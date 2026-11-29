; ============================================================================
; os/smp_limine.asm — Native 64-bit Limine SMP Engine + Lock-Free Matmul Pool
; ============================================================================

bits 64
default rel

%include "constants.inc"
%include "os_constants.inc"

%ifndef FAST_Q8
%define FAST_Q8 1
%endif

extern idt64_ptr
extern enable_avx_fpu
extern timer_ns
extern g_limine_smp_resp
extern matmul_q8_0_range
%if FAST_Q8
extern quantize_x_q8_0
extern gqa_attn_range
%endif

section .text

global smp_init
global tp_shutdown
global tp_matmul_q8_0
%if FAST_Q8
global tp_gqa_attn
%endif
global g_smp_total_cpus
global g_smp_online_cpus

; ----------------------------------------------------------------------------
; uint64 smp_init(uint64 max_threads in rdi; 0 = use all detected CPUs)
; Wakes APs directly in 64-bit Long Mode via Limine's limine_smp_info->goto_address.
; ----------------------------------------------------------------------------
smp_init:
    push    rbx
    push    rbp
    push    r12
    push    r13
    push    r14
    push    r15

    mov     r12, rdi                    ; requested max_threads (0 = all)

    mov     qword [rel tp_n_threads], 1
    mov     dword [rel tp_gen], 0
    mov     dword [rel tp_stop], 0
    mov     dword [rel smp_next_tid], 1
    mov     dword [rel g_smp_online_cpus], 1
    mov     dword [rel g_smp_total_cpus], 1

    ; Zero completion array
    lea     rdi, [rel tp_done_arr]
    xor     eax, eax
    mov     ecx, (OS_MAX_CPUS * 64) / 4
    rep     stosd

    mov     rax, [rel g_limine_smp_resp]
    test    rax, rax
    jz      .done

    mov     r13d, [rax + 12]            ; bsp_lapic_id
    mov     r14, [rax + 16]             ; cpu_count
    mov     r15, [rax + 24]             ; cpus**
    test    r14, r14
    jz      .done

    mov     [rel g_smp_total_cpus], r14d

    ; If explicitly requested 1 thread, skip waking APs
    cmp     r12, 1
    je      .done
    cmp     r14, 1
    jbe     .done

    ; Target number of APs to wake = min(cpu_count - 1, OS_MAX_CPUS - 1, max_threads - 1)
    lea     rbp, [r14 - 1]
    test    r12, r12
    jz      .chk_max
    lea     rax, [r12 - 1]
    cmp     rbp, rax
    jbe     .chk_max
    mov     rbp, rax
.chk_max:
    cmp     rbp, OS_MAX_CPUS - 1
    jbe     .wake_loop_init
    mov     rbp, OS_MAX_CPUS - 1

.wake_loop_init:
    xor     ebx, ebx                    ; i = 0
    xor     ecx, ecx                    ; woken_sent = 0
.wake_lp:
    cmp     rbx, r14
    jae     .wait_aps
    cmp     rcx, rbp
    jae     .wait_aps
    mov     rdx, [r15 + rbx*8]          ; limine_smp_info*
    cmp     dword [rdx + 4], r13d       ; lapic_id == bsp_lapic_id?
    je      .wake_next
    lea     rax, [rel ap_entry64_limine]
    xchg    [rdx + 16], rax             ; atomic write to goto_address
    inc     rcx
.wake_next:
    inc     rbx
    jmp     .wake_lp

.wait_aps:
    ; Wait up to 200 ms for all woken APs to check in
    lea     rbp, [rcx + 1]              ; expected online CPUs
    call    timer_ns
    mov     r14, rax
    add     r14, 200000000              ; 200 ms deadline
.wait_lp:
    mov     eax, [rel g_smp_online_cpus]
    cmp     rax, rbp
    jae     .ready
    call    timer_ns
    cmp     rax, r14
    jae     .ready
    pause
    jmp     .wait_lp

.ready:
    mov     eax, [rel g_smp_online_cpus]
    test    r12, r12
    jz      .cap_cnt
    cmp     rax, r12
    jbe     .cap_cnt
    mov     rax, r12
.cap_cnt:
    cmp     rax, OS_MAX_CPUS
    jbe     .store_cnt
    mov     rax, OS_MAX_CPUS
.store_cnt:
    mov     [rel tp_n_threads], rax

.done:
    mov     rax, [rel tp_n_threads]
    pop     r15
    pop     r14
    pop     r13
    pop     r12
    pop     rbp
    pop     rbx
    ret

; ============================================================================
; 64-bit AP Worker Entrypoint (called directly by Limine on 64 KiB AP stack)
; ============================================================================
ap_entry64_limine:
    cli
    cld
    and     rsp, -16
    push    0
    popfq

    lidt    [rel idt64_ptr]
    call    enable_avx_fpu

    ; Atomically claim unique worker tid = 1, 2, 3, ...
    mov     eax, 1
    lock xadd dword [rel smp_next_tid], eax
    mov     r12d, eax
    cmp     r12, OS_MAX_CPUS
    jae     .ap_halt

    lock inc dword [rel g_smp_online_cpus]

    ; Enter lock-free spin-barrier matmul worker loop (identical math to Phase 1!)
    xor     r13d, r13d                  ; my_gen = 0
.worker_wait:
    mov     eax, [rel tp_gen]
    cmp     eax, r13d
    jne     .got_job
    pause
    jmp     .worker_wait

.got_job:
    cmp     dword [rel tp_stop], 0
    jne     .ap_halt
    mov     r13d, eax                   ; latch new generation

    ; Only participate if tid < tp_n_threads
    mov     r8, [rel tp_n_threads]
    cmp     r12, r8
    jae     .job_done

    ; Deterministic balanced row/head slice [r0, r1) for tid = r12
    mov     rcx, [rel tp_M]
%if FAST_Q8
    lea     r9, [r8 - 1]                ; N - 1
    mov     rax, rcx
    imul    rax, r12
    add     rax, r9
    xor     edx, edx
    div     r8
    mov     r14, rax                    ; r0

    lea     rax, [r12 + 1]
    cmp     rax, r8
    je      .last_slice
    imul    rax, rcx
    add     rax, r9
    xor     edx, edx
    div     r8
    mov     r15, rax                    ; r1
    jmp     .run_slice
%else
    mov     r9, rcx
    shr     r9, 2                       ; blocks4 = M / 4

    mov     rax, r9
    imul    rax, r12
    xor     edx, edx
    div     r8
    shl     rax, 2
    mov     r14, rax                    ; r0

    lea     rax, [r12 + 1]
    cmp     rax, r8
    je      .last_slice
    imul    rax, r9
    xor     edx, edx
    div     r8
    shl     rax, 2
    mov     r15, rax                    ; r1
    jmp     .run_slice
%endif
.last_slice:
    mov     r15, rcx                    ; r1 = M

.run_slice:
    cmp     r15, r14
    jle     .job_done

    mov     rdi, [rel tp_W]
    mov     rsi, [rel tp_x]
    mov     rdx, [rel tp_out]
    mov     rcx, [rel tp_K]
%if FAST_Q8
    test    rcx, rcx
    jz      .run_attn
%endif
    mov     r8,  r14                    ; r0
    mov     r9,  r15                    ; r1
    call    matmul_q8_0_range
    jmp     .job_done
%if FAST_Q8
.run_attn:
    mov     rcx, r14                    ; h0
    mov     r8,  r15                    ; h1
    call    gqa_attn_range
%endif

.job_done:
    ; Lock-free TSO release store to this core's private 64B cache line
    lea     rax, [rel tp_done_arr]
    mov     rcx, r12
    shl     rcx, 6                      ; tid * 64
    mov     [rax + rcx], r13d
    jmp     .worker_wait

.ap_halt:
    cli
    hlt
    jmp     .ap_halt

; ----------------------------------------------------------------------------
; void tp_shutdown(void) — halts all AP workers cleanly
; ----------------------------------------------------------------------------
tp_shutdown:
    cmp     dword [rel g_smp_online_cpus], 1
    jle     .ret
    mov     dword [rel tp_stop], 1
    lock inc dword [rel tp_gen]
.ret:
    ret

; ----------------------------------------------------------------------------
; void tp_matmul_q8_0(const void *W, const float *x, float *out, uint64 M, uint64 K)
; Exact same ABI and 4-row-aligned partitioning as Phase 1 src/threads.asm!
; ----------------------------------------------------------------------------
tp_matmul_q8_0:
%if FAST_Q8
    ; Quantize input vector x[0..K-1] to Q8_0 ONCE before waking AP cores
    push    rdi
    push    rsi
    push    rdx
    push    rcx
    push    r8
    mov     rdi, rsi                    ; x
    mov     rsi, r8                     ; K
    call    quantize_x_q8_0
    pop     r8
    pop     rcx
    pop     rdx
    pop     rsi
    pop     rdi
%endif
    mov     rax, [rel tp_n_threads]
    cmp     rax, 1
    jle     .single_thread

    push    rbx
    push    r12
    sub     rsp, 8                      ; 16B aligned
    mov     rbx, rax                    ; n_threads

    mov     [rel tp_W], rdi
    mov     [rel tp_x], rsi
    mov     [rel tp_out], rdx
    mov     [rel tp_M], rcx
    mov     [rel tp_K], r8

    ; Full memory barrier + broadcast new generation to all spinning APs
    mov     r12d, 1
    lock xadd dword [rel tp_gen], r12d
    inc     r12d                        ; r12d = new_gen

.run_bsp_slice:
    ; Run BSP's own slice (tid = 0)
    mov     rax, [rel tp_M]
%if FAST_Q8
    lea     rax, [rax + rbx - 1]
    xor     edx, edx
    div     rbx                         ; r1 for tid = 0: ceil(M / N)
%else
    shr     rax, 2                      ; blocks4
    xor     edx, edx
    div     rbx
    shl     rax, 2                      ; r1 for tid = 0
%endif
    test    rax, rax
    jz      .wait_workers

    mov     rdi, [rel tp_W]
    mov     rsi, [rel tp_x]
    mov     rdx, [rel tp_out]
    mov     rcx, [rel tp_K]
%if FAST_Q8
    test    rcx, rcx
    jz      .bsp_attn
%endif
    xor     r8d, r8d                    ; r0 = 0
    mov     r9,  rax                    ; r1
    call    matmul_q8_0_range
    jmp     .wait_workers
%if FAST_Q8
.bsp_attn:
    xor     ecx, ecx                    ; h0 = 0
    mov     r8,  rax                    ; h1
    call    gqa_attn_range
%endif

.wait_workers:
    ; Spin-wait for each worker tid = 1 .. n_threads - 1
    lea     rdi, [rel tp_done_arr]
    mov     rcx, 1
.wait_tid:
    cmp     rcx, rbx
    jae     .all_done
    mov     rdx, rcx
    shl     rdx, 6
.spin_tid:
    cmp     dword [rdi + rdx], r12d
    je      .next_tid
    pause
    jmp     .spin_tid
.next_tid:
    inc     rcx
    jmp     .wait_tid

.all_done:
    lfence
    add     rsp, 8
    pop     r12
    pop     rbx
    ret

.single_thread:
    mov     r9,  rcx                    ; r1 = M
    mov     rcx, r8                     ; K
    xor     r8d, r8d                    ; r0 = 0
    jmp     matmul_q8_0_range

%if FAST_Q8
; ----------------------------------------------------------------------------
; void tp_gqa_attn(uint64 layer_kv_base, uint64 pos, uint64 scale_gqa_packed,
;                  uint64 n_heads)
; Dispatches GQA attention across SMP AP cores (tp_K = 0 signals attn job).
; ----------------------------------------------------------------------------
tp_gqa_attn:
    mov     rax, [rel tp_n_threads]
    cmp     rax, 1
    jle     .attn_single

    push    rbx
    push    r12
    sub     rsp, 8
    mov     rbx, rax

    mov     [rel tp_W], rdi
    mov     [rel tp_x], rsi
    mov     [rel tp_out], rdx
    mov     [rel tp_M], rcx
    mov     qword [rel tp_K], 0

    mov     r12d, 1
    lock xadd dword [rel tp_gen], r12d
    inc     r12d
    jmp     tp_matmul_q8_0.run_bsp_slice

.attn_single:
    mov     r8, rcx                     ; h1 = n_heads
    xor     ecx, ecx                    ; h0 = 0
    jmp     gqa_attn_range
%endif



section .bss
alignb 64
tp_done_arr:      resb OS_MAX_CPUS * 64
alignb 8
tp_n_threads:     resq 1
tp_W:             resq 1
tp_x:             resq 1
tp_out:           resq 1
tp_M:             resq 1
tp_K:             resq 1
tp_gen:           resd 1
tp_stop:          resd 1
smp_next_tid:     resd 1
g_smp_total_cpus: resd 1
g_smp_online_cpus: resd 1
