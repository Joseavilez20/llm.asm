; ============================================================================
; os/boot_limine.asm — Native 64-bit Limine UEFI Entrypoint for asm-llm OS
;
; Boots directly in 64-bit Long Mode via Limine (v8/v9/v10):
;   - Requests HHDM, Framebuffer (UEFI GOP), Memory Map, Modules, SMP, Kernel File
;   - Loads 32-entry 64-bit exception IDT using Limine's active CS selector
;   - Enables SSE / AVX / AVX2 / FMA / F16C + MXCSR
;   - Enters kernel_main
; ============================================================================

bits 64
default rel

%include "os_constants.inc"

extern kernel_main
extern serial_putc
extern console_write_cstr
extern write_hex64_raw

global _start
global enable_avx_fpu
global idt_load
global idt64_ptr
global g_boot_tsc
global g_has_avx2_fma
global g_fb_ptr
global g_fb_pitch
global g_fb_width
global g_fb_height
global g_limine_hhdm
global g_limine_memmap
global g_limine_mod_resp
global g_limine_smp_resp
global g_limine_kfile_resp
global g_limine_kphys
global g_limine_kvirt

%define LIMINE_COMMON_MAGIC_0 0xc7b1dd30df4c8b88
%define LIMINE_COMMON_MAGIC_1 0x0a82e883a194f07b

; ============================================================================
; Limine Boot Protocol Requests (kept alive across --gc-sections)
; ============================================================================
section .limine_requests alloc write align=8

; Base Revision 3 (compatible with Limine v8/v9/v10)
limine_base_revision:
    dq 0xf9562b2d5c95a6c8, 0x6a7b384944536bdc, 3

limine_hhdm_req:
    dq LIMINE_COMMON_MAGIC_0, LIMINE_COMMON_MAGIC_1
    dq 0x48dcf1cb8ad2b852, 0x63984e959a98244b
    dq 0                                ; revision
    dq 0                                ; response ptr (filled by Limine)

limine_fb_req:
    dq LIMINE_COMMON_MAGIC_0, LIMINE_COMMON_MAGIC_1
    dq 0x9d5827dcd881dd75, 0xa3148604f6fab11b
    dq 0
    dq 0

limine_memmap_req:
    dq LIMINE_COMMON_MAGIC_0, LIMINE_COMMON_MAGIC_1
    dq 0x67cf3d9d378a806f, 0xe304acdfc50c3c62
    dq 0
    dq 0

limine_mod_req:
    dq LIMINE_COMMON_MAGIC_0, LIMINE_COMMON_MAGIC_1
    dq 0x3e7e279702be32af, 0xca1c4f3bd1280cee
    dq 0
    dq 0

limine_smp_req:
    dq LIMINE_COMMON_MAGIC_0, LIMINE_COMMON_MAGIC_1
    dq 0x95a67b819a1b857e, 0xa0b61b723b6a73e0
    dq 0
    dq 0
    dq 0                                ; flags = 0


limine_kaddr_req:
    dq LIMINE_COMMON_MAGIC_0, LIMINE_COMMON_MAGIC_1
    dq 0x71ba76863cc55f63, 0xb2644a48c516a487
    dq 0
    dq 0

limine_kfile_req:
    dq LIMINE_COMMON_MAGIC_0, LIMINE_COMMON_MAGIC_1
    dq 0xad97e90e83f1ed67, 0x31eb5d1c5ff23b69
    dq 0
    dq 0

; ============================================================================
; 64-bit Long Mode Entry (Limine jumps directly here)
; ============================================================================
section .text

_start:
    cli
    cld

    ; Capture earliest RDTSC
    rdtsc
    shl     rdx, 32
    or      rax, rdx
    mov     [rel g_boot_tsc], rax

    ; Switch to our own 16-byte-aligned BSP stack
    lea     rsp, [rel bsp_stack_top]
    and     rsp, -16
    push    0
    popfq

    ; Install minimal 32-entry exception IDT using Limine's active CS
    call    idt_setup_and_load

    ; Extract Limine responses into globals
    mov     rax, [rel limine_hhdm_req + 40]
    test    rax, rax
    jz      .no_hhdm
    mov     rax, [rax + 8]              ; hhdm->offset
    mov     [rel g_limine_hhdm], rax
.no_hhdm:

    mov     rax, [rel limine_memmap_req + 40]
    mov     [rel g_limine_memmap], rax

    mov     rax, [rel limine_mod_req + 40]
    mov     [rel g_limine_mod_resp], rax

    mov     rax, [rel limine_smp_req + 40]
    mov     [rel g_limine_smp_resp], rax


    mov     rax, [rel limine_kaddr_req + 40]
    test    rax, rax
    jz      .no_kaddr
    mov     rcx, [rax + 8]              ; physical_base
    mov     [rel g_limine_kphys], rcx
    mov     rcx, [rax + 16]             ; virtual_base
    mov     [rel g_limine_kvirt], rcx
.no_kaddr:
    mov     rax, [rel limine_kfile_req + 40]
    mov     [rel g_limine_kfile_resp], rax

    ; Framebuffer response: [resp+8]=count, [resp+16]=framebuffers**
    mov     rax, [rel limine_fb_req + 40]
    test    rax, rax
    jz      .no_fb
    cmp     qword [rax + 8], 0
    je      .no_fb
    mov     rax, [rax + 16]             ; framebuffers**
    mov     rax, [rax]                  ; framebuffers[0]
    test    rax, rax
    jz      .no_fb
    cmp     word [rax + 32], 32         ; bpp == 32?
    jne     .no_fb
    mov     rcx, [rax + 0]              ; address (HHDM-mapped WC)
    mov     [rel g_fb_ptr], rcx
    mov     ecx, [rax + 8]              ; width
    mov     [rel g_fb_width], ecx
    mov     ecx, [rax + 16]             ; height
    mov     [rel g_fb_height], ecx
    mov     ecx, [rax + 24]             ; pitch
    mov     [rel g_fb_pitch], ecx
.no_fb:

    ; Check CPUID for XSAVE + AVX + FMA + F16C + AVX2
    call    check_cpu_features
    mov     [rel g_has_avx2_fma], eax
    test    eax, eax
    jz      .skip_avx
    call    enable_avx_fpu
.skip_avx:

    call    kernel_main

.halt_forever:
    cli
    hlt
    jmp     .halt_forever

; ----------------------------------------------------------------------------
; uint32 check_cpu_features(void) -> eax = 1 if XSAVE+AVX+FMA+F16C+AVX2
; ----------------------------------------------------------------------------
check_cpu_features:
    push    rbx
    mov     eax, 1
    cpuid
    mov     edx, (1 << 12) | (1 << 26) | (1 << 28) | (1 << 29)
    and     ecx, edx
    cmp     ecx, edx
    jne     .no

    xor     eax, eax
    cpuid
    cmp     eax, 7
    jb      .no

    mov     eax, 7
    xor     ecx, ecx
    cpuid
    test    ebx, (1 << 5)
    jz      .no

    mov     eax, 1
    pop     rbx
    ret
.no:
    xor     eax, eax
    pop     rbx
    ret

; ----------------------------------------------------------------------------
; void enable_avx_fpu(void)
; ----------------------------------------------------------------------------
enable_avx_fpu:
    mov     rax, cr0
    and     ax, 0xFFFB                  ; clear CR0.EM
    or      ax, 0x0002                  ; set CR0.MP
    mov     cr0, rax

    mov     rax, cr4
    or      eax, (1 << 9) | (1 << 10) | (1 << 18) ; OSFXSR | OSXMMEXCPT | OSXSAVE
    mov     cr4, rax

    xor     ecx, ecx                    ; XCR0
    xgetbv
    or      eax, 7                      ; x87 | SSE | AVX
    xsetbv

    fninit
    ldmxcsr [rel default_mxcsr]
    ret

; ----------------------------------------------------------------------------
; Minimal 64-bit Exception IDT (vectors 0..31), auto-detects active CS
; ----------------------------------------------------------------------------
idt_setup_and_load:
    lea     rdi, [rel idt64]
    lea     rsi, [rel isr_stub_table]
    mov     r8w, cs                     ; Limine's active 64-bit code selector
    xor     ecx, ecx
.fill:
    cmp     ecx, 32
    jae     .load
    mov     rax, [rsi + rcx*8]
    mov     [rdi + 0], ax
    mov     [rdi + 2], r8w
    mov     byte [rdi + 4], 0
    mov     byte [rdi + 5], 0x8E
    shr     rax, 16
    mov     [rdi + 6], ax
    shr     rax, 16
    mov     [rdi + 8], eax
    mov     dword [rdi + 12], 0
    add     rdi, 16
    inc     ecx
    jmp     .fill
.load:
    lidt    [rel idt64_ptr]
    ret

idt_load:
    lidt    [rel idt64_ptr]
    ret

isr_common:
    mov     r12, [rsp + 0]              ; vec
    mov     r13, [rsp + 8]              ; err
    mov     r14, [rsp + 16]             ; rip
    and     rsp, -16
    lea     rdi, [rel msg_exc_hdr]
    call    console_write_cstr
    mov     rdi, r12
    call    write_hex64_raw
    lea     rdi, [rel msg_exc_rip]
    call    console_write_cstr
    mov     rdi, r14
    call    write_hex64_raw
    lea     rdi, [rel msg_exc_err]
    call    console_write_cstr
    mov     rdi, r13
    call    write_hex64_raw
    lea     rdi, [rel msg_exc_cr2]
    call    console_write_cstr
    mov     rdi, cr2
    call    write_hex64_raw
    mov     al, 10
    call    serial_putc
.hang:
    cli
    hlt
    jmp     .hang

%macro ISR_NOERR 1
isr_stub_%1:
    push    qword 0
    push    qword %1
    jmp     isr_common
%endmacro

%macro ISR_ERR 1
isr_stub_%1:
    push    qword %1
    jmp     isr_common
%endmacro

ISR_NOERR 0
ISR_NOERR 1
ISR_NOERR 2
ISR_NOERR 3
ISR_NOERR 4
ISR_NOERR 5
ISR_NOERR 6
ISR_NOERR 7
ISR_ERR   8
ISR_NOERR 9
ISR_ERR   10
ISR_ERR   11
ISR_ERR   12
ISR_ERR   13
ISR_ERR   14
ISR_NOERR 15
ISR_NOERR 16
ISR_ERR   17
ISR_NOERR 18
ISR_NOERR 19
ISR_NOERR 20
ISR_ERR   21
ISR_NOERR 22
ISR_NOERR 23
ISR_NOERR 24
ISR_NOERR 25
ISR_NOERR 26
ISR_NOERR 27
ISR_NOERR 28
ISR_ERR   29
ISR_ERR   30
ISR_NOERR 31

section .rodata
align 8
idt64_ptr:
    dw 32 * 16 - 1
    dq idt64

align 8
isr_stub_table:
%assign i 0
%rep 32
    dq isr_stub_%+i
%assign i i+1
%endrep

align 4
default_mxcsr:  dd 0x00001F80

msg_exc_hdr:    db 10, "[PANIC] CPU Exception vec=0x", 0
msg_exc_rip:    db " RIP=0x", 0
msg_exc_err:    db " ERR=0x", 0
msg_exc_cr2:    db " CR2=0x", 0

section .bss
alignb 16
idt64:          resb 32 * 16

alignb 16
bsp_stack:      resb BSP_STACK_SIZE
bsp_stack_top:

alignb 8
g_boot_tsc:          resq 1
g_has_avx2_fma:      resd 1
alignb 8
g_fb_ptr:            resq 1
g_fb_pitch:          resd 1
g_fb_width:          resd 1
g_fb_height:         resd 1
alignb 8
g_limine_hhdm:       resq 1
g_limine_memmap:     resq 1
g_limine_mod_resp:   resq 1
g_limine_smp_resp:   resq 1
g_limine_kfile_resp: resq 1
g_limine_kphys:      resq 1
g_limine_kvirt:      resq 1
