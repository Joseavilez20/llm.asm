; ============================================================================
; os/drivers.asm — Pure x86-64 Bare-Metal Hardware Drivers
;
;   1. COM1 Serial UART (0x3F8, 115200 8N1) — raw UTF-8 TX & RX
;   2. VGA Text Mode (0xB8000, 80x25, color attributes, HW cursor, scrolling,
;      clean UTF-8 decoder with Cyrillic transliteration on VGA)
;   3. PS/2 Keyboard Controller (0x60/0x64 polling, scancode set 1 -> ASCII)
;   4. PIT Channel 2 + RDTSC calibrated nanosecond timer & microsecond delay
;   5. QEMU / Bochs / ACPI clean poweroff
; ============================================================================

bits 64
default rel

%include "os_constants.inc"

section .text

global serial_init
global serial_putc
global serial_try_getc
global vga_clear
global vga_set_color
global vga_putc_utf8
global console_write
global console_write_cstr
global console_putc
global console_readline
global ps2_try_getc
global pit_delay_us
global timer_init
global timer_ns
global qemu_shutdown
global g_tsc_hz
global g_tsc_mhz

extern g_boot_tsc
extern g_fb_ptr
extern g_fb_pitch
extern g_fb_width
extern g_fb_height

; ============================================================================
; 1. COM1 Serial Driver (0x3F8, 115200 8N1)
; ============================================================================
serial_init:
    ; Probe 16550 scratch register (COM1_PORT + 7) & LSR to detect real UART
    mov     dx, COM1_PORT + 7
    mov     al, 0x5A
    out     dx, al
    in      al, dx
    cmp     al, 0x5A
    jne     .no_serial
    mov     dx, COM1_LSR
    in      al, dx
    cmp     al, 0xFF
    je      .no_serial

    mov     byte [rel g_has_serial], 1

    mov     dx, COM1_IER
    xor     al, al
    out     dx, al                      ; Disable interrupts

    mov     dx, COM1_LCR
    mov     al, 0x80                    ; Enable DLAB
    out     dx, al

    mov     dx, COM1_PORT
    mov     al, 0x01                    ; Divisor low = 1 (115200 baud)
    out     dx, al
    mov     dx, COM1_IER
    xor     al, al                      ; Divisor high = 0
    out     dx, al

    mov     dx, COM1_LCR
    mov     al, 0x03                    ; 8 bits, no parity, 1 stop bit, DLAB=0
    out     dx, al

    mov     dx, COM1_FCR
    mov     al, 0xC7                    ; Enable FIFO, clear TX/RX, 14-byte thresh
    out     dx, al

    mov     dx, COM1_MCR
    mov     al, 0x03                    ; DTR + RTS
    out     dx, al
    ret
.no_serial:
    mov     byte [rel g_has_serial], 0
    ret

; void serial_putc(uint8 al) — no-op when COM1 is absent; bounded wait prevents hangs
serial_putc:
    cmp     byte [rel g_has_serial], 0
    je      .done
    push    rcx
    mov     r8b, al
    mov     dx, COM1_LSR
    mov     ecx, 65536
.wait:
    in      al, dx
    test    al, 0x20                    ; THRE (Transmit Holding Register Empty)
    jnz     .send
    dec     ecx
    jnz     .wait
    pop     rcx
    ret
.send:
    mov     dx, COM1_PORT
    mov     al, r8b
    out     dx, al
    pop     rcx
.done:
    ret

; int32 serial_try_getc(void) -> eax = byte (0..255) or -1 if empty/absent
serial_try_getc:
    cmp     byte [rel g_has_serial], 0
    je      .none
    mov     dx, COM1_LSR
    in      al, dx
    cmp     al, 0xFF
    je      .none
    test    al, 0x01                    ; DR (Data Ready)
    jz      .none
    mov     dx, COM1_PORT
    xor     eax, eax
    in      al, dx
    ret
.none:
    mov     eax, -1
    ret

; ============================================================================
; 2. VGA Text Mode Driver (0xB8000, 80x25)
; ============================================================================

; void vga_clear(uint8 attr in dil)
vga_clear:
    mov     [rel vga_attr], dil
    mov     dword [rel vga_row], 0
    mov     dword [rel vga_col], 0
    mov     dword [rel utf8_rem], 0
    mov     dword [rel utf8_cp], 0

    cmp     qword [rel g_fb_ptr], 0
    jne     .fb_clear

    movzx   eax, dil
    shl     eax, 8
    or      eax, 0x20                   ; space + attr
    mov     edx, eax
    shl     eax, 16
    or      eax, edx                    ; 2 cells in eax
    mov     rdi, VGA_MEM
    mov     ecx, (VGA_COLS * VGA_ROWS) / 2
    rep     stosd
    call    vga_update_cursor
    ret

.fb_clear:
    movzx   eax, dil
    shr     eax, 4
    and     eax, 0x0F
    lea     rdx, [rel vga_palette_rgb32]
    mov     r9d, [rdx + rax*4]          ; background RGB32
    mov     r10, [rel g_fb_ptr]
    mov     r8d, [rel g_fb_pitch]
    mov     r11d, [rel g_fb_width]
    mov     edx, [rel g_fb_height]
    test    edx, edx
    jz      .fb_clr_done
    cld
.fb_clr_row:
    mov     rdi, r10
    mov     ecx, r11d
    mov     eax, r9d
    rep     stosd
    add     r10, r8
    dec     edx
    jnz     .fb_clr_row
.fb_clr_done:
    ret

; void vga_set_color(uint8 attr in dil)
vga_set_color:
    mov     [rel vga_attr], dil
    ret

; Internal: update hardware VGA cursor via CRTC 0x3D4/0x3D5 (no-op in UEFI FB mode)
vga_update_cursor:
    cmp     qword [rel g_fb_ptr], 0
    jne     .done
    mov     eax, [rel vga_row]
    imul    eax, eax, VGA_COLS
    add     eax, [rel vga_col]
    mov     ecx, eax

    mov     dx, VGA_CRTC_IDX
    mov     al, 0x0F                    ; Cursor Location Low
    out     dx, al
    mov     dx, VGA_CRTC_DATA
    mov     al, cl
    out     dx, al

    mov     dx, VGA_CRTC_IDX
    mov     al, 0x0E                    ; Cursor Location High
    out     dx, al
    mov     dx, VGA_CRTC_DATA
    mov     al, ch
    out     dx, al
.done:
    ret

; Internal: draw 8x16 glyph for ASCII byte (al) at (edi = col, esi = row) on UEFI FB
; Preserves all callee-saved registers.
fb_draw_char:
    push    rbx
    push    r12
    push    r13

    mov     ecx, [rel g_fb_width]
    shr     ecx, 3                      ; max_cols = width / 8
    cmp     edi, ecx
    jae     .done
    mov     ecx, [rel g_fb_height]
    shr     ecx, 4                      ; max_rows = height / 16
    cmp     esi, ecx
    jae     .done

    ; Map VGA 4-bit fg/bg nibbles to 32-bit XRGB8888 (default 0x0F if attr == 0)
    movzx   ecx, byte [rel vga_attr]
    test    cl, cl
    jnz     .have_attr
    mov     cl, 0x0F
.have_attr:
    lea     rbx, [rel vga_palette_rgb32]
    mov     edx, ecx
    and     edx, 0x0F
    mov     r12d, [rbx + rdx*4]         ; fg color
    shr     ecx, 4
    and     ecx, 0x0F
    mov     r13d, [rbx + rcx*4]         ; bg color

    ; Glyph pointer: font8x16 + (ascii - 0x20) * 16
    movzx   eax, al
    sub     eax, 0x20
    shl     eax, 4
    lea     r9, [rel font8x16]
    add     r9, rax                     ; r9 = glyph ptr (16 bytes)

    ; Destination pixel pointer: g_fb_ptr + (row * 16) * pitch + col * 32
    mov     r8d, [rel g_fb_pitch]       ; zero-extended to r8
    mov     eax, esi
    shl     eax, 4                      ; row * 16
    imul    rax, r8                     ; (row * 16) * pitch
    mov     ecx, edi
    shl     ecx, 5                      ; col * 8 * 4 = col * 32
    add     rax, rcx
    add     rax, [rel g_fb_ptr]         ; rax = top-left pixel ptr

    xor     ecx, ecx                    ; y = 0..15
.row_lp:
    mov     dl, [r9 + rcx]              ; 8-bit glyph row (MSB = leftmost)
    xor     r10d, r10d                  ; x = 0..7
.col_lp:
    shl     dl, 1
    mov     r11d, r13d                  ; bg
    cmovc   r11d, r12d                  ; fg if bit was 1
    mov     [rax + r10*4], r11d
    inc     r10d
    cmp     r10d, 8
    jb      .col_lp

    add     rax, r8                     ; next scanline
    inc     ecx
    cmp     ecx, 16
    jb      .row_lp

.done:
    pop     r13
    pop     r12
    pop     rbx
    ret

; Internal: scroll screen up by 1 text line (UEFI FB or legacy VGA)
vga_scroll:
    push    rdi
    push    rsi
    push    rcx
    cmp     qword [rel g_fb_ptr], 0
    jne     .fb_scroll

    mov     rdi, VGA_MEM
    mov     rsi, VGA_MEM + (VGA_COLS * 2)
    mov     ecx, ((VGA_ROWS - 1) * VGA_COLS) / 2
    rep     movsd

    ; Clear bottom row with current attribute
    movzx   eax, byte [rel vga_attr]
    shl     eax, 8
    or      eax, 0x20
    mov     edx, eax
    shl     eax, 16
    or      eax, edx
    mov     ecx, VGA_COLS / 2
    rep     stosd
    mov     dword [rel vga_row], VGA_ROWS - 1
    pop     rcx
    pop     rsi
    pop     rdi
    ret

.fb_scroll:
    mov     r8d, [rel g_fb_pitch]
    mov     r9d, [rel g_fb_width]
    mov     edx, [rel g_fb_height]
    shr     edx, 4                      ; max_rows = height / 16
    cmp     edx, 1
    jbe     .fb_scroll_top

    mov     eax, edx
    dec     eax
    mov     [rel vga_row], eax
    shl     eax, 4                      ; copy_scanlines = (max_rows - 1) * 16

    mov     r10, [rel g_fb_ptr]         ; dst row ptr
    mov     r11, r8
    shl     r11, 4                      ; 16 * pitch
    add     r11, r10                    ; src row ptr
    cld
.fb_copy_lp:
    mov     rdi, r10
    mov     rsi, r11
    mov     ecx, r9d
    rep     movsd
    add     r10, r8
    add     r11, r8
    dec     eax
    jnz     .fb_copy_lp

    ; Clear bottom 16 scanlines with background color
    movzx   eax, byte [rel vga_attr]
    shr     eax, 4
    and     eax, 0x0F
    lea     rdx, [rel vga_palette_rgb32]
    mov     edx, [rdx + rax*4]          ; bg RGB32
    mov     eax, 16
.fb_bot_lp:
    mov     rdi, r10
    mov     ecx, r9d
    push    rax
    mov     eax, edx
    rep     stosd
    pop     rax
    add     r10, r8
    dec     eax
    jnz     .fb_bot_lp
    jmp     .fb_scroll_done

.fb_scroll_top:
    mov     dword [rel vga_row], 0
.fb_scroll_done:
    pop     rcx
    pop     rsi
    pop     rdi
    ret

; Internal: emit a single ASCII byte (al) to UEFI FB or VGA text buffer
vga_emit_ascii:
    cmp     al, 10                      ; '\n'
    je      .newline
    cmp     al, 13                      ; '\r'
    je      .cr
    cmp     al, 8                       ; '\b'
    je      .bs
    cmp     al, 9                       ; '\t'
    je      .tab

    ; Printable ASCII 0x20..0x7E
    cmp     al, 0x20
    jb      .ret
    cmp     al, 0x7E
    ja      .ret

    cmp     qword [rel g_fb_ptr], 0
    jne     .fb_print

    mov     ecx, [rel vga_row]
    imul    ecx, ecx, VGA_COLS
    add     ecx, [rel vga_col]
    mov     ah, [rel vga_attr]
    mov     rdx, VGA_MEM
    mov     [rdx + rcx*2], ax

    mov     eax, [rel vga_col]
    inc     eax
    cmp     eax, VGA_COLS
    jb      .store_col
    xor     eax, eax
    mov     [rel vga_col], eax
    jmp     .advance_row

.fb_print:
    mov     edi, [rel vga_col]
    mov     esi, [rel vga_row]
    call    fb_draw_char

    mov     ecx, [rel g_fb_width]
    shr     ecx, 3                      ; max_cols
    mov     eax, [rel vga_col]
    inc     eax
    cmp     eax, ecx
    jb      .store_col
    xor     eax, eax
    mov     [rel vga_col], eax
    jmp     .advance_row

.store_col:
    mov     [rel vga_col], eax
    ret

.cr:
    mov     dword [rel vga_col], 0
    ret

.bs:
    mov     eax, [rel vga_col]
    test    eax, eax
    jz      .ret
    dec     eax
    mov     [rel vga_col], eax
    cmp     qword [rel g_fb_ptr], 0
    jne     .fb_bs
    mov     ecx, [rel vga_row]
    imul    ecx, ecx, VGA_COLS
    add     ecx, eax
    mov     ah, [rel vga_attr]
    mov     al, ' '
    mov     rdx, VGA_MEM
    mov     [rdx + rcx*2], ax
    ret
.fb_bs:
    mov     edi, eax
    mov     esi, [rel vga_row]
    mov     al, ' '
    call    fb_draw_char
    ret

.tab:
    mov     al, ' '
    call    vga_emit_ascii
    mov     eax, [rel vga_col]
    test    eax, 3
    jnz     .tab
    ret

.newline:
    mov     dword [rel vga_col], 0
.advance_row:
    mov     ecx, VGA_ROWS
    cmp     qword [rel g_fb_ptr], 0
    je      .chk_row
    mov     ecx, [rel g_fb_height]
    shr     ecx, 4                      ; max_rows = height / 16
.chk_row:
    mov     eax, [rel vga_row]
    inc     eax
    cmp     eax, ecx
    jb      .store_row
    call    vga_scroll
    ret
.store_row:
    mov     [rel vga_row], eax
.ret:
    ret

; void vga_putc_utf8(uint8 byte in dil)
; Streams UTF-8 bytes cleanly onto VGA text mode:
;   - ASCII passes straight through
;   - Cyrillic (U+0410..U+044F, U+0401, U+0451) transliterates cleanly to ASCII
;   - Common Unicode dashes/quotes map to '-', '\'', '"'
;   - Other non-ASCII renders as '?' (COM1 serial ALWAYS gets raw UTF-8!)
vga_putc_utf8:
    movzx   eax, dil
    cmp     eax, 0x80
    jb      .ascii_fast

    ; Continuation byte 10xxxxxx?
    mov     ecx, eax
    and     ecx, 0xC0
    cmp     ecx, 0x80
    je      .cont

    ; Leading byte of multi-byte UTF-8 sequence
    cmp     eax, 0xE0
    jb      .lead2
    cmp     eax, 0xF0
    jb      .lead3
    ; 4-byte sequence
    and     eax, 0x07
    mov     [rel utf8_cp], eax
    mov     dword [rel utf8_rem], 3
    ret
.lead3:
    and     eax, 0x0F
    mov     [rel utf8_cp], eax
    mov     dword [rel utf8_rem], 2
    ret
.lead2:
    and     eax, 0x1F
    mov     [rel utf8_cp], eax
    mov     dword [rel utf8_rem], 1
    ret

.cont:
    mov     ecx, [rel utf8_rem]
    test    ecx, ecx
    jz      .ret
    mov     edx, [rel utf8_cp]
    shl     edx, 6
    and     eax, 0x3F
    or      edx, eax
    mov     [rel utf8_cp], edx
    dec     ecx
    mov     [rel utf8_rem], ecx
    jnz     .ret

    ; Complete Unicode codepoint in edx!
    ; Map Cyrillic U+0410..U+044F -> single ASCII translit char
    cmp     edx, 0x0401                 ; 'Ё'
    je      .emit_E
    cmp     edx, 0x0451                 ; 'ё'
    je      .emit_e
    cmp     edx, 0x0410
    jb      .chk_punct
    cmp     edx, 0x044F
    ja      .chk_punct
    sub     edx, 0x0410
    lea     rax, [rel cyr_ascii_tbl]
    movzx   eax, byte [rax + rdx]
    jmp     vga_emit_ascii

.chk_punct:
    cmp     edx, 0x2013                 ; en-dash
    je      .emit_dash
    cmp     edx, 0x2014                 ; em-dash
    je      .emit_dash
    cmp     edx, 0x2018                 ; left single quote
    je      .emit_sq
    cmp     edx, 0x2019                 ; right single quote
    je      .emit_sq
    cmp     edx, 0x201C                 ; left double quote
    je      .emit_dq
    cmp     edx, 0x201D                 ; right double quote
    je      .emit_dq
    cmp     edx, 0x2022                 ; bullet
    je      .emit_star
    mov     al, '?'
    jmp     vga_emit_ascii

.emit_E:    mov al, 'E'
            jmp vga_emit_ascii
.emit_e:    mov al, 'e'
            jmp vga_emit_ascii
.emit_dash: mov al, '-'
            jmp vga_emit_ascii
.emit_sq:   mov al, "'"
            jmp vga_emit_ascii
.emit_dq:   mov al, '"'
            jmp vga_emit_ascii
.emit_star: mov al, '*'
            jmp vga_emit_ascii

.ascii_fast:
    mov     dword [rel utf8_rem], 0
    jmp     vga_emit_ascii
.ret:
    ret

; ============================================================================
; Unified Console Output (COM1 Raw UTF-8 + VGA Text Mode)
; ============================================================================

; void console_putc(uint8 ch in dil)
console_putc:
    push    rbx
    mov     bl, dil
    mov     al, bl
    call    serial_putc
    movzx   edi, bl
    call    vga_putc_utf8
    call    vga_update_cursor
    pop     rbx
    ret

; void console_write(const void *buf in rdi, uint64 len in rsi)
; Batches VGA CRTC hardware cursor update to once per write (4x fewer KVM exits).
console_write:
    push    rbx
    push    r12
    push    r13
    mov     r12, rdi
    mov     r13, rsi
    xor     ebx, ebx
.lp:
    cmp     rbx, r13
    jae     .done
    movzx   eax, byte [r12 + rbx]
    push    rax
    call    serial_putc
    pop     rdi
    call    vga_putc_utf8
    inc     rbx
    jmp     .lp
.done:
    call    vga_update_cursor
    pop     r13
    pop     r12
    pop     rbx
    ret

; void console_write_cstr(const char *s in rdi)
console_write_cstr:
    push    rbx
    mov     rbx, rdi
.lp:
    movzx   eax, byte [rbx]
    test    al, al
    jz      .done
    push    rax
    call    serial_putc
    pop     rdi
    call    vga_putc_utf8
    inc     rbx
    jmp     .lp
.done:
    call    vga_update_cursor
    pop     rbx
    ret

; ============================================================================
; 3. PS/2 Keyboard Driver (0x60 / 0x64 polling, Scancode Set 1 -> ASCII)
; ============================================================================

; int32 ps2_try_getc(void) -> eax = ASCII (0..127) or -1 if no key
ps2_try_getc:
    in      al, PS2_STATUS
    test    al, 0x01                    ; Output buffer full?
    jz      .none
    test    al, 0x20                    ; Mouse data? Skip
    jnz     .drain_none

    xor     eax, eax
    in      al, PS2_DATA

    ; Ignore 0xE0 / 0xE1 extended prefix
    cmp     al, 0xE0
    je      .none
    cmp     al, 0xE1
    je      .none

    ; Track Left/Right Shift make & break
    cmp     al, 0x2A                    ; LShift make
    je      .shift_on
    cmp     al, 0x36                    ; RShift make
    je      .shift_on
    cmp     al, 0xAA                    ; LShift break
    je      .shift_off
    cmp     al, 0xB6                    ; RShift break
    je      .shift_off

    ; Ignore other key releases (bit 7 set)
    test    al, 0x80
    jnz     .none

    ; Translate scancode -> ASCII
    cmp     byte [rel ps2_shift], 0
    jne     .use_shift
    lea     rdx, [rel ps2_tbl_norm]
    jmp     .lookup
.use_shift:
    lea     rdx, [rel ps2_tbl_shift]
.lookup:
    movzx   eax, byte [rdx + rax]
    test    eax, eax
    jz      .none
    ret

.shift_on:
    mov     byte [rel ps2_shift], 1
    jmp     .none
.shift_off:
    mov     byte [rel ps2_shift], 0
    jmp     .none
.drain_none:
    in      al, PS2_DATA
.none:
    mov     eax, -1
    ret

; ============================================================================
; Interactive Line Reader (polls COM1 Serial AND PS/2 Keyboard simultaneously)
; int64 console_readline(char *buf in rdi, uint64 max_len in rsi)
; Returns length >= 0 (NUL-terminated), or -1 on Ctrl-D (EOF).
; ============================================================================
console_readline:
    push    rbx
    push    r12
    push    r13
    mov     r12, rdi                    ; buf
    lea     r13, [rsi - 1]              ; max chars (leave room for NUL)
    xor     ebx, ebx                    ; len = 0

.poll:
    call    serial_try_getc
    cmp     eax, -1
    jne     .got_char
    call    ps2_try_getc
    cmp     eax, -1
    jne     .got_char
    pause
    jmp     .poll

.got_char:
    ; Ignore trailing '\n' right after '\r'
    cmp     eax, 10
    jne     .not_lf_after_cr
    cmp     byte [rel last_was_cr], 0
    je      .enter
    mov     byte [rel last_was_cr], 0
    jmp     .poll

.not_lf_after_cr:
    mov     byte [rel last_was_cr], 0

    cmp     eax, 13                     ; '\r'
    je      .got_cr
    cmp     eax, 4                      ; Ctrl-D (EOF)
    je      .got_eof
    cmp     eax, 8                      ; Backspace
    je      .got_bs
    cmp     eax, 127                    ; DEL (Backspace over serial)
    je      .got_bs

    ; Accept printable ASCII & UTF-8 bytes >= 0x20
    cmp     eax, 0x20
    jb      .poll
    cmp     rbx, r13
    jae     .poll

    mov     [r12 + rbx], al
    inc     rbx
    mov     edi, eax
    call    console_putc
    jmp     .poll

.got_bs:
    test    rbx, rbx
    jz      .poll
    dec     rbx
    ; Echo "\b \b" to COM1 and '\b' to VGA
    mov     al, 8
    call    serial_putc
    mov     al, ' '
    call    serial_putc
    mov     al, 8
    call    serial_putc
    mov     dil, 8
    call    vga_putc_utf8
    call    vga_update_cursor
    jmp     .poll

.got_cr:
    mov     byte [rel last_was_cr], 1
.enter:
    mov     byte [r12 + rbx], 0
    mov     edi, 10
    call    console_putc
    mov     rax, rbx
    pop     r13
    pop     r12
    pop     rbx
    ret

.got_eof:
    mov     byte [r12 + rbx], 0
    mov     rax, -1
    pop     r13
    pop     r12
    pop     rbx
    ret

; ============================================================================
; 4. PIT Channel 2 Delay & RDTSC Calibrated Nanosecond Timer
; ============================================================================

; Internal: wait for exact N PIT ticks (1..65535 in edi) using PIT Channel 2
pit_wait_ticks:
    mov     ecx, edi
    ; Gate CH2 ON (bit 0 = 1), Speaker OFF (bit 1 = 0)
    in      al, PIT_PORT_B
    and     al, 0xFC                    ; clear bits 0,1
    out     PIT_PORT_B, al
    or      al, 0x01                    ; enable CH2 gate
    out     PIT_PORT_B, al

    ; Program CH2: mode 0 (interrupt on terminal count), lobyte/hibyte
    mov     al, 0xB0
    out     PIT_CMD, al
    mov     al, cl
    out     PIT_CH2_DATA, al
    mov     al, ch
    out     PIT_CH2_DATA, al

    ; Poll OUT2 (bit 5 of port 0x61) until high
.wait:
    in      al, PIT_PORT_B
    test    al, 0x20
    jz      .wait
    ret

; void pit_delay_us(uint64 us in rdi)
; Accurate microsecond delay using PIT Channel 2 (supports arbitrary durations).
pit_delay_us:
    push    rbx
    ; Total PIT ticks = us * 1193182 / 1000000
    mov     rax, rdi
    mov     rcx, PIT_FREQ_HZ
    mul     rcx
    mov     rcx, 1000000
    div     rcx
    test    rax, rax
    jnz     .have_ticks
    mov     rax, 1
.have_ticks:
    mov     rbx, rax
.chunk_lp:
    test    rbx, rbx
    jz      .done
    mov     rdi, rbx
    cmp     rdi, 50000
    jbe     .run_chunk
    mov     rdi, 50000
.run_chunk:
    sub     rbx, rdi
    call    pit_wait_ticks
    jmp     .chunk_lp
.done:
    pop     rbx
    ret

; void timer_init(void)
; Calibrates RDTSC frequency against PIT Channel 2 using a 20 ms window
; (23,864 PIT ticks = 20.0003 ms) for accurate bare-metal tok/s timing.
timer_init:
    push    rbx
    push    r12

    ; Warm up PIT channel 2 briefly (1 ms)
    mov     edi, 1193
    call    pit_wait_ticks

    ; Measure RDTSC across 23,864 PIT ticks (~20.000 ms)
    lfence
    rdtsc
    shl     rdx, 32
    or      rax, rdx
    mov     r12, rax                    ; t0

    mov     edi, 23864
    call    pit_wait_ticks

    lfence
    rdtsc
    shl     rdx, 32
    or      rax, rdx
    sub     rax, r12                    ; delta_tsc

    ; tsc_hz = (delta_tsc * 1,193,182) / 23864
    mov     rcx, PIT_FREQ_HZ
    mul     rcx                         ; rdx:rax = delta_tsc * PIT_FREQ_HZ
    mov     rcx, 23864
    div     rcx                         ; rax = tsc_hz

    ; Sanity floor (>= 100 MHz) to prevent division by zero in weird emulators
    cmp     rax, 100000000
    jae     .hz_ok
    mov     rax, 2000000000             ; fallback 2.0 GHz
.hz_ok:
    mov     [rel g_tsc_hz], rax

    ; tsc_mhz = (tsc_hz + 500000) / 1000000
    add     rax, 500000
    xor     edx, edx
    mov     rcx, 1000000
    div     rcx
    mov     [rel g_tsc_mhz], rax

    pop     r12
    pop     rbx
    ret

; uint64 timer_ns(void) -> rax = nanoseconds since boot (_start)
timer_ns:
    lfence
    rdtsc
    shl     rdx, 32
    or      rax, rdx
    sub     rax, [rel g_boot_tsc]
    jnc     .pos
    xor     eax, eax
.pos:
    mov     rcx, 1000000000
    mul     rcx                         ; rdx:rax = delta_tsc * 1e9
    div     qword [rel g_tsc_hz]        ; rax = ns
    ret

; ============================================================================
; 5. Clean QEMU / Bochs / VirtualBox Poweroff
; ============================================================================
qemu_shutdown:
    ; QEMU PIIX4 / i440fx / q35 ACPI S5 shutdown
    mov     dx, 0x604
    mov     ax, 0x2000
    out     dx, ax

    ; Older QEMU / Bochs ACPI shutdown
    mov     dx, 0xB004
    mov     ax, 0x2000
    out     dx, ax

    ; VirtualBox ACPI shutdown
    mov     dx, 0x4004
    mov     ax, 0x3400
    out     dx, ax

    ; QEMU isa-debug-exit device (if enabled)
    mov     dx, 0x501
    xor     al, al
    out     dx, al

.halt:
    cli
    hlt
    jmp     .halt

; ============================================================================
; Read-only Lookup Tables
; ============================================================================
section .rodata

; Cyrillic U+0410..U+044F (А..Я, а..я) -> single-char ASCII translit for VGA
cyr_ascii_tbl:
    ; А Б В Г Д Е Ж З И Й К Л М Н О П Р С Т У Ф Х Ц Ч Ш Щ Ъ Ы Ь Э Ю Я
    db 'A','B','V','G','D','E','Z','Z','I','Y','K','L','M','N','O','P'
    db 'R','S','T','U','F','H','C','C','S','S',"'",'Y',"'",'E','U','A'
    ; а б в г д е ж з и й к л м н о п р с т у ф х ц ч ш щ ъ ы ь э ю я
    db 'a','b','v','g','d','e','z','z','i','y','k','l','m','n','o','p'
    db 'r','s','t','u','f','h','c','c','s','s',"'",'y',"'",'e','u','a'

; PS/2 Scancode Set 1 -> ASCII (unshifted, 128 bytes)
ps2_tbl_norm:
    db 0,   27,  '1', '2', '3', '4', '5', '6', '7', '8', '9', '0', '-', '=', 8,   9
    db 'q', 'w', 'e', 'r', 't', 'y', 'u', 'i', 'o', 'p', '[', ']', 10,  0,   'a', 's'
    db 'd', 'f', 'g', 'h', 'j', 'k', 'l', ';', "'", '`', 0,   '\', 'z', 'x', 'c', 'v'
    db 'b', 'n', 'm', ',', '.', '/', 0,   '*', 0,   ' ', 0,   0,   0,   0,   0,   0
    times 64 db 0

; PS/2 Scancode Set 1 -> ASCII (shifted, 128 bytes)
ps2_tbl_shift:
    db 0,   27,  '!', '@', '#', '$', '%', '^', '&', '*', '(', ')', '_', '+', 8,   9
    db 'Q', 'W', 'E', 'R', 'T', 'Y', 'U', 'I', 'O', 'P', '{', '}', 10,  0,   'A', 'S'
    db 'D', 'F', 'G', 'H', 'J', 'K', 'L', ':', '"', '~', 0,   '|', 'Z', 'X', 'C', 'V'
    db 'B', 'N', 'M', '<', '>', '?', 0,   '*', 0,   ' ', 0,   0,   0,   0,   0,   0
    times 64 db 0


; 16-color VGA palette -> 32-bit XRGB8888 (matches EFI GOP pos 16/8/0/24)
align 4
vga_palette_rgb32:
    dd 0x00000000, 0x000000AA, 0x0000AA00, 0x0000AAAA
    dd 0x00AA0000, 0x00AA00AA, 0x00AA5500, 0x00AAAAAA
    dd 0x00555555, 0x005555FF, 0x0055FF55, 0x0055FFFF
    dd 0x00FF5555, 0x00FF55FF, 0x00FFFF55, 0x00FFFFFF

; 8x16 bitmap font for printable ASCII 0x20..0x7E (95 glyphs x 16 bytes = 1520 bytes)
font8x16:
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 ; 0x20 ( )
    db 0x00, 0x00, 0x00, 0x00, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x00, 0x10, 0x10, 0x00, 0x00, 0x00 ; 0x21 (!)
    db 0x00, 0x00, 0x00, 0x00, 0x6C, 0x6C, 0x6C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 ; 0x22 (")
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x16, 0x34, 0x7E, 0x2C, 0x2C, 0xFE, 0x48, 0x58, 0x00, 0x00, 0x00 ; 0x23 (#)
    db 0x00, 0x00, 0x00, 0x00, 0x10, 0x3C, 0x74, 0x70, 0x38, 0x1C, 0x14, 0x5C, 0x3C, 0x10, 0x10, 0x00 ; 0x24 ($)
    db 0x00, 0x00, 0x00, 0x00, 0x60, 0xD0, 0xD0, 0x66, 0x18, 0x4C, 0x1A, 0x1A, 0x0E, 0x00, 0x00, 0x00 ; 0x25 (%)
    db 0x00, 0x00, 0x00, 0x00, 0x38, 0x60, 0x60, 0x70, 0x7A, 0xDA, 0xCE, 0x6C, 0x7E, 0x00, 0x00, 0x00 ; 0x26 (&)
    db 0x00, 0x00, 0x00, 0x00, 0x10, 0x10, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 ; 0x27 (')
    db 0x00, 0x00, 0x00, 0x08, 0x18, 0x10, 0x30, 0x30, 0x30, 0x30, 0x30, 0x10, 0x18, 0x08, 0x00, 0x00 ; 0x28 (()
    db 0x00, 0x00, 0x00, 0x30, 0x30, 0x10, 0x18, 0x18, 0x18, 0x18, 0x18, 0x10, 0x30, 0x30, 0x00, 0x00 ; 0x29 ())
    db 0x00, 0x00, 0x00, 0x00, 0x10, 0x54, 0x3C, 0x3C, 0x54, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 ; 0x2A (*)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x10, 0x10, 0xFE, 0x10, 0x10, 0x10, 0x00, 0x00, 0x00 ; 0x2B (+)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x18, 0x18, 0x30, 0x30, 0x00 ; 0x2C (,)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3C, 0x3C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 ; 0x2D (-)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x18, 0x18, 0x00, 0x00, 0x00 ; 0x2E (.)
    db 0x00, 0x00, 0x00, 0x00, 0x04, 0x0C, 0x08, 0x08, 0x18, 0x10, 0x30, 0x20, 0x60, 0x40, 0x00, 0x00 ; 0x2F (/)
    db 0x00, 0x00, 0x00, 0x00, 0x38, 0x6C, 0x64, 0x66, 0x76, 0x66, 0x64, 0x6C, 0x38, 0x00, 0x00, 0x00 ; 0x30 (0)
    db 0x00, 0x00, 0x00, 0x00, 0x78, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x7E, 0x00, 0x00, 0x00 ; 0x31 (1)
    db 0x00, 0x00, 0x00, 0x00, 0x38, 0x4C, 0x0C, 0x0C, 0x1C, 0x18, 0x30, 0x60, 0x7C, 0x00, 0x00, 0x00 ; 0x32 (2)
    db 0x00, 0x00, 0x00, 0x00, 0x38, 0x4C, 0x0C, 0x0C, 0x38, 0x0C, 0x04, 0x4C, 0x78, 0x00, 0x00, 0x00 ; 0x33 (3)
    db 0x00, 0x00, 0x00, 0x00, 0x0C, 0x1C, 0x3C, 0x2C, 0x6C, 0x4C, 0x7E, 0x0C, 0x0C, 0x00, 0x00, 0x00 ; 0x34 (4)
    db 0x00, 0x00, 0x00, 0x00, 0x7C, 0x60, 0x60, 0x78, 0x0C, 0x04, 0x04, 0x4C, 0x38, 0x00, 0x00, 0x00 ; 0x35 (5)
    db 0x00, 0x00, 0x00, 0x00, 0x3C, 0x64, 0x60, 0x7C, 0x6C, 0x66, 0x66, 0x6C, 0x38, 0x00, 0x00, 0x00 ; 0x36 (6)
    db 0x00, 0x00, 0x00, 0x00, 0x7C, 0x0C, 0x0C, 0x1C, 0x18, 0x18, 0x30, 0x30, 0x30, 0x00, 0x00, 0x00 ; 0x37 (7)
    db 0x00, 0x00, 0x00, 0x00, 0x38, 0x6C, 0x64, 0x6C, 0x38, 0x6C, 0x44, 0x6C, 0x3C, 0x00, 0x00, 0x00 ; 0x38 (8)
    db 0x00, 0x00, 0x00, 0x00, 0x38, 0x6C, 0x4C, 0x4C, 0x6E, 0x3C, 0x04, 0x4C, 0x38, 0x00, 0x00, 0x00 ; 0x39 (9)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x18, 0x18, 0x00, 0x00, 0x18, 0x18, 0x00, 0x00, 0x00 ; 0x3A (:)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x18, 0x18, 0x00, 0x00, 0x18, 0x18, 0x30, 0x30, 0x00 ; 0x3B (;)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x06, 0x1C, 0x70, 0x70, 0x1C, 0x06, 0x00, 0x00, 0x00, 0x00 ; 0x3C (<)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFE, 0x00, 0xFE, 0x00, 0x00, 0x00, 0x00, 0x00 ; 0x3D (=)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC0, 0x78, 0x1E, 0x0E, 0x78, 0xC0, 0x00, 0x00, 0x00, 0x00 ; 0x3E (>)
    db 0x00, 0x00, 0x00, 0x00, 0x3C, 0x4C, 0x0C, 0x18, 0x10, 0x10, 0x00, 0x10, 0x10, 0x00, 0x00, 0x00 ; 0x3F (?)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x3C, 0x66, 0xDE, 0xB6, 0xB2, 0xB2, 0xF6, 0xDE, 0x60, 0x3C, 0x00 ; 0x40 (@)
    db 0x00, 0x00, 0x00, 0x00, 0x38, 0x38, 0x38, 0x2C, 0x6C, 0x7C, 0x44, 0x46, 0xC6, 0x00, 0x00, 0x00 ; 0x41 (A)
    db 0x00, 0x00, 0x00, 0x00, 0x7C, 0x4C, 0x46, 0x4C, 0x7C, 0x46, 0x46, 0x46, 0x7C, 0x00, 0x00, 0x00 ; 0x42 (B)
    db 0x00, 0x00, 0x00, 0x00, 0x1C, 0x30, 0x60, 0x60, 0x60, 0x60, 0x60, 0x30, 0x1C, 0x00, 0x00, 0x00 ; 0x43 (C)
    db 0x00, 0x00, 0x00, 0x00, 0x78, 0x6C, 0x66, 0x66, 0x66, 0x66, 0x66, 0x6C, 0x78, 0x00, 0x00, 0x00 ; 0x44 (D)
    db 0x00, 0x00, 0x00, 0x00, 0x7E, 0x60, 0x60, 0x60, 0x7C, 0x60, 0x60, 0x60, 0x7E, 0x00, 0x00, 0x00 ; 0x45 (E)
    db 0x00, 0x00, 0x00, 0x00, 0x7E, 0x60, 0x60, 0x60, 0x7C, 0x60, 0x60, 0x60, 0x60, 0x00, 0x00, 0x00 ; 0x46 (F)
    db 0x00, 0x00, 0x00, 0x00, 0x3C, 0x60, 0x60, 0x60, 0x60, 0x6E, 0x66, 0x66, 0x3C, 0x00, 0x00, 0x00 ; 0x47 (G)
    db 0x00, 0x00, 0x00, 0x00, 0x64, 0x64, 0x64, 0x64, 0x7C, 0x64, 0x64, 0x64, 0x64, 0x00, 0x00, 0x00 ; 0x48 (H)
    db 0x00, 0x00, 0x00, 0x00, 0x7C, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x7C, 0x00, 0x00, 0x00 ; 0x49 (I)
    db 0x00, 0x00, 0x00, 0x00, 0x3C, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x78, 0x00, 0x00, 0x00 ; 0x4A (J)
    db 0x00, 0x00, 0x00, 0x00, 0x46, 0x4C, 0x78, 0x78, 0x78, 0x78, 0x4C, 0x4C, 0x46, 0x00, 0x00, 0x00 ; 0x4B (K)
    db 0x00, 0x00, 0x00, 0x00, 0x60, 0x60, 0x60, 0x60, 0x60, 0x60, 0x60, 0x60, 0x7E, 0x00, 0x00, 0x00 ; 0x4C (L)
    db 0x00, 0x00, 0x00, 0x00, 0xEE, 0xEE, 0xEE, 0xFE, 0xDE, 0xD6, 0xC6, 0xC6, 0xC6, 0x00, 0x00, 0x00 ; 0x4D (M)
    db 0x00, 0x00, 0x00, 0x00, 0x66, 0x66, 0x76, 0x76, 0x56, 0x5E, 0x4E, 0x4E, 0x4E, 0x00, 0x00, 0x00 ; 0x4E (N)
    db 0x00, 0x00, 0x00, 0x00, 0x38, 0x6C, 0x66, 0x46, 0xC6, 0x46, 0x66, 0x6C, 0x38, 0x00, 0x00, 0x00 ; 0x4F (O)
    db 0x00, 0x00, 0x00, 0x00, 0x7C, 0x66, 0x66, 0x66, 0x7C, 0x60, 0x60, 0x60, 0x60, 0x00, 0x00, 0x00 ; 0x50 (P)
    db 0x00, 0x00, 0x00, 0x00, 0x38, 0x6C, 0x66, 0x46, 0xC6, 0x46, 0x66, 0x6C, 0x3C, 0x0C, 0x00, 0x00 ; 0x51 (Q)
    db 0x00, 0x00, 0x00, 0x00, 0x7C, 0x6C, 0x64, 0x6C, 0x78, 0x6C, 0x6C, 0x66, 0x66, 0x00, 0x00, 0x00 ; 0x52 (R)
    db 0x00, 0x00, 0x00, 0x00, 0x38, 0x64, 0x60, 0x70, 0x3C, 0x0C, 0x06, 0x4C, 0x3C, 0x00, 0x00, 0x00 ; 0x53 (S)
    db 0x00, 0x00, 0x00, 0x00, 0xFE, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x00, 0x00, 0x00 ; 0x54 (T)
    db 0x00, 0x00, 0x00, 0x00, 0x46, 0x46, 0x46, 0x46, 0x46, 0x46, 0x46, 0x6C, 0x3C, 0x00, 0x00, 0x00 ; 0x55 (U)
    db 0x00, 0x00, 0x00, 0x00, 0xC6, 0x46, 0x64, 0x6C, 0x6C, 0x2C, 0x38, 0x38, 0x38, 0x00, 0x00, 0x00 ; 0x56 (V)
    db 0x00, 0x00, 0x00, 0x00, 0xC2, 0xC2, 0xD6, 0xDE, 0xFE, 0x6E, 0x6E, 0x6C, 0x6C, 0x00, 0x00, 0x00 ; 0x57 (W)
    db 0x00, 0x00, 0x00, 0x00, 0xC6, 0x6C, 0x3C, 0x38, 0x18, 0x38, 0x7C, 0x6C, 0xC6, 0x00, 0x00, 0x00 ; 0x58 (X)
    db 0x00, 0x00, 0x00, 0x00, 0xC6, 0x66, 0x6C, 0x3C, 0x38, 0x18, 0x18, 0x18, 0x18, 0x00, 0x00, 0x00 ; 0x59 (Y)
    db 0x00, 0x00, 0x00, 0x00, 0x7E, 0x0E, 0x0C, 0x1C, 0x38, 0x30, 0x70, 0x60, 0x7E, 0x00, 0x00, 0x00 ; 0x5A (Z)
    db 0x00, 0x00, 0x00, 0x3C, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x3C, 0x00, 0x00 ; 0x5B ([)
    db 0x00, 0x00, 0x00, 0x00, 0x40, 0x60, 0x20, 0x30, 0x10, 0x18, 0x08, 0x08, 0x0C, 0x04, 0x00, 0x00 ; 0x5C (backslash)
    db 0x00, 0x00, 0x00, 0x38, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x38, 0x00, 0x00 ; 0x5D (])
    db 0x00, 0x00, 0x00, 0x00, 0x38, 0x3C, 0x46, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 ; 0x5E (^)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFE ; 0x5F (_)
    db 0x00, 0x00, 0x00, 0x20, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 ; 0x60 (`)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7C, 0x04, 0x06, 0x7E, 0x66, 0x6E, 0x7E, 0x00, 0x00, 0x00 ; 0x61 (a)
    db 0x00, 0x00, 0x00, 0x60, 0x60, 0x60, 0x7C, 0x6C, 0x66, 0x66, 0x66, 0x6C, 0x7C, 0x00, 0x00, 0x00 ; 0x62 (b)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3C, 0x60, 0x60, 0x60, 0x60, 0x60, 0x3C, 0x00, 0x00, 0x00 ; 0x63 (c)
    db 0x00, 0x00, 0x00, 0x04, 0x04, 0x04, 0x3C, 0x6C, 0x4C, 0xC4, 0x4C, 0x6C, 0x3C, 0x00, 0x00, 0x00 ; 0x64 (d)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x38, 0x6C, 0x46, 0x7E, 0x40, 0x60, 0x3C, 0x00, 0x00, 0x00 ; 0x65 (e)
    db 0x00, 0x00, 0x00, 0x1C, 0x18, 0x10, 0x7C, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x00, 0x00, 0x00 ; 0x66 (f)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3C, 0x6C, 0x44, 0x44, 0x44, 0x6C, 0x3C, 0x04, 0x4C, 0x38 ; 0x67 (g)
    db 0x00, 0x00, 0x00, 0x60, 0x60, 0x60, 0x7C, 0x6C, 0x6C, 0x64, 0x64, 0x64, 0x64, 0x00, 0x00, 0x00 ; 0x68 (h)
    db 0x00, 0x00, 0x00, 0x18, 0x18, 0x00, 0x78, 0x18, 0x18, 0x18, 0x18, 0x18, 0x7E, 0x00, 0x00, 0x00 ; 0x69 (i)
    db 0x00, 0x00, 0x00, 0x18, 0x18, 0x00, 0x78, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x70 ; 0x6A (j)
    db 0x00, 0x00, 0x00, 0x60, 0x60, 0x60, 0x6C, 0x7C, 0x78, 0x78, 0x6C, 0x6C, 0x66, 0x00, 0x00, 0x00 ; 0x6B (k)
    db 0x00, 0x00, 0x00, 0xF0, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x1C, 0x00, 0x00, 0x00 ; 0x6C (l)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFC, 0xD6, 0xD6, 0xD6, 0xD6, 0xD6, 0xD6, 0x00, 0x00, 0x00 ; 0x6D (m)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7C, 0x6C, 0x6C, 0x64, 0x64, 0x64, 0x64, 0x00, 0x00, 0x00 ; 0x6E (n)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x38, 0x6C, 0x46, 0x46, 0x46, 0x6C, 0x38, 0x00, 0x00, 0x00 ; 0x6F (o)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7C, 0x6C, 0x66, 0x66, 0x66, 0x6C, 0x7C, 0x60, 0x60, 0x60 ; 0x70 (p)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3C, 0x6C, 0x4C, 0xC4, 0x4C, 0x6C, 0x3C, 0x04, 0x04, 0x04 ; 0x71 (q)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3E, 0x32, 0x30, 0x20, 0x20, 0x20, 0x20, 0x00, 0x00, 0x00 ; 0x72 (r)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x38, 0x64, 0x60, 0x3C, 0x0C, 0x4C, 0x3C, 0x00, 0x00, 0x00 ; 0x73 (s)
    db 0x00, 0x00, 0x00, 0x00, 0x30, 0x30, 0x7C, 0x30, 0x30, 0x30, 0x30, 0x30, 0x1C, 0x00, 0x00, 0x00 ; 0x74 (t)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x6C, 0x6C, 0x6C, 0x6C, 0x6C, 0x6C, 0x7C, 0x00, 0x00, 0x00 ; 0x75 (u)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x46, 0x64, 0x6C, 0x6C, 0x38, 0x38, 0x38, 0x00, 0x00, 0x00 ; 0x76 (v)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC2, 0xC2, 0xD6, 0x5E, 0x7E, 0x6C, 0x6C, 0x00, 0x00, 0x00 ; 0x77 (w)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x6C, 0x6C, 0x38, 0x38, 0x38, 0x6C, 0x66, 0x00, 0x00, 0x00 ; 0x78 (x)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC6, 0x64, 0x6C, 0x2C, 0x3C, 0x38, 0x18, 0x18, 0x30, 0x70 ; 0x79 (y)
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7C, 0x0C, 0x1C, 0x38, 0x30, 0x60, 0x7C, 0x00, 0x00, 0x00 ; 0x7A (z)
    db 0x00, 0x00, 0x00, 0x1C, 0x18, 0x18, 0x18, 0x30, 0x70, 0x30, 0x18, 0x18, 0x18, 0x1C, 0x00, 0x00 ; 0x7B ({)
    db 0x00, 0x00, 0x00, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x00 ; 0x7C (|)
    db 0x00, 0x00, 0x00, 0x70, 0x10, 0x10, 0x10, 0x18, 0x1C, 0x18, 0x10, 0x10, 0x10, 0x70, 0x00, 0x00 ; 0x7D (})
    db 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x72, 0x1C, 0x00, 0x00, 0x00, 0x00, 0x00 ; 0x7E (~)

; ============================================================================
; Driver State (.bss)
; ============================================================================
section .bss
alignb 8
g_tsc_hz:       resq 1
g_tsc_mhz:      resq 1
vga_row:        resd 1
vga_col:        resd 1
utf8_cp:        resd 1
utf8_rem:       resd 1
vga_attr:       resb 1
ps2_shift:      resb 1
last_was_cr:    resb 1
g_has_serial:   resb 1
