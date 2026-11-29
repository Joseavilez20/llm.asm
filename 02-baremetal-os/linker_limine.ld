/* ============================================================================
 * os/linker_limine.ld — Higher-Half x86-64 Linker Script for Limine UEFI Boot
 * ============================================================================ */

ENTRY(_start)

PHDRS
{
    text    PT_LOAD FLAGS(5);   /* PF_R | PF_X */
    rodata  PT_LOAD FLAGS(4);   /* PF_R */
    data    PT_LOAD FLAGS(6);   /* PF_R | PF_W */
}

SECTIONS
{
    . = 0xFFFFFFFF80000000;
    _kernel_start = .;

    .text ALIGN(4096) :
    {
        *(.text .text.*)
    } :text

    .rodata ALIGN(4096) :
    {
        *(.rodata .rodata.*)
    } :rodata

    .data ALIGN(4096) :
    {
        KEEP(*(.limine_requests))
        *(.data .data.*)
    } :data

    .bss ALIGN(4096) :
    {
        _bss_start = .;
        *(.bss .bss.*)
        *(COMMON)
        . = ALIGN(4096);
        _bss_end = .;
    } :data

    . = ALIGN(4096);
    _kernel_end = .;

    /DISCARD/ :
    {
        *(.comment)
        *(.eh_frame)
        *(.eh_frame_hdr)
        *(.note .note.*)
    }
}
