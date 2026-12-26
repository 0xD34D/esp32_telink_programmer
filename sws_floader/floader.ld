OUTPUT_ARCH(tc32)
ENTRY(__start)

MEMORY
{
    SRAM (rwx) : ORIGIN = 0x00840000, LENGTH = 32K
}

SECTIONS
{
    .text :
    {
        KEEP(*(.vectors))
        *(.text*)
        *(.rodata*)
        . = ALIGN(4);
    } > SRAM

    .data :
    {
        *(.data*)
        . = ALIGN(4);
    } > SRAM

    .bss (NOLOAD) :
    {
        _bss_start = .;
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _bss_end = .;
    } > SRAM
}
