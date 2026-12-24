/* Memory layout of a Baochip-1x bare-metal image. Link with
 * -Tbao1x.x -Tlink.x (riscv-rt), in that order.
 *
 *   0x60000000  boot0, boot1       never written
 *   0x60060000  signature block    768 bytes, added by the signing tool
 *   0x60060300  image              up to 0x60160000
 *   0x60160000  storage            see src/rram.rs
 *   0x603DA000  security area      never written
 *
 * boot1 starts an image at 0x60060300 (through the jump in the signature
 * block) or, since August 2026, at 0x60060400. `.entry` puts a jump to
 * `_start` at the first and `_start` itself at the second.
 *
 * Do not use flip-link: it moves RAM sections in ways that can end in writes
 * to security-related RRAM.
 */
MEMORY
{
    ENTRY : ORIGIN = 0x60060300, LENGTH = 0x100
    RRAM  : ORIGIN = 0x60060400, LENGTH = 0x100000 - 0x400
    RAM   : ORIGIN = 0x61000000, LENGTH = 2M
    /* The only memory DMA can reach. The top 4K of the first bank is boot1's
     * console buffer. */
    IFRAM : ORIGIN = 0x50000000, LENGTH = 0x1F000
}

REGION_ALIAS("REGION_TEXT", RRAM);
REGION_ALIAS("REGION_RODATA", RRAM);
REGION_ALIAS("REGION_DATA", RAM);
REGION_ALIAS("REGION_BSS", RAM);
REGION_ALIAS("REGION_HEAP", RAM);
REGION_ALIAS("REGION_STACK", RAM);

SECTIONS
{
    .entry : { KEEP(*(.bao1x_entry)); } > ENTRY
    .udma_buffers (NOLOAD) : ALIGN(256)
    {
        *(.udma_buffers .udma_buffers.*);
        . = ALIGN(4);
    } > IFRAM
}

ASSERT(_start == 0x60060400, "bao1x: _start must sit where boot1 jumps to");
