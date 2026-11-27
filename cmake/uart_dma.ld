/* DMA1/2 cannot access DTCM. UART BSP enables SRAM1 before starting DMA.
 * This fragment survives CubeMX regeneration of the main linker script. */
SECTIONS
{
  .dma_buffer (NOLOAD) : ALIGN(32)
  {
    KEEP(*(.dma_buffer))
    . = ALIGN(32);
  } >RAM_D2
}
