/* STM32MP13 bare-metal image: everything runs from the RAM it is loaded to (the SYSRAM for the first
   stage boot loader, the DDR for the applications), so nothing is copied at start-up.

   memory.x defines the region RAM and, optionally, _stack_size. The stack is after the initialized
   variables: an overflow reaches the exception stack and then them (`_stack_end`: its limit). */
INCLUDE memory.x
/* SRAM1-3: the buffers of the DMA, not cached (`dma_buffer!`) */
MEMORY { SRAM : ORIGIN = 0x30000000, LENGTH = 32K }

ENTRY(_start);
EXTERN(_start);
EXTERN(DefaultHandler);
EXTERN(_mp13_default_on_fault);

/* The interrupts without a handler */
PROVIDE(SGI0 = DefaultHandler);
PROVIDE(SGI1 = DefaultHandler);
PROVIDE(SGI2 = DefaultHandler);
PROVIDE(SGI3 = DefaultHandler);
PROVIDE(SGI4 = DefaultHandler);
PROVIDE(SGI5 = DefaultHandler);
PROVIDE(SGI6 = DefaultHandler);
PROVIDE(SGI7 = DefaultHandler);
PROVIDE(SGI8 = DefaultHandler);
PROVIDE(SGI9 = DefaultHandler);
PROVIDE(SGI10 = DefaultHandler);
PROVIDE(SGI11 = DefaultHandler);
PROVIDE(SGI12 = DefaultHandler);
PROVIDE(SGI13 = DefaultHandler);
PROVIDE(SGI14 = DefaultHandler);
PROVIDE(SGI15 = DefaultHandler);
PROVIDE(VIRTUAL_MAINTENANCE = DefaultHandler);
PROVIDE(HYP_TIMER = DefaultHandler);
PROVIDE(VIRTUAL_TIMER = DefaultHandler);
PROVIDE(SECURE_PHYS_TIMER = DefaultHandler);
PROVIDE(PHYS_TIMER = DefaultHandler);
PROVIDE(PVD_AVD = DefaultHandler);
PROVIDE(TAMP = DefaultHandler);
PROVIDE(RTC_WKUP_ALARM = DefaultHandler);
PROVIDE(TZC_IT = DefaultHandler);
PROVIDE(RCC = DefaultHandler);
PROVIDE(EXTI0 = DefaultHandler);
PROVIDE(EXTI1 = DefaultHandler);
PROVIDE(EXTI2 = DefaultHandler);
PROVIDE(EXTI3 = DefaultHandler);
PROVIDE(EXTI4 = DefaultHandler);
PROVIDE(DMA1_STREAM0 = DefaultHandler);
PROVIDE(DMA1_STREAM1 = DefaultHandler);
PROVIDE(DMA1_STREAM2 = DefaultHandler);
PROVIDE(DMA1_STREAM3 = DefaultHandler);
PROVIDE(DMA1_STREAM4 = DefaultHandler);
PROVIDE(DMA1_STREAM5 = DefaultHandler);
PROVIDE(DMA1_STREAM6 = DefaultHandler);
PROVIDE(ADC1 = DefaultHandler);
PROVIDE(ADC2 = DefaultHandler);
PROVIDE(FDCAN1_IT0 = DefaultHandler);
PROVIDE(FDCAN2_IT0 = DefaultHandler);
PROVIDE(FDCAN1_IT1 = DefaultHandler);
PROVIDE(FDCAN2_IT1 = DefaultHandler);
PROVIDE(EXTI5 = DefaultHandler);
PROVIDE(TIM1_BRK = DefaultHandler);
PROVIDE(TIM1_UP = DefaultHandler);
PROVIDE(TIM1_TRG_COM = DefaultHandler);
PROVIDE(TIM1_CC = DefaultHandler);
PROVIDE(TIM2 = DefaultHandler);
PROVIDE(TIM3 = DefaultHandler);
PROVIDE(TIM4 = DefaultHandler);
PROVIDE(I2C1_EV = DefaultHandler);
PROVIDE(I2C1_ER = DefaultHandler);
PROVIDE(I2C2_EV = DefaultHandler);
PROVIDE(I2C2_ER = DefaultHandler);
PROVIDE(SPI1 = DefaultHandler);
PROVIDE(SPI2 = DefaultHandler);
PROVIDE(USART1 = DefaultHandler);
PROVIDE(USART2 = DefaultHandler);
PROVIDE(USART3 = DefaultHandler);
PROVIDE(EXTI10 = DefaultHandler);
PROVIDE(RTC_TIMESTAMP = DefaultHandler);
PROVIDE(EXTI11 = DefaultHandler);
PROVIDE(TIM8_BRK = DefaultHandler);
PROVIDE(TIM8_UP = DefaultHandler);
PROVIDE(TIM8_TRG_COM = DefaultHandler);
PROVIDE(TIM8_CC = DefaultHandler);
PROVIDE(DMA1_STREAM7 = DefaultHandler);
PROVIDE(FMC = DefaultHandler);
PROVIDE(SDMMC1 = DefaultHandler);
PROVIDE(TIM5 = DefaultHandler);
PROVIDE(SPI3 = DefaultHandler);
PROVIDE(UART4 = DefaultHandler);
PROVIDE(UART5 = DefaultHandler);
PROVIDE(TIM6 = DefaultHandler);
PROVIDE(TIM7 = DefaultHandler);
PROVIDE(DMA2_STREAM0 = DefaultHandler);
PROVIDE(DMA2_STREAM1 = DefaultHandler);
PROVIDE(DMA2_STREAM2 = DefaultHandler);
PROVIDE(DMA2_STREAM3 = DefaultHandler);
PROVIDE(DMA2_STREAM4 = DefaultHandler);
PROVIDE(ETH1 = DefaultHandler);
PROVIDE(ETH1_WKUP = DefaultHandler);
PROVIDE(FDCAN_CAL = DefaultHandler);
PROVIDE(EXTI6 = DefaultHandler);
PROVIDE(EXTI7 = DefaultHandler);
PROVIDE(EXTI8 = DefaultHandler);
PROVIDE(EXTI9 = DefaultHandler);
PROVIDE(DMA2_STREAM5 = DefaultHandler);
PROVIDE(DMA2_STREAM6 = DefaultHandler);
PROVIDE(DMA2_STREAM7 = DefaultHandler);
PROVIDE(USART6 = DefaultHandler);
PROVIDE(I2C3_EV = DefaultHandler);
PROVIDE(I2C3_ER = DefaultHandler);
PROVIDE(USBH_PORT1 = DefaultHandler);
PROVIDE(USBH_PORT2 = DefaultHandler);
PROVIDE(EXTI12 = DefaultHandler);
PROVIDE(EXTI13 = DefaultHandler);
PROVIDE(DCMIPP = DefaultHandler);
PROVIDE(HASH1 = DefaultHandler);
PROVIDE(UART7 = DefaultHandler);
PROVIDE(UART8 = DefaultHandler);
PROVIDE(SPI4 = DefaultHandler);
PROVIDE(SPI5 = DefaultHandler);
PROVIDE(SAI1 = DefaultHandler);
PROVIDE(LTDC = DefaultHandler);
PROVIDE(LTDC_ER = DefaultHandler);
PROVIDE(SAI2 = DefaultHandler);
PROVIDE(QUADSPI = DefaultHandler);
PROVIDE(LPTIM1 = DefaultHandler);
PROVIDE(I2C4_EV = DefaultHandler);
PROVIDE(I2C4_ER = DefaultHandler);
PROVIDE(SPDIF_RX = DefaultHandler);
PROVIDE(OTG = DefaultHandler);
PROVIDE(ETH2 = DefaultHandler);
PROVIDE(ETH2_WKUP = DefaultHandler);
PROVIDE(DMAMUX1_OVR = DefaultHandler);
PROVIDE(DMAMUX2_OVR = DefaultHandler);
PROVIDE(TIM15 = DefaultHandler);
PROVIDE(TIM16 = DefaultHandler);
PROVIDE(TIM17 = DefaultHandler);
PROVIDE(TIM12 = DefaultHandler);
PROVIDE(PKA = DefaultHandler);
PROVIDE(EXTI14 = DefaultHandler);
PROVIDE(MDMA = DefaultHandler);
PROVIDE(SDMMC2 = DefaultHandler);
PROVIDE(EXTI15 = DefaultHandler);
PROVIDE(MDMA_SEC_IT = DefaultHandler);
PROVIDE(TIM13 = DefaultHandler);
PROVIDE(TIM14 = DefaultHandler);
PROVIDE(RNG1 = DefaultHandler);
PROVIDE(I2C5_EV = DefaultHandler);
PROVIDE(I2C5_ER = DefaultHandler);
PROVIDE(LPTIM2 = DefaultHandler);
PROVIDE(LPTIM3 = DefaultHandler);
PROVIDE(LPTIM4 = DefaultHandler);
PROVIDE(LPTIM5 = DefaultHandler);
PROVIDE(ETH1_LPI = DefaultHandler);
PROVIDE(ETH2_LPI = DefaultHandler);
PROVIDE(RCC_WAKEUP = DefaultHandler);
PROVIDE(DTS = DefaultHandler);
PROVIDE(MPU_WAKEUP_PIN = DefaultHandler);
PROVIDE(IWDG1 = DefaultHandler);
PROVIDE(IWDG2 = DefaultHandler);
PROVIDE(TAMP_S = DefaultHandler);
PROVIDE(RTC_WKUP_ALARM_S = DefaultHandler);
PROVIDE(RTC_TS_S = DefaultHandler);
PROVIDE(LTDC_SEC = DefaultHandler);
PROVIDE(LTDC_SEC_ER = DefaultHandler);
PROVIDE(PMUIRQ0 = DefaultHandler);
PROVIDE(COMMRX0 = DefaultHandler);
PROVIDE(COMMTX0 = DefaultHandler);
PROVIDE(AXIERRIRQ = DefaultHandler);
PROVIDE(DDRPERFM = DefaultHandler);
PROVIDE(NCTIIRQ0 = DefaultHandler);
PROVIDE(DFSDM1 = DefaultHandler);
PROVIDE(DFSDM2 = DefaultHandler);
PROVIDE(DMA3_STREAM0 = DefaultHandler);
PROVIDE(DMA3_STREAM1 = DefaultHandler);
PROVIDE(DMA3_STREAM2 = DefaultHandler);
PROVIDE(DMA3_STREAM3 = DefaultHandler);
PROVIDE(DMA3_STREAM4 = DefaultHandler);
PROVIDE(DMA3_STREAM5 = DefaultHandler);
PROVIDE(DMA3_STREAM6 = DefaultHandler);
PROVIDE(DMA3_STREAM7 = DefaultHandler);
PROVIDE(_mp13_on_fault = _mp13_default_on_fault);

PROVIDE(_stack_size = 64K);
PROVIDE(_exception_stack_size = 2K);

SECTIONS
{
    /* The entry point first: the image starts by its first byte */
    .text ORIGIN(RAM) : {
        __image_start = .;
        KEEP(*(.text._start));
        *(.text._vectors);
        *(.text .text.*);
        . = ALIGN(4);
    } > RAM

    .rodata : ALIGN(8) {
        *(.rodata .rodata.*);
        . = ALIGN(8);
    } > RAM

    .data : ALIGN(8) {
        *(.data .data.*);
        . = ALIGN(8);
        __image_end = .;
    } > RAM

    .stack (NOLOAD) : ALIGN(8) {
        _exception_stack_end = .;
        . += _exception_stack_size;
        _exception_stack_start = .;
        /* The lowest address of the stack (the name cortex-m-rt gives it) */
        _stack_end = .;
        . += _stack_size;
        . = ALIGN(8);
        _stack_start = .;
    } > RAM

    .uninit (NOLOAD) : ALIGN(8) {
        *(.uninit .uninit.*);
        . = ALIGN(8);
    } > RAM

    .bss (NOLOAD) : ALIGN(8) {
        __sbss = .;
        *(.bss .bss.* COMMON);
        . = ALIGN(8);
    } > RAM

    /* The MMU table, 16 KB aligned: last, the stack and the variables fill the gap before it */
    .mmu_table (NOLOAD) : ALIGN(16K) {
        *(.mmu_table);
        __ebss = .;
    } > RAM

    .sram (NOLOAD) : ALIGN(8) {
        __ssram = .;
        *(.sram .sram.*);
        . = ALIGN(8);
        __esram = .;
    } > SRAM

    __ram_end = ORIGIN(RAM) + LENGTH(RAM);

    /DISCARD/ : { *(.ARM.exidx* .ARM.extab* .note .note.*); }
}

ASSERT(__image_start == ORIGIN(RAM), "the image must start at the load address");
