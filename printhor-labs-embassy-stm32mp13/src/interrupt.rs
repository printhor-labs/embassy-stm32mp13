//! The interrupts of the MCU, as in embassy-stm32: [bind_interrupts](crate::bind_interrupts) binds
//! handlers to them, [InterruptExt] sets them up, and [typelevel] has a type for each

// Generated from the IRQn_Type of ST's stm32mp135dxx_ca7.h

/// The interrupts, by their number in the GIC. The names are those of ST's header
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[allow(missing_docs, non_camel_case_types)]
#[repr(u16)]
pub enum Interrupt {
    SGI0 = 0,
    SGI1 = 1,
    SGI2 = 2,
    SGI3 = 3,
    SGI4 = 4,
    SGI5 = 5,
    SGI6 = 6,
    SGI7 = 7,
    SGI8 = 8,
    SGI9 = 9,
    SGI10 = 10,
    SGI11 = 11,
    SGI12 = 12,
    SGI13 = 13,
    SGI14 = 14,
    SGI15 = 15,
    VIRTUAL_MAINTENANCE = 25,
    HYP_TIMER = 26,
    VIRTUAL_TIMER = 27,
    SECURE_PHYS_TIMER = 29,
    PHYS_TIMER = 30,
    PVD_AVD = 33,
    TAMP = 34,
    RTC_WKUP_ALARM = 35,
    TZC_IT = 36,
    RCC = 37,
    EXTI0 = 38,
    EXTI1 = 39,
    EXTI2 = 40,
    EXTI3 = 41,
    EXTI4 = 42,
    DMA1_STREAM0 = 43,
    DMA1_STREAM1 = 44,
    DMA1_STREAM2 = 45,
    DMA1_STREAM3 = 46,
    DMA1_STREAM4 = 47,
    DMA1_STREAM5 = 48,
    DMA1_STREAM6 = 49,
    ADC1 = 50,
    ADC2 = 51,
    FDCAN1_IT0 = 52,
    FDCAN2_IT0 = 53,
    FDCAN1_IT1 = 54,
    FDCAN2_IT1 = 55,
    EXTI5 = 56,
    TIM1_BRK = 57,
    TIM1_UP = 58,
    TIM1_TRG_COM = 59,
    TIM1_CC = 60,
    TIM2 = 61,
    TIM3 = 62,
    TIM4 = 63,
    I2C1_EV = 64,
    I2C1_ER = 65,
    I2C2_EV = 66,
    I2C2_ER = 67,
    SPI1 = 68,
    SPI2 = 69,
    USART1 = 70,
    USART2 = 71,
    USART3 = 72,
    EXTI10 = 73,
    RTC_TIMESTAMP = 74,
    EXTI11 = 75,
    TIM8_BRK = 76,
    TIM8_UP = 77,
    TIM8_TRG_COM = 78,
    TIM8_CC = 79,
    DMA1_STREAM7 = 80,
    FMC = 81,
    SDMMC1 = 82,
    TIM5 = 83,
    SPI3 = 84,
    UART4 = 85,
    UART5 = 86,
    TIM6 = 87,
    TIM7 = 88,
    DMA2_STREAM0 = 89,
    DMA2_STREAM1 = 90,
    DMA2_STREAM2 = 91,
    DMA2_STREAM3 = 92,
    DMA2_STREAM4 = 93,
    ETH1 = 94,
    ETH1_WKUP = 95,
    FDCAN_CAL = 96,
    EXTI6 = 97,
    EXTI7 = 98,
    EXTI8 = 99,
    EXTI9 = 100,
    DMA2_STREAM5 = 101,
    DMA2_STREAM6 = 102,
    DMA2_STREAM7 = 103,
    USART6 = 104,
    I2C3_EV = 105,
    I2C3_ER = 106,
    USBH_PORT1 = 107,
    USBH_PORT2 = 108,
    EXTI12 = 109,
    EXTI13 = 110,
    DCMIPP = 111,
    HASH1 = 113,
    UART7 = 115,
    UART8 = 116,
    SPI4 = 117,
    SPI5 = 118,
    SAI1 = 119,
    LTDC = 120,
    LTDC_ER = 121,
    SAI2 = 122,
    QUADSPI = 123,
    LPTIM1 = 124,
    I2C4_EV = 125,
    I2C4_ER = 126,
    SPDIF_RX = 127,
    OTG = 128,
    ETH2 = 129,
    ETH2_WKUP = 130,
    DMAMUX1_OVR = 131,
    DMAMUX2_OVR = 132,
    TIM15 = 133,
    TIM16 = 134,
    TIM17 = 135,
    TIM12 = 136,
    PKA = 137,
    EXTI14 = 138,
    MDMA = 139,
    SDMMC2 = 140,
    EXTI15 = 141,
    MDMA_SEC_IT = 142,
    TIM13 = 143,
    TIM14 = 144,
    RNG1 = 145,
    I2C5_EV = 146,
    I2C5_ER = 147,
    LPTIM2 = 148,
    LPTIM3 = 149,
    LPTIM4 = 150,
    LPTIM5 = 151,
    ETH1_LPI = 152,
    ETH2_LPI = 153,
    RCC_WAKEUP = 154,
    DTS = 156,
    MPU_WAKEUP_PIN = 157,
    IWDG1 = 158,
    IWDG2 = 159,
    TAMP_S = 160,
    RTC_WKUP_ALARM_S = 161,
    RTC_TS_S = 162,
    LTDC_SEC = 163,
    LTDC_SEC_ER = 164,
    PMUIRQ0 = 165,
    COMMRX0 = 166,
    COMMTX0 = 167,
    AXIERRIRQ = 168,
    DDRPERFM = 169,
    NCTIIRQ0 = 170,
    DFSDM1 = 172,
    DFSDM2 = 173,
    DMA3_STREAM0 = 174,
    DMA3_STREAM1 = 175,
    DMA3_STREAM2 = 176,
    DMA3_STREAM3 = 177,
    DMA3_STREAM4 = 178,
    DMA3_STREAM5 = 179,
    DMA3_STREAM6 = 180,
    DMA3_STREAM7 = 181,
}

/// Priorities: 0 is the highest. An interrupt preempts the handlers of the lower ones
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[allow(missing_docs)]
#[repr(u8)]
pub enum Priority {
    P0 = 0x00,
    P1 = 0x10,
    P2 = 0x20,
    P3 = 0x30,
    P4 = 0x40,
    P5 = 0x50,
    P6 = 0x60,
    P7 = 0x70,
    P8 = 0x80,
    P9 = 0x90,
    P10 = 0xa0,
    P11 = 0xb0,
    P12 = 0xc0,
    P13 = 0xd0,
    P14 = 0xe0,
    P15 = 0xf0,
}

impl From<u8> for Priority {
    fn from(value: u8) -> Self {
        // SAFETY: the 16 values of the 4 high bits are the variants
        unsafe { core::mem::transmute(value & 0xF0) }
    }
}

trait SealedInterruptExt {}

/// Setting up an interrupt
#[allow(private_bounds)]
pub trait InterruptExt: SealedInterruptExt + Copy {
    /// Its number in the GIC
    fn number(self) -> u16;
    /// Enables it
    ///
    /// # Safety
    /// Its handler can run at once
    unsafe fn enable(self) {
        crate::gic::enable(self.number())
    }
    /// Disables it
    fn disable(self) {
        crate::gic::disable(self.number())
    }
    /// Whether it is enabled
    fn is_enabled(self) -> bool {
        crate::gic::is_enabled(self.number())
    }
    /// Raises it
    fn pend(self) {
        crate::gic::pend(self.number())
    }
    /// Forgets that it was raised
    fn unpend(self) {
        crate::gic::unpend(self.number())
    }
    /// Whether it is raised, and its handler has not run yet
    fn is_pending(self) -> bool {
        crate::gic::is_pending(self.number())
    }
    /// Sets its priority
    fn set_priority(self, priority: Priority) {
        crate::gic::set_priority(self.number(), priority as u8)
    }
    /// Its priority
    fn priority(self) -> Priority {
        crate::gic::priority(self.number()).into()
    }
}

impl SealedInterruptExt for Interrupt {}
impl InterruptExt for Interrupt {
    fn number(self) -> u16 {
        self as u16
    }
}

unsafe extern "C" {
    fn SGI0();
    fn SGI1();
    fn SGI2();
    fn SGI3();
    fn SGI4();
    fn SGI5();
    fn SGI6();
    fn SGI7();
    fn SGI8();
    fn SGI9();
    fn SGI10();
    fn SGI11();
    fn SGI12();
    fn SGI13();
    fn SGI14();
    fn SGI15();
    fn VIRTUAL_MAINTENANCE();
    fn HYP_TIMER();
    fn VIRTUAL_TIMER();
    fn SECURE_PHYS_TIMER();
    fn PHYS_TIMER();
    fn PVD_AVD();
    fn TAMP();
    fn RTC_WKUP_ALARM();
    fn TZC_IT();
    fn RCC();
    fn EXTI0();
    fn EXTI1();
    fn EXTI2();
    fn EXTI3();
    fn EXTI4();
    fn DMA1_STREAM0();
    fn DMA1_STREAM1();
    fn DMA1_STREAM2();
    fn DMA1_STREAM3();
    fn DMA1_STREAM4();
    fn DMA1_STREAM5();
    fn DMA1_STREAM6();
    fn ADC1();
    fn ADC2();
    fn FDCAN1_IT0();
    fn FDCAN2_IT0();
    fn FDCAN1_IT1();
    fn FDCAN2_IT1();
    fn EXTI5();
    fn TIM1_BRK();
    fn TIM1_UP();
    fn TIM1_TRG_COM();
    fn TIM1_CC();
    fn TIM2();
    fn TIM3();
    fn TIM4();
    fn I2C1_EV();
    fn I2C1_ER();
    fn I2C2_EV();
    fn I2C2_ER();
    fn SPI1();
    fn SPI2();
    fn USART1();
    fn USART2();
    fn USART3();
    fn EXTI10();
    fn RTC_TIMESTAMP();
    fn EXTI11();
    fn TIM8_BRK();
    fn TIM8_UP();
    fn TIM8_TRG_COM();
    fn TIM8_CC();
    fn DMA1_STREAM7();
    fn FMC();
    fn SDMMC1();
    fn TIM5();
    fn SPI3();
    fn UART4();
    fn UART5();
    fn TIM6();
    fn TIM7();
    fn DMA2_STREAM0();
    fn DMA2_STREAM1();
    fn DMA2_STREAM2();
    fn DMA2_STREAM3();
    fn DMA2_STREAM4();
    fn ETH1();
    fn ETH1_WKUP();
    fn FDCAN_CAL();
    fn EXTI6();
    fn EXTI7();
    fn EXTI8();
    fn EXTI9();
    fn DMA2_STREAM5();
    fn DMA2_STREAM6();
    fn DMA2_STREAM7();
    fn USART6();
    fn I2C3_EV();
    fn I2C3_ER();
    fn USBH_PORT1();
    fn USBH_PORT2();
    fn EXTI12();
    fn EXTI13();
    fn DCMIPP();
    fn HASH1();
    fn UART7();
    fn UART8();
    fn SPI4();
    fn SPI5();
    fn SAI1();
    fn LTDC();
    fn LTDC_ER();
    fn SAI2();
    fn QUADSPI();
    fn LPTIM1();
    fn I2C4_EV();
    fn I2C4_ER();
    fn SPDIF_RX();
    fn OTG();
    fn ETH2();
    fn ETH2_WKUP();
    fn DMAMUX1_OVR();
    fn DMAMUX2_OVR();
    fn TIM15();
    fn TIM16();
    fn TIM17();
    fn TIM12();
    fn PKA();
    fn EXTI14();
    fn MDMA();
    fn SDMMC2();
    fn EXTI15();
    fn MDMA_SEC_IT();
    fn TIM13();
    fn TIM14();
    fn RNG1();
    fn I2C5_EV();
    fn I2C5_ER();
    fn LPTIM2();
    fn LPTIM3();
    fn LPTIM4();
    fn LPTIM5();
    fn ETH1_LPI();
    fn ETH2_LPI();
    fn RCC_WAKEUP();
    fn DTS();
    fn MPU_WAKEUP_PIN();
    fn IWDG1();
    fn IWDG2();
    fn TAMP_S();
    fn RTC_WKUP_ALARM_S();
    fn RTC_TS_S();
    fn LTDC_SEC();
    fn LTDC_SEC_ER();
    fn PMUIRQ0();
    fn COMMRX0();
    fn COMMTX0();
    fn AXIERRIRQ();
    fn DDRPERFM();
    fn NCTIIRQ0();
    fn DFSDM1();
    fn DFSDM2();
    fn DMA3_STREAM0();
    fn DMA3_STREAM1();
    fn DMA3_STREAM2();
    fn DMA3_STREAM3();
    fn DMA3_STREAM4();
    fn DMA3_STREAM5();
    fn DMA3_STREAM6();
    fn DMA3_STREAM7();
}

unsafe extern "C" fn unhandled() {}

/// The handlers, by the number of their interrupt. Those nobody defines are `DefaultHandler`
/// (device.x)
pub(crate) static HANDLERS: [unsafe extern "C" fn(); 192] = [
    SGI0,
    SGI1,
    SGI2,
    SGI3,
    SGI4,
    SGI5,
    SGI6,
    SGI7,
    SGI8,
    SGI9,
    SGI10,
    SGI11,
    SGI12,
    SGI13,
    SGI14,
    SGI15,
    unhandled,
    unhandled,
    unhandled,
    unhandled,
    unhandled,
    unhandled,
    unhandled,
    unhandled,
    unhandled,
    VIRTUAL_MAINTENANCE,
    HYP_TIMER,
    VIRTUAL_TIMER,
    unhandled,
    SECURE_PHYS_TIMER,
    PHYS_TIMER,
    unhandled,
    unhandled,
    PVD_AVD,
    TAMP,
    RTC_WKUP_ALARM,
    TZC_IT,
    RCC,
    EXTI0,
    EXTI1,
    EXTI2,
    EXTI3,
    EXTI4,
    DMA1_STREAM0,
    DMA1_STREAM1,
    DMA1_STREAM2,
    DMA1_STREAM3,
    DMA1_STREAM4,
    DMA1_STREAM5,
    DMA1_STREAM6,
    ADC1,
    ADC2,
    FDCAN1_IT0,
    FDCAN2_IT0,
    FDCAN1_IT1,
    FDCAN2_IT1,
    EXTI5,
    TIM1_BRK,
    TIM1_UP,
    TIM1_TRG_COM,
    TIM1_CC,
    TIM2,
    TIM3,
    TIM4,
    I2C1_EV,
    I2C1_ER,
    I2C2_EV,
    I2C2_ER,
    SPI1,
    SPI2,
    USART1,
    USART2,
    USART3,
    EXTI10,
    RTC_TIMESTAMP,
    EXTI11,
    TIM8_BRK,
    TIM8_UP,
    TIM8_TRG_COM,
    TIM8_CC,
    DMA1_STREAM7,
    FMC,
    SDMMC1,
    TIM5,
    SPI3,
    UART4,
    UART5,
    TIM6,
    TIM7,
    DMA2_STREAM0,
    DMA2_STREAM1,
    DMA2_STREAM2,
    DMA2_STREAM3,
    DMA2_STREAM4,
    ETH1,
    ETH1_WKUP,
    FDCAN_CAL,
    EXTI6,
    EXTI7,
    EXTI8,
    EXTI9,
    DMA2_STREAM5,
    DMA2_STREAM6,
    DMA2_STREAM7,
    USART6,
    I2C3_EV,
    I2C3_ER,
    USBH_PORT1,
    USBH_PORT2,
    EXTI12,
    EXTI13,
    DCMIPP,
    unhandled,
    HASH1,
    unhandled,
    UART7,
    UART8,
    SPI4,
    SPI5,
    SAI1,
    LTDC,
    LTDC_ER,
    SAI2,
    QUADSPI,
    LPTIM1,
    I2C4_EV,
    I2C4_ER,
    SPDIF_RX,
    OTG,
    ETH2,
    ETH2_WKUP,
    DMAMUX1_OVR,
    DMAMUX2_OVR,
    TIM15,
    TIM16,
    TIM17,
    TIM12,
    PKA,
    EXTI14,
    MDMA,
    SDMMC2,
    EXTI15,
    MDMA_SEC_IT,
    TIM13,
    TIM14,
    RNG1,
    I2C5_EV,
    I2C5_ER,
    LPTIM2,
    LPTIM3,
    LPTIM4,
    LPTIM5,
    ETH1_LPI,
    ETH2_LPI,
    RCC_WAKEUP,
    unhandled,
    DTS,
    MPU_WAKEUP_PIN,
    IWDG1,
    IWDG2,
    TAMP_S,
    RTC_WKUP_ALARM_S,
    RTC_TS_S,
    LTDC_SEC,
    LTDC_SEC_ER,
    PMUIRQ0,
    COMMRX0,
    COMMTX0,
    AXIERRIRQ,
    DDRPERFM,
    NCTIIRQ0,
    unhandled,
    DFSDM1,
    DFSDM2,
    DMA3_STREAM0,
    DMA3_STREAM1,
    DMA3_STREAM2,
    DMA3_STREAM3,
    DMA3_STREAM4,
    DMA3_STREAM5,
    DMA3_STREAM6,
    DMA3_STREAM7,
    unhandled,
    unhandled,
    unhandled,
    unhandled,
    unhandled,
    unhandled,
    unhandled,
    unhandled,
    unhandled,
    unhandled,
];

/// An interrupt without a handler: disabled, or it would fire for ever
#[unsafe(no_mangle)]
extern "C" fn DefaultHandler() {
    // The active one: its number was read by the dispatcher, the running one is the highest active
    for word in 0..6u32 {
        let active = crate::reg::Reg(crate::map::GICD + 0x300 + 4 * word).read();
        let enabled = crate::reg::Reg(crate::map::GICD + 0x100 + 4 * word).read();
        for bit in 0..32 {
            if active & enabled & (1 << bit) != 0
                && HANDLERS[(word * 32 + bit) as usize] as usize == DefaultHandler as *const () as usize
            {
                crate::gic::disable((word * 32 + bit) as u16);
            }
        }
    }
}

/// A type for each interrupt
pub mod typelevel {
    use super::InterruptExt;

    trait SealedInterrupt {}

    /// An interrupt, as a type
    #[allow(private_bounds)]
    pub trait Interrupt: SealedInterrupt {
        /// The interrupt
        const IRQ: super::Interrupt;
        /// Enables it
        ///
        /// # Safety
        /// Its handler can run at once
        unsafe fn enable() {
            // SAFETY: as documented
            unsafe { Self::IRQ.enable() }
        }
        /// Disables it
        fn disable() {
            Self::IRQ.disable()
        }
        /// Raises it
        fn pend() {
            Self::IRQ.pend()
        }
        /// Forgets that it was raised
        fn unpend() {
            Self::IRQ.unpend()
        }
        /// Sets its priority
        fn set_priority(priority: super::Priority) {
            Self::IRQ.set_priority(priority)
        }
    }

    /// A handler of the interrupt `I`
    pub trait Handler<I: Interrupt> {
        /// What it does
        ///
        /// # Safety
        /// Only from the interrupt `I`
        unsafe fn on_interrupt();
    }

    /// Proof that the handler `H` is bound to the interrupt `I`: made by
    /// [bind_interrupts](crate::bind_interrupts)
    ///
    /// # Safety
    /// The interrupt must call the handler
    pub unsafe trait Binding<I: Interrupt, H: Handler<I>>: Copy {}

    macro_rules! interrupts {
        ($($name:ident),* $(,)?) => {$(
            #[doc = concat!("The interrupt `", stringify!($name), "`")]
            #[allow(non_camel_case_types)]
            pub enum $name {}
            impl SealedInterrupt for $name {}
            impl Interrupt for $name {
                const IRQ: super::Interrupt = super::Interrupt::$name;
            }
        )*};
    }
    interrupts! {
        SGI0,
        SGI1,
        SGI2,
        SGI3,
        SGI4,
        SGI5,
        SGI6,
        SGI7,
        SGI8,
        SGI9,
        SGI10,
        SGI11,
        SGI12,
        SGI13,
        SGI14,
        SGI15,
        VIRTUAL_MAINTENANCE,
        HYP_TIMER,
        VIRTUAL_TIMER,
        SECURE_PHYS_TIMER,
        PHYS_TIMER,
        PVD_AVD,
        TAMP,
        RTC_WKUP_ALARM,
        TZC_IT,
        RCC,
        EXTI0,
        EXTI1,
        EXTI2,
        EXTI3,
        EXTI4,
        DMA1_STREAM0,
        DMA1_STREAM1,
        DMA1_STREAM2,
        DMA1_STREAM3,
        DMA1_STREAM4,
        DMA1_STREAM5,
        DMA1_STREAM6,
        ADC1,
        ADC2,
        FDCAN1_IT0,
        FDCAN2_IT0,
        FDCAN1_IT1,
        FDCAN2_IT1,
        EXTI5,
        TIM1_BRK,
        TIM1_UP,
        TIM1_TRG_COM,
        TIM1_CC,
        TIM2,
        TIM3,
        TIM4,
        I2C1_EV,
        I2C1_ER,
        I2C2_EV,
        I2C2_ER,
        SPI1,
        SPI2,
        USART1,
        USART2,
        USART3,
        EXTI10,
        RTC_TIMESTAMP,
        EXTI11,
        TIM8_BRK,
        TIM8_UP,
        TIM8_TRG_COM,
        TIM8_CC,
        DMA1_STREAM7,
        FMC,
        SDMMC1,
        TIM5,
        SPI3,
        UART4,
        UART5,
        TIM6,
        TIM7,
        DMA2_STREAM0,
        DMA2_STREAM1,
        DMA2_STREAM2,
        DMA2_STREAM3,
        DMA2_STREAM4,
        ETH1,
        ETH1_WKUP,
        FDCAN_CAL,
        EXTI6,
        EXTI7,
        EXTI8,
        EXTI9,
        DMA2_STREAM5,
        DMA2_STREAM6,
        DMA2_STREAM7,
        USART6,
        I2C3_EV,
        I2C3_ER,
        USBH_PORT1,
        USBH_PORT2,
        EXTI12,
        EXTI13,
        DCMIPP,
        HASH1,
        UART7,
        UART8,
        SPI4,
        SPI5,
        SAI1,
        LTDC,
        LTDC_ER,
        SAI2,
        QUADSPI,
        LPTIM1,
        I2C4_EV,
        I2C4_ER,
        SPDIF_RX,
        OTG,
        ETH2,
        ETH2_WKUP,
        DMAMUX1_OVR,
        DMAMUX2_OVR,
        TIM15,
        TIM16,
        TIM17,
        TIM12,
        PKA,
        EXTI14,
        MDMA,
        SDMMC2,
        EXTI15,
        MDMA_SEC_IT,
        TIM13,
        TIM14,
        RNG1,
        I2C5_EV,
        I2C5_ER,
        LPTIM2,
        LPTIM3,
        LPTIM4,
        LPTIM5,
        ETH1_LPI,
        ETH2_LPI,
        RCC_WAKEUP,
        DTS,
        MPU_WAKEUP_PIN,
        IWDG1,
        IWDG2,
        TAMP_S,
        RTC_WKUP_ALARM_S,
        RTC_TS_S,
        LTDC_SEC,
        LTDC_SEC_ER,
        PMUIRQ0,
        COMMRX0,
        COMMTX0,
        AXIERRIRQ,
        DDRPERFM,
        NCTIIRQ0,
        DFSDM1,
        DFSDM2,
        DMA3_STREAM0,
        DMA3_STREAM1,
        DMA3_STREAM2,
        DMA3_STREAM3,
        DMA3_STREAM4,
        DMA3_STREAM5,
        DMA3_STREAM6,
        DMA3_STREAM7,
    }
}

/// Binds handlers to interrupts, as embassy-stm32's:
///
/// ```ignore
/// bind_interrupts!(struct Irqs {
///     USART2 => usart::InterruptHandler<peripherals::USART2>;
/// });
/// ```
#[macro_export]
macro_rules! bind_interrupts {
    ($(#[$attr:meta])* $vis:vis struct $name:ident { $($irq:ident => $($handler:ty),*;)* }) => {
        #[derive(Copy, Clone)]
        $(#[$attr])*
        $vis struct $name;
        $(
            #[allow(non_snake_case)]
            #[unsafe(no_mangle)]
            unsafe extern "C" fn $irq() {
                unsafe {
                    $(<$handler as $crate::interrupt::typelevel::Handler<$crate::interrupt::typelevel::$irq>>::on_interrupt();)*
                }
            }
            $(
                unsafe impl $crate::interrupt::typelevel::Binding<$crate::interrupt::typelevel::$irq, $handler> for $name {}
            )*
        )*
    };
}
