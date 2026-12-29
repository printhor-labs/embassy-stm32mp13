#![no_std]
#![warn(missing_docs)]
//! Bare-metal Embassy HAL for the STM32MP13 (one Cortex-A7), a family that embassy-stm32 does not cover
//! yet. It is a complement to it, not an alternative: the abstractions and the names are its own.
//!
//! No operating system and none of ST's firmware: the boot ROM loads the first stage boot loader
//! (`printhor-labs-stm32mp13-fsbl`) into the SYSRAM, which sets up the supplies, the clocks and the DDR and
//! loads the application there. Everything runs in the secure world, in SYS mode, with the MMU and
//! the caches on.
//!
//! It follows embassy-stm32: [init] gives the [Peripherals], [bind_interrupts] binds the handlers,
//! and the drivers have its names and signatures. The executors are in `executor`: the main function is
//! `#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]`
//! (the start-up calls the symbol `main`).

pub use embassy_hal_internal::{Peri, PeripheralType};

#[macro_use]
mod macros;

pub mod adc;
#[cfg(feature = "boot")]
pub mod boot;
pub mod can;
pub mod cpu;
pub mod crc;
pub mod dma;
pub mod dts;
#[cfg(feature = "executor")]
pub mod executor;
pub mod exti;
mod gic;
pub mod gpio;
pub mod i2c;
pub mod i2s;
pub mod interrupt;
#[cfg(feature = "rt")]
pub mod low_power;
pub mod lptim;
mod map;
pub mod mmu;
pub mod mode;
pub mod pmic;
pub mod rcc;
#[doc(hidden)]
pub mod reg;
pub mod rng;
#[cfg(feature = "rt")]
pub mod rt;
pub mod rtc;
pub mod sdmmc;
pub mod spi;
pub mod time;
#[cfg(feature = "time-driver")]
mod time_driver;
pub mod timer;
pub mod usart;
#[cfg(feature = "usb-otg")]
pub mod usb;
pub mod wdg;

embassy_hal_internal::peripherals! {
    PA0, PA1, PA2, PA3, PA4, PA5, PA6, PA7, PA8, PA9, PA10, PA11,
    PA12, PA13, PA14, PA15, PB0, PB1, PB2, PB3, PB4, PB5, PB6, PB7,
    PB8, PB9, PB10, PB11, PB12, PB13, PB14, PB15, PC0, PC1, PC2, PC3,
    PC4, PC5, PC6, PC7, PC8, PC9, PC10, PC11, PC12, PC13, PC14, PC15,
    PD0, PD1, PD2, PD3, PD4, PD5, PD6, PD7, PD8, PD9, PD10, PD11,
    PD12, PD13, PD14, PD15, PE0, PE1, PE2, PE3, PE4, PE5, PE6, PE7,
    PE8, PE9, PE10, PE11, PE12, PE13, PE14, PE15, PF0, PF1, PF2, PF3,
    PF4, PF5, PF6, PF7, PF8, PF9, PF10, PF11, PF12, PF13, PF14, PF15,
    PG0, PG1, PG2, PG3, PG4, PG5, PG6, PG7, PG8, PG9, PG10, PG11,
    PG12, PG13, PG14, PG15, PH0, PH1, PH2, PH3, PH4, PH5, PH6, PH7,
    PH8, PH9, PH10, PH11, PH12, PH13, PH14, PH15, PI0, PI1, PI2, PI3,
    PI4, PI5, PI6, PI7,
    TIM1, TIM2, TIM3, TIM4, TIM5, TIM6, TIM7, TIM8, TIM12, TIM13, TIM14, TIM15,
    TIM16, TIM17, USART1, USART2, USART3, UART4, UART5, USART6, UART7, UART8, I2C1, I2C2,
    I2C3, I2C4, I2C5, SPI1, SPI2, SPI3, SPI4, SPI5, ADC1, ADC2, FDCAN1, FDCAN2, SDMMC1, SDMMC2,
    DMA1_CH0, DMA1_CH1, DMA1_CH2, DMA1_CH3, DMA1_CH4, DMA1_CH5, DMA1_CH6, DMA1_CH7,
    DMA2_CH0, DMA2_CH1, DMA2_CH2, DMA2_CH3, DMA2_CH4, DMA2_CH5, DMA2_CH6, DMA2_CH7,
    MCO1, MCO2, LPTIM1, LPTIM2, LPTIM3, LPTIM4, LPTIM5, RTC, DTS, RNG1, CRC1,
    IWDG1, IWDG2, USB_OTG_HS, EXTI0, EXTI1, EXTI2, EXTI3, EXTI4, EXTI5, EXTI6, EXTI7, EXTI8,
    EXTI9, EXTI10, EXTI11, EXTI12, EXTI13, EXTI14, EXTI15,
}

/// The configuration of [init]
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// The priority of the interrupt of the time driver
    pub time_interrupt_priority: interrupt::Priority,
    /// The clocks. By default, those of the boot loader
    pub rcc: rcc::Config,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            time_interrupt_priority: interrupt::Priority::P8,
            rcc: rcc::Config::default(),
        }
    }
}

/// Starts the HAL: the system counter, the clocks and the time driver. Panics if called twice, or if the
/// clocks of the configuration cannot be
pub fn init(config: Config) -> Peripherals {
    let peripherals = Peripherals::take();
    rcc::init_system_counter();
    if let Err(error) = rcc::init(config.rcc) {
        // UNAVOIDABLE-PANIC: clocks of the program that the MCU cannot give, or a crystal that is not there: no
        // driver would work, as in embassy-stm32
        panic!("RCC: {error}");
    }
    #[cfg(feature = "time-driver")]
    time_driver::init(config.time_interrupt_priority);
    peripherals
}
