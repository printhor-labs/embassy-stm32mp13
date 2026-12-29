//! GPIO, with the interface of embassy-stm32
use core::convert::Infallible;

use embassy_hal_internal::{Peri, PeripheralType, impl_peripheral};

use crate::map::GPIO;
use crate::reg::Reg;

const MODER: u32 = 0x00;
const OTYPER: u32 = 0x04;
const OSPEEDR: u32 = 0x08;
const PUPDR: u32 = 0x0C;
const IDR: u32 = 0x10;
const ODR: u32 = 0x14;
const BSRR: u32 = 0x18;
const AFR: u32 = 0x20;

/// The pull resistor of a pin
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Pull {
    /// None
    None = 0,
    /// To the supply
    Up = 1,
    /// To ground
    Down = 2,
}

/// How fast the edges of an output are
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Speed {
    /// The slowest
    Low = 0,
    /// Medium
    Medium = 1,
    /// High
    High = 2,
    /// The fastest
    VeryHigh = 3,
}

/// The level of a pin
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Level {
    /// Low
    Low,
    /// High
    High,
}

impl From<Level> for bool {
    fn from(level: Level) -> Self {
        level == Level::High
    }
}

impl From<bool> for Level {
    fn from(high: bool) -> Self {
        if high { Level::High } else { Level::Low }
    }
}

/// How an output drives its pin
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum OutputType {
    /// Both levels
    PushPull,
    /// The low level only
    OpenDrain,
}

pub(crate) trait SealedPin {
    /// The port (0: A) times 16, plus the line
    fn pin_port(&self) -> u8;

    #[inline(always)]
    fn line(&self) -> u32 {
        (self.pin_port() % 16) as u32
    }
    #[inline(always)]
    fn block(&self) -> u32 {
        GPIO + 0x1000 * (self.pin_port() / 16) as u32
    }
    #[inline(always)]
    fn set_high(&self) {
        Reg(self.block() + BSRR).write(1 << self.line())
    }
    #[inline(always)]
    fn set_low(&self) {
        Reg(self.block() + BSRR).write(1 << (self.line() + 16))
    }
    #[inline(always)]
    fn is_high(&self) -> bool {
        Reg(self.block() + IDR).any(1 << self.line())
    }
    #[inline(always)]
    fn output_is_high(&self) -> bool {
        Reg(self.block() + ODR).any(1 << self.line())
    }

    fn configure(&self, mode: u32, output: OutputType, speed: Speed, pull: Pull, af: u8) {
        let (block, line) = (self.block(), self.line());
        let two = line * 2;
        critical_section::with(|_| {
            crate::rcc::enable(crate::rcc::S_AHB4, 1 << (self.pin_port() / 16));
            Reg(block + AFR + 4 * (line / 8)).modify(0xF << (4 * (line % 8)), (af as u32) << (4 * (line % 8)));
            Reg(block + OTYPER).modify(1 << line, (matches!(output, OutputType::OpenDrain) as u32) << line);
            Reg(block + OSPEEDR).modify(3 << two, (speed as u32) << two);
            Reg(block + PUPDR).modify(3 << two, (pull as u32) << two);
            Reg(block + MODER).modify(3 << two, mode << two);
        })
    }
    /// 0: input, 1: output, 2: of a peripheral, 3: analog, disconnected
    fn mode(&self) -> u32 {
        Reg(self.block() + MODER).read() >> (self.line() * 2) & 0b11
    }
    fn set_as_af(&self, af: u8, output: OutputType, speed: Speed, pull: Pull) {
        self.configure(0b10, output, speed, pull, af)
    }
    fn set_pull(&self, pull: Pull) {
        let two = self.line() * 2;
        critical_section::with(|_| Reg(self.block() + PUPDR).modify(3 << two, (pull as u32) << two))
    }
    fn set_as_analog(&self) {
        self.configure(0b11, OutputType::PushPull, Speed::Low, Pull::None, 0)
    }
}

/// The address of the `BSRR` of a port (0: A): for the DMA
pub fn port_bsrr(port: u8) -> u32 {
    GPIO + 0x1000 * port as u32 + BSRR
}
/// The levels a port (0: A) drives, of all its pins
#[inline(always)]
pub fn port_output(port: u8) -> u16 {
    Reg(GPIO + 0x1000 * port as u32 + ODR).read() as u16
}

/// A GPIO pin
#[allow(private_bounds)]
pub trait Pin: PeripheralType + Into<AnyPin> + SealedPin + Sized + 'static {
    /// The line of its port, which is that of its external interrupt
    fn pin(&self) -> u8 {
        self.pin_port() % 16
    }
    /// The port (0: A)
    fn port(&self) -> u8 {
        self.pin_port() / 16
    }
}

/// Any pin, its type erased
pub struct AnyPin {
    pin_port: u8,
}
impl AnyPin {
    /// # Safety
    /// The pin must not be in use elsewhere. `pin_port`: the port (0: A) times 16, plus the line
    pub const unsafe fn steal(pin_port: u8) -> Peri<'static, Self> {
        unsafe { Peri::new_unchecked(Self { pin_port }) }
    }
}
impl_peripheral!(AnyPin);
impl Pin for AnyPin {}
impl SealedPin for AnyPin {
    #[inline(always)]
    fn pin_port(&self) -> u8 {
        self.pin_port
    }
}

macro_rules! pins {
    ($($port:literal: $($line:literal $name:ident),*;)*) => {$($(
        impl Pin for crate::peripherals::$name {}
        impl SealedPin for crate::peripherals::$name {
            #[inline(always)]
            fn pin_port(&self) -> u8 {
                $port * 16 + $line
            }
        }
        impl From<crate::peripherals::$name> for AnyPin {
            fn from(pin: crate::peripherals::$name) -> Self {
                Self { pin_port: pin.pin_port() }
            }
        }
    )*)*};
}
pins! {
    0: 0 PA0, 1 PA1, 2 PA2, 3 PA3, 4 PA4, 5 PA5, 6 PA6, 7 PA7, 8 PA8, 9 PA9, 10 PA10, 11 PA11, 12 PA12, 13 PA13, 14 PA14, 15 PA15;
    1: 0 PB0, 1 PB1, 2 PB2, 3 PB3, 4 PB4, 5 PB5, 6 PB6, 7 PB7, 8 PB8, 9 PB9, 10 PB10, 11 PB11, 12 PB12, 13 PB13, 14 PB14, 15 PB15;
    2: 0 PC0, 1 PC1, 2 PC2, 3 PC3, 4 PC4, 5 PC5, 6 PC6, 7 PC7, 8 PC8, 9 PC9, 10 PC10, 11 PC11, 12 PC12, 13 PC13, 14 PC14, 15 PC15;
    3: 0 PD0, 1 PD1, 2 PD2, 3 PD3, 4 PD4, 5 PD5, 6 PD6, 7 PD7, 8 PD8, 9 PD9, 10 PD10, 11 PD11, 12 PD12, 13 PD13, 14 PD14, 15 PD15;
    4: 0 PE0, 1 PE1, 2 PE2, 3 PE3, 4 PE4, 5 PE5, 6 PE6, 7 PE7, 8 PE8, 9 PE9, 10 PE10, 11 PE11, 12 PE12, 13 PE13, 14 PE14, 15 PE15;
    5: 0 PF0, 1 PF1, 2 PF2, 3 PF3, 4 PF4, 5 PF5, 6 PF6, 7 PF7, 8 PF8, 9 PF9, 10 PF10, 11 PF11, 12 PF12, 13 PF13, 14 PF14, 15 PF15;
    6: 0 PG0, 1 PG1, 2 PG2, 3 PG3, 4 PG4, 5 PG5, 6 PG6, 7 PG7, 8 PG8, 9 PG9, 10 PG10, 11 PG11, 12 PG12, 13 PG13, 14 PG14, 15 PG15;
    7: 0 PH0, 1 PH1, 2 PH2, 3 PH3, 4 PH4, 5 PH5, 6 PH6, 7 PH7, 8 PH8, 9 PH9, 10 PH10, 11 PH11, 12 PH12, 13 PH13, 14 PH14, 15 PH15;
    8: 0 PI0, 1 PI1, 2 PI2, 3 PI3, 4 PI4, 5 PI5, 6 PI6, 7 PI7;
}

/// A pin whose mode can change
pub struct Flex<'d> {
    pub(crate) pin: Peri<'d, AnyPin>,
}

impl<'d> Flex<'d> {
    /// The pin stays disconnected, as after the reset, until its mode is set
    pub fn new(pin: Peri<'d, impl Pin>) -> Self {
        // Its registers are there to be read
        critical_section::with(|_| crate::rcc::enable(crate::rcc::S_AHB4, 1 << pin.port()));
        Self { pin: pin.into() }
    }
    /// An input
    pub fn set_as_input(&mut self, pull: Pull) {
        self.pin.configure(0b00, OutputType::PushPull, Speed::Low, pull, 0)
    }
    /// A push-pull output
    pub fn set_as_output(&mut self, speed: Speed) {
        self.pin.configure(0b01, OutputType::PushPull, speed, Pull::None, 0)
    }
    /// An open drain output, which can be read back
    pub fn set_as_input_output(&mut self, speed: Speed) {
        self.pin.configure(0b01, OutputType::OpenDrain, speed, Pull::None, 0)
    }
    /// Disconnected: analog, as after the reset
    pub fn set_as_disconnected(&mut self) {
        self.pin.set_as_analog()
    }
    /// Whether the pin is an input
    pub fn is_input(&self) -> bool {
        self.pin.mode() == 0b00
    }
    /// Whether the pin is an output
    pub fn is_output(&self) -> bool {
        self.pin.mode() == 0b01
    }
    /// Whether the pin is disconnected
    pub fn is_disconnected(&self) -> bool {
        self.pin.mode() == 0b11
    }
    /// Whether the pin is high
    #[inline(always)]
    pub fn is_high(&self) -> bool {
        self.pin.is_high()
    }
    /// Whether the pin is low
    #[inline(always)]
    pub fn is_low(&self) -> bool {
        !self.is_high()
    }
    /// The level of the pin
    #[inline(always)]
    pub fn level(&self) -> Level {
        self.is_high().into()
    }
    /// Sets the output high
    #[inline(always)]
    pub fn set_high(&mut self) {
        self.pin.set_high()
    }
    /// Sets the output low
    #[inline(always)]
    pub fn set_low(&mut self) {
        self.pin.set_low()
    }
    /// Sets the level of the output
    #[inline(always)]
    pub fn set_level(&mut self, level: Level) {
        match level {
            Level::Low => self.set_low(),
            Level::High => self.set_high(),
        }
    }
    /// Toggles the output
    #[inline(always)]
    pub fn toggle(&mut self) {
        if self.output_is_high() {
            self.set_low()
        } else {
            self.set_high()
        }
    }
    /// Whether the output is set high
    #[inline(always)]
    pub fn output_is_high(&self) -> bool {
        self.pin.output_is_high()
    }
    /// Whether the output is set low
    #[inline(always)]
    pub fn output_is_low(&self) -> bool {
        !self.output_is_high()
    }
    /// The level the output is set to
    #[inline(always)]
    pub fn output_level(&self) -> Level {
        self.output_is_high().into()
    }
}

impl Drop for Flex<'_> {
    fn drop(&mut self) {
        self.set_as_disconnected()
    }
}

/// An input. [ExtiInput](crate::exti::ExtiInput) also waits for its edges and levels
pub struct Input<'d> {
    pub(crate) pin: Flex<'d>,
}
impl<'d> Input<'d> {
    /// An input with this pull resistor
    pub fn new(pin: Peri<'d, impl Pin>, pull: Pull) -> Self {
        let mut pin = Flex::new(pin);
        pin.set_as_input(pull);
        Self { pin }
    }
    /// Whether the pin is high
    #[inline(always)]
    pub fn is_high(&self) -> bool {
        self.pin.is_high()
    }
    /// Whether the pin is low
    #[inline(always)]
    pub fn is_low(&self) -> bool {
        !self.is_high()
    }
    /// The level of the pin
    #[inline(always)]
    pub fn level(&self) -> Level {
        self.is_high().into()
    }
}

/// A push-pull output
pub struct Output<'d> {
    pin: Flex<'d>,
}
impl<'d> Output<'d> {
    /// The level is set before the pin drives it: no glitch
    pub fn new(pin: Peri<'d, impl Pin>, initial_output: Level, speed: Speed) -> Self {
        let mut pin = Flex::new(pin);
        pin.set_level(initial_output);
        pin.set_as_output(speed);
        Self { pin }
    }
    /// Sets the output high
    #[inline(always)]
    pub fn set_high(&mut self) {
        self.pin.set_high()
    }
    /// Sets the output low
    #[inline(always)]
    pub fn set_low(&mut self) {
        self.pin.set_low()
    }
    /// Sets the level of the output
    #[inline(always)]
    pub fn set_level(&mut self, level: Level) {
        match level {
            Level::Low => self.set_low(),
            Level::High => self.set_high(),
        }
    }
    /// Toggles the output
    #[inline(always)]
    pub fn toggle(&mut self) {
        if self.output_is_high() {
            self.set_low()
        } else {
            self.set_high()
        }
    }
    /// Whether the output is set high
    #[inline(always)]
    pub fn output_is_high(&self) -> bool {
        self.pin.output_is_high()
    }
    /// Whether the output is set low
    #[inline(always)]
    pub fn output_is_low(&self) -> bool {
        !self.output_is_high()
    }
    /// The level the output is set to
    #[inline(always)]
    pub fn output_level(&self) -> Level {
        self.output_is_high().into()
    }
}

/// An open drain output, which can be read back
pub struct OutputOpenDrain<'d> {
    pin: Flex<'d>,
}
impl<'d> OutputOpenDrain<'d> {
    /// The level is set before the pin drives it: no glitch
    pub fn new(pin: Peri<'d, impl Pin>, initial_output: Level, speed: Speed) -> Self {
        let mut pin = Flex::new(pin);
        pin.set_level(initial_output);
        pin.set_as_input_output(speed);
        Self { pin }
    }
    /// Sets the output high
    #[inline(always)]
    pub fn set_high(&mut self) {
        self.pin.set_high()
    }
    /// Sets the output low
    #[inline(always)]
    pub fn set_low(&mut self) {
        self.pin.set_low()
    }
    /// Sets the level of the output
    #[inline(always)]
    pub fn set_level(&mut self, level: Level) {
        match level {
            Level::Low => self.set_low(),
            Level::High => self.set_high(),
        }
    }
    /// Toggles the output
    #[inline(always)]
    pub fn toggle(&mut self) {
        if self.output_is_high() {
            self.set_low()
        } else {
            self.set_high()
        }
    }
    /// Whether the output is set high
    #[inline(always)]
    pub fn output_is_high(&self) -> bool {
        self.pin.output_is_high()
    }
    /// Whether the output is set low
    #[inline(always)]
    pub fn output_is_low(&self) -> bool {
        !self.output_is_high()
    }
    /// The level the output is set to
    #[inline(always)]
    pub fn output_level(&self) -> Level {
        self.output_is_high().into()
    }
    /// Whether the pin is high
    #[inline(always)]
    pub fn is_high(&self) -> bool {
        self.pin.is_high()
    }
    /// Whether the pin is low
    #[inline(always)]
    pub fn is_low(&self) -> bool {
        !self.is_high()
    }
    /// The level of the pin
    #[inline(always)]
    pub fn level(&self) -> Level {
        self.is_high().into()
    }
}

macro_rules! input_traits {
    ($($name:ident),*) => {$(
        impl embedded_hal::digital::InputPin for $name<'_> {
            fn is_high(&mut self) -> Result<bool, Infallible> {
                Ok((*self).is_high())
            }
            fn is_low(&mut self) -> Result<bool, Infallible> {
                Ok((*self).is_low())
            }
        }
        impl embedded_hal_02::digital::v2::InputPin for $name<'_> {
            type Error = Infallible;
            fn is_high(&self) -> Result<bool, Infallible> {
                Ok(self.is_high())
            }
            fn is_low(&self) -> Result<bool, Infallible> {
                Ok(self.is_low())
            }
        }
    )*};
}
input_traits!(Input, OutputOpenDrain, Flex);

macro_rules! output_traits {
    ($($name:ident),*) => {$(
        impl embedded_hal::digital::OutputPin for $name<'_> {
            #[inline(always)]
            fn set_low(&mut self) -> Result<(), Infallible> {
                self.set_low();
                Ok(())
            }
            #[inline(always)]
            fn set_high(&mut self) -> Result<(), Infallible> {
                self.set_high();
                Ok(())
            }
        }
        impl embedded_hal::digital::StatefulOutputPin for $name<'_> {
            fn is_set_high(&mut self) -> Result<bool, Infallible> {
                Ok(self.output_is_high())
            }
            fn is_set_low(&mut self) -> Result<bool, Infallible> {
                Ok(self.output_is_low())
            }
        }
        impl embedded_hal_02::digital::v2::OutputPin for $name<'_> {
            type Error = Infallible;
            #[inline(always)]
            fn set_low(&mut self) -> Result<(), Infallible> {
                self.set_low();
                Ok(())
            }
            #[inline(always)]
            fn set_high(&mut self) -> Result<(), Infallible> {
                self.set_high();
                Ok(())
            }
        }
        impl embedded_hal_02::digital::v2::StatefulOutputPin for $name<'_> {
            fn is_set_high(&self) -> Result<bool, Infallible> {
                Ok(self.output_is_high())
            }
            fn is_set_low(&self) -> Result<bool, Infallible> {
                Ok(self.output_is_low())
            }
        }
        impl embedded_hal_02::digital::v2::ToggleableOutputPin for $name<'_> {
            type Error = Infallible;
            fn toggle(&mut self) -> Result<(), Infallible> {
                self.toggle();
                Ok(())
            }
        }
    )*};
}
output_traits!(Output, OutputOpenDrain, Flex);

macro_rules! error_type {
    ($($name:ident),*) => {$(
        impl embedded_hal::digital::ErrorType for $name<'_> {
            type Error = Infallible;
        }
    )*};
}
error_type!(Input, Output, OutputOpenDrain, Flex);
