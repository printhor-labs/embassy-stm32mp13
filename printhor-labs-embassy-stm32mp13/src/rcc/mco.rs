//! Clocks on a pin: MCO1 and MCO2
use embassy_hal_internal::Peri;

use super::reg;
use crate::gpio::{AnyPin, OutputType, Pin, Pull, SealedPin as _, Speed};
use crate::peripherals;

trait SealedMco1Pin {
    const AF: u8;
}
trait SealedMco2Pin {
    const AF: u8;
}
/// A pin of the MCO1
#[allow(private_bounds)]
pub trait Mco1Pin: Pin + SealedMco1Pin {}
/// A pin of the MCO2
#[allow(private_bounds)]
pub trait Mco2Pin: Pin + SealedMco2Pin {}

macro_rules! pins {
    ($name:ident $sealed:ident: $($pin:ident $af:literal;)*) => {$(
        impl $sealed for peripherals::$pin {
            const AF: u8 = $af;
        }
        impl $name for peripherals::$pin {}
    )*};
}
pins! { Mco1Pin SealedMco1Pin:
    PA8 0;
    PA13 2;
    PD7 0;
}
pins! { Mco2Pin SealedMco2Pin:
    PA14 2;
    PE6 0;
    PG2 1;
}

/// What the MCO1 gives
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Mco1Source {
    /// The internal oscillator, 64 MHz
    Hsi = 0,
    /// The crystal, 24 MHz
    Hse = 1,
    /// The low power internal oscillator, 4 MHz
    Csi = 2,
    /// The low speed internal oscillator, 32 kHz
    Lsi = 3,
    /// The low speed external clock, 32.768 kHz
    Lse = 4,
}
/// What the MCO2 gives
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Mco2Source {
    /// The CPU
    Mpu = 0,
    /// The AXI bus
    Axi = 1,
    /// The bus of the DMA and of the APBs
    Mlahb = 2,
    /// The output P of the PLL4
    Pll4P = 3,
    /// The crystal, 24 MHz
    Hse = 4,
    /// The internal oscillator, 64 MHz
    Hsi = 5,
}

/// The divider of a MCO, 1 to 16
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct McoPrescaler(u32);
impl McoPrescaler {
    /// None out of 1 to 16
    pub const fn new(divider: u8) -> Option<Self> {
        match divider {
            1..=16 => Some(Self(divider as u32)),
            _ => None,
        }
    }
}

/// A clock on a pin, until it is dropped. The pins of the datasheet take up to 166 MHz
pub struct Mco<'d> {
    pin: Peri<'d, AnyPin>,
    register: u32,
}
impl<'d> Mco<'d> {
    /// On the MCO1
    pub fn new_mco1<P: Mco1Pin>(
        _peri: Peri<'d, peripherals::MCO1>,
        pin: Peri<'d, P>,
        source: Mco1Source,
        prescaler: McoPrescaler,
    ) -> Self {
        pin.set_as_af(P::AF, OutputType::PushPull, Speed::VeryHigh, Pull::None);
        Self::start(pin.into(), 0x460, source as u32, prescaler)
    }
    /// On the MCO2
    pub fn new_mco2<P: Mco2Pin>(
        _peri: Peri<'d, peripherals::MCO2>,
        pin: Peri<'d, P>,
        source: Mco2Source,
        prescaler: McoPrescaler,
    ) -> Self {
        pin.set_as_af(P::AF, OutputType::PushPull, Speed::VeryHigh, Pull::None);
        Self::start(pin.into(), 0x464, source as u32, prescaler)
    }
    fn start(pin: Peri<'d, AnyPin>, register: u32, source: u32, prescaler: McoPrescaler) -> Self {
        reg(register).write(0);
        reg(register).write(source | (prescaler.0 - 1) << 4);
        reg(register).set(1 << 12);
        Self { pin, register }
    }
}
impl Drop for Mco<'_> {
    fn drop(&mut self) {
        reg(self.register).clear(1 << 12);
        self.pin.set_as_analog();
    }
}
