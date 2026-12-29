//! The pulses of a pin, or the position of an encoder, counted by a low power timer
use embassy_hal_internal::Peri;

use super::{ARR, ARROK, CFGR, CNTSTRT, CR, ConfigError, ENABLE, Input1Pin, Input2Pin, Instance};
use crate::gpio::{AnyPin, OutputType, Pull, SealedPin as _, Speed};
use crate::peripherals;

/// The edges that count
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Edge {
    /// The rising ones
    #[default]
    Rising = 0,
    /// The falling ones
    Falling = 1,
    /// Both
    Both = 2,
}

trait SealedEncoderInstance {}
/// A low power timer with an encoder mode
#[allow(private_bounds)]
pub trait EncoderInstance: Instance + SealedEncoderInstance {}
impl SealedEncoderInstance for peripherals::LPTIM1 {}
impl EncoderInstance for peripherals::LPTIM1 {}
impl SealedEncoderInstance for peripherals::LPTIM2 {}
impl EncoderInstance for peripherals::LPTIM2 {}

/// A counter of 16 bits
pub struct Counter<'d, T: Instance> {
    _peri: Peri<'d, T>,
    pins: [Option<Peri<'d, AnyPin>>; 2],
}
impl<'d, T: Instance> Counter<'d, T> {
    /// Counts the edges of a pin, up to a quarter of the frequency of the clock of the timer
    pub fn new<P: Input1Pin<T>>(
        peri: Peri<'d, T>,
        pin: Peri<'d, P>,
        pull: Pull,
        edge: Edge,
    ) -> Result<Self, ConfigError> {
        T::start()?;
        pin.set_as_af(pin.af(), OutputType::PushPull, Speed::Low, pull);
        Ok(Self::run(peri, [Some(pin.into()), None], 1 << 23 | (edge as u32) << 1))
    }
    fn run(peri: Peri<'d, T>, pins: [Option<Peri<'d, AnyPin>>; 2], config: u32) -> Self {
        T::reg(CFGR).write(config);
        T::reg(CR).write(ENABLE);
        T::load(ARR, ARROK, 0xFFFF);
        T::reg(CR).write(ENABLE | CNTSTRT);
        Self { _peri: peri, pins }
    }
    /// The count. It wraps around
    pub fn count(&self) -> u16 {
        T::count()
    }
}
impl<'d, T: EncoderInstance> Counter<'d, T> {
    /// The position of a quadrature encoder: four counts per cycle
    pub fn new_encoder<A: Input1Pin<T>, B: Input2Pin<T>>(
        peri: Peri<'d, T>,
        a: Peri<'d, A>,
        b: Peri<'d, B>,
        pull: Pull,
    ) -> Result<Self, ConfigError> {
        T::start()?;
        a.set_as_af(a.af(), OutputType::PushPull, Speed::Low, pull);
        b.set_as_af(b.af(), OutputType::PushPull, Speed::Low, pull);
        Ok(Self::run(
            peri,
            [Some(a.into()), Some(b.into())],
            1 << 24 | (Edge::Both as u32) << 1,
        ))
    }
}
impl<T: Instance> Drop for Counter<'_, T> {
    fn drop(&mut self) {
        for pin in self.pins.iter().flatten() {
            pin.set_as_analog();
        }
        T::stop();
    }
}
