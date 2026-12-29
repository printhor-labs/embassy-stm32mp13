//! Counts the steps of a quadrature encoder
use embassy_hal_internal::Peri;

use super::{
    ARR, CNT, CR1, Ch1, Ch2, Channel, EGR, FilterValue, InputCaptureMode, InputTISelection, QeiInstance, SMCR, TimerPin,
};
use crate::gpio::{AnyPin, OutputType, Pull, SealedPin as _, Speed};

/// The edges that count
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum QeiMode {
    /// Those of the channel 1: 2 counts per period
    Mode1 = 1,
    /// Those of the channel 2: 2 counts per period
    Mode2 = 2,
    /// All: 4 counts per period
    #[default]
    Mode3 = 3,
}

/// The configuration of a [Qei]
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// The pull resistor of the channel 1
    pub ch1_pull: Pull,
    /// The pull resistor of the channel 2
    pub ch2_pull: Pull,
    /// The edges that count
    pub mode: QeiMode,
    /// The highest count: after it comes 0, and before 0 comes it. Limited to 65535 but in the TIM2 and the TIM5
    pub auto_reload: u32,
    /// The digital filter of both inputs
    pub filter: FilterValue,
}
impl Default for Config {
    fn default() -> Self {
        Self {
            ch1_pull: Pull::None,
            ch2_pull: Pull::None,
            mode: QeiMode::Mode3,
            auto_reload: u16::MAX as u32,
            filter: FilterValue::NO_FILTER,
        }
    }
}

/// Which way an encoder turns
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Direction {
    /// The count goes up
    Upcounting,
    /// The count goes down
    Downcounting,
}

/// Counts the steps of a quadrature encoder on the channels 1 and 2 of a timer
pub struct Qei<'d, T: QeiInstance> {
    _peri: Peri<'d, T>,
    pins: [Peri<'d, AnyPin>; 2],
}

impl<'d, T: QeiInstance> Qei<'d, T> {
    /// Counting already, from 0
    pub fn new<P1: TimerPin<T, Ch1>, P2: TimerPin<T, Ch2>>(
        peri: Peri<'d, T>,
        ch1: Peri<'d, P1>,
        ch2: Peri<'d, P2>,
        config: Config,
    ) -> Self {
        ch1.set_as_af(P1::AF, OutputType::PushPull, Speed::Low, config.ch1_pull);
        ch2.set_as_af(P2::AF, OutputType::PushPull, Speed::Low, config.ch2_pull);
        T::start();
        for channel in [Channel::Ch1, Channel::Ch2] {
            T::set_input(channel, InputTISelection::Normal, InputCaptureMode::Rising);
            T::set_input_filter(channel, config.filter);
        }
        T::regs(ARR).write(config.auto_reload.clamp(1, T::max_count()));
        T::regs(EGR).write(1);
        T::regs(SMCR).write(config.mode as u32);
        T::regs(CR1).write(1);
        Self {
            _peri: peri,
            pins: [ch1.into(), ch2.into()],
        }
    }
    /// The count
    pub fn count(&self) -> u32 {
        T::regs(CNT).read()
    }
    /// Sets the count
    pub fn set_count(&mut self, count: u32) {
        T::regs(CNT).write(count.min(T::regs(ARR).read()))
    }
    /// The way of the last step
    pub fn read_direction(&self) -> Direction {
        if T::regs(CR1).any(1 << 4) {
            Direction::Downcounting
        } else {
            Direction::Upcounting
        }
    }
}

impl<T: QeiInstance> Drop for Qei<'_, T> {
    fn drop(&mut self) {
        for pin in &self.pins {
            pin.set_as_analog();
        }
        T::stop();
    }
}
