//! PWM on up to four channels of a timer, which share their frequency
use core::marker::PhantomData;

use embassy_hal_internal::Peri;

pub use super::CountingMode;
use super::{
    ARR, CCER, CR1, Ch1, Ch2, Ch3, Ch4, Channel, EGR, Instance, MasterInstance, MasterMode, OutputPolarity, PSC,
    PwmOutputPin,
};
use crate::gpio::{AnyPin, OutputType, Pull, SealedPin as _, Speed};
use crate::time::Hertz;

/// A pin of a channel, set up for it
pub struct PwmPin<'d, T: Instance, C> {
    pub(super) pin: Peri<'d, AnyPin>,
    pub(super) complementary: bool,
    _channel: PhantomData<(T, C)>,
}
impl<'d, T: Instance, C> PwmPin<'d, T, C> {
    /// The pin of a channel, or of its complementary output. Low until the timer drives it
    pub fn new<P: PwmOutputPin<T, C>>(pin: Peri<'d, P>, output_type: OutputType) -> Self {
        pin.set_low();
        pin.set_as_af(P::AF, output_type, Speed::Medium, Pull::Down);
        Self {
            pin: pin.into(),
            complementary: P::COMPLEMENTARY,
            _channel: PhantomData,
        }
    }
}

/// PWM on up to four channels
pub struct SimplePwm<'d, T: Instance> {
    _peri: Peri<'d, T>,
    pins: [Option<Peri<'d, AnyPin>>; 4],
    center_aligned: bool,
    /// The bit of CCER that enables the output of each channel
    enable: [u32; 4],
}

impl<'d, T: Instance> SimplePwm<'d, T> {
    /// On the channels with a pin, their outputs disabled. `frequency`: the closest the timer has
    pub fn new(
        peri: Peri<'d, T>,
        ch1: Option<PwmPin<'d, T, Ch1>>,
        ch2: Option<PwmPin<'d, T, Ch2>>,
        ch3: Option<PwmPin<'d, T, Ch3>>,
        ch4: Option<PwmPin<'d, T, Ch4>>,
        frequency: Hertz,
        mode: CountingMode,
    ) -> Self {
        T::start();
        fn parts<'d, T: Instance, C>(channel: u32, pin: Option<PwmPin<'d, T, C>>) -> (u32, Option<Peri<'d, AnyPin>>) {
            match pin {
                Some(PwmPin { pin, complementary, .. }) => {
                    (1 << (4 * channel + if complementary { 2 } else { 0 }), Some(pin))
                }
                None => (0, None),
            }
        }
        let ((bit1, pin1), (bit2, pin2)) = (parts(0, ch1), parts(1, ch2));
        let ((bit3, pin3), (bit4, pin4)) = (parts(2, ch3), parts(3, ch4));
        let enable = [bit1, bit2, bit3, bit4];
        let counting = T::counting(mode);
        let center_aligned = counting != 0;
        let mut pwm = Self {
            _peri: peri,
            pins: [pin1, pin2, pin3, pin4],
            center_aligned,
            enable,
        };
        for channel in [Channel::Ch1, Channel::Ch2, Channel::Ch3, Channel::Ch4]
            .into_iter()
            .take(T::CHANNELS)
        {
            // The compare is preloaded: the duty changes between two periods
            T::set_pwm_output(channel, false);
            T::compare(channel).write(0);
        }
        T::enable_outputs();
        pwm.set_frequency(frequency);
        T::regs(CR1).write(1 | 1 << 7 | counting);
        pwm
    }

    /// A channel by itself
    pub fn channel(&mut self, channel: Channel) -> SimplePwmChannel<'_, 'd, T> {
        SimplePwmChannel { pwm: self, channel }
    }

    /// Changes the frequency. The duties are not kept: they are counts of the period
    pub fn set_frequency(&mut self, frequency: Hertz) {
        let factor = if self.center_aligned { 2 } else { 1 };
        T::set_period(T::frequency() / (frequency.0 * factor).max(1));
        T::regs(EGR).write(1);
    }
    /// Enables the output of a channel
    pub fn enable(&mut self, channel: Channel) {
        critical_section::with(|_| T::regs(CCER).set(self.enable[channel as usize]))
    }
    /// Disables the output of a channel
    pub fn disable(&mut self, channel: Channel) {
        critical_section::with(|_| T::regs(CCER).clear(self.enable[channel as usize]))
    }
    /// Whether the output of a channel is enabled
    pub fn is_enabled(&self, channel: Channel) -> bool {
        T::regs(CCER).any(self.enable[channel as usize])
    }
    /// The duty of an output always on
    pub fn max_duty(&self) -> u32 {
        T::regs(ARR).read() + if self.center_aligned { 0 } else { 1 }
    }
    /// Sets the duty of a channel, up to [Self::max_duty]
    pub fn set_duty(&mut self, channel: Channel, duty: u32) {
        T::compare(channel).write(duty.min(self.max_duty()))
    }
    /// The duty of a channel
    pub fn duty(&self, channel: Channel) -> u32 {
        T::compare(channel).read()
    }
    /// Which level of the output of a channel is the active one
    pub fn set_polarity(&mut self, channel: Channel, polarity: OutputPolarity) {
        let complementary = self.enable[channel as usize] == 1 << (4 * channel as u32 + 2);
        T::set_output_polarity(channel, complementary, polarity)
    }
    /// The frequency
    pub fn frequency(&self) -> Hertz {
        let factor = if self.center_aligned { 2 } else { 1 };
        Hertz(T::frequency() / (T::regs(PSC).read() + 1) / self.max_duty().max(1) / factor)
    }
}

impl<T: MasterInstance> SimplePwm<'_, T> {
    /// What it sends to the other timers and to the ADC (`TRGO`)
    pub fn set_master_mode(&mut self, mode: MasterMode) {
        T::set_master_mode(mode)
    }
}

impl<T: Instance> Drop for SimplePwm<'_, T> {
    fn drop(&mut self) {
        for pin in self.pins.iter().flatten() {
            pin.set_as_analog();
        }
        T::stop();
    }
}

/// A channel of a [SimplePwm]
pub struct SimplePwmChannel<'a, 'd, T: Instance> {
    pwm: &'a mut SimplePwm<'d, T>,
    channel: Channel,
}
impl<T: Instance> SimplePwmChannel<'_, '_, T> {
    /// Enables the output
    pub fn enable(&mut self) {
        self.pwm.enable(self.channel)
    }
    /// Disables the output
    pub fn disable(&mut self) {
        self.pwm.disable(self.channel)
    }
    /// Whether the output is enabled
    pub fn is_enabled(&self) -> bool {
        self.pwm.is_enabled(self.channel)
    }
    /// The duty of an output always on
    pub fn max_duty(&self) -> u32 {
        self.pwm.max_duty()
    }
    /// Sets the duty, up to [Self::max_duty]
    pub fn set_duty(&mut self, duty: u32) {
        self.pwm.set_duty(self.channel, duty)
    }
    /// The duty
    pub fn duty(&self) -> u32 {
        self.pwm.duty(self.channel)
    }
}
impl<T: Instance> embedded_hal::pwm::ErrorType for SimplePwmChannel<'_, '_, T> {
    type Error = core::convert::Infallible;
}
impl<T: Instance> embedded_hal::pwm::SetDutyCycle for SimplePwmChannel<'_, '_, T> {
    fn max_duty_cycle(&self) -> u16 {
        self.max_duty().min(u16::MAX as u32) as u16
    }
    /// A period longer than 16 bits (the 32-bit timers) is scaled
    fn set_duty_cycle(&mut self, duty: u16) -> Result<(), Self::Error> {
        let (max, steps) = (self.max_duty() as u64, self.max_duty_cycle().max(1) as u64);
        self.set_duty((duty as u64 * max / steps) as u32);
        Ok(())
    }
}

impl<T: Instance> embedded_hal_02::Pwm for SimplePwm<'_, T> {
    type Channel = Channel;
    type Time = Hertz;
    type Duty = u32;

    fn disable(&mut self, channel: Channel) {
        SimplePwm::disable(self, channel)
    }
    fn enable(&mut self, channel: Channel) {
        SimplePwm::enable(self, channel)
    }
    fn get_period(&self) -> Hertz {
        self.frequency()
    }
    fn get_duty(&self, channel: Channel) -> u32 {
        self.duty(channel)
    }
    fn get_max_duty(&self) -> u32 {
        self.max_duty()
    }
    fn set_duty(&mut self, channel: Channel, duty: u32) {
        SimplePwm::set_duty(self, channel, duty)
    }
    fn set_period<P: Into<Hertz>>(&mut self, period: P) {
        self.set_frequency(period.into())
    }
}
