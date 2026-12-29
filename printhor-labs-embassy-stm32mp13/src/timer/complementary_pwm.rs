//! PWM with complementary outputs, a dead time between both, and breaks that turn them off: for half bridges
use core::marker::PhantomData;

use embassy_hal_internal::Peri;

use super::{
    ARR, AdvancedInstance, BDTR, BreakInput2Pin, BreakInputPin, CCER, CR1, CR2, Ch1, Ch2, Ch3, Ch4, Channel,
    ComplementaryInstance, EGR, MasterInstance, MasterMode, PSC, RCR, SR, TimerComplementaryPin,
};
pub use super::{CountingMode, FilterValue, OutputPolarity};
use crate::cpu;
use crate::gpio::{AnyPin, OutputType, Pull, SealedPin as _, Speed};
use crate::time::Hertz;
use crate::timer::simple_pwm::PwmPin;

const MOE: u32 = 1 << 15;
const AOE: u32 = 1 << 14;
const CHANNELS: [Channel; 4] = [Channel::Ch1, Channel::Ch2, Channel::Ch3, Channel::Ch4];

/// A pin of a complementary output (CHxN), set up for it
pub struct ComplementaryPwmPin<'d, T, C> {
    pin: Peri<'d, AnyPin>,
    _channel: PhantomData<(T, C)>,
}
impl<'d, T: ComplementaryInstance, C> ComplementaryPwmPin<'d, T, C> {
    /// The pin of the complementary output of a channel. Low until the timer drives it
    pub fn new<P: TimerComplementaryPin<T, C>>(pin: Peri<'d, P>, output_type: OutputType) -> Self {
        pin.set_low();
        pin.set_as_af(P::AF, output_type, Speed::Medium, Pull::Down);
        Self {
            pin: pin.into(),
            _channel: PhantomData,
        }
    }
}

/// The level of the break input that turns the outputs off
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BreakInputPolarity {
    /// The low one
    ActiveLow = 0,
    /// The high one
    ActiveHigh = 1,
}

/// The levels of the outputs of a channel after a break
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum IdlePolarity {
    /// Both low
    BothLow,
    /// CHx high, CHxN low
    OisActive,
    /// CHx low, CHxN high
    OisnActive,
}

/// PWM on up to four channels, with their complementary outputs
pub struct ComplementaryPwm<'d, T: ComplementaryInstance> {
    _peri: Peri<'d, T>,
    /// The pins of the channels, of their complementary outputs, and of the breaks
    pins: [Option<Peri<'d, AnyPin>>; 10],
    center_aligned: bool,
    /// The bits of CCER that enable the outputs of each channel
    enable: [u32; 4],
}

impl<'d, T: ComplementaryInstance> ComplementaryPwm<'d, T> {
    /// On the channels with a pin, their outputs disabled. `frequency`: the closest the timer has.
    ///
    /// The channel 4 has no complementary output in this MCU: `ch4n` is there for the programs of embassy-stm32. The
    /// TIM15 has the channels 1 and 2, only the first one with it; the TIM16 and the TIM17, the 1
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        peri: Peri<'d, T>,
        ch1: Option<PwmPin<'d, T, Ch1>>,
        ch1n: Option<ComplementaryPwmPin<'d, T, Ch1>>,
        ch2: Option<PwmPin<'d, T, Ch2>>,
        ch2n: Option<ComplementaryPwmPin<'d, T, Ch2>>,
        ch3: Option<PwmPin<'d, T, Ch3>>,
        ch3n: Option<ComplementaryPwmPin<'d, T, Ch3>>,
        ch4: Option<PwmPin<'d, T, Ch4>>,
        ch4n: Option<ComplementaryPwmPin<'d, T, Ch4>>,
        frequency: Hertz,
        mode: CountingMode,
    ) -> Self {
        T::start();
        /// The bit of a pin in CCER, from that of its channel, and the pin
        fn main<'d, T: ComplementaryInstance, C>(pin: Option<PwmPin<'d, T, C>>) -> (u32, Option<Peri<'d, AnyPin>>) {
            pin.map_or((0, None), |pin| {
                (if pin.complementary { 0b100 } else { 1 }, Some(pin.pin))
            })
        }
        fn other<'d, T, C>(pin: Option<ComplementaryPwmPin<'d, T, C>>) -> (u32, Option<Peri<'d, AnyPin>>) {
            pin.map_or((0, None), |pin| (0b100, Some(pin.pin)))
        }
        let ((e1, p1), (e2, p2), (e3, p3), (e4, p4)) = (main(ch1), main(ch2), main(ch3), main(ch4));
        let ((n1, q1), (n2, q2), (n3, q3), (n4, q4)) = (other(ch1n), other(ch2n), other(ch3n), other(ch4n));
        let counting = T::counting(mode);
        let mut pwm = Self {
            _peri: peri,
            pins: [p1, p2, p3, p4, q1, q2, q3, q4, None, None],
            center_aligned: counting != 0,
            enable: [e1 | n1, (e2 | n2) << 4, (e3 | n3) << 8, (e4 | n4) << 12],
        };
        for channel in CHANNELS.into_iter().take(T::CHANNELS) {
            T::set_pwm_output(channel, false);
            T::compare(channel).write(0);
        }
        T::enable_outputs();
        pwm.set_frequency(frequency);
        T::regs(CR1).write(1 | 1 << 7 | counting);
        pwm
    }

    /// Changes the frequency. The duties are not kept: they are counts of the period
    pub fn set_frequency(&mut self, frequency: Hertz) {
        let factor = if self.center_aligned { 2 } else { 1 };
        T::set_period(T::frequency() / frequency.0.saturating_mul(factor).max(1));
        T::regs(EGR).write(1);
    }
    /// The frequency
    pub fn frequency(&self) -> Hertz {
        let factor = if self.center_aligned { 2 } else { 1 };
        Hertz(T::frequency() / (T::regs(PSC).read() + 1) / self.max_duty().max(1) / factor)
    }
    /// Enables the outputs of a channel
    pub fn enable(&mut self, channel: Channel) {
        critical_section::with(|_| T::regs(CCER).set(self.enable[channel as usize]))
    }
    /// Disables the outputs of a channel: both at their inactive level
    pub fn disable(&mut self, channel: Channel) {
        critical_section::with(|_| T::regs(CCER).clear(self.enable[channel as usize]))
    }
    /// Whether the outputs of a channel are enabled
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
    /// Which level of both outputs of a channel is the active one
    pub fn set_polarity(&mut self, channel: Channel, polarity: OutputPolarity) {
        self.set_main_polarity(channel, polarity);
        self.set_complementary_polarity(channel, polarity);
    }
    /// Which level of the output CHx is the active one
    pub fn set_main_polarity(&mut self, channel: Channel, polarity: OutputPolarity) {
        T::set_output_polarity(channel, false, polarity)
    }
    /// Which level of the output CHxN is the active one
    pub fn set_complementary_polarity(&mut self, channel: Channel, polarity: OutputPolarity) {
        T::set_output_polarity(channel, true, polarity)
    }
    /// An update of the timer, and what it triggers, each `value + 1` periods
    pub fn set_repetition_counter(&mut self, value: u16) {
        T::regs(RCR).write(value as u32)
    }

    /// The time that both outputs of a channel are off between one and the other, in cycles of the clock of the
    /// timer. The next one that the timer has, never shorter, up to 4032
    pub fn set_dead_time(&mut self, cycles: u16) {
        let (division, generator) = dead_time(cycles);
        critical_section::with(|_| {
            T::regs(CR1).modify(0b11 << 8, division << 8);
            T::regs(BDTR).modify(0xFF, generator);
        })
    }
    /// The dead time that the timer has, in cycles of its clock
    pub fn dead_time(&self) -> u16 {
        dead_time_cycles(T::regs(CR1).read() >> 8 & 0b11, T::regs(BDTR).read() & 0xFF)
    }

    /// The levels of the outputs of some channels while a break has them off. By default, both low
    pub fn set_output_idle_state(&mut self, channels: &[Channel], polarity: IdlePolarity) {
        let bits = match polarity {
            IdlePolarity::BothLow => 0,
            IdlePolarity::OisActive => 0b01,
            IdlePolarity::OisnActive => 0b10,
        };
        for channel in channels {
            let shift = 8 + 2 * *channel as u32;
            critical_section::with(|_| T::regs(CR2).modify(0b11 << shift, bits << shift));
        }
    }
    /// Turns the outputs off, or on again after a break
    pub fn set_master_output_enable(&mut self, enable: bool) {
        self.set_break_bits(MOE, enable)
    }
    /// Whether the outputs are on: a break turns them off
    pub fn master_output_enable(&self) -> bool {
        T::regs(BDTR).any(MOE)
    }
    /// Whether the outputs go on by themselves, in the next period, when no break is active. By default, not
    pub fn set_automatic_output_enable(&mut self, enable: bool) {
        self.set_break_bits(AOE, enable)
    }
    /// A pin that turns the outputs off at once, without the program, at its active level
    pub fn set_break_input(
        &mut self,
        pin: Peri<'d, impl BreakInputPin<T>>,
        pull: Pull,
        polarity: BreakInputPolarity,
        filter: FilterValue,
    ) {
        pin.set_as_af(pin.af(), OutputType::PushPull, Speed::Low, pull);
        self.pins[8] = Some(pin.into());
        self.set_break_enable(false);
        critical_section::with(|_| {
            T::regs(BDTR).modify(0xF << 16 | 1 << 13, (filter as u32) << 16 | (polarity as u32) << 13)
        });
        // The pull resistor needs some time
        cpu::delay_us(10);
        self.set_break_enable(true);
        self.clear_break();
        self.set_master_output_enable(true);
    }
    /// Whether the break input is attended
    pub fn set_break_enable(&mut self, enable: bool) {
        self.set_break_bits(1 << 12, enable)
    }
    /// A break of the program: the outputs go off. `n`: 0, or 1 for the second break of the TIM1 and the TIM8
    pub fn trigger_software_break(&mut self, n: usize) {
        T::regs(EGR).write(1 << (7 + n.min(1)))
    }
    /// Whether there was a break since [Self::clear_break], of either input or of the program
    pub fn break_occurred(&self) -> bool {
        T::regs(SR).any(0b11 << 7)
    }
    /// Forgets the breaks. The outputs stay off: see [Self::set_master_output_enable]
    pub fn clear_break(&mut self) {
        T::regs(SR).write(!(0b11 << 7))
    }
    fn set_break_bits(&mut self, bits: u32, on: bool) {
        critical_section::with(|_| T::regs(BDTR).modify(bits, if on { bits } else { 0 }));
        // The write takes a cycle of the bus to be effective
        T::regs(BDTR).read();
    }
}

impl<'d, T: AdvancedInstance> ComplementaryPwm<'d, T> {
    /// As [Self::set_break_input], with the second break input. The first one wins over it
    pub fn set_break2_input(
        &mut self,
        pin: Peri<'d, impl BreakInput2Pin<T>>,
        pull: Pull,
        polarity: BreakInputPolarity,
        filter: FilterValue,
    ) {
        pin.set_as_af(pin.af(), OutputType::PushPull, Speed::Low, pull);
        self.pins[9] = Some(pin.into());
        self.set_break2_enable(false);
        critical_section::with(|_| {
            T::regs(BDTR).modify(0xF << 20 | 1 << 25, (filter as u32) << 20 | (polarity as u32) << 25)
        });
        cpu::delay_us(10);
        self.set_break2_enable(true);
        self.clear_break();
        self.set_master_output_enable(true);
    }
    /// Whether the second break input is attended
    pub fn set_break2_enable(&mut self, enable: bool) {
        self.set_break_bits(1 << 24, enable)
    }
}

impl<T: ComplementaryInstance + MasterInstance> ComplementaryPwm<'_, T> {
    /// What it sends to the other timers and to the ADC (`TRGO`)
    pub fn set_master_mode(&mut self, mode: MasterMode) {
        T::set_master_mode(mode)
    }
}

impl<T: ComplementaryInstance> Drop for ComplementaryPwm<'_, T> {
    fn drop(&mut self) {
        for pin in self.pins.iter().flatten() {
            pin.set_as_analog();
        }
        T::stop();
    }
}

impl<T: ComplementaryInstance> embedded_hal_02::Pwm for ComplementaryPwm<'_, T> {
    type Channel = Channel;
    type Time = Hertz;
    type Duty = u32;

    fn disable(&mut self, channel: Channel) {
        ComplementaryPwm::disable(self, channel)
    }
    fn enable(&mut self, channel: Channel) {
        ComplementaryPwm::enable(self, channel)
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
        ComplementaryPwm::set_duty(self, channel, duty)
    }
    fn set_period<P: Into<Hertz>>(&mut self, period: P) {
        self.set_frequency(period.into())
    }
}

/// The cycles of a dead time, from `CKD` and `DTG`
const fn dead_time_cycles(division: u32, generator: u32) -> u16 {
    let cycles = match generator >> 5 {
        0..=3 => generator,
        4 | 5 => (64 + (generator & 0x3F)) * 2,
        6 => (32 + (generator & 0x1F)) * 8,
        _ => (32 + (generator & 0x1F)) * 16,
    };
    (cycles << division) as u16
}
/// The `CKD` and the `DTG` of the shortest dead time of `cycles` at least, or the longest one
const fn dead_time(cycles: u16) -> (u32, u32) {
    let mut best = (2, 0xFF);
    let mut division = 0;
    while division < 3 {
        // The dead times go up with the generator
        let mut generator = 0;
        while generator < 0x100 {
            let found = dead_time_cycles(division, generator);
            if found >= cycles {
                if found < dead_time_cycles(best.0, best.1) {
                    best = (division, generator);
                }
                break;
            }
            generator += 1;
        }
        division += 1;
    }
    best
}
const _: () = {
    let cases = [
        (0, 0),
        (1, 1),
        (127, 127),
        (129, 130),
        (255, 256),
        (505, 508),
        (1008, 1008),
        (4032, 4032),
        (5000, 4032),
    ];
    let mut i = 0;
    while i < cases.len() {
        let (division, generator) = dead_time(cases[i].0);
        assert!(dead_time_cycles(division, generator) == cases[i].1);
        i += 1;
    }
};
