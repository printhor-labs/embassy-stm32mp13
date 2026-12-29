//! Single pulses, started by an edge of a pin or by the program: after a delay, a pulse of a width
use core::marker::PhantomData;

use embassy_hal_internal::Peri;

use super::{
    ARR, CCER, CR1, Ch1, Ch2, Channel, ExternalTriggerPin, GeneralInstance, InputTISelection, SMCR, SlaveInstance,
    SlaveMode, TimerChannel, TimerPin, TriggerSource,
};
pub use super::{CaptureCompareInterruptHandler, FilterValue, InputCaptureMode};
use crate::gpio::{AnyPin, OutputType, Pull, SealedPin as _, Speed};
use crate::interrupt::typelevel::Binding;
use crate::time::Hertz;
use crate::timer::simple_pwm::PwmPin;

/// The external trigger, as a type
pub struct Ext;

/// The edge of the external trigger that starts a pulse
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ExternalTriggerPolarity {
    /// The rising one
    Rising = 0,
    /// The falling one
    Falling = 1,
}

/// A pin that starts the pulses, set up for it: of the channel 1, of the 2, or the [external trigger](Ext)
pub struct TriggerPin<'d, T, C> {
    pin: Peri<'d, AnyPin>,
    _channel: PhantomData<(T, C)>,
}
impl<'d, T: SlaveInstance, C: TimerChannel> TriggerPin<'d, T, C> {
    /// A pin of a channel
    pub fn new<P: TimerPin<T, C>>(pin: Peri<'d, P>, pull: Pull) -> Self {
        pin.set_as_af(P::AF, OutputType::PushPull, Speed::Low, pull);
        Self {
            pin: pin.into(),
            _channel: PhantomData,
        }
    }
}
impl<'d, T: SlaveInstance> TriggerPin<'d, T, Ext> {
    /// A pin of the external trigger
    pub fn new_external(pin: Peri<'d, impl ExternalTriggerPin<T>>, pull: Pull) -> Self {
        pin.set_as_af(pin.af(), OutputType::PushPull, Speed::Low, pull);
        Self {
            pin: pin.into(),
            _channel: PhantomData,
        }
    }
}

/// Single pulses on the outputs of a timer. All end at the same time, and each has its delay
pub struct OnePulse<'d, T: GeneralInstance> {
    _peri: Peri<'d, T>,
    trigger: Option<Peri<'d, AnyPin>>,
    outputs: [Option<Peri<'d, AnyPin>>; 4],
}

impl<'d, T: GeneralInstance> OnePulse<'d, T> {
    /// The program starts the pulses, with [Self::trigger]. `frequency`: that of the counter, the closest it has.
    /// `pulse_end`: when they end, in counts since the trigger (up to 65536 but in the TIM2 and the TIM5)
    pub fn new(
        peri: Peri<'d, T>,
        _irq: impl Binding<T::CaptureCompareInterrupt, CaptureCompareInterruptHandler<T>> + 'd,
        frequency: Hertz,
        pulse_end: u32,
    ) -> Self {
        Self::new_inner(peri, None, frequency, pulse_end)
    }

    /// Its handler is bound: the constructors prove it
    fn new_inner(peri: Peri<'d, T>, trigger: Option<Peri<'d, AnyPin>>, frequency: Hertz, pulse_end: u32) -> Self {
        T::start();
        T::set_tick(frequency, pulse_end.saturating_sub(1));
        T::regs(CR1).write(1 << 3 | 1 << 7); // it stops at the end of the period
        T::enable_outputs();
        // SAFETY: bound, as said above
        unsafe { super::enable_interrupt::<T>() };
        Self {
            _peri: peri,
            trigger,
            outputs: [None, None, None, None],
        }
    }

    /// Gives the pulse to a pin, `delay` counts after the trigger: 1 at least. Not that of the channel of the trigger
    pub fn set_output<C: TimerChannel>(&mut self, pin: PwmPin<'d, T, C>, delay: u32) {
        let channel = C::CHANNEL;
        T::set_pwm_output(channel, true);
        self.outputs[channel as usize] = Some(pin.pin);
        self.set_pulse_delay(channel, delay);
        T::regs(super::EGR).write(1);
        let bit = 4 * channel as u32 + if pin.complementary { 2 } else { 0 };
        critical_section::with(|_| T::regs(CCER).set(1 << bit));
    }
    /// Starts a pulse. Ignored during another one
    pub fn trigger(&mut self) {
        critical_section::with(|_| T::regs(CR1).set(1))
    }
    /// Whether a pulse, or its delay, runs
    pub fn is_busy(&self) -> bool {
        T::regs(CR1).any(1)
    }
    /// The frequency of the counter
    pub fn frequency(&self) -> Hertz {
        T::tick()
    }
    /// When the pulses end, in counts since the trigger
    pub fn pulse_end(&self) -> u32 {
        T::regs(ARR).read().saturating_add(1)
    }
    /// Sets when the pulses end, from the one after the next
    pub fn set_pulse_end(&mut self, ticks: u32) {
        T::regs(ARR).write(ticks.saturating_sub(1).clamp(1, T::max_count()))
    }
    /// When the pulse of a channel starts, in counts since the trigger
    pub fn pulse_delay(&self, channel: Channel) -> u32 {
        T::compare(channel).read()
    }
    /// Sets when the pulse of a channel starts: 1 at least, and up to [Self::pulse_end], which gives no pulse. From
    /// the one after the next
    pub fn set_pulse_delay(&mut self, channel: Channel, ticks: u32) {
        // With 0 it would be always active: the counter waits at 0
        T::compare(channel).write(ticks.clamp(1, self.pulse_end().min(T::max_count())))
    }
    /// The width of the pulse of a channel, in counts
    pub fn pulse_width(&self, channel: Channel) -> u32 {
        self.pulse_end().saturating_sub(self.pulse_delay(channel))
    }
    /// Sets the width of the pulse of a channel, in counts, with its delay
    pub fn set_pulse_width(&mut self, channel: Channel, ticks: u32) {
        self.set_pulse_delay(channel, self.pulse_end().saturating_sub(ticks))
    }
    /// Waits for the start of the next pulse of a channel, with its delay
    pub async fn wait_for_pulse_start(&mut self, channel: Channel) {
        super::wait_for_channel::<T>(channel).await;
    }
}

impl<'d, T: SlaveInstance> OnePulse<'d, T> {
    /// Both edges of a pin of the channel 1 start a pulse
    pub fn new_ch1_edge_detect(
        peri: Peri<'d, T>,
        pin: TriggerPin<'d, T, Ch1>,
        _irq: impl Binding<T::CaptureCompareInterrupt, CaptureCompareInterruptHandler<T>> + 'd,
        frequency: Hertz,
        pulse_end: u32,
    ) -> Self {
        let pulse = Self::new_inner(peri, Some(pin.pin), frequency, pulse_end);
        T::set_input(Channel::Ch1, InputTISelection::Normal, InputCaptureMode::Rising);
        pulse.triggered_by(TriggerSource::TI1F_ED)
    }
    /// A pin of the channel 1 starts a pulse
    pub fn new_ch1(
        peri: Peri<'d, T>,
        pin: TriggerPin<'d, T, Ch1>,
        _irq: impl Binding<T::CaptureCompareInterrupt, CaptureCompareInterruptHandler<T>> + 'd,
        frequency: Hertz,
        pulse_end: u32,
        capture_mode: InputCaptureMode,
    ) -> Self {
        let pulse = Self::new_inner(peri, Some(pin.pin), frequency, pulse_end);
        T::set_input(Channel::Ch1, InputTISelection::Normal, capture_mode);
        pulse.triggered_by(TriggerSource::TI1FP1)
    }
    /// A pin of the channel 2 starts a pulse
    pub fn new_ch2(
        peri: Peri<'d, T>,
        pin: TriggerPin<'d, T, Ch2>,
        _irq: impl Binding<T::CaptureCompareInterrupt, CaptureCompareInterruptHandler<T>> + 'd,
        frequency: Hertz,
        pulse_end: u32,
        capture_mode: InputCaptureMode,
    ) -> Self {
        let pulse = Self::new_inner(peri, Some(pin.pin), frequency, pulse_end);
        T::set_input(Channel::Ch2, InputTISelection::Normal, capture_mode);
        pulse.triggered_by(TriggerSource::TI2FP2)
    }
    /// The external trigger starts a pulse. The TIM12 and the TIM15 have none
    pub fn new_ext(
        peri: Peri<'d, T>,
        pin: TriggerPin<'d, T, Ext>,
        _irq: impl Binding<T::CaptureCompareInterrupt, CaptureCompareInterruptHandler<T>> + 'd,
        frequency: Hertz,
        pulse_end: u32,
        polarity: ExternalTriggerPolarity,
    ) -> Self {
        let pulse = Self::new_inner(peri, Some(pin.pin), frequency, pulse_end);
        T::regs(SMCR).modify(0xFF00, (polarity as u32) << 15);
        pulse.triggered_by(TriggerSource::ETRF)
    }
    fn triggered_by(self, source: TriggerSource) -> Self {
        T::set_trigger(source);
        T::set_slave_mode(SlaveMode::Trigger);
        self
    }
    /// Whether an edge during a pulse, or its delay, starts it again. By default, it is ignored. Only after a
    /// constructor with a pin
    pub fn set_reset_on_trigger(&mut self, reset: bool) {
        T::set_slave_mode(if reset {
            SlaveMode::ResetTrigger
        } else {
            SlaveMode::Trigger
        })
    }
}

impl<T: GeneralInstance> Drop for OnePulse<'_, T> {
    fn drop(&mut self) {
        super::disable_interrupt::<T>();
        for pin in self.outputs.iter().chain([&self.trigger]).flatten() {
            pin.set_as_analog();
        }
        T::stop();
    }
}
