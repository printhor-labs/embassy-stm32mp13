//! Measures the period and the width of the pulses of a pin
use embassy_hal_internal::Peri;

pub use super::CaptureCompareInterruptHandler;
use super::{
    CCER, CR1, Ch1, Ch2, Channel, FilterValue, InputCaptureMode, InputTISelection, SlaveInstance, SlaveMode, TimerPin,
    TriggerSource,
};
use crate::gpio::{AnyPin, OutputType, Pull, SealedPin as _, Speed};
use crate::interrupt::typelevel::Binding;
use crate::time::Hertz;

/// Measures the pulses of a pin of the channel 1 or 2 of a timer. It takes both channels
pub struct PwmInput<'d, T: SlaveInstance> {
    _peri: Peri<'d, T>,
    pin: Peri<'d, AnyPin>,
    /// The channel of the pin, which captures the period, and the other one, the width
    period: Channel,
    width: Channel,
}

impl<'d, T: SlaveInstance> PwmInput<'d, T> {
    /// On a pin of the channel 1, stopped until [Self::enable]. `frequency`: that of the counter, the closest it has.
    /// A period has to fit in it: 65535 counts, or 32 bits in the TIM2 and the TIM5
    pub fn new_ch1<P: TimerPin<T, Ch1>>(
        peri: Peri<'d, T>,
        pin: Peri<'d, P>,
        _irq: impl Binding<T::CaptureCompareInterrupt, CaptureCompareInterruptHandler<T>> + 'd,
        pull: Pull,
        frequency: Hertz,
    ) -> Self {
        pin.set_as_af(P::AF, OutputType::PushPull, Speed::Low, pull);
        Self::new_inner(peri, pin.into(), frequency, Channel::Ch1, Channel::Ch2)
    }
    /// As [Self::new_ch1], on a pin of the channel 2
    pub fn new_ch2<P: TimerPin<T, Ch2>>(
        peri: Peri<'d, T>,
        pin: Peri<'d, P>,
        _irq: impl Binding<T::CaptureCompareInterrupt, CaptureCompareInterruptHandler<T>> + 'd,
        pull: Pull,
        frequency: Hertz,
    ) -> Self {
        pin.set_as_af(P::AF, OutputType::PushPull, Speed::Low, pull);
        Self::new_inner(peri, pin.into(), frequency, Channel::Ch2, Channel::Ch1)
    }

    /// Its handler is bound: the constructors prove it
    fn new_inner(peri: Peri<'d, T>, pin: Peri<'d, AnyPin>, frequency: Hertz, period: Channel, width: Channel) -> Self {
        T::start();
        T::set_tick(frequency, T::max_count());
        T::set_input(period, InputTISelection::Normal, InputCaptureMode::Rising);
        T::set_input(width, InputTISelection::Alternate, InputCaptureMode::Falling);
        // Each period starts the count again, once captured
        T::set_trigger(match period {
            Channel::Ch1 => TriggerSource::TI1FP1,
            _ => TriggerSource::TI2FP2,
        });
        T::set_slave_mode(SlaveMode::Reset);
        let mut input = Self {
            _peri: peri,
            pin,
            period,
            width,
        };
        input.disable();
        T::regs(CR1).write(1);
        // SAFETY: bound, as said above
        unsafe { super::enable_interrupt::<T>() };
        input
    }

    const ENABLE: u32 = 1 | 1 << 4;
    /// Starts to measure
    pub fn enable(&mut self) {
        critical_section::with(|_| T::regs(CCER).set(Self::ENABLE))
    }
    /// Stops
    pub fn disable(&mut self) {
        critical_section::with(|_| T::regs(CCER).clear(Self::ENABLE))
    }
    /// Whether it measures
    pub fn is_enabled(&self) -> bool {
        T::regs(CCER).all(Self::ENABLE)
    }
    /// The digital filter of the pin. By default, none
    pub fn set_filter(&mut self, filter: FilterValue) {
        T::set_input_filter(self.period, filter);
        T::set_input_filter(self.width, filter);
    }
    /// The frequency of the counter
    pub fn frequency(&self) -> Hertz {
        T::tick()
    }
    /// The last period, in counts. The first one after it starts is not a whole one
    pub fn period_ticks(&self) -> u32 {
        T::compare(self.period).read()
    }
    /// The last width, in counts: how long the pin was high
    pub fn width_ticks(&self) -> u32 {
        T::compare(self.width).read()
    }
    /// The part of the period that the pin is high, per cent
    pub fn duty_cycle(&self) -> f32 {
        match self.period_ticks() {
            0 => 0.0,
            period => 100.0 * self.width_ticks() as f32 / period as f32,
        }
    }
    /// Waits for the next rising edge: the period that ends, in counts
    pub async fn wait_for_period(&mut self) -> u32 {
        self.enable();
        super::wait_for_channel::<T>(self.period).await
    }
    /// Waits for the next falling edge: the width of the pulse that ends, in counts
    pub async fn wait_for_width(&mut self) -> u32 {
        self.enable();
        super::wait_for_channel::<T>(self.width).await
    }
}

impl<T: SlaveInstance> Drop for PwmInput<'_, T> {
    fn drop(&mut self) {
        super::disable_interrupt::<T>();
        self.pin.set_as_analog();
        T::stop();
    }
}
