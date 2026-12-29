//! Capture: the counter at the edges of up to four pins, awaited one by one or stored by the DMA
use core::marker::PhantomData;

use embassy_hal_internal::Peri;
use embassy_hal_internal::drop::OnDrop;

use super::{
    CCER, CCR1, CR1, Ch1, Ch2, Ch3, Ch4, Channel, ChannelDma, DIER, GeneralInstance, SR, SlaveInstance, TISEL,
    TimerChannel, TimerPin, TriggerSource,
};
pub use super::{CaptureCompareInterruptHandler, CountingMode, FilterValue, InputCaptureMode, InputTISelection};
use crate::dma::{self, Transfer, Word};
use crate::gpio::{AnyPin, OutputType, Pull, SealedPin as _, Speed};
use crate::interrupt::typelevel::Binding;
use crate::peripherals;
use crate::time::Hertz;

/// A pin of a channel, set up as its input
pub struct CapturePin<'d, T, C> {
    pub(super) pin: Peri<'d, AnyPin>,
    _channel: PhantomData<(T, C)>,
}
impl<'d, T: GeneralInstance, C: TimerChannel> CapturePin<'d, T, C> {
    /// The pin of a channel
    pub fn new<P: TimerPin<T, C>>(pin: Peri<'d, P>, pull: Pull) -> Self {
        pin.set_as_af(P::AF, OutputType::PushPull, Speed::Low, pull);
        Self {
            pin: pin.into(),
            _channel: PhantomData,
        }
    }
}

/// Captures the edges of up to four pins, with one counter
pub struct InputCapture<'d, T: GeneralInstance> {
    _peri: Peri<'d, T>,
    pins: [Option<Peri<'d, AnyPin>>; 4],
}

impl<'d, T: GeneralInstance> InputCapture<'d, T> {
    /// Counting already. `frequency`: that of the counter, the closest it has
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        peri: Peri<'d, T>,
        ch1: Option<CapturePin<'d, T, Ch1>>,
        ch2: Option<CapturePin<'d, T, Ch2>>,
        ch3: Option<CapturePin<'d, T, Ch3>>,
        ch4: Option<CapturePin<'d, T, Ch4>>,
        _irq: impl Binding<T::CaptureCompareInterrupt, CaptureCompareInterruptHandler<T>> + 'd,
        frequency: Hertz,
        mode: CountingMode,
    ) -> Self {
        T::start();
        T::set_tick(frequency, T::max_count());
        T::regs(CR1).write(1 | T::counting(mode));
        // SAFETY: bound (proved by the binding)
        unsafe { super::enable_interrupt::<T>() };
        Self {
            _peri: peri,
            pins: [
                ch1.map(|ch| ch.pin),
                ch2.map(|ch| ch.pin),
                ch3.map(|ch| ch.pin),
                ch4.map(|ch| ch.pin),
            ],
        }
    }

    /// The frequency of the counter
    pub fn frequency(&self) -> Hertz {
        T::tick()
    }
    /// The highest count, after which it starts again
    pub fn max_count(&self) -> u32 {
        T::max_count()
    }
    /// The counter, now
    pub fn count(&self) -> u32 {
        T::regs(super::CNT).read()
    }
    /// Enables a channel: it captures
    pub fn enable(&mut self, channel: Channel) {
        critical_section::with(|_| T::regs(CCER).set(1 << (4 * channel as u32)))
    }
    /// Disables a channel
    pub fn disable(&mut self, channel: Channel) {
        critical_section::with(|_| T::regs(CCER).clear(1 << (4 * channel as u32)))
    }
    /// Whether a channel is enabled
    pub fn is_enabled(&self, channel: Channel) -> bool {
        T::regs(CCER).any(1 << (4 * channel as u32))
    }
    /// Captures without waiting, from now on: see [Self::capture_value]
    pub fn set_input_capture_mode(&mut self, channel: Channel, selection: InputTISelection, mode: InputCaptureMode) {
        T::set_input(channel, selection, mode)
    }
    /// The digital filter of a channel. By default, none
    pub fn set_input_capture_filter(&mut self, channel: Channel, filter: FilterValue) {
        T::set_input_filter(channel, filter)
    }
    /// Only one edge of each 2 to the `exponent` is captured: up to 3, one of 8. By default 0, all
    pub fn set_input_capture_prescaler(&mut self, channel: Channel, exponent: u8) {
        T::set_input_field(channel, 2, 0b11, exponent.min(3) as u32)
    }
    /// The last capture
    pub fn capture_value(&self, channel: Channel) -> u32 {
        T::compare(channel).read()
    }
    /// The last capture, if there is one since the last time that this was called
    pub fn try_capture(&mut self, channel: Channel) -> Option<u32> {
        // Read, the register clears its flag
        T::regs(SR).any(2 << channel as u32).then(|| T::compare(channel).read())
    }

    async fn wait(&mut self, channel: Channel, selection: InputTISelection, mode: InputCaptureMode) -> u32 {
        T::set_input(channel, selection, mode);
        super::wait_for_channel::<T>(channel).await
    }
    /// Waits for the next rising edge: the count when it came
    pub async fn wait_for_rising_edge(&mut self, channel: Channel) -> u32 {
        self.wait(channel, InputTISelection::Normal, InputCaptureMode::Rising)
            .await
    }
    /// Waits for the next falling edge: the count when it came
    pub async fn wait_for_falling_edge(&mut self, channel: Channel) -> u32 {
        self.wait(channel, InputTISelection::Normal, InputCaptureMode::Falling)
            .await
    }
    /// Waits for the next edge: the count when it came
    pub async fn wait_for_any_edge(&mut self, channel: Channel) -> u32 {
        self.wait(channel, InputTISelection::Normal, InputCaptureMode::BothEdges)
            .await
    }
    /// Waits for the next rising edge of the pin of the other channel of the pair
    pub async fn wait_for_rising_edge_alternate(&mut self, channel: Channel) -> u32 {
        self.wait(channel, InputTISelection::Alternate, InputCaptureMode::Rising)
            .await
    }
    /// Waits for the next falling edge of the pin of the other channel of the pair
    pub async fn wait_for_falling_edge_alternate(&mut self, channel: Channel) -> u32 {
        self.wait(channel, InputTISelection::Alternate, InputCaptureMode::Falling)
            .await
    }
    /// Waits for the next edge of the pin of the other channel of the pair
    pub async fn wait_for_any_edge_alternate(&mut self, channel: Channel) -> u32 {
        self.wait(channel, InputTISelection::Alternate, InputCaptureMode::BothEdges)
            .await
    }

    /// Fills `buffer` (of [dma_buffer!](crate::dma_buffer)) with the counts at the next edges, of both directions,
    /// of the channel `C`: with no edge lost, at any speed. `u32` for the whole count of the TIM2 and the TIM5
    pub async fn receive_waveform<C: TimerChannel, D: dma::ChannelInstance, W: Word>(
        &mut self,
        dma: Peri<'_, D>,
        _irq: impl Binding<D::Interrupt, dma::InterruptHandler<D>>,
        buffer: &mut [W],
    ) -> Result<(), dma::Error>
    where
        T: ChannelDma<C>,
    {
        let (channel, request) = (C::CHANNEL as u32, 1 << (9 + C::CHANNEL as u32));
        if let Some(number) = T::ETZPC {
            dma::open_peripheral(number);
        }
        T::set_input(C::CHANNEL, InputTISelection::Normal, InputCaptureMode::BothEdges);
        // SAFETY: its handler is bound (proved by the binding); the register of the capture of the request, open
        let transfer = unsafe {
            dma::enable_interrupt::<D>();
            Transfer::new_read(dma, T::REQUEST, T::BASE + CCR1 + 4 * channel, buffer)?
        };
        // What was captured before does not count
        T::compare(C::CHANNEL).read();
        T::regs(SR).write(!(2 << channel));
        critical_section::with(|_| T::regs(DIER).set(request));
        let _disable = OnDrop::new(|| critical_section::with(|_| T::regs(DIER).clear(request)));
        transfer.await
    }
}

impl<T: SlaveInstance> InputCapture<'_, T> {
    /// What [InputTISelection::TRC] captures: another timer (`ITR0` to `ITR3`) or both edges of the input 1
    pub fn set_trigger_source(&mut self, source: TriggerSource) {
        T::set_trigger(source)
    }
}

impl<T: GeneralInstance> Drop for InputCapture<'_, T> {
    fn drop(&mut self) {
        super::disable_interrupt::<T>();
        for pin in self.pins.iter().flatten() {
            pin.set_as_analog();
        }
        T::stop();
    }
}

/// The input 1 of the TIM15
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Tim15Input1 {
    /// Its pin
    Pin = 0,
    /// The pin of the channel 1 of the TIM2
    Tim2Ch1 = 1,
    /// The pin of the channel 1 of the TIM3
    Tim3Ch1 = 2,
    /// The pin of the channel 1 of the TIM4
    Tim4Ch1 = 3,
    /// The LSE
    Lse = 4,
    /// The CSI
    Csi = 5,
    /// The MCO2
    Mco2 = 6,
}
/// The input 2 of the TIM15
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Tim15Input2 {
    /// Its pin
    Pin = 0,
    /// The pin of the channel 2 of the TIM2
    Tim2Ch2 = 1,
    /// The pin of the channel 2 of the TIM3
    Tim3Ch2 = 2,
    /// The pin of the channel 2 of the TIM4
    Tim4Ch2 = 3,
}
/// The input of the TIM16
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Tim16Input {
    /// Its pin
    Pin = 0,
    /// The LSI
    Lsi = 1,
    /// The LSE
    Lse = 2,
    /// The wake-up of the RTC
    RtcWakeup = 3,
}
/// The input of the TIM17
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Tim17Input {
    /// Its pin
    Pin = 0,
    /// The frames of the SPDIFRX
    SpdifFrameSync = 1,
    /// The HSE, divided for the RTC
    HseRtc = 2,
    /// The MCO1
    Mco1 = 3,
}
impl InputCapture<'_, peripherals::TIM15> {
    /// Selects the input 1: a signal of the inside of the MCU needs no pin
    pub fn set_input1(&mut self, input: Tim15Input1) {
        select_input::<peripherals::TIM15>(0, input as u32)
    }
    /// Selects the input 2: a signal of the inside of the MCU needs no pin
    pub fn set_input2(&mut self, input: Tim15Input2) {
        select_input::<peripherals::TIM15>(8, input as u32)
    }
}
impl InputCapture<'_, peripherals::TIM16> {
    /// Selects the input: a signal of the inside of the MCU needs no pin
    pub fn set_input1(&mut self, input: Tim16Input) {
        select_input::<peripherals::TIM16>(0, input as u32)
    }
}
impl InputCapture<'_, peripherals::TIM17> {
    /// Selects the input: a signal of the inside of the MCU needs no pin
    pub fn set_input1(&mut self, input: Tim17Input) {
        select_input::<peripherals::TIM17>(0, input as u32)
    }
}
fn select_input<T: GeneralInstance>(shift: u32, input: u32) {
    critical_section::with(|_| T::regs(TISEL).modify(0xF << shift, input << shift))
}
