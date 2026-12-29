//! ADC: single conversions, sequences by DMA (once or for ever), injected conversions, and an analog watchdog.
//! Oversampled by the hardware, on single-ended or differential channels
use core::future::{Future, poll_fn};
use core::marker::PhantomData;
use core::pin::Pin as FuturePin;
use core::sync::atomic::{AtomicU8, Ordering};
use core::task::Poll;

use embassy_hal_internal::drop::OnDrop;
use embassy_hal_internal::{Peri, PeripheralType};
use embassy_sync::waitqueue::AtomicWaker;

use crate::dma::{self, RingReceiver, Transfer};
use crate::gpio::{AnyPin, Pin};
use crate::interrupt::typelevel::{self, Binding, Interrupt as _};
use crate::mode::block_on;
use crate::reg::Reg;
use crate::{cpu, map, peripherals, rcc};

const ISR: u32 = 0x00;
const IER: u32 = 0x04;
const CR: u32 = 0x08;
const CFGR: u32 = 0x0C;
const CFGR2: u32 = 0x10;
const SMPR1: u32 = 0x14;
const TR1: u32 = 0x20;
const SQR1: u32 = 0x30;
const DR: u32 = 0x40;
const JSQR: u32 = 0x4C;
const JDR1: u32 = 0x80;
const DIFSEL: u32 = 0xB0;
const OR: u32 = 0xC8;
const CCR: u32 = 0x308;

const ADRDY: u32 = 1 << 0;
const EOC: u32 = 1 << 2;
const EOS: u32 = 1 << 3;
const OVR: u32 = 1 << 4;
const JEOC: u32 = 1 << 5;
const JEOS: u32 = 1 << 6;
const AWD1: u32 = 1 << 7;

const ADEN: u32 = 1 << 0;
const ADDIS: u32 = 1 << 1;
const ADSTART: u32 = 1 << 2;
const JADSTART: u32 = 1 << 3;
const ADSTP: u32 = 1 << 4;
const JADSTP: u32 = 1 << 5;
const ADVREGEN: u32 = 1 << 28;
const DEEPPWD: u32 = 1 << 29;
const ADCALDIF: u32 = 1 << 30;
const ADCAL: u32 = 1 << 31;

const DMAEN: u32 = 1 << 0;
/// The requests to the DMA do not end
const DMACFG: u32 = 1 << 1;
/// The last value is kept
const OVRMOD: u32 = 1 << 12;
const CONT: u32 = 1 << 13;
/// The injected sequence has no queue
const JQDIS: u32 = 1 << 31;

/// The voltage of the calibrations of the factory, millivolts
pub const VREF_CALIB_MV: u32 = 3300;
/// The factory reading of VREFINT (DS13874, table 17), in the upper half of an OTP word
const VREFINT_CAL: Reg = Reg(map::BSEC + 0x250);
/// Those of the temperature sensor (DS13874, table 84): at 30 C in the lower half, at 130 C in the upper one
const TS_CAL: Reg = Reg(map::BSEC + 0x25C);

//#region "Settings"

/// The bits of a conversion
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[allow(missing_docs)]
pub enum Resolution {
    #[default]
    BITS12 = 0,
    BITS10 = 1,
    BITS8 = 2,
    BITS6 = 3,
}
impl Resolution {
    /// The highest reading
    pub const fn max_count(self) -> u16 {
        0xFFF >> (2 * self as u32)
    }
}

/// How long a channel is sampled, in cycles of the clock of the ADC. A conversion takes 12.5 more, with 12 bits
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[allow(missing_docs, non_camel_case_types)]
pub enum SampleTime {
    CYCLES2_5 = 0,
    CYCLES6_5 = 1,
    CYCLES12_5 = 2,
    CYCLES24_5 = 3,
    CYCLES47_5 = 4,
    CYCLES92_5 = 5,
    #[default]
    CYCLES247_5 = 6,
    CYCLES640_5 = 7,
}

/// The conversions that make a reading
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[allow(missing_docs)]
pub enum Averaging {
    Disabled = 0,
    Samples2 = 1,
    Samples4 = 2,
    Samples8 = 3,
    #[default]
    Samples16 = 4,
    Samples32 = 5,
    Samples64 = 6,
    Samples128 = 7,
    Samples256 = 8,
}

/// The configuration of an [Adc]
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// The bits of a conversion. By default, 12
    pub resolution: Resolution,
    /// The conversions that make a reading. By default, 16
    pub averaging: Averaging,
    /// The bits that the average keeps over those of the resolution, up to 4 and to those that the averaging adds:
    /// with 4, 256 conversions of 12 bits give a reading of 16. By default, none
    pub extra_bits: u8,
    /// How long [Adc::read] samples a channel. By default, 247.5 cycles
    pub sample_time: SampleTime,
}

/// What an ADC cannot do
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ConfigError {
    /// Its clock does not run
    Clock,
    /// More extra bits than the averaging gives, or than 4
    ExtraBits,
}
impl core::fmt::Display for ConfigError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Clock => "the clock of the ADC does not run",
            Self::ExtraBits => "the averaging does not give so many bits",
        })
    }
}
impl core::error::Error for ConfigError {}

/// Why some conversions failed
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// A sequence without channels, or of more than 16
    Sequence,
    /// The buffer is not one of the DMA ([dma_buffer!](crate::dma_buffer)), its length is not a multiple of that of
    /// the sequence, or more is read at a time than half of the circular one
    Buffer,
    /// The program, or the DMA, was late: some readings are lost
    Overrun,
    /// The DMA failed
    Dma,
}
impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Sequence => "a sequence has 1 to 16 channels",
            Self::Buffer => "not a buffer of the DMA, or not of a right length",
            Self::Overrun => "overrun",
            Self::Dma => "DMA error",
        })
    }
}
impl core::error::Error for Error {}
impl From<dma::Error> for Error {
    fn from(error: dma::Error) -> Self {
        match error {
            dma::Error::Buffer => Self::Buffer,
            _ => Self::Dma,
        }
    }
}

/// The edges of a trigger that start the conversions
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[allow(clippy::upper_case_acronyms)]
pub enum Exten {
    /// The rising ones
    RISING = 1,
    /// The falling ones
    FALLING = 2,
    /// Both
    BOTH = 3,
}

/// What can start a sequence (RM0475, table 207). `Cc`: the output of a channel; `Trgo`: what
/// [MasterMode](crate::timer::MasterMode) selects
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[allow(missing_docs)]
pub enum RegularTrigger {
    Tim1Cc1 = 0,
    Tim1Cc2 = 1,
    Tim1Cc3 = 2,
    Tim2Cc2 = 3,
    Tim3Trgo = 4,
    Tim4Cc4 = 5,
    Exti11 = 6,
    Tim8Trgo = 7,
    Tim8Trgo2 = 8,
    Tim1Trgo = 9,
    Tim1Trgo2 = 10,
    Tim2Trgo = 11,
    Tim4Trgo = 12,
    Tim6Trgo = 13,
    Tim15Trgo = 14,
    Tim3Cc4 = 15,
    Lptim1Out = 18,
    Lptim2Out = 19,
    Lptim3Out = 20,
}

/// What can start the injected conversions (RM0475, table 207)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[allow(missing_docs)]
pub enum InjectedTrigger {
    Tim1Trgo = 0,
    Tim1Cc4 = 1,
    Tim2Trgo = 2,
    Tim2Cc1 = 3,
    Tim3Cc4 = 4,
    Tim4Trgo = 5,
    Exti15 = 6,
    Tim8Cc4 = 7,
    Tim1Trgo2 = 8,
    Tim8Trgo = 9,
    Tim8Trgo2 = 10,
    Tim3Cc3 = 11,
    Tim3Trgo = 12,
    Tim3Cc1 = 13,
    Tim6Trgo = 14,
    Tim15Trgo = 15,
    Lptim1Out = 18,
    Lptim2Out = 19,
    Lptim3Out = 20,
}

/// When the sequences of a [RingBufferedAdc] are converted
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ConversionMode {
    /// One after the other
    Continuous,
    /// One per trigger
    Triggered(RegularTrigger, Exten),
}

//#endregion

//#region "Instances and channels"

struct State {
    /// Of the regular conversions and of the watchdog
    waker: AtomicWaker,
    injected: AtomicWaker,
    /// The drivers that use it: the last one turns it off
    users: AtomicU8,
}

trait SealedInstance {
    const BASE: u32;
    const CLOCK: u32;
    const REQUEST: dma::Request;
    /// Its number in the ETZPC
    const ETZPC: u32;
    /// Selects its kernel clock: the frequency
    fn kernel() -> u32;
    fn state() -> &'static State;
    #[inline(always)]
    fn reg(offset: u32) -> Reg {
        Reg(Self::BASE + offset)
    }

    /// Waits for some bits of the control register to clear: 10 ms at the most
    fn wait_clear(bits: u32) {
        let start = cpu::counter();
        while Self::reg(CR).any(bits) && cpu::counter() - start < (rcc::HSE_HZ / 100) as u64 {}
    }
    fn enable() {
        Self::reg(ISR).write(ADRDY);
        Self::reg(CR).write(ADVREGEN | ADEN);
        let start = cpu::counter();
        while !Self::reg(ISR).any(ADRDY) && cpu::counter() - start < (rcc::HSE_HZ / 100) as u64 {}
    }
    /// Its conversions are stopped
    fn disable() {
        if Self::reg(CR).any(ADEN) {
            Self::reg(CR).write(ADVREGEN | ADDIS);
            Self::wait_clear(ADEN);
        }
    }
    /// On, calibrated and enabled. `clock`: that of its kernel
    fn power_up(clock: u32) {
        critical_section::with(|_| {
            rcc::enable(rcc::AHB2, Self::CLOCK);
            rcc::reset(rcc::AHB2_RST, Self::CLOCK);
        });
        // 36 MHz at the most: divided by 1, 2, 4, 6...
        let divider = [1, 2, 4, 6, 8, 10, 12].iter().position(|d| clock / d <= 36_000_000);
        Self::reg(CCR).write((divider.unwrap_or(7) as u32) << 18);
        Self::reg(CR).write(0); // out of the deep power down
        Self::reg(CR).write(ADVREGEN);
        cpu::delay_us(20);
        // The single-ended channels have a calibration, and the differential ones another
        for kind in [0, ADCALDIF] {
            Self::reg(CR).write(ADVREGEN | kind);
            Self::reg(CR).write(ADVREGEN | kind | ADCAL);
            Self::wait_clear(ADCAL);
            // Some cycles of its clock before the next step
            cpu::delay_us(3);
        }
        Self::reg(CR).write(ADVREGEN);
        Self::enable();
    }
    fn stop_regular() {
        if Self::reg(CR).any(ADSTART) {
            Self::reg(CR).write(ADVREGEN | ADSTP);
            Self::wait_clear(ADSTART | ADSTP);
        }
    }
    fn stop_injected() {
        if Self::reg(CR).any(JADSTART) {
            Self::reg(CR).write(ADVREGEN | JADSTP);
            Self::wait_clear(JADSTART | JADSTP);
        }
    }
    /// The sampling time of a channel, and whether it is differential. With no conversion running
    fn set_channel(channel: u8, differential: bool, time: SampleTime) {
        let n = channel as u32;
        let (register, shift) = (Self::reg(SMPR1 + 4 * (n / 10)), 3 * (n % 10));
        register.modify(0b111 << shift, (time as u32) << shift);
        let (selected, wanted) = (Self::reg(DIFSEL).read(), (differential as u32) << n);
        if selected & 1 << n != wanted {
            // Only written with the ADC disabled, which keeps its calibration
            Self::disable();
            Self::reg(DIFSEL).write(selected & !(1 << n) | wanted);
            Self::enable();
        }
    }
    /// Sets the regular sequence. With no conversion running
    fn set_sequence(channels: impl Iterator<Item = (u8, bool, SampleTime)>) -> Result<usize, Error> {
        let (mut registers, mut len) = ([0u32; 4], 0);
        for (channel, differential, time) in channels {
            if len == 16 {
                return Err(Error::Sequence);
            }
            Self::set_channel(channel, differential, time);
            len += 1;
            // Five in each register, but the first one starts with the length
            registers[len / 5] |= (channel as u32) << (6 * (len % 5));
        }
        registers[0] |= len.checked_sub(1).ok_or(Error::Sequence)? as u32;
        for (i, value) in registers.into_iter().enumerate() {
            Self::reg(SQR1 + 4 * i as u32).write(value);
        }
        Ok(len)
    }
    /// Sets the injected sequence. With no conversion running
    fn set_injected(channels: impl Iterator<Item = (u8, bool, SampleTime)>, trigger: Option<(InjectedTrigger, Exten)>) {
        let (mut value, mut len) = (0, 0);
        for (channel, differential, time) in channels.take(4) {
            Self::set_channel(channel, differential, time);
            value |= (channel as u32) << (9 + 6 * len);
            len += 1;
        }
        if let Some((source, edge)) = trigger {
            value |= (edge as u32) << 7 | (source as u32) << 2;
        }
        Self::reg(JSQR).write(value | (len as u32).saturating_sub(1));
    }
    /// Asks for an interrupt
    fn listen(events: u32) {
        critical_section::with(|_| Self::reg(IER).set(events))
    }
    fn unlisten(events: u32) {
        critical_section::with(|_| Self::reg(IER).clear(events))
    }
}
/// An ADC
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static {
    /// Its interrupt
    type Interrupt: typelevel::Interrupt;
}
trait SealedAdcPin<T> {
    const CHANNEL: u8;
}
/// A pin that the ADC `T` can sample
#[allow(private_bounds)]
pub trait AdcPin<T: Instance>: Pin + SealedAdcPin<T> {}
/// A pin that the ADC `T` can sample against the pin `N`
pub trait DifferentialPin<T: Instance, N: Pin>: AdcPin<T> {}

/// Any channel
pub struct AnyAdcChannel<'d, T> {
    channel: u8,
    differential: bool,
    _pins: [Option<Peri<'d, AnyPin>>; 2],
    _adc: PhantomData<T>,
}

impl<'d, T: Instance> AnyAdcChannel<'d, T> {
    /// The channel of a pin, which becomes analog
    pub fn new<P: AdcPin<T>>(pin: Peri<'d, P>) -> Self {
        pin.set_as_analog();
        Self {
            channel: P::CHANNEL,
            differential: false,
            _pins: [Some(pin.into()), None],
            _adc: PhantomData,
        }
    }
    /// The difference of two pins, which become analog. It reads half of the scale when both are equal, 0 when
    /// `negative` is the reference above `positive`, and all the scale when it is below. The mean of both has to be
    /// half of the reference, 10% more or less
    pub fn new_differential<P: DifferentialPin<T, N>, N: Pin>(positive: Peri<'d, P>, negative: Peri<'d, N>) -> Self {
        positive.set_as_analog();
        negative.set_as_analog();
        Self {
            channel: P::CHANNEL,
            differential: true,
            _pins: [Some(positive.into()), Some(negative.into())],
            _adc: PhantomData,
        }
    }
    /// A signal of the inside of the MCU
    fn internal(channel: u8) -> Self {
        Self {
            channel,
            differential: false,
            _pins: [None, None],
            _adc: PhantomData,
        }
    }
    /// Its number in the ADC
    pub fn channel(&self) -> u8 {
        self.channel
    }
}

macro_rules! adcs {
    ($($name:ident $base:expr, $clock:literal, $kernel:path, $request:literal, $etzpc:literal
        [$($pin:ident $channel:literal),*] [$($positive:ident $negative:ident),*];)*) => {$(
        impl SealedInstance for peripherals::$name {
            const BASE: u32 = $base;
            const CLOCK: u32 = 1 << $clock;
            const REQUEST: dma::Request = $request;
            const ETZPC: u32 = $etzpc;
            fn kernel() -> u32 {
                $kernel()
            }
            fn state() -> &'static State {
                static STATE: State = State {
                    waker: AtomicWaker::new(),
                    injected: AtomicWaker::new(),
                    users: AtomicU8::new(0),
                };
                &STATE
            }
        }
        impl Instance for peripherals::$name {
            type Interrupt = typelevel::$name;
        }
        $(
            impl SealedAdcPin<peripherals::$name> for peripherals::$pin {
                const CHANNEL: u8 = $channel;
            }
            impl AdcPin<peripherals::$name> for peripherals::$pin {}
        )*
        $(impl DifferentialPin<peripherals::$name, peripherals::$negative> for peripherals::$positive {})*
    )*};
}
// The channels of the datasheet (DS13874, pin definitions): the INP of each pin, and the pairs of the INP and the INN of
// a same number
adcs! {
    ADC1 map::AHB2 + 0x3000, 5, rcc::mux::adc1, 9, 32
        [PC0 0, PA2 1, PA5 2, PA1 3, PC4 4, PB1 5, PF12 6, PA0 7, PF11 8, PB0 9, PC5 10, PF13 11, PA3 12, PC3 13, PA4 14,
            PC2 15, PA7 16, PA6 17]
        [PA2 PC0, PA5 PF12, PA1 PA0, PC4 PF11, PB1 PB0, PC5 PF13, PF13 PA3, PA3 PC3, PA7 PA6];
    ADC2 map::AHB2 + 0x4000, 6, rcc::mux::adc2, 10, 33
        [PC0 0, PA2 1, PC1 2, PA1 3, PC4 4, PB1 5, PG13 6, PA0 7, PF11 8, PB0 9, PC5 10, PF13 11]
        [PA2 PC0, PC1 PG13, PA1 PA0, PC4 PF11, PB1 PB0, PC5 PF13];
}

/// The handler of the interrupt of an ADC
pub struct InterruptHandler<T: Instance>(PhantomData<T>);
impl<T: Instance> typelevel::Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        let fired = T::reg(ISR).read() & T::reg(IER).read();
        // The flags stay for who waits
        T::reg(IER).clear(fired);
        if fired & (JEOC | JEOS) != 0 {
            T::state().injected.wake();
        }
        if fired & !(JEOC | JEOS) != 0 {
            T::state().waker.wake();
        }
        // The write reaches the ADC before the handler ends: it would run again otherwise
        T::reg(IER).read();
    }
}

/// The ADC, on: off when the last one is dropped
struct Power<'d, T: Instance>(Peri<'d, T>);
impl<T: Instance> Power<'_, T> {
    fn share(&self) -> Self {
        T::state().users.fetch_add(1, Ordering::Relaxed);
        // SAFETY: the two drivers use different registers, or their interrupts disabled
        Self(unsafe { self.0.clone_unchecked() })
    }
}
impl<T: Instance> Drop for Power<'_, T> {
    fn drop(&mut self) {
        if T::state().users.fetch_sub(1, Ordering::AcqRel) == 1 {
            T::Interrupt::disable();
            T::disable();
            T::reg(CR).write(DEEPPWD);
            critical_section::with(|_| rcc::disable(rcc::AHB2, T::CLOCK));
        }
    }
}

//#endregion

/// An ADC driver
pub struct Adc<'d, T: Instance> {
    power: Power<'d, T>,
    resolution: Resolution,
    sample_time: SampleTime,
}

impl<'d, T: Instance> Adc<'d, T> {
    /// 12 bits, the average of 16 samples of 247.5 cycles each
    pub fn new(peri: Peri<'d, T>, _irq: impl Binding<T::Interrupt, InterruptHandler<T>> + 'd) -> Self {
        Self::new_inner(peri, T::kernel(), Config::default())
    }
    /// With a configuration
    pub fn new_with_config(
        peri: Peri<'d, T>,
        _irq: impl Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        config: Config,
    ) -> Result<Self, ConfigError> {
        if config.extra_bits > 4.min(config.averaging as u8) {
            return Err(ConfigError::ExtraBits);
        }
        match T::kernel() {
            0 => Err(ConfigError::Clock),
            clock => Ok(Self::new_inner(peri, clock, config)),
        }
    }
    /// Its handler is bound: the constructors prove it
    fn new_inner(peri: Peri<'d, T>, clock: u32, config: Config) -> Self {
        T::power_up(clock);
        T::state().users.store(1, Ordering::Relaxed);
        let samples = config.averaging as u32;
        if let Some(ratio) = samples.checked_sub(1) {
            let shift = samples - config.extra_bits as u32;
            // Of the regular conversions and of the injected ones, which start those again
            T::reg(CFGR2).write(0b11 | ratio << 2 | shift << 5 | 1 << 10);
        }
        // SAFETY: bound, as said above
        unsafe { T::Interrupt::enable() };
        let adc = Self {
            power: Power(peri),
            resolution: config.resolution,
            sample_time: config.sample_time,
        };
        T::reg(CFGR).write(adc.cfgr());
        adc
    }
    fn cfgr(&self) -> u32 {
        JQDIS | OVRMOD | (self.resolution as u32) << 3
    }

    /// Changes how long [Self::read] samples a channel
    pub fn set_sample_time(&mut self, time: SampleTime) {
        self.sample_time = time;
    }

    /// Reads a channel, with the sampling time and the averaging of the configuration: 175 us by default
    pub async fn read(&mut self, channel: &mut AnyAdcChannel<'_, T>) -> u16 {
        let one = [(channel.channel, channel.differential, self.sample_time)];
        // A sequence of one is right
        let _ = T::set_sequence(one.into_iter());
        T::reg(ISR).write(EOC | EOS | OVR);
        T::reg(CR).write(ADVREGEN | ADSTART);
        // Dropped before its end, it stops: the next one finds the ADC idle
        let _stop = OnDrop::new(|| {
            T::unlisten(EOC);
            T::stop_regular();
        });
        poll_fn(|cx| {
            T::state().waker.register(cx.waker());
            if T::reg(ISR).any(EOC) {
                return Poll::Ready(T::reg(DR).read() as u16);
            }
            T::listen(EOC);
            Poll::Pending
        })
        .await
    }
    /// As [Self::read], without the executor
    pub fn blocking_read(&mut self, channel: &mut AnyAdcChannel<'_, T>) -> u16 {
        block_on(self.read(channel))
    }

    /// Fills `readings` (of [dma_buffer!](crate::dma_buffer)) with the channels of a sequence, up to 16, in its order,
    /// as many times as they fit: the length is a multiple of that of the sequence. A channel has a single sampling
    /// time: the last one, if it is twice in it
    pub async fn read_sequence<'a, 'b: 'a, D: dma::ChannelInstance>(
        &mut self,
        dma: Peri<'_, D>,
        _irq: impl Binding<D::Interrupt, dma::InterruptHandler<D>>,
        sequence: impl ExactSizeIterator<Item = (&'a mut AnyAdcChannel<'b, T>, SampleTime)>,
        readings: &mut [u16],
    ) -> Result<(), Error>
    where
        T: 'b,
    {
        let len = T::set_sequence(sequence.map(|(channel, time)| (channel.channel, channel.differential, time)))?;
        if readings.is_empty() || !readings.len().is_multiple_of(len) {
            return Err(Error::Buffer);
        }
        let repeat = if readings.len() > len { CONT } else { 0 };
        dma::open_peripheral(T::ETZPC);
        // SAFETY: its handler is bound (proved by the binding); the data register of the request, open
        let mut transfer = unsafe {
            dma::enable_interrupt::<D>();
            Transfer::new_read(dma, T::REQUEST, T::BASE + DR, readings)?
        };
        let configured = self.cfgr();
        T::reg(ISR).write(EOC | EOS | OVR);
        T::reg(CFGR).write(configured | DMAEN | repeat);
        let _stop = OnDrop::new(|| {
            T::unlisten(OVR);
            T::stop_regular();
            T::reg(CFGR).write(configured);
        });
        T::reg(CR).write(ADVREGEN | ADSTART);
        poll_fn(|cx| {
            T::state().waker.register(cx.waker());
            if let Poll::Ready(result) = FuturePin::new(&mut transfer).poll(cx) {
                return Poll::Ready(result.map_err(Error::from));
            }
            if T::reg(ISR).any(OVR) {
                return Poll::Ready(Err(Error::Overrun));
            }
            T::listen(OVR);
            Poll::Pending
        })
        .await
    }

    /// Converts a sequence for ever, to a circular `buffer` (of [dma_buffer!](crate::dma_buffer)). Its length: a
    /// multiple of that of the sequence, and twice what is read at a time, at least. It starts with the first read
    pub fn into_ring_buffered<D: dma::ChannelInstance>(
        self,
        dma: Peri<'d, D>,
        _irq: impl Binding<D::Interrupt, dma::InterruptHandler<D>> + 'd,
        buffer: &'d mut [u16],
        sequence: impl ExactSizeIterator<Item = (AnyAdcChannel<'d, T>, SampleTime)>,
        mode: ConversionMode,
    ) -> Result<RingBufferedAdc<'d, T>, Error> {
        let len = T::set_sequence(sequence.map(|(channel, time)| (channel.channel, channel.differential, time)))?;
        if !buffer.len().is_multiple_of(len) {
            return Err(Error::Buffer);
        }
        dma::open_peripheral(T::ETZPC);
        let half = buffer.len() / 2;
        // SAFETY: its handler is bound (proved by the binding); the data register of the request, open
        let ring = unsafe {
            dma::enable_interrupt::<D>();
            RingReceiver::new(dma, T::REQUEST, T::BASE + DR, buffer)?
        };
        let start = match mode {
            ConversionMode::Continuous => CONT,
            ConversionMode::Triggered(source, edge) => (edge as u32) << 10 | (source as u32) << 5,
        };
        T::reg(CFGR).write(self.cfgr() | DMAEN | DMACFG | start);
        Ok(RingBufferedAdc {
            ring,
            len,
            half,
            _power: self.power,
        })
    }

    /// Up to 4 channels, converted when the program asks for them or at a trigger
    pub fn injected<'a, const N: usize>(
        &'a mut self,
        sequence: [(AnyAdcChannel<'a, T>, SampleTime); N],
        trigger: Option<(InjectedTrigger, Exten)>,
    ) -> InjectedAdc<'a, T, N> {
        InjectedAdc::new(self.power.share(), sequence, trigger)
    }
    /// As [Self::into_ring_buffered], and some injected conversions that interrupt those, as [Self::injected]
    #[allow(clippy::too_many_arguments)]
    pub fn into_ring_buffered_and_injected<D: dma::ChannelInstance, const N: usize>(
        self,
        dma: Peri<'d, D>,
        irq: impl Binding<D::Interrupt, dma::InterruptHandler<D>> + 'd,
        buffer: &'d mut [u16],
        sequence: impl ExactSizeIterator<Item = (AnyAdcChannel<'d, T>, SampleTime)>,
        mode: ConversionMode,
        injected_sequence: [(AnyAdcChannel<'d, T>, SampleTime); N],
        injected_trigger: Option<(InjectedTrigger, Exten)>,
    ) -> Result<(RingBufferedAdc<'d, T>, InjectedAdc<'d, T, N>), Error> {
        let ring = self.into_ring_buffered(dma, irq, buffer, sequence, mode)?;
        let injected = InjectedAdc::new(ring._power.share(), injected_sequence, injected_trigger);
        Ok((ring, injected))
    }

    /// Converts some channels for ever, until one is out of a window: below `low` or above `high`, in the units of a
    /// reading. The CPU does nothing meanwhile. Without averaging. It returns a reading: that one, or a later one
    pub async fn monitor_watchdog(&mut self, channels: WatchdogChannels, low: u16, high: u16) -> Result<u16, Error> {
        let numbers = (0..19u8).filter(|n| channels.mask & 1 << n != 0);
        let time = self.sample_time;
        T::set_sequence(numbers.map(|n| (n, channels.differential & 1 << n != 0, time)))?;
        let shift = 2 * self.resolution as u32;
        let limit = |value: u16| (value.min(self.resolution.max_count()) as u32) << shift;
        T::reg(TR1).write(limit(high) << 16 | limit(low));
        let (configured, oversampling) = (self.cfgr(), T::reg(CFGR2).read());
        // Every regular channel is watched
        T::reg(CFGR).write(configured | CONT | 1 << 23);
        T::reg(CFGR2).write(0);
        T::reg(ISR).write(EOC | EOS | OVR | AWD1);
        let _stop = OnDrop::new(|| {
            T::unlisten(AWD1);
            T::stop_regular();
            T::reg(CFGR).write(configured);
            T::reg(CFGR2).write(oversampling);
        });
        T::reg(CR).write(ADVREGEN | ADSTART);
        poll_fn(|cx| {
            T::state().waker.register(cx.waker());
            if T::reg(ISR).any(AWD1) {
                return Poll::Ready(Ok(T::reg(DR).read() as u16));
            }
            T::listen(AWD1);
            Poll::Pending
        })
        .await
    }
}

/// The channels that [Adc::monitor_watchdog] watches
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct WatchdogChannels {
    mask: u32,
    differential: u32,
}
impl WatchdogChannels {
    /// One
    pub fn from_channel<T: Instance>(channel: &AnyAdcChannel<'_, T>) -> Self {
        Self {
            mask: 1 << channel.channel,
            differential: (channel.differential as u32) << channel.channel,
        }
    }
    /// One more. Up to 16, in the order of their numbers
    pub fn add_channel<T: Instance>(self, channel: &AnyAdcChannel<'_, T>) -> Self {
        let other = Self::from_channel(channel);
        Self {
            mask: self.mask | other.mask,
            differential: self.differential | other.differential,
        }
    }
}

/// An ADC that converts a sequence for ever, to a circular buffer
pub struct RingBufferedAdc<'d, T: Instance> {
    ring: RingReceiver<'d, u16>,
    /// The channels of the sequence
    len: usize,
    half: usize,
    _power: Power<'d, T>,
}
impl<T: Instance> RingBufferedAdc<'_, T> {
    /// Starts, if it has not: with the first channel of the sequence
    pub fn start(&mut self) {
        if !T::reg(CR).any(ADSTART) {
            self.ring.restart();
            T::reg(ISR).write(EOC | EOS | OVR);
            T::reg(CR).write(ADVREGEN | ADSTART);
        }
    }
    /// Stops. What was not read is lost
    pub fn stop(&mut self) {
        T::stop_regular();
        self.ring.restart();
    }
    /// Forgets the readings that wait
    pub fn clear(&mut self) {
        self.ring.clear_to_group(self.len);
    }
    /// Waits until there are enough readings to fill `readings`, always from the first channel of the sequence. Its
    /// length: a multiple of that of the sequence, up to half of the circular buffer. It is only checked at each half of
    /// that buffer: it sets the delay. After an [overrun](Error::Overrun) it goes on with the new ones
    pub async fn read(&mut self, readings: &mut [u16]) -> Result<(), Error> {
        if !readings.len().is_multiple_of(self.len) || readings.len() > self.half {
            return Err(Error::Buffer);
        }
        self.start();
        let _unlisten = OnDrop::new(|| T::unlisten(OVR));
        poll_fn(|cx| {
            self.ring.register(cx.waker());
            T::state().waker.register(cx.waker());
            if T::reg(ISR).any(OVR) {
                // The DMA was late, and it gets nothing more until it all starts again
                T::stop_regular();
                self.start();
                return Poll::Ready(Err(Error::Overrun));
            }
            if self.ring.available() < readings.len() {
                T::listen(OVR);
                return Poll::Pending;
            }
            Poll::Ready(match self.ring.read(readings) {
                Ok(_) => Ok(()),
                Err(_) => {
                    self.clear();
                    Err(Error::Overrun)
                }
            })
        })
        .await
    }
}
impl<T: Instance> Drop for RingBufferedAdc<'_, T> {
    fn drop(&mut self) {
        T::stop_regular();
    }
}

/// The injected conversions of an ADC: up to 4 channels, which interrupt the sequences
pub struct InjectedAdc<'d, T: Instance, const N: usize> {
    /// The program starts them
    on_demand: bool,
    _power: Power<'d, T>,
}
impl<'d, T: Instance, const N: usize> InjectedAdc<'d, T, N> {
    fn new(
        power: Power<'d, T>,
        sequence: [(AnyAdcChannel<'d, T>, SampleTime); N],
        trigger: Option<(InjectedTrigger, Exten)>,
    ) -> Self {
        const { assert!(N >= 1 && N <= 4, "there are 1 to 4 injected channels") };
        let channels = sequence
            .iter()
            .map(|(channel, time)| (channel.channel, channel.differential, *time));
        T::set_injected(channels, trigger);
        T::reg(ISR).write(JEOC | JEOS);
        if trigger.is_some() {
            T::reg(CR).write(ADVREGEN | JADSTART);
        }
        Self {
            on_demand: trigger.is_none(),
            _power: power,
        }
    }
    /// Converts the channels, or waits for the next trigger that does: their readings, in their order
    pub async fn read(&mut self) -> [u16; N] {
        T::reg(ISR).write(JEOC | JEOS);
        if self.on_demand {
            T::reg(CR).write(ADVREGEN | JADSTART);
        }
        let on_demand = self.on_demand;
        let _stop = OnDrop::new(|| {
            T::unlisten(JEOS);
            if on_demand {
                T::stop_injected();
            }
        });
        poll_fn(|cx| {
            T::state().injected.register(cx.waker());
            if T::reg(ISR).any(JEOS) {
                return Poll::Ready(core::array::from_fn(|i| T::reg(JDR1 + 4 * i as u32).read() as u16));
            }
            T::listen(JEOS);
            Poll::Pending
        })
        .await
    }
    /// As [Self::read], without the executor
    pub fn blocking_read(&mut self) -> [u16; N] {
        block_on(self.read())
    }
}
impl<T: Instance, const N: usize> Drop for InjectedAdc<'_, T, N> {
    fn drop(&mut self) {
        T::stop_injected();
    }
}

/// Reads a word of the fuses
fn fuses(word: Reg) -> u32 {
    rcc::enable(rcc::APB5, 1 << 16);
    word.read()
}

impl Adc<'_, peripherals::ADC1> {
    /// Connects the internal reference (VREFINT, 1.21 V): its channel. It needs 4.3 us of sampling
    pub fn enable_vrefint(&mut self) -> AnyAdcChannel<'static, peripherals::ADC1> {
        peripherals::ADC1::reg(CCR).set(1 << 22);
        AnyAdcChannel::internal(18)
    }
    /// What VREFINT read at [VREF_CALIB_MV] in the factory
    pub fn vrefint_calibration() -> u16 {
        (fuses(VREFINT_CAL) >> 16) as u16
    }
}

impl Adc<'_, peripherals::ADC2> {
    /// Connects the internal reference (VREFINT, 1.21 V): its channel. It needs 4.3 us of sampling
    pub fn enable_vrefint(&mut self) -> AnyAdcChannel<'static, peripherals::ADC2> {
        peripherals::ADC2::reg(CCR).set(1 << 22);
        AnyAdcChannel::internal(13)
    }
    /// Connects the temperature sensor of the die: its channel. It needs 9.8 us of sampling, and 41 us to start
    pub fn enable_temperature(&mut self) -> AnyAdcChannel<'static, peripherals::ADC2> {
        peripherals::ADC2::reg(CCR).set(1 << 23);
        AnyAdcChannel::internal(12)
    }
    /// The degrees of a reading of 12 bits of the temperature sensor, with a reference of `vref_mv` millivolts
    pub fn to_degrees_centigrade(sample: u16, vref_mv: u32) -> f32 {
        let calibration = fuses(TS_CAL);
        let (at_30, at_130) = ((calibration & 0xFFFF) as f32, (calibration >> 16) as f32);
        let sample = sample as f32 * vref_mv as f32 / VREF_CALIB_MV as f32;
        30.0 + (sample - at_30) * 100.0 / (at_130 - at_30)
    }
    /// Connects a fourth of VBAT, which it loads until [Self::disable_vbat]: its channel. It needs 9.8 us of sampling
    pub fn enable_vbat(&mut self) -> AnyAdcChannel<'static, peripherals::ADC2> {
        peripherals::ADC2::reg(CCR).set(1 << 24);
        AnyAdcChannel::internal(15)
    }
    /// Disconnects VBAT
    pub fn disable_vbat(&mut self) {
        peripherals::ADC2::reg(CCR).clear(1 << 24);
    }
    /// Connects the supply of the core domain: its channel
    pub fn enable_vddcore(&mut self) -> AnyAdcChannel<'static, peripherals::ADC2> {
        peripherals::ADC2::reg(OR).set(1 << 0);
        AnyAdcChannel::internal(14)
    }
    /// Connects the supply of the Cortex-A7: its channel
    pub fn enable_vddcpu(&mut self) -> AnyAdcChannel<'static, peripherals::ADC2> {
        peripherals::ADC2::reg(OR).set(1 << 1);
        AnyAdcChannel::internal(16)
    }
    /// Connects the supply of the DDR: its channel
    pub fn enable_vddq_ddr(&mut self) -> AnyAdcChannel<'static, peripherals::ADC2> {
        peripherals::ADC2::reg(OR).set(1 << 2);
        AnyAdcChannel::internal(17)
    }
}
