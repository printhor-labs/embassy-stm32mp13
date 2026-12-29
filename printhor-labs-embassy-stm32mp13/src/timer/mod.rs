//! Timers: PWM ([simple_pwm]), with complementary outputs, dead time and break ([complementary_pwm]), capture
//! of the edges of a pin ([input_capture]), measure of a PWM ([pwm_input]), encoders ([qei]), single pulses
//! ([one_pulse]), a periodic interrupt ([tick]) and periods loaded by the DMA ([burst]).
//!
//! | Timers | Counter | Channels | Complementary, break | Encoder |
//! |---|---|---|---|---|
//! | TIM1, TIM8 | 16 bits | 4 | 3 channels, 2 breaks | Yes |
//! | TIM2, TIM5 | 32 bits | 4 | | Yes |
//! | TIM3, TIM4 | 16 bits | 4 | | Yes |
//! | TIM6, TIM7 | 16 bits | | | |
//! | TIM12 | 16 bits, only up | 2 | | |
//! | TIM13, TIM14 | 16 bits, only up | 1 | | |
//! | TIM15 | 16 bits, only up | 2 | 1 channel, 1 break | |
//! | TIM16, TIM17 | 16 bits, only up | 1 | 1 channel, 1 break | |
use core::future::poll_fn;
use core::marker::PhantomData;
use core::task::Poll;

use embassy_hal_internal::PeripheralType;
use embassy_hal_internal::drop::OnDrop;
use embassy_sync::waitqueue::AtomicWaker;

use crate::dma::Request;
use crate::gpio::Pin;
use crate::interrupt::typelevel;
use crate::reg::Reg;
use crate::time::Hertz;
use crate::{map, peripherals, rcc};

pub mod burst;
pub mod complementary_pwm;
pub mod input_capture;
pub mod one_pulse;
pub mod pwm_input;
pub mod qei;
pub mod simple_pwm;
pub mod tick;

const CR1: u32 = 0x00;
const CR2: u32 = 0x04;
const SMCR: u32 = 0x08;
const DIER: u32 = 0x0C;
const SR: u32 = 0x10;
const EGR: u32 = 0x14;
const CCMR1: u32 = 0x18;
const CCER: u32 = 0x20;
const CNT: u32 = 0x24;
const PSC: u32 = 0x28;
const ARR: u32 = 0x2C;
const RCR: u32 = 0x30;
const CCR1: u32 = 0x34;
const BDTR: u32 = 0x44;
const TISEL: u32 = 0x68;

/// The compares and captures 1 to 4 in `SR` and in `DIER`
const CC_FLAGS: u32 = 0b1_1110;
/// `BDTR`: outputs on, and at their inactive level when they are disabled
const OUTPUTS_ON: u32 = 1 << 15 | 1 << 11 | 1 << 10;

//#region "Settings"

/// A channel of a timer
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Channel {
    /// The channel 1
    Ch1 = 0,
    /// The channel 2
    Ch2 = 1,
    /// The channel 3
    Ch3 = 2,
    /// The channel 4
    Ch4 = 3,
}

impl Channel {
    /// From 0
    pub fn index(self) -> usize {
        self as usize
    }
}

trait SealedTimerChannel {}
/// A channel, as a type
#[allow(private_bounds)]
pub trait TimerChannel: SealedTimerChannel {
    /// Which one
    const CHANNEL: Channel;
}
macro_rules! channel_types {
    ($($(#[$doc:meta])* $name:ident),*) => {$(
        $(#[$doc])*
        pub struct $name;
        impl SealedTimerChannel for $name {}
        impl TimerChannel for $name {
            const CHANNEL: Channel = Channel::$name;
        }
    )*};
}
channel_types! {
    /// The channel 1, as a type
    Ch1,
    /// The channel 2, as a type
    Ch2,
    /// The channel 3, as a type
    Ch3,
    /// The channel 4, as a type
    Ch4
}

/// How the counter runs. The TIM12 to TIM17 only count up: with them, all are [Self::EdgeAlignedUp]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum CountingMode {
    /// Up: the pulses start together
    #[default]
    EdgeAlignedUp,
    /// Up and down: the pulses are centered. The compares are flagged while it counts down
    CenterAlignedDownInterrupts,
    /// Up and down: the pulses are centered. The compares are flagged while it counts up
    CenterAlignedUpInterrupts,
    /// Up and down: the pulses are centered. The compares are flagged in both directions
    CenterAlignedBothInterrupts,
}

/// Which level is the active one of an output
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum OutputPolarity {
    /// The high one
    #[default]
    ActiveHigh = 0,
    /// The low one
    ActiveLow = 1,
}

/// The digital filter of an input: the equal samples that make a level, and how often they are taken (`FCK`: the
/// clock of the timer; `FDTS`: that of its filters, the same one unless a dead time divides it)
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[allow(missing_docs, non_camel_case_types)]
pub enum FilterValue {
    #[default]
    NO_FILTER = 0,
    FCK_INT_N2 = 1,
    FCK_INT_N4 = 2,
    FCK_INT_N8 = 3,
    FDTS_DIV2_N6 = 4,
    FDTS_DIV2_N8 = 5,
    FDTS_DIV4_N6 = 6,
    FDTS_DIV4_N8 = 7,
    FDTS_DIV8_N6 = 8,
    FDTS_DIV8_N8 = 9,
    FDTS_DIV16_N5 = 10,
    FDTS_DIV16_N6 = 11,
    FDTS_DIV16_N8 = 12,
    FDTS_DIV32_N5 = 13,
    FDTS_DIV32_N6 = 14,
    FDTS_DIV32_N8 = 15,
}

/// What a timer sends to the others and to the ADC (`TRGO`)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum MasterMode {
    /// Its reset by the program
    Reset = 0,
    /// Whether it counts
    Enable = 1,
    /// The start of each period
    Update = 2,
    /// A pulse at each compare or capture of the channel 1
    ComparePulse = 3,
    /// The output of the channel 1
    CompareOc1 = 4,
    /// The output of the channel 2
    CompareOc2 = 5,
    /// The output of the channel 3. Not in the TIM6, the TIM7 and the TIM15, which do not have it
    CompareOc3 = 6,
    /// The output of the channel 4. Not in the TIM6, the TIM7 and the TIM15, which do not have it
    CompareOc4 = 7,
}

/// The edges that an input captures
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum InputCaptureMode {
    /// The rising ones
    Rising,
    /// The falling ones
    Falling,
    /// Both
    BothEdges,
}

/// What a channel captures
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum InputTISelection {
    /// Its own input
    Normal = 1,
    /// That of the other channel of its pair: 1 and 2, 3 and 4. Not in the timers of one channel
    Alternate = 2,
    /// The [trigger](TriggerSource) of the timer. Not in the timers of one channel
    TRC = 3,
}

/// What triggers a timer. Which timer each `ITR` is depends on the one that it triggers:
///
/// | Triggered | ITR0 | ITR1 | ITR2 | ITR3 |
/// |---|---|---|---|---|
/// | TIM1 | TIM15 | TIM2 | TIM3 | TIM4 |
/// | TIM2, TIM5 | TIM1 | TIM8 | TIM3 | TIM4 |
/// | TIM3 | TIM1 | TIM2 | TIM15 | TIM4 |
/// | TIM4 | TIM1 | TIM2 | TIM3 | TIM8 |
/// | TIM8 | TIM1 | TIM2 | TIM4 | TIM5 |
/// | TIM12 | TIM4 | TIM5 | TIM13 (its output) | TIM14 (its output) |
/// | TIM15 | TIM1 | TIM3 | TIM16 (its output) | TIM17 (its output) |
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[allow(non_camel_case_types)]
pub enum TriggerSource {
    /// Another timer
    ITR0 = 0,
    /// Another timer
    ITR1 = 1,
    /// Another timer
    ITR2 = 2,
    /// Another timer
    ITR3 = 3,
    /// Both edges of the input 1
    TI1F_ED = 4,
    /// The input 1, filtered
    TI1FP1 = 5,
    /// The input 2, filtered
    TI2FP2 = 6,
    /// The external trigger. Not in the TIM12 and the TIM15
    ETRF = 7,
}

/// What a trigger does to the counter (`SMS`)
#[derive(Clone, Copy)]
enum SlaveMode {
    Reset = 4,
    Trigger = 6,
    ResetTrigger = 0x1_0000,
}

//#endregion

//#region "Instances"

trait SealedInstance {
    const BASE: u32;
    const CLOCK: (u32, u32);
    const RESET: u32;
    /// A 32-bit counter
    const WIDE: bool;
    const CHANNELS: usize;
    /// It also counts down
    const DOWN: bool;
    /// It has the register of the break: no output works until it enables them
    const BREAK: bool;
    /// Its number in the ETZPC, if it is there: closed to the DMA
    const ETZPC: Option<u32>;
    fn wakers() -> &'static [AtomicWaker; 4];
    #[inline(always)]
    fn regs(offset: u32) -> Reg {
        Reg(Self::BASE + offset)
    }
    /// Clocked and reset
    fn start() {
        critical_section::with(|_| {
            rcc::enable(Self::CLOCK.0, Self::CLOCK.1);
            rcc::reset(Self::RESET, Self::CLOCK.1);
        })
    }
    fn frequency() -> u32 {
        let clocks = rcc::clocks();
        match Self::RESET {
            rcc::APB1_RST => clocks.timg1,
            rcc::APB2_RST => clocks.timg2,
            _ => clocks.timg3,
        }
    }
    /// Stopped, without its clock
    fn stop() {
        critical_section::with(|_| {
            Self::regs(CR1).write(0);
            rcc::disable(Self::CLOCK.0, Self::CLOCK.1);
        })
    }
    /// Sets the prescaler and the reload for a period of `cycles` of the clock of the timer: the
    /// prescaler it takes
    fn set_period(cycles: u32) -> u32 {
        let prescaler = if Self::WIDE { 1 } else { cycles.div_ceil(1 << 16).max(1) };
        Self::regs(PSC).write(prescaler - 1);
        Self::regs(ARR).write((cycles / prescaler).max(2) - 1);
        prescaler
    }
    /// The highest count
    fn max_count() -> u32 {
        if Self::WIDE { u32::MAX } else { u16::MAX as u32 }
    }
    /// Counts at `frequency`, the closest it has, up to `last`
    fn set_tick(frequency: Hertz, last: u32) {
        let clock = Self::frequency() as u64;
        let ticks = frequency.0.max(1) as u64;
        let prescaler = ((clock + ticks / 2) / ticks).clamp(1, 1 << 16) as u32;
        Self::regs(PSC).write(prescaler - 1);
        Self::regs(ARR).write(last.clamp(1, Self::max_count()));
        Self::regs(EGR).write(1);
    }
    /// The frequency it counts at
    fn tick() -> Hertz {
        Hertz(Self::frequency() / (Self::regs(PSC).read() + 1))
    }
    /// The bits of `CR1` of a counting mode
    fn counting(mode: CountingMode) -> u32 {
        if Self::DOWN { (mode as u32) << 5 } else { 0 }
    }
    /// The outputs of a timer with a break are off until this
    fn enable_outputs() {
        if Self::BREAK {
            Self::regs(BDTR).set(OUTPUTS_ON);
        }
    }
    /// The channel captures `selection`, on the edges of `mode`. It is left as it is if it already does
    fn set_input(channel: Channel, selection: InputTISelection, mode: InputCaptureMode) {
        let n = channel as u32;
        let polarity = match mode {
            InputCaptureMode::Rising => 0,
            InputCaptureMode::Falling => 0b0010,
            InputCaptureMode::BothEdges => 0b1010,
        } << (4 * n);
        let (mask, enabled) = (0b1010 << (4 * n), 1 << (4 * n));
        let (register, shift) = (Self::regs(CCMR1 + 4 * (n / 2)), 8 * (n % 2));
        let wanted = (selection as u32) << shift;
        critical_section::with(|_| {
            if register.read() & 0b11 << shift != wanted {
                // Only written with the channel disabled
                Self::regs(CCER).clear(enabled);
                register.modify(0b11 << shift, wanted);
            }
            Self::regs(CCER).modify(mask, polarity | enabled);
        })
    }
    /// The digital filter of the input of a channel
    fn set_input_filter(channel: Channel, filter: FilterValue) {
        Self::set_input_field(channel, 4, 0xF, filter as u32)
    }
    /// A field of an input in `CCMR`
    fn set_input_field(channel: Channel, at: u32, mask: u32, value: u32) {
        let n = channel as u32;
        let shift = 8 * (n % 2) + at;
        critical_section::with(|_| Self::regs(CCMR1 + 4 * (n / 2)).modify(mask << shift, value << shift))
    }
    /// The channel is a PWM output, its compare preloaded: active before the compare, or `after` it
    fn set_pwm_output(channel: Channel, after: bool) {
        let n = channel as u32;
        let shift = 8 * (n % 2);
        let mode = if after { 0x78 } else { 0x68 };
        critical_section::with(|_| Self::regs(CCMR1 + 4 * (n / 2)).modify(0xFF << shift, mode << shift))
    }
    /// Which level of an output is the active one. `complementary`: that of the CHxN
    fn set_output_polarity(channel: Channel, complementary: bool, polarity: OutputPolarity) {
        let bit = 4 * channel as u32 + if complementary { 3 } else { 1 };
        critical_section::with(|_| Self::regs(CCER).modify(1 << bit, (polarity as u32) << bit))
    }
    fn compare(channel: Channel) -> Reg {
        Self::regs(CCR1 + 4 * channel as u32)
    }
    fn set_trigger(source: TriggerSource) {
        // Only written while no mode uses it
        critical_section::with(|_| Self::regs(SMCR).modify(0b111 << 4, (source as u32) << 4))
    }
    fn set_slave_mode(mode: SlaveMode) {
        critical_section::with(|_| Self::regs(SMCR).modify(1 << 16 | 0b111, mode as u32))
    }
    fn set_master_mode(mode: MasterMode) {
        critical_section::with(|_| Self::regs(CR2).modify(0b111 << 4, (mode as u32) << 4))
    }
}
/// A timer
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static {}
/// A timer with an interrupt of its periods. That of the TIM2 to TIM5 and of the TIM12 to TIM17 is also that of
/// their channels
pub trait InterruptInstance: Instance {
    /// Its interrupt
    type Interrupt: typelevel::Interrupt;
}
/// A timer with channels: all but the TIM6 and the TIM7
pub trait GeneralInstance: Instance {
    /// The interrupt of its channels
    type CaptureCompareInterrupt: typelevel::Interrupt;
}
/// A timer that others, its own inputs or its external trigger drive: TIM1 to TIM5, TIM8, TIM12 and TIM15. It has
/// two channels at least
pub trait SlaveInstance: GeneralInstance {}
/// A timer that drives others or the ADC: TIM1 to TIM8 and TIM15
pub trait MasterInstance: Instance {}
/// A timer that counts an encoder: TIM1 to TIM5 and TIM8
pub trait QeiInstance: SlaveInstance {}
/// A timer with complementary outputs, dead time and a break: TIM1, TIM8, TIM15, TIM16 and TIM17
pub trait ComplementaryInstance: GeneralInstance {}
/// A timer with a second break: TIM1 and TIM8
pub trait AdvancedInstance: ComplementaryInstance + SlaveInstance {}
/// A timer whose channel `C` asks the DMA to move its captures
pub trait ChannelDma<C: TimerChannel>: GeneralInstance {
    #[doc(hidden)]
    const REQUEST: Request;
}

//#endregion

//#region "Pins"

trait SealedTimerPin<T, C> {
    const AF: u8;
}
/// A pin of the channel `C` of the timer `T` (CHx)
#[allow(private_bounds)]
pub trait TimerPin<T: Instance, C>: Pin + SealedTimerPin<T, C> {}
trait SealedTimerComplementaryPin<T, C> {
    const AF: u8;
}
/// A pin of the complementary output of the channel `C` of the timer `T` (CHxN)
#[allow(private_bounds)]
pub trait TimerComplementaryPin<T: Instance, C>: Pin + SealedTimerComplementaryPin<T, C> {}
trait SealedPwmOutputPin<T, C> {
    const AF: u8;
    /// The complementary output (CHxN)
    const COMPLEMENTARY: bool;
}
/// A pin where the channel `C` of the timer `T` has an output: CHx or CHxN
#[allow(private_bounds)]
pub trait PwmOutputPin<T: Instance, C>: Pin + SealedPwmOutputPin<T, C> {}

pin_traits! {
    /// The external trigger of the timer `T` (ETR)
    ExternalTriggerPin: SealedExternalTriggerPin,
    /// The break input of the timer `T` (BKIN)
    BreakInputPin: SealedBreakInputPin,
    /// The second break input of the timer `T` (BKIN2)
    BreakInput2Pin: SealedBreakInput2Pin,
}

//#endregion

//#region "Interrupts"

/// The handler of the interrupt of the channels
pub struct CaptureCompareInterruptHandler<T: GeneralInstance>(PhantomData<T>);
impl<T: GeneralInstance> typelevel::Handler<T::CaptureCompareInterrupt> for CaptureCompareInterruptHandler<T> {
    unsafe fn on_interrupt() {
        let fired = T::regs(SR).read() & T::regs(DIER).read() & CC_FLAGS;
        // Its interrupt disabled tells who waits that it happened
        T::regs(DIER).clear(fired);
        for (n, waker) in T::wakers().iter().enumerate() {
            if fired & 2 << n != 0 {
                waker.wake();
            }
        }
        // The write reaches the timer before the handler ends: it would run again otherwise
        T::regs(DIER).read();
    }
}

/// Enables the interrupt of the channels
///
/// # Safety
/// Its [CaptureCompareInterruptHandler] is bound
unsafe fn enable_interrupt<T: GeneralInstance>() {
    use typelevel::Interrupt as _;
    T::CaptureCompareInterrupt::unpend();
    // SAFETY: as documented
    unsafe { T::CaptureCompareInterrupt::enable() };
}
fn disable_interrupt<T: GeneralInstance>() {
    use typelevel::Interrupt as _;
    T::CaptureCompareInterrupt::disable();
}

/// Waits for the next capture or compare of a channel: the value of its register
async fn wait_for_channel<T: GeneralInstance>(channel: Channel) -> u32 {
    let bit = 2 << channel as u32;
    // What happened before does not count
    T::regs(SR).write(!bit);
    critical_section::with(|_| T::regs(DIER).set(bit));
    let _disable = OnDrop::new(|| critical_section::with(|_| T::regs(DIER).clear(bit)));
    poll_fn(|cx| {
        T::wakers()[channel as usize].register(cx.waker());
        if T::regs(DIER).any(bit) {
            Poll::Pending
        } else {
            Poll::Ready(T::compare(channel).read())
        }
    })
    .await
}

//#endregion

macro_rules! timers {
    ($($name:ident $base:expr, $clock:expr, $reset:expr, $wide:literal, $channels:literal, $down:literal, $break:literal, $etzpc:expr;)*) => {$(
        impl SealedInstance for peripherals::$name {
            const BASE: u32 = $base;
            const CLOCK: (u32, u32) = $clock;
            const RESET: u32 = $reset;
            const WIDE: bool = $wide;
            const CHANNELS: usize = $channels;
            const DOWN: bool = $down;
            const BREAK: bool = $break;
            const ETZPC: Option<u32> = $etzpc;
            fn wakers() -> &'static [AtomicWaker; 4] {
                static WAKERS: [AtomicWaker; 4] = [const { AtomicWaker::new() }; 4];
                &WAKERS
            }
        }
        impl Instance for peripherals::$name {}
    )*};
}
// The base, the clock, the reset, a 32-bit counter, the channels, whether it counts down, whether it has a break, and
// its number in the ETZPC (RM0475, table 85)
timers! {
    TIM1 map::APB2, (rcc::APB2, 1 << 0), rcc::APB2_RST, false, 4, true, true, None;
    TIM2 map::APB1, (rcc::APB1, 1 << 0), rcc::APB1_RST, true, 4, true, false, None;
    TIM3 map::APB1 + 0x1000, (rcc::APB1, 1 << 1), rcc::APB1_RST, false, 4, true, false, None;
    TIM4 map::APB1 + 0x2000, (rcc::APB1, 1 << 2), rcc::APB1_RST, false, 4, true, false, None;
    TIM5 map::APB1 + 0x3000, (rcc::APB1, 1 << 3), rcc::APB1_RST, true, 4, true, false, None;
    TIM6 map::APB1 + 0x4000, (rcc::APB1, 1 << 4), rcc::APB1_RST, false, 0, false, false, None;
    TIM7 map::APB1 + 0x5000, (rcc::APB1, 1 << 5), rcc::APB1_RST, false, 0, false, false, None;
    TIM8 map::APB2 + 0x1000, (rcc::APB2, 1 << 1), rcc::APB2_RST, false, 4, true, true, None;
    TIM12 map::APB6 + 0x7000, (rcc::APB6, 1 << 7), rcc::APB6_RST, false, 2, false, false, Some(23);
    TIM13 map::APB6 + 0x8000, (rcc::APB6, 1 << 8), rcc::APB6_RST, false, 1, false, false, Some(24);
    TIM14 map::APB6 + 0x9000, (rcc::APB6, 1 << 9), rcc::APB6_RST, false, 1, false, false, Some(25);
    TIM15 map::APB6 + 0xA000, (rcc::APB6, 1 << 10), rcc::APB6_RST, false, 2, false, true, Some(26);
    TIM16 map::APB6 + 0xB000, (rcc::APB6, 1 << 11), rcc::APB6_RST, false, 1, false, true, Some(27);
    TIM17 map::APB6 + 0xC000, (rcc::APB6, 1 << 12), rcc::APB6_RST, false, 1, false, true, Some(28);
}

macro_rules! interrupts {
    ($($name:ident $update:ident $($capture:ident)?;)*) => {$(
        impl InterruptInstance for peripherals::$name {
            type Interrupt = typelevel::$update;
        }
        $(impl GeneralInstance for peripherals::$name {
            type CaptureCompareInterrupt = typelevel::$capture;
        })?
    )*};
}
interrupts! {
    TIM1 TIM1_UP TIM1_CC;
    TIM2 TIM2 TIM2;
    TIM3 TIM3 TIM3;
    TIM4 TIM4 TIM4;
    TIM5 TIM5 TIM5;
    TIM6 TIM6;
    TIM7 TIM7;
    TIM8 TIM8_UP TIM8_CC;
    TIM12 TIM12 TIM12;
    TIM13 TIM13 TIM13;
    TIM14 TIM14 TIM14;
    TIM15 TIM15 TIM15;
    TIM16 TIM16 TIM16;
    TIM17 TIM17 TIM17;
}

macro_rules! capabilities {
    ($($capability:ident: $($name:ident)*;)*) => {$($(impl $capability for peripherals::$name {})*)*};
}
capabilities! {
    SlaveInstance: TIM1 TIM2 TIM3 TIM4 TIM5 TIM8 TIM12 TIM15;
    MasterInstance: TIM1 TIM2 TIM3 TIM4 TIM5 TIM6 TIM7 TIM8 TIM15;
    QeiInstance: TIM1 TIM2 TIM3 TIM4 TIM5 TIM8;
    ComplementaryInstance: TIM1 TIM8 TIM15 TIM16 TIM17;
    AdvancedInstance: TIM1 TIM8;
}

macro_rules! requests {
    ($($name:ident $($channel:ident $request:literal),*;)*) => {$($(
        impl ChannelDma<$channel> for peripherals::$name {
            const REQUEST: Request = $request;
        }
    )*)*};
}
// The channel 4 of the TIM4 has none
requests! {
    TIM1 Ch1 11, Ch2 12, Ch3 13, Ch4 14;
    TIM2 Ch1 18, Ch2 19, Ch3 20, Ch4 21;
    TIM3 Ch1 23, Ch2 24, Ch3 25, Ch4 26;
    TIM4 Ch1 29, Ch2 30, Ch3 31;
    TIM5 Ch1 55, Ch2 56, Ch3 57, Ch4 58;
    TIM8 Ch1 47, Ch2 48, Ch3 49, Ch4 50;
    TIM15 Ch1 105;
    TIM16 Ch1 109;
    TIM17 Ch1 111;
}

macro_rules! channel_pins {
    ($($name:ident $($channel:ident [$($pin:ident $af:literal),*] [$($pin_n:ident $af_n:literal),*]),*;)*) => {$($(
        $(
            impl SealedTimerPin<peripherals::$name, $channel> for peripherals::$pin {
                const AF: u8 = $af;
            }
            impl TimerPin<peripherals::$name, $channel> for peripherals::$pin {}
            impl SealedPwmOutputPin<peripherals::$name, $channel> for peripherals::$pin {
                const AF: u8 = $af;
                const COMPLEMENTARY: bool = false;
            }
            impl PwmOutputPin<peripherals::$name, $channel> for peripherals::$pin {}
        )*
        $(
            impl SealedTimerComplementaryPin<peripherals::$name, $channel> for peripherals::$pin_n {
                const AF: u8 = $af_n;
            }
            impl TimerComplementaryPin<peripherals::$name, $channel> for peripherals::$pin_n {}
            impl SealedPwmOutputPin<peripherals::$name, $channel> for peripherals::$pin_n {
                const AF: u8 = $af_n;
                const COMPLEMENTARY: bool = true;
            }
            impl PwmOutputPin<peripherals::$name, $channel> for peripherals::$pin_n {}
        )*
    )*)*};
}
// Generated from reference/gen/pins.json: the pins of each CHx, then those of its CHxN
channel_pins! {
    TIM1 Ch1 [PE9 1, PF9 2] [PA7 1, PB13 1, PE8 1],
        Ch2 [PA9 1, PE11 1] [PB0 1, PB14 1, PE10 1],
        Ch3 [PA10 1, PE13 1] [PB1 1, PB15 1, PE12 1],
        Ch4 [PA11 1, PH9 1] [];
    TIM2 Ch1 [PA0 1, PA5 1, PA15 1, PD3 2, PG8 1] [],
        Ch2 [PA1 1, PB3 1] [],
        Ch3 [PA2 1, PB10 1] [],
        Ch4 [PA3 1, PB11 1] [];
    TIM3 Ch1 [PA6 2, PB4 2, PC6 2] [],
        Ch2 [PA7 2, PB5 2, PC7 2] [],
        Ch3 [PB0 2, PC8 2] [],
        Ch4 [PB1 2, PC9 2] [];
    TIM4 Ch1 [PB6 2, PD12 2] [],
        Ch2 [PB7 2, PD13 2] [],
        Ch3 [PB8 2, PD14 2, PF8 2] [],
        Ch4 [PB9 2, PD15 2] [];
    TIM5 Ch1 [PA0 2, PH10 2] [],
        Ch2 [PA1 2, PH11 2] [],
        Ch3 [PA2 2, PH12 2] [],
        Ch4 [PA3 2, PG6 2] [];
    TIM8 Ch1 [PB6 3, PC6 3] [PA5 3, PA7 3, PH13 3],
        Ch2 [PC7 3, PD13 3] [PB0 3, PB14 3],
        Ch3 [PC8 3, PE5 3, PF8 3] [PB1 3, PB15 3],
        Ch4 [PC9 3] [];
    TIM12 Ch1 [PB14 2, PH6 2] [],
        Ch2 [PB15 2, PH9 2] [];
    TIM13 Ch1 [PA6 9, PF8 9] [];
    TIM14 Ch1 [PA7 9, PF9 9] [];
    TIM15 Ch1 [PA2 4, PE5 4] [PA1 4, PE4 4],
        Ch2 [PA3 4, PE6 4] [];
    TIM16 Ch1 [PB8 1, PF6 1] [PB6 1, PD6 1, PF8 1];
    TIM17 Ch1 [PF7 1, PG5 1] [PB7 1, PF9 1];
}
impl_pins!(ExternalTriggerPin: SealedExternalTriggerPin, TIM1, [PA12 1, PE7 1, PG7 1]);
impl_pins!(ExternalTriggerPin: SealedExternalTriggerPin, TIM2, [PA5 1, PE2 1, PE15 1, PF13 1]);
impl_pins!(ExternalTriggerPin: SealedExternalTriggerPin, TIM3, [PC4 2, PD2 2]);
impl_pins!(ExternalTriggerPin: SealedExternalTriggerPin, TIM4, [PG1 2]);
impl_pins!(ExternalTriggerPin: SealedExternalTriggerPin, TIM5, [PA4 2, PH8 2]);
impl_pins!(ExternalTriggerPin: SealedExternalTriggerPin, TIM8, [PA0 3, PG8 3]);
impl_pins!(BreakInputPin: SealedBreakInputPin, TIM1, [PA6 1, PE14 1, PE15 2]);
impl_pins!(BreakInputPin: SealedBreakInputPin, TIM8, [PA6 3, PF10 3, PG2 3]);
impl_pins!(BreakInputPin: SealedBreakInputPin, TIM15, [PA0 4, PE3 4]);
impl_pins!(BreakInputPin: SealedBreakInputPin, TIM16, [PB4 1, PF10 1]);
impl_pins!(BreakInputPin: SealedBreakInputPin, TIM17, [PB5 1, PG6 1]);
impl_pins!(BreakInput2Pin: SealedBreakInput2Pin, TIM1, [PE6 1, PG4 1]);
impl_pins!(BreakInput2Pin: SealedBreakInput2Pin, TIM8, [PA8 3, PG3 3]);
