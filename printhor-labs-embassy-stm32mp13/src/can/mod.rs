//! CAN, classic and FD: the FDCAN1 and the FDCAN2.
//!
//! [CanConfigurator] sets it up, with its filters, and starts it: from then on it is a [Can], which can be split in its
//! two directions. Each FDCAN sends through a queue of 16 frames, and receives in two FIFOs of 24. Up to 64 filters of
//! standard identifiers and 32 of extended ones choose the FIFO; without filters, everything goes to the FIFO 0.
//!
//! Both share the clock of their registers and their kernel clock ([rcc::mux]): by default the HSE of 24 MHz, exact for
//! the usual bit rates up to 4 Mbit/s.
use core::future::poll_fn;
use core::marker::PhantomData;
use core::sync::atomic::{AtomicU8, Ordering};
use core::task::Poll;

use embassy_hal_internal::{Peri, PeripheralType};
use embassy_sync::waitqueue::AtomicWaker;
use embassy_time::{Duration, Instant};

use crate::gpio::{AnyPin, OutputType, Pull, SealedPin as _, Speed};
use crate::interrupt::typelevel::{self, Binding, Interrupt as _};
use crate::interrupt::{Interrupt, InterruptExt as _};
use crate::reg::Reg;
use crate::{cpu, map, peripherals, rcc};

pub mod filter;
pub mod frame;

use filter::{ExtendedFilter, StandardFilter};
pub use frame::{Envelope, ExtendedId, FdEnvelope, FdFrame, Frame, FrameCreateError, Header, Id, StandardId};

const DBTP: u32 = 0x0C;
const TEST: u32 = 0x10;
const CCCR: u32 = 0x18;
const NBTP: u32 = 0x1C;
const TSCC: u32 = 0x20;
const TSCV: u32 = 0x24;
const ECR: u32 = 0x40;
const PSR: u32 = 0x44;
const TDCR: u32 = 0x48;
const IR: u32 = 0x50;
const IE: u32 = 0x54;
const ILS: u32 = 0x58;
const ILE: u32 = 0x5C;
const GFC: u32 = 0x80;
const SIDFC: u32 = 0x84;
const XIDFC: u32 = 0x88;
const XIDAM: u32 = 0x90;
/// Configuration, status and acknowledge of each FIFO
const RXFC: [u32; 2] = [0xA0, 0xB0];
const RXFS: [u32; 2] = [0xA4, 0xB4];
const RXFA: [u32; 2] = [0xA8, 0xB8];
const RXESC: u32 = 0xBC;
const TXBC: u32 = 0xC0;
const TXFQS: u32 = 0xC4;
const TXESC: u32 = 0xC8;
const TXBRP: u32 = 0xCC;
const TXBAR: u32 = 0xD0;
const TXBCR: u32 = 0xD4;
const TXBTIE: u32 = 0xE0;
const TXBCIE: u32 = 0xE4;

/// CCCR
const INIT: u32 = 1 << 0;
const CCE: u32 = 1 << 1;
/// Something in a FIFO, and something lost, in both
const NEW: u32 = 1 << 0 | 1 << 4;
const LOST: u32 = 1 << 3 | 1 << 7;
/// Sent, and cancelled
const SENT: u32 = 1 << 9 | 1 << 10;
const BUS_OFF: u32 = 1 << 25;
/// An error of the protocol, in the first part of the frame and in the data
const PROTOCOL: u32 = 1 << 27;
const PROTOCOL_DATA: u32 = 1 << 28;

/// The message RAM: 2560 words, half for each FDCAN
const RAM: u32 = map::APB2 + 0x1_1000;
const RAM_WORDS: u32 = 1280;
const STANDARD_FILTERS: u32 = 64;
const EXTENDED_FILTERS: u32 = 32;
const RX_FRAMES: u32 = 24;
const TX_FRAMES: u32 = 16;
/// A frame of 64 bytes, with its header
const FRAME_WORDS: u32 = 18;
/// Where each part starts, in words
const EXTENDED_AT: u32 = STANDARD_FILTERS;
const RX_AT: [u32; 2] = [EXTENDED_AT + 2 * EXTENDED_FILTERS, RX_END - RX_FRAMES * FRAME_WORDS];
const RX_END: u32 = EXTENDED_AT + 2 * EXTENDED_FILTERS + 2 * RX_FRAMES * FRAME_WORDS;
const TX_AT: u32 = RX_END;
const _: () = assert!(TX_AT + TX_FRAMES * FRAME_WORDS == RAM_WORDS);

/// What went wrong in the bus
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum BusError {
    /// More than 5 equal bits in a row
    Stuff,
    /// A fixed part of a frame was not as it has to be
    Form,
    /// Nobody acknowledged a sent frame: it is sent again
    Acknowledge,
    /// It sent a recessive bit, and the bus was dominant
    BitRecessive,
    /// It sent a dominant bit, and the bus was recessive
    BitDominant,
    /// The checksum of a received frame is wrong
    Crc,
    /// Too many errors: it left the bus. See [Config::automatic_bus_off_recovery]
    BusOff,
    /// A frame was lost: its FIFO was full
    Overrun,
}
impl BusError {
    /// From the last error code of the peripheral, or those of the next two
    fn from_code(code: u8) -> Option<Self> {
        Some(match code {
            1 => Self::Stuff,
            2 => Self::Form,
            3 => Self::Acknowledge,
            4 => Self::BitRecessive,
            5 => Self::BitDominant,
            6 => Self::Crc,
            CODE_BUS_OFF => Self::BusOff,
            CODE_OVERRUN => Self::Overrun,
            _ => return None,
        })
    }
}
const CODE_BUS_OFF: u8 = 8;
const CODE_OVERRUN: u8 = 9;
impl core::fmt::Display for BusError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Stuff => "stuff error",
            Self::Form => "form error",
            Self::Acknowledge => "not acknowledged",
            Self::BitRecessive => "a recessive bit was dominant",
            Self::BitDominant => "a dominant bit was recessive",
            Self::Crc => "wrong checksum",
            Self::BusOff => "bus off",
            Self::Overrun => "a frame lost",
        })
    }
}
impl core::error::Error for BusError {}
impl embedded_can::Error for BusError {
    fn kind(&self) -> embedded_can::ErrorKind {
        use embedded_can::ErrorKind;
        match self {
            Self::Stuff => ErrorKind::Stuff,
            Self::Form => ErrorKind::Form,
            Self::Acknowledge => ErrorKind::Acknowledge,
            Self::BitRecessive | Self::BitDominant => ErrorKind::Bit,
            Self::Crc => ErrorKind::Crc,
            Self::Overrun => ErrorKind::Overrun,
            Self::BusOff => ErrorKind::Other,
        }
    }
}
/// How it takes part in the bus
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BusErrorMode {
    /// Fully
    ErrorActive,
    /// An error counter went over 127: it cannot stop the frames of others any more
    ErrorPassive,
    /// The counter of the transmission went over 255: out of the bus
    BusOff,
}

/// Why a configuration cannot be used
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum ConfigError {
    /// Its kernel clock does not run
    Clock,
    /// The kernel clock does not give exactly this bit rate
    Bitrate,
    /// The kernel clock does not give exactly this bit rate of the data, or it is below the other one
    DataBitrate,
    /// There is no such filter: 64 standard and 32 extended
    FilterSlot,
}
impl core::fmt::Display for ConfigError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Clock => "its clock does not run",
            Self::Bitrate => "its clock does not give this bit rate",
            Self::DataBitrate => "its clock does not give this bit rate of the data",
            Self::FilterSlot => "no such filter",
        })
    }
}
impl core::error::Error for ConfigError {}

/// Which of the waiting frames goes first
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TxBufferMode {
    /// The first written
    Fifo,
    /// The one with the lowest identifier, which has the priority in the bus
    Priority,
}
/// What to do with the frames that match no filter
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum NonMatchingFilter {
    /// To the FIFO 0, which is read first
    IntoRxFifo0 = 0b00,
    /// To the FIFO 1
    IntoRxFifo1 = 0b01,
    /// Not received
    Reject = 0b10,
}

/// The configuration
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// Bits per second
    pub bitrate: u32,
    /// Bits per second of the data of the FD frames that switch the rate. None: only classic frames, and a FD one in the
    /// bus is an error
    pub data_bitrate: Option<u32>,
    /// Where a bit is sampled, in thousandths: 875 in most of the buses
    pub sample_point: u16,
    /// The same in the data at [Self::data_bitrate]
    pub data_sample_point: u16,
    /// Counts the delay of the transceiver in the data at [Self::data_bitrate]: needed from some 2 Mbit/s
    pub transceiver_delay_compensation: bool,
    /// Sends again the frames with errors
    pub automatic_retransmit: bool,
    /// Comes back to the bus after a bus off, once it has been idle for 128 times 11 bits. If not, see
    /// [Properties::recover]
    pub automatic_bus_off_recovery: bool,
    /// Which of the waiting frames goes first
    pub tx_buffer_mode: TxBufferMode,
    /// The frames with a standard identifier that match no filter
    pub non_matching_standard: NonMatchingFilter,
    /// The frames with an extended identifier that match no filter
    pub non_matching_extended: NonMatchingFilter,
    /// Does not receive the remote frames, whatever their identifier
    pub reject_remote: bool,
}
impl Default for Config {
    fn default() -> Self {
        Self {
            bitrate: 500_000,
            data_bitrate: None,
            sample_point: 875,
            data_sample_point: 750,
            transceiver_delay_compensation: true,
            automatic_retransmit: true,
            automatic_bus_off_recovery: true,
            tx_buffer_mode: TxBufferMode::Fifo,
            non_matching_standard: NonMatchingFilter::IntoRxFifo0,
            non_matching_extended: NonMatchingFilter::IntoRxFifo0,
            reject_remote: false,
        }
    }
}

/// How it runs
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum OperatingMode {
    /// In the bus
    NormalOperationMode,
    /// It receives what it sends, without the pins
    InternalLoopbackMode,
    /// It receives what it sends, which also goes out by the TX pin. The RX pin is not used
    ExternalLoopbackMode,
    /// It receives and acknowledges, and sends nothing
    RestrictedOperationMode,
    /// It only listens: not even the acknowledge goes out
    BusMonitoringMode,
}

/// The segments of a bit, in quanta
struct Timing {
    prescaler: u32,
    seg1: u32,
    seg2: u32,
}
/// The shortest quantum that gives exactly `bitrate`. The limits: of the prescaler and of both segments
fn timing(clock: u32, bitrate: u32, sample_point: u16, limits: (u32, u32, u32)) -> Option<Timing> {
    let ticks = clock.checked_div(bitrate).filter(|ticks| ticks * bitrate == clock)?;
    (1..=limits.0)
        .filter(|prescaler| ticks.is_multiple_of(*prescaler))
        .find_map(|prescaler| {
            let quanta = ticks / prescaler;
            if quanta < 4 || quanta > 1 + limits.1 + limits.2 {
                return None;
            }
            // The first quantum is of the synchronization
            let seg1 = ((quanta * sample_point.min(1000) as u32 + 500) / 1000).clamp(2, quanta - 1) - 1;
            let seg2 = quanta - 1 - seg1;
            (seg1 <= limits.1 && seg2 <= limits.2).then_some(Timing { prescaler, seg1, seg2 })
        })
}

/// What an instance is
struct Info {
    base: u32,
    /// Its part of the message RAM, in words
    ram: u32,
    interrupt: Interrupt,
}
impl Info {
    fn reg(&self, offset: u32) -> Reg {
        Reg(self.base + offset)
    }
    /// A word of its part of the message RAM
    fn word(&self, word: u32) -> Reg {
        Reg(RAM + 4 * (self.ram + word))
    }
    /// Where a part is, for the registers
    fn at(&self, word: u32) -> u32 {
        4 * (self.ram + word)
    }
    /// In or out of the initialization, which the kernel clock has to see: some cycles
    fn set_init(&self, init: bool) {
        let cccr = self.reg(CCCR);
        cccr.modify(INIT, init as u32);
        let start = cpu::counter();
        while cccr.any(INIT) != init && cpu::counter() - start < (rcc::HSE_HZ / 1000) as u64 {}
    }
}
/// What an instance does
struct State {
    rx: AtomicWaker,
    tx: AtomicWaker,
    /// The last error not told yet: a code of [BusError]
    error: AtomicU8,
    /// Comes back by itself from a bus off
    recovers: AtomicU8,
    /// The halves not dropped yet
    halves: AtomicU8,
}
impl State {
    const fn new() -> Self {
        Self {
            rx: AtomicWaker::new(),
            tx: AtomicWaker::new(),
            error: AtomicU8::new(0),
            recovers: AtomicU8::new(0),
            halves: AtomicU8::new(0),
        }
    }
}

/// The clock and the reset are of both FDCAN: how many use them
static USERS: AtomicU8 = AtomicU8::new(0);
const CLOCK: u32 = 1 << 24;
fn start_clock() {
    critical_section::with(|_| {
        rcc::enable(rcc::APB2, CLOCK);
        if USERS.fetch_add(1, Ordering::Relaxed) == 0 {
            rcc::reset(rcc::APB2_RST, CLOCK);
        }
    })
}
fn stop_clock() {
    critical_section::with(|_| {
        if USERS.fetch_sub(1, Ordering::Relaxed) == 1 {
            rcc::disable(rcc::APB2, CLOCK);
        }
    })
}

trait SealedInstance {
    fn info() -> &'static Info;
    fn state() -> &'static State;
}
/// A FDCAN
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static {
    /// Its interrupt, the first of its two lines
    type IT0Interrupt: typelevel::Interrupt;
}
pin_traits! {
    /// The output of the FDCAN `T`, to its transceiver
    TxPin: SealedTxPin,
    /// The input of the FDCAN `T`, from its transceiver
    RxPin: SealedRxPin,
}
macro_rules! cans {
    ($($name:ident $interrupt:ident $base:expr, $ram:expr, tx $tx:tt rx $rx:tt;)*) => {$(
        impl SealedInstance for peripherals::$name {
            fn info() -> &'static Info {
                static INFO: Info = Info { base: $base, ram: $ram, interrupt: Interrupt::$interrupt };
                &INFO
            }
            fn state() -> &'static State {
                static STATE: State = State::new();
                &STATE
            }
        }
        impl Instance for peripherals::$name {
            type IT0Interrupt = typelevel::$interrupt;
        }
        impl_pins!(TxPin: SealedTxPin, $name, $tx);
        impl_pins!(RxPin: SealedRxPin, $name, $rx);
    )*};
}
// The pins, from reference/gen/pins.json
cans! {
    FDCAN1 FDCAN1_IT0 map::APB2 + 0xE000, 0, tx[PB9 9, PC9 9, PE10 9, PG10 9] rx[PD0 9, PE3 9, PG9 9];
    FDCAN2 FDCAN2_IT0 map::APB2 + 0xF000, RAM_WORDS, tx[PB13 9, PG0 9, PG1 9] rx[PB5 9, PE0 9, PG3 9];
}

/// The handler of the interrupt
pub struct IT0InterruptHandler<T: Instance>(PhantomData<T>);
impl<T: Instance> typelevel::Handler<T::IT0Interrupt> for IT0InterruptHandler<T> {
    unsafe fn on_interrupt() {
        let (info, state) = (T::info(), T::state());
        let flags = info.reg(IR).read();
        info.reg(IR).write(flags);
        let mut error = 0;
        if flags & (PROTOCOL | PROTOCOL_DATA) != 0 {
            // Reading it leaves both codes at 7: no change
            let status = info.reg(PSR).read();
            let code = |shift: u32| (status >> shift & 0b111) as u8;
            error = if flags & PROTOCOL_DATA != 0 { code(8) } else { code(0) };
        }
        if flags & LOST != 0 {
            error = CODE_OVERRUN;
        }
        if flags & BUS_OFF != 0 && info.reg(PSR).any(1 << 7) {
            error = CODE_BUS_OFF;
            if state.recovers.load(Ordering::Relaxed) != 0 {
                info.reg(CCCR).clear(INIT);
            }
        }
        if error != 0 && error != 7 {
            state.error.store(error, Ordering::Release);
        }
        if flags & SENT != 0 {
            state.tx.wake();
        }
        if flags & (NEW | LOST | PROTOCOL | PROTOCOL_DATA | BUS_OFF) != 0 {
            state.rx.wake();
        }
    }
}

/// The clock, the pins and the interrupt of a FDCAN: released with the last half
struct Guard<'d> {
    info: &'static Info,
    state: &'static State,
    pin: Peri<'d, AnyPin>,
}
impl Drop for Guard<'_> {
    fn drop(&mut self) {
        self.pin.set_as_analog();
        if self.state.halves.fetch_sub(1, Ordering::AcqRel) == 1 {
            self.info.interrupt.disable();
            self.info.reg(IE).write(0);
            self.info.set_init(true);
            stop_clock();
        }
    }
}

/// A FDCAN still out of the bus: its filters are set before it starts
pub struct CanConfigurator<'d> {
    tx: Guard<'d>,
    rx: Guard<'d>,
    properties: Properties,
    config: Config,
}
impl<'d> CanConfigurator<'d> {
    /// Sets it up
    pub fn new<T: Instance>(
        _peri: Peri<'d, T>,
        tx: Peri<'d, impl TxPin<T>>,
        rx: Peri<'d, impl RxPin<T>>,
        _irq: impl Binding<T::IT0Interrupt, IT0InterruptHandler<T>> + 'd,
        config: Config,
    ) -> Result<Self, ConfigError> {
        let (info, state) = (T::info(), T::state());
        let clock = rcc::mux::fdcan();
        if clock == 0 {
            return Err(ConfigError::Clock);
        }
        let nominal =
            timing(clock, config.bitrate, config.sample_point, (512, 256, 128)).ok_or(ConfigError::Bitrate)?;
        let data = match config.data_bitrate {
            Some(bitrate) if bitrate < config.bitrate => return Err(ConfigError::DataBitrate),
            Some(bitrate) => {
                Some(timing(clock, bitrate, config.data_sample_point, (32, 32, 16)).ok_or(ConfigError::DataBitrate)?)
            }
            None => None,
        };

        start_clock();
        state.halves.store(2, Ordering::Relaxed);
        state.error.store(0, Ordering::Relaxed);
        state
            .recovers
            .store(config.automatic_bus_off_recovery as u8, Ordering::Relaxed);
        info.set_init(true);
        info.reg(CCCR).set(CCE);
        let fd = if data.is_some() { 0b11 << 8 } else { 0 };
        info.reg(CCCR)
            .write(INIT | CCE | fd | (!config.automatic_retransmit as u32) << 6);
        info.reg(NBTP).write(
            (nominal.seg2.min(128) - 1) << 25
                | (nominal.prescaler - 1) << 16
                | (nominal.seg1 - 1) << 8
                | (nominal.seg2 - 1),
        );
        if let Some(data) = data {
            let compensation = config.transceiver_delay_compensation && data.prescaler <= 2;
            info.reg(DBTP).write(
                (compensation as u32) << 23
                    | (data.prescaler - 1) << 16
                    | (data.seg1 - 1) << 8
                    | (data.seg2 - 1) << 4
                    | (data.seg2.min(16) - 1),
            );
            // The second sample point: the one of the data after the delay
            info.reg(TDCR).write((data.prescaler * (data.seg1 + 1)).min(127) << 8);
        }
        // The timestamps count groups of 16 bits
        info.reg(TSCC).write(15 << 16 | 1);

        (0..RAM_WORDS).for_each(|word| info.word(word).write(0));
        info.reg(GFC).write(
            (config.non_matching_standard as u32) << 4
                | (config.non_matching_extended as u32) << 2
                | if config.reject_remote { 0b11 } else { 0 },
        );
        info.reg(SIDFC).write(STANDARD_FILTERS << 16 | info.at(0));
        info.reg(XIDFC).write(EXTENDED_FILTERS << 16 | info.at(EXTENDED_AT));
        info.reg(XIDAM).write(0x1FFF_FFFF);
        for fifo in 0..2 {
            info.reg(RXFC[fifo]).write(RX_FRAMES << 16 | info.at(RX_AT[fifo]));
        }
        // Every element of 64 bytes
        info.reg(RXESC).write(0x777);
        info.reg(TXESC).write(0x7);
        let priority = (config.tx_buffer_mode == TxBufferMode::Priority) as u32;
        info.reg(TXBC).write(priority << 30 | TX_FRAMES << 24 | info.at(TX_AT));
        info.reg(TXBTIE).write((1 << TX_FRAMES) - 1);
        info.reg(TXBCIE).write((1 << TX_FRAMES) - 1);
        info.reg(IR).write(0xFFFF_FFFF);
        info.reg(ILS).write(0);
        info.reg(ILE).write(1);
        info.reg(IE)
            .write(NEW | LOST | SENT | BUS_OFF | PROTOCOL | PROTOCOL_DATA);

        // The recessive level, high, before the pin is of the peripheral
        tx.set_as_af(tx.af(), OutputType::PushPull, Speed::High, Pull::Up);
        rx.set_as_af(rx.af(), OutputType::PushPull, Speed::Low, Pull::Up);
        T::IT0Interrupt::unpend();
        // SAFETY: its handler is bound (proved by the binding)
        unsafe { T::IT0Interrupt::enable() };
        let guard = |pin| Guard { info, state, pin };
        Ok(Self {
            tx: guard(tx.into()),
            rx: guard(rx.into()),
            properties: Properties {
                info,
                state,
                fd: config.data_bitrate.is_some(),
                group: Duration::from_nanos(16_000_000_000 / config.bitrate as u64),
            },
            config,
        })
    }

    /// The filters
    pub fn properties(&self) -> &Properties {
        &self.properties
    }
    /// The configuration
    pub fn config(&self) -> &Config {
        &self.config
    }
    /// Starts
    pub fn start(self, mode: OperatingMode) -> Can<'d> {
        let info = self.tx.info;
        // TEST, MON and ASM (CCCR)
        let (bits, loop_back) = match mode {
            OperatingMode::NormalOperationMode => (0, false),
            OperatingMode::InternalLoopbackMode => (1 << 7 | 1 << 5, true),
            OperatingMode::ExternalLoopbackMode => (1 << 7, true),
            OperatingMode::RestrictedOperationMode => (1 << 2, false),
            OperatingMode::BusMonitoringMode => (1 << 5, false),
        };
        info.reg(CCCR).set(bits);
        if loop_back {
            info.reg(TEST).set(1 << 4);
        }
        // Leaving the initialization locks the configuration
        info.set_init(false);
        Can {
            tx: CanTx {
                guard: self.tx,
                properties: self.properties,
            },
            rx: CanRx {
                guard: self.rx,
                properties: self.properties,
            },
        }
    }
    /// Starts, in the bus
    pub fn into_normal_mode(self) -> Can<'d> {
        self.start(OperatingMode::NormalOperationMode)
    }
    /// Starts: it receives what it sends, without the pins
    pub fn into_internal_loopback_mode(self) -> Can<'d> {
        self.start(OperatingMode::InternalLoopbackMode)
    }
    /// Starts: it receives what it sends, which also goes out by the TX pin
    pub fn into_external_loopback_mode(self) -> Can<'d> {
        self.start(OperatingMode::ExternalLoopbackMode)
    }
}

/// The filters and the state of the bus. They can be used while it runs
#[derive(Clone, Copy)]
pub struct Properties {
    info: &'static Info,
    state: &'static State,
    fd: bool,
    /// 16 bits of the bus
    group: Duration,
}
impl Properties {
    /// Sets a filter of standard identifiers, of the 64
    pub fn set_standard_filter(&self, slot: usize, filter: StandardFilter) -> Result<(), ConfigError> {
        if slot >= STANDARD_FILTERS as usize {
            return Err(ConfigError::FilterSlot);
        }
        let (kind, action, first, second) = filter.parts();
        let word = kind << 30 | action << 27 | (first & 0x7FF) << 16 | second & 0x7FF;
        self.info.word(slot as u32).write(word);
        Ok(())
    }
    /// Sets a filter of extended identifiers, of the 32
    pub fn set_extended_filter(&self, slot: usize, filter: ExtendedFilter) -> Result<(), ConfigError> {
        if slot >= EXTENDED_FILTERS as usize {
            return Err(ConfigError::FilterSlot);
        }
        let (kind, action, first, second) = filter.parts();
        let word = EXTENDED_AT + 2 * slot as u32;
        // Disabled meanwhile: it has two words
        self.info.word(word).write(0);
        self.info.word(word + 1).write(kind << 30 | second & 0x1FFF_FFFF);
        self.info.word(word).write(action << 29 | first & 0x1FFF_FFFF);
        Ok(())
    }
    /// The errors of the transmission: up to 255
    pub fn tx_error_count(&self) -> u8 {
        self.info.reg(ECR).read() as u8
    }
    /// The errors of the reception: up to 127
    pub fn rx_error_count(&self) -> u8 {
        (self.info.reg(ECR).read() >> 8 & 0x7F) as u8
    }
    /// How it takes part in the bus
    pub fn bus_error_mode(&self) -> BusErrorMode {
        // Reading the register clears the code of the last error, which is for the interrupt
        critical_section::with(|_| {
            let status = self.info.reg(PSR).read();
            let code = (status & 0b111) as u8;
            if self.info.reg(IR).any(PROTOCOL) && BusError::from_code(code).is_some() {
                self.state.error.store(code, Ordering::Release);
            }
            if status & 1 << 7 != 0 {
                BusErrorMode::BusOff
            } else if status & 1 << 5 != 0 {
                BusErrorMode::ErrorPassive
            } else {
                BusErrorMode::ErrorActive
            }
        })
    }
    /// Comes back to the bus after a bus off, once it has been idle for 128 times 11 bits. Only without
    /// [Config::automatic_bus_off_recovery]
    pub fn recover(&self) {
        critical_section::with(|_| {
            if self.info.reg(PSR).any(1 << 7) {
                self.info.reg(CCCR).clear(INIT);
            }
        })
    }

    fn try_write(&self, header: &Header, data: &[u8]) -> bool {
        let info = self.info;
        let status = info.reg(TXFQS).read();
        if status & 1 << 21 != 0 {
            return false;
        }
        let index = status >> 16 & 0x1F;
        let first = TX_AT + index * FRAME_WORDS;
        let words = header.words();
        info.word(first).write(words[0]);
        info.word(first + 1).write(words[1]);
        for (word, bytes) in (first + 2..).zip(data.chunks(4)) {
            let mut value = [0; 4];
            value[..bytes.len()].copy_from_slice(bytes);
            info.word(word).write(u32::from_le_bytes(value));
        }
        cpu::dsb();
        info.reg(TXBAR).write(1 << index);
        true
    }
    fn try_read(&self) -> Option<FdEnvelope> {
        let info = self.info;
        let (fifo, status) = (0..2)
            .map(|fifo| (fifo, info.reg(RXFS[fifo]).read()))
            .find(|(_, status)| status & 0x7F != 0)?;
        let index = status >> 8 & 0x3F;
        let first = RX_AT[fifo] + index * FRAME_WORDS;
        let words = [info.word(first).read(), info.word(first + 1).read()];
        let header = Header::from_words(words);
        let mut data = [0; 64];
        if !header.rtr() {
            for (word, bytes) in (first + 2..).zip(data[..header.len() as usize].chunks_mut(4)) {
                bytes.copy_from_slice(&info.word(word).read().to_le_bytes()[..bytes.len()]);
            }
        }
        let groups = (info.reg(TSCV).read() as u16).wrapping_sub(words[1] as u16);
        info.reg(RXFA[fifo]).write(index);
        let ago = Duration::from_ticks(self.group.as_ticks() * groups as u64);
        let ts = Instant::now().checked_sub(ago).unwrap_or(Instant::MIN);
        Some(FdEnvelope {
            ts,
            frame: FdFrame { header, data },
        })
    }
    fn try_read_classic(&self) -> Option<Envelope> {
        loop {
            let FdEnvelope { ts, frame } = self.try_read()?;
            if let (false, Some(data)) = (frame.header.fdcan(), frame.data.first_chunk()) {
                let header = frame.header;
                return Some(Envelope {
                    ts,
                    frame: Frame { header, data: *data },
                });
            }
        }
    }
    fn take_error(&self) -> Result<(), BusError> {
        BusError::from_code(self.state.error.swap(0, Ordering::AcqRel)).map_or(Ok(()), Err)
    }
    async fn wait<T>(&self, mut read: impl FnMut() -> Option<T>) -> Result<T, BusError> {
        poll_fn(|cx| {
            self.state.rx.register(cx.waker());
            // What was received before an error, first
            if let Some(envelope) = read() {
                return Poll::Ready(Ok(envelope));
            }
            self.take_error()
                .map_or_else(|error| Poll::Ready(Err(error)), |()| Poll::Pending)
        })
        .await
    }
}

/// A FDCAN that runs
pub struct Can<'d> {
    tx: CanTx<'d>,
    rx: CanRx<'d>,
}
/// The transmitter of a FDCAN
pub struct CanTx<'d> {
    #[allow(dead_code)]
    guard: Guard<'d>,
    properties: Properties,
}
/// The receiver of a FDCAN
pub struct CanRx<'d> {
    #[allow(dead_code)]
    guard: Guard<'d>,
    properties: Properties,
}
impl CanTx<'_> {
    /// Leaves a frame in the queue of the transmission, once there is room
    pub async fn write(&mut self, frame: &Frame) {
        self.send(&frame.header, frame.data()).await
    }
    /// As [Self::write], of a FD frame
    pub async fn write_fd(&mut self, frame: &FdFrame) -> Result<(), FrameCreateError> {
        if frame.header.fdcan() && !self.properties.fd {
            return Err(FrameCreateError::FdDisabled);
        }
        self.send(&frame.header, frame.data()).await;
        Ok(())
    }
    async fn send(&mut self, header: &Header, data: &[u8]) {
        poll_fn(|cx| {
            self.properties.state.tx.register(cx.waker());
            if self.properties.try_write(header, data) {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await
    }
    /// Leaves a frame in the queue of the transmission: whether there was room
    pub fn try_write(&mut self, frame: &Frame) -> bool {
        self.properties.try_write(&frame.header, frame.data())
    }
    /// Waits until every frame of the queue is sent, or cancelled
    pub async fn flush(&mut self) {
        poll_fn(|cx| {
            self.properties.state.tx.register(cx.waker());
            if self.properties.info.reg(TXBRP).read() == 0 {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await
    }
    /// Cancels the frames of the queue. The one in the bus ends first: see [Self::flush]
    pub fn cancel(&mut self) {
        self.properties.info.reg(TXBCR).write((1 << TX_FRAMES) - 1);
    }
    /// The filters and the state of the bus
    pub fn properties(&self) -> &Properties {
        &self.properties
    }
}
impl CanRx<'_> {
    /// The next classic frame, of the FIFO 0 before the FIFO 1. The FD ones are dropped. An error of the bus is told
    /// once, and it goes on
    pub async fn read(&mut self) -> Result<Envelope, BusError> {
        self.properties.wait(|| self.properties.try_read_classic()).await
    }
    /// As [Self::read], of any frame
    pub async fn read_fd(&mut self) -> Result<FdEnvelope, BusError> {
        self.properties.wait(|| self.properties.try_read()).await
    }
    /// As [Self::read], if there is one already
    pub fn try_read(&mut self) -> Result<Option<Envelope>, BusError> {
        match self.properties.try_read_classic() {
            None => self.properties.take_error().map(|()| None),
            envelope => Ok(envelope),
        }
    }
    /// The filters and the state of the bus
    pub fn properties(&self) -> &Properties {
        &self.properties
    }
}
impl<'d> Can<'d> {
    /// Leaves a frame in the queue of the transmission, once there is room
    pub async fn write(&mut self, frame: &Frame) {
        self.tx.write(frame).await
    }
    /// As [Self::write], of a FD frame
    pub async fn write_fd(&mut self, frame: &FdFrame) -> Result<(), FrameCreateError> {
        self.tx.write_fd(frame).await
    }
    /// See [CanTx::try_write]
    pub fn try_write(&mut self, frame: &Frame) -> bool {
        self.tx.try_write(frame)
    }
    /// Waits until every frame of the queue is sent, or cancelled
    pub async fn flush(&mut self) {
        self.tx.flush().await
    }
    /// See [CanTx::cancel]
    pub fn cancel(&mut self) {
        self.tx.cancel()
    }
    /// See [CanRx::read]
    pub async fn read(&mut self) -> Result<Envelope, BusError> {
        self.rx.read().await
    }
    /// See [CanRx::read_fd]
    pub async fn read_fd(&mut self) -> Result<FdEnvelope, BusError> {
        self.rx.read_fd().await
    }
    /// See [CanRx::try_read]
    pub fn try_read(&mut self) -> Result<Option<Envelope>, BusError> {
        self.rx.try_read()
    }
    /// The filters and the state of the bus
    pub fn properties(&self) -> &Properties {
        self.tx.properties()
    }
    /// Both directions
    pub fn split(self) -> (CanTx<'d>, CanRx<'d>) {
        (self.tx, self.rx)
    }
}
impl embedded_can::nb::Can for Can<'_> {
    type Frame = Frame;
    type Error = BusError;
    fn transmit(&mut self, frame: &Frame) -> nb::Result<Option<Frame>, BusError> {
        if self.try_write(frame) {
            Ok(None)
        } else {
            Err(nb::Error::WouldBlock)
        }
    }
    fn receive(&mut self) -> nb::Result<Frame, BusError> {
        match self.try_read()? {
            Some(envelope) => Ok(envelope.frame),
            None => Err(nb::Error::WouldBlock),
        }
    }
}
