//! USART and UART, in the three families of embassy:
//! - [Uart], by DMA ([Async]) or by polling ([Blocking]), on two wires or on a single one (the TMC
//!   drivers). In the async mode the reception never stops, it goes to a circular buffer: nothing is
//!   lost between two reads.
//! - [RingBufferedUartRx], the same reception read as a stream of bytes.
//! - [BufferedUart], with ring buffers filled and drained by the interrupt, for when there are no
//!   streams of the DMA left.
//!
//! The eight instances work the same. With a flow control (`new_with_rtscts`), the transmitter waits for the CTS, and the
//! RTS asks the other side to wait while the FIFO is full. With a driver enable (`new_with_de`), a pin tells the RS-485
//! transceiver when to drive the line.
use core::future::poll_fn;
use core::marker::PhantomData;
use core::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use core::task::Poll;

use embassy_embedded_hal::SetConfig;
use embassy_hal_internal::atomic_ring_buffer::RingBuffer;
use embassy_hal_internal::{Peri, PeripheralType};
use embassy_sync::waitqueue::AtomicWaker;

use crate::gpio::{AnyPin, OutputType, Pull, SealedPin as _, Speed};
use crate::interrupt::typelevel::{self, Binding, Interrupt as _};
use crate::interrupt::{Interrupt, InterruptExt as _};
use crate::mode::{Async, Blocking, Mode, block_on};
use crate::reg::Reg;
use crate::{dma, map, peripherals, rcc};

const CR1: u32 = 0x00;
const CR2: u32 = 0x04;
const CR3: u32 = 0x08;
const BRR: u32 = 0x0C;
const RQR: u32 = 0x18;
const ISR: u32 = 0x1C;
const ICR: u32 = 0x20;
const RDR: u32 = 0x24;
const TDR: u32 = 0x28;

const UE: u32 = 1 << 0;
const RE: u32 = 1 << 2;
const TE: u32 = 1 << 3;
/// The line idle after a message (CR1 enable, ISR flag)
const IDLE: u32 = 1 << 4;
/// RX FIFO not empty (CR1 enable, ISR flag)
const RXNE: u32 = 1 << 5;
/// The last bit sent (CR1 enable, ISR flag)
const TC: u32 = 1 << 6;
/// TX FIFO not full (CR1 enable, ISR flag)
const TXE: u32 = 1 << 7;
const FIFOEN: u32 = 1 << 29;
/// Receiving a character (ISR)
const BUSY: u32 = 1 << 16;
/// Reception and transmission by DMA (CR3)
const DMAR: u32 = 1 << 6;
const DMAT: u32 = 1 << 7;
/// Single wire (CR3)
const HDSEL: u32 = 1 << 3;

/// The errors of the reception (ISR and ICR): parity, framing, noise and overrun
const PE: u32 = 1 << 0;
const FE: u32 = 1 << 1;
const NE: u32 = 1 << 2;
const ORE: u32 = 1 << 3;
const ERRORS: u32 = PE | FE | NE | ORE;

/// Why a read or a write failed
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error {
    /// A character without its stop bit: another baud rate, or a break
    Framing,
    /// Noise on the line
    Noise,
    /// No more room for the characters received: some were lost
    Overrun,
    /// A character with the wrong parity
    Parity,
    /// The DMA failed
    Dma,
}
impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Framing => "framing error",
            Self::Noise => "noise on the line",
            Self::Overrun => "characters lost",
            Self::Parity => "parity error",
            Self::Dma => "DMA error",
        })
    }
}
impl core::error::Error for Error {}
impl embedded_io::Error for Error {
    fn kind(&self) -> embedded_io::ErrorKind {
        match self {
            Self::Framing | Self::Noise | Self::Parity => embedded_io::ErrorKind::InvalidData,
            _ => embedded_io::ErrorKind::Other,
        }
    }
}

/// Why a configuration cannot be used
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum ConfigError {
    /// Its kernel clock does not run
    Clock,
    /// Out of the 16 bits of the divider: with the HSI, below 977 baud
    BaudrateTooLow,
    /// Above a 16th of the kernel clock: with the HSI, 4 Mbaud
    BaudrateTooHigh,
    /// A buffer that is not one of the DMA, or (the reception) not of a power of two bytes
    Buffer,
    /// 9 data bits and a parity: a character has 9 bits at the most
    DataParityNotSupported,
}
impl core::fmt::Display for ConfigError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Clock => "its clock does not run",
            Self::BaudrateTooLow => "baud rate too low",
            Self::BaudrateTooHigh => "baud rate too high",
            Self::Buffer => "not a buffer of the DMA, or not of a power of two bytes",
            Self::DataParityNotSupported => "9 data bits have no room for the parity",
        })
    }
}
impl core::error::Error for ConfigError {}

/// The data bits of a character, without its parity
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DataBits {
    /// 7
    DataBits7,
    /// 8
    #[default]
    DataBits8,
    /// 9: in the drivers of bytes, the ninth is sent as 0 and dropped when received. See
    /// [UartTx::blocking_write_words] and [UartRx::blocking_read_words]
    DataBits9,
}
/// The parity bit
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Parity {
    /// None
    #[default]
    ParityNone,
    /// Even
    ParityEven,
    /// Odd
    ParityOdd,
}
/// The stop bits
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum StopBits {
    /// 1
    #[default]
    STOP1 = 0,
    /// 0.5
    STOP0P5 = 1,
    /// 2
    STOP2 = 2,
    /// 1.5
    STOP1P5 = 3,
}

/// The configuration: by default, 8 data bits, no parity, 1 stop bit
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// Bits per second
    pub baudrate: u32,
    /// The data bits of a character
    pub data_bits: DataBits,
    /// The stop bits
    pub stop_bits: StopBits,
    /// The parity
    pub parity: Parity,
    /// Takes one sample of each bit instead of three: it stands a worse baud rate, and tells no noise
    pub assume_noise_free: bool,
    /// The TX pin receives and the RX pin sends
    pub swap_rx_tx: bool,
    /// The TX line is low when it is idle
    pub invert_tx: bool,
    /// The RX line is low when it is idle
    pub invert_rx: bool,
    /// The pull resistor of the RX pin. The line is high when it is idle
    pub rx_pull: Pull,
    /// The pull resistor of the CTS pin. Low, it lets the transmitter send
    pub cts_pull: Pull,
    /// How long the driver is enabled before a character, in 16ths of a bit: up to 31
    pub de_assertion_time: u8,
    /// How long the driver stays enabled after the last character, in 16ths of a bit: up to 31
    pub de_deassertion_time: u8,
}
impl Default for Config {
    fn default() -> Self {
        Self {
            baudrate: 115_200,
            data_bits: DataBits::DataBits8,
            stop_bits: StopBits::STOP1,
            parity: Parity::ParityNone,
            assume_noise_free: false,
            swap_rx_tx: false,
            invert_tx: false,
            invert_rx: false,
            rx_pull: Pull::Up,
            cts_pull: Pull::None,
            de_assertion_time: 0,
            de_deassertion_time: 0,
        }
    }
}

/// The bits of a configuration in CR1, CR2 and CR3
const CR1_FORMAT: u32 = 1 << 28 | 1 << 12 | 0b11 << 9 | 0x3FF << 16;
const CR2_FORMAT: u32 = 0b11 << 12 | 0b111 << 15;
const CR3_FORMAT: u32 = 1 << 11;
/// The flow control and the driver enable (CR3)
const RTSE: u32 = 1 << 8;
const CTSE: u32 = 1 << 9;
const DEM: u32 = 1 << 14;

/// What a configuration is in the registers
struct Format {
    divider: u32,
    cr1: u32,
    cr2: u32,
    cr3: u32,
    /// The data bits of what is received: with 7 and a parity, the parity comes with them
    mask: u8,
}

/// What an instance is
struct Info {
    base: u32,
    clock: (u32, u32),
    reset: u32,
    /// Selects its kernel clock: the frequency, 0 if it does not run
    kernel: fn() -> u32,
    /// The requests of the DMA: reception and transmission
    dma: (dma::Request, dma::Request),
    /// Its number in the ETZPC, if it has one
    etzpc: Option<u32>,
    interrupt: Interrupt,
}
impl Info {
    #[inline(always)]
    fn reg(&self, offset: u32) -> Reg {
        Reg(self.base + offset)
    }

    /// The divider of a baud rate
    fn divider(&self, baudrate: u32) -> Result<u32, ConfigError> {
        divider((self.kernel)(), baudrate)
    }
    fn format(&self, config: &Config) -> Result<Format, ConfigError> {
        let parity = match config.parity {
            Parity::ParityNone => 0,
            Parity::ParityEven => 0b10 << 9,
            Parity::ParityOdd => 0b11 << 9,
        };
        // The length of the peripheral counts the parity
        let length = match (config.data_bits, parity != 0) {
            (DataBits::DataBits7, false) => 1 << 28,
            (DataBits::DataBits7, true) | (DataBits::DataBits8, false) => 0,
            (DataBits::DataBits8, true) | (DataBits::DataBits9, false) => 1 << 12,
            (DataBits::DataBits9, true) => return Err(ConfigError::DataParityNotSupported),
        };
        let times = (config.de_assertion_time.min(31) as u32) << 21 | (config.de_deassertion_time.min(31) as u32) << 16;
        Ok(Format {
            divider: self.divider(config.baudrate)?,
            cr1: length | parity | times,
            cr2: (config.stop_bits as u32) << 12
                | (config.swap_rx_tx as u32) << 15
                | (config.invert_rx as u32) << 16
                | (config.invert_tx as u32) << 17,
            cr3: (config.assume_noise_free as u32) << 11,
            mask: if config.data_bits == DataBits::DataBits7 {
                0x7F
            } else {
                0xFF
            },
        })
    }
    /// Changes the configuration, also while it runs
    fn set_format(&self, state: &State, config: &Config) -> Result<(), ConfigError> {
        let format = self.format(config)?;
        critical_section::with(|_| {
            let cr1 = self.reg(CR1);
            let enabled = cr1.read() & !CR1_FORMAT | format.cr1;
            cr1.clear(UE);
            cr1.write(enabled & !UE);
            self.reg(CR2).modify(CR2_FORMAT, format.cr2);
            self.reg(CR3).modify(CR3_FORMAT, format.cr3);
            self.reg(BRR).write(format.divider);
            cr1.write(enabled);
            state.mask.store(format.mask, Ordering::Relaxed);
        });
        Ok(())
    }
    /// On its kernel clock, and as after a reset
    fn start_clock(&self) {
        (self.kernel)();
        critical_section::with(|_| {
            rcc::enable(self.clock.0, self.clock.1);
            rcc::reset(self.reset, self.clock.1);
        });
    }
    fn stop(&self) {
        self.interrupt.disable();
        self.reg(CR1).write(0);
        critical_section::with(|_| rcc::disable(self.clock.0, self.clock.1));
    }
    /// The baud rate, also while it runs
    fn set_divider(&self, divider: u32) {
        critical_section::with(|_| {
            let cr1 = self.reg(CR1);
            let enabled = cr1.read();
            cr1.write(enabled & !UE);
            self.reg(BRR).write(divider);
            cr1.write(enabled);
        });
    }
    fn set_baudrate(&self, baudrate: u32) -> Result<(), ConfigError> {
        self.divider(baudrate).map(|divider| self.set_divider(divider))
    }
    /// The time of the longest character, of 12 bits
    fn character(&self) -> embassy_time::Duration {
        embassy_time::Duration::from_micros(
            self.reg(BRR).read() as u64 * 12_000_000 / (self.kernel)().max(1) as u64 + 1,
        )
    }
}

/// What an instance does
struct State {
    rx: RingBuffer,
    tx: RingBuffer,
    rx_waker: AtomicWaker,
    tx_waker: AtomicWaker,
    /// The errors of the reception not told yet, as in the ISR
    errors: AtomicU8,
    /// The stream that receives ([Uart]), woken when the line goes idle
    rx_stream: AtomicU8,
    /// Both directions on a single wire: the receiver is off while it sends
    single_wire: AtomicBool,
    /// The halves of the driver not dropped yet
    halves: AtomicU8,
    /// The data bits of what is received
    mask: AtomicU8,
}
impl State {
    const fn new() -> Self {
        Self {
            rx: RingBuffer::new(),
            tx: RingBuffer::new(),
            rx_waker: AtomicWaker::new(),
            tx_waker: AtomicWaker::new(),
            errors: AtomicU8::new(0),
            rx_stream: AtomicU8::new(0),
            single_wire: AtomicBool::new(false),
            halves: AtomicU8::new(0),
            mask: AtomicU8::new(0xFF),
        }
    }
    /// For a new driver
    fn reset(&self, halves: u8, single_wire: bool) {
        self.errors.store(0, Ordering::Relaxed);
        self.single_wire.store(single_wire, Ordering::Relaxed);
        self.halves.store(halves, Ordering::Relaxed);
    }
    /// Leaves only the data bits of what was received
    fn trim(&self, data: &mut [u8]) {
        let mask = self.mask.load(Ordering::Relaxed);
        if mask != 0xFF {
            data.iter_mut().for_each(|byte| *byte &= mask);
        }
    }
    /// A half is dropped: whether it was the last one
    fn release(&self) -> bool {
        self.halves.fetch_sub(1, Ordering::AcqRel) == 1
    }
}

/// The errors of the reception since the last time. Only the worst one is told
fn take_error(info: &Info, state: &State) -> Result<(), Error> {
    let flags = info.reg(ISR).read() & ERRORS;
    if flags != 0 {
        info.reg(ICR).write(flags);
    }
    match flags | state.errors.swap(0, Ordering::Relaxed) as u32 {
        0 => Ok(()),
        flags if flags & ORE != 0 => Err(Error::Overrun),
        flags if flags & FE != 0 => Err(Error::Framing),
        flags if flags & PE != 0 => Err(Error::Parity),
        _ => Err(Error::Noise),
    }
}

trait SealedInstance {
    fn info() -> &'static Info;
    fn state() -> &'static State;
}
/// A USART
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static {
    /// Its interrupt
    type Interrupt: typelevel::Interrupt;
}
pin_traits! {
    /// A pin that transmits for the USART `T`
    TxPin: SealedTxPin,
    /// A pin that receives for the USART `T`
    RxPin: SealedRxPin,
    /// A pin that asks the other side to send (low), for the USART `T`
    RtsPin: SealedRtsPin,
    /// A pin by which the other side lets the USART `T` send (low)
    CtsPin: SealedCtsPin,
    /// A pin that enables the driver of the line (high), for the USART `T`
    DePin: SealedDePin,
}

macro_rules! usarts {
    ($($name:ident $base:expr, $clock:expr, $reset:expr, $kernel:expr, $dma:expr, $etzpc:expr, tx $tx:tt rx $rx:tt rts $rts:tt cts $cts:tt;)*) => {$(
        impl SealedInstance for peripherals::$name {
            fn info() -> &'static Info {
                static INFO: Info = Info {
                    base: $base,
                    clock: $clock,
                    reset: $reset,
                    kernel: $kernel,
                    dma: $dma,
                    etzpc: $etzpc,
                    interrupt: Interrupt::$name,
                };
                &INFO
            }
            fn state() -> &'static State {
                static STATE: State = State::new();
                &STATE
            }
        }
        impl Instance for peripherals::$name {
            type Interrupt = typelevel::$name;
        }
        impl_pins!(TxPin: SealedTxPin, $name, $tx);
        impl_pins!(RxPin: SealedRxPin, $name, $rx);
        impl_pins!(RtsPin: SealedRtsPin, $name, $rts);
        impl_pins!(DePin: SealedDePin, $name, $rts);
        impl_pins!(CtsPin: SealedCtsPin, $name, $cts);
    )*};
}
// The pins, from reference/gen/pins.json. The DE of each one is on the pins of its RTS
usarts! {
    USART1 map::APB6, (rcc::APB6, 1 << 0), rcc::APB6_RST, rcc::mux::usart1, (41, 42), Some(16),
        tx[PA9 7, PB6 4, PB14 4, PC0 7]
        rx[PB0 4, PD13 7, PD14 7, PG6 4]
        rts[PA12 7, PC2 7]
        cts[PA7 7, PA11 7];
    USART2 map::APB6 + 0x1000, (rcc::APB6, 1 << 1), rcc::APB6_RST, rcc::mux::usart2, (43, 44), Some(17),
        tx[PA2 7, PD8 3, PF11 1, PF13 7, PH12 1]
        rx[PA3 7, PD15 1, PF4 3, PH8 3]
        rts[PA1 7, PD4 3]
        cts[PC5 7, PD3 3, PE11 2, PE15 3];
    USART3 map::APB1 + 0xF000, (rcc::APB1, 1 << 15), rcc::APB1_RST, rcc::mux::usart35, (45, 46), None,
        tx[PB10 7, PC10 7, PD8 7, PG11 7]
        rx[PB11 7, PB12 8, PD2 7, PG4 8]
        rts[PC9 7, PD12 7, PE3 8, PG8 8]
        cts[PC7 8, PC8 8, PD11 7, PG12 8, PH10 7];
    UART4 map::APB1 + 0x1_0000, (rcc::APB1, 1 << 16), rcc::APB1_RST, rcc::mux::uart4, (63, 64), None,
        tx[PA9 8, PA13 8, PD1 8, PD6 8, PF12 8, PG11 8, PH13 8]
        rx[PA15 8, PB1 7, PB2 8, PB8 8, PD8 8, PE5 8, PH14 8]
        rts[PA6 8, PA15 7, PE6 8]
        cts[PB0 8, PF7 8];
    UART5 map::APB1 + 0x1_1000, (rcc::APB1, 1 << 17), rcc::APB1_RST, rcc::mux::usart35, (65, 66), None,
        tx[PA0 8, PB9 11, PB13 11, PE7 8]
        rx[PB5 11, PB12 11, PC11 8, PF13 8]
        rts[PC4 8, PC8 11]
        cts[PC3 8, PC9 8];
    USART6 map::APB2 + 0x3000, (rcc::APB2, 1 << 13), rcc::APB2_RST, rcc::mux::usart6, (71, 72), None,
        tx[PC6 7, PF8 7, PG14 7]
        rx[PC7 7, PG9 7, PH11 7]
        rts[PE2 7, PF10 7, PG12 7]
        cts[PG13 7, PG15 7];
    UART7 map::APB1 + 0x1_8000, (rcc::APB1, 1 << 18), rcc::APB1_RST, rcc::mux::uart78, (79, 80), None,
        tx[PC12 8, PE8 7, PF7 7, PH2 8]
        rx[PB3 13, PD11 13, PE10 7, PF6 7]
        rts[PB12 7, PE4 7, PF10 8]
        cts[PB15 7, PF9 7, PG7 8, PG15 8];
    UART8 map::APB1 + 0x1_9000, (rcc::APB1, 1 << 19), rcc::APB1_RST, rcc::mux::uart78, (81, 82), None,
        tx[PE1 8, PE4 8]
        rx[PE0 8, PF9 8]
        rts[PE12 8, PE14 8]
        cts[PD14 8, PG10 8];
}

/// The divider of the baud rate
fn divider(clock: u32, baudrate: u32) -> Result<u32, ConfigError> {
    if clock == 0 {
        return Err(ConfigError::Clock);
    }
    match (clock as u64 + baudrate as u64 / 2) / baudrate.max(1) as u64 {
        0..16 => Err(ConfigError::BaudrateTooHigh),
        divider @ 16..=0xFFFF => Ok(divider as u32),
        _ => Err(ConfigError::BaudrateTooLow),
    }
}

/// Pins as the USART wants them
fn setup_rx(pin: &impl crate::gpio::Pin, af: u8, pull: Pull) {
    pin.set_as_af(af, OutputType::PushPull, Speed::Low, pull)
}
fn setup_tx(pin: &impl crate::gpio::Pin, af: u8) {
    pin.set_as_af(af, OutputType::PushPull, Speed::Medium, Pull::None)
}

//#region "By DMA, and blocking"

/// The interrupt of the [Uart]: the line idle after a message, and the last character sent
pub struct InterruptHandler<T: Instance>(PhantomData<T>);
impl<T: Instance> typelevel::Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        let (info, state) = (T::info(), T::state());
        let cr1 = info.reg(CR1);
        let flags = info.reg(ISR).read();
        info.reg(ICR).write(flags & (ERRORS | IDLE));
        state.errors.fetch_or((flags & ERRORS) as u8, Ordering::Relaxed);
        if flags & IDLE != 0 {
            dma::wake(state.rx_stream.load(Ordering::Relaxed));
        }
        if flags & TC != 0 && cr1.any(TC) {
            // On a single wire the receiver was off: the answer may start in a few bit times
            cr1.modify(
                TC,
                if state.single_wire.load(Ordering::Relaxed) {
                    RE
                } else {
                    0
                },
            );
            state.tx_waker.wake();
        }
    }
}

/// Both directions
pub struct Uart<'d, M: Mode> {
    tx: UartTx<'d, M>,
    rx: UartRx<'d, M>,
}
/// The transmitter
pub struct UartTx<'d, M: Mode> {
    info: &'static Info,
    state: &'static State,
    pin: Peri<'d, AnyPin>,
    /// CTS, or DE
    flow: Option<Peri<'d, AnyPin>>,
    dma: Option<TxDma<'d>>,
    /// Not borrowed from a [Uart]: what it uses is released when it is dropped
    owned: bool,
    _mode: PhantomData<M>,
}
struct TxDma<'d> {
    channel: Peri<'d, dma::AnyChannel>,
    buffer: &'d mut [u8],
}
/// The receiver
pub struct UartRx<'d, M: Mode> {
    info: &'static Info,
    state: &'static State,
    /// None on a single wire
    pin: Option<Peri<'d, AnyPin>>,
    /// RTS
    flow: Option<Peri<'d, AnyPin>>,
    /// None in the blocking mode
    ring: Option<dma::RingReceiver<'d>>,
    owned: bool,
    _mode: PhantomData<M>,
}

/// What the constructors of the async mode pass on
struct AsyncParts<'d> {
    tx: Option<(Peri<'d, AnyPin>, TxDma<'d>)>,
    rx: Option<RxParts<'d>>,
    flow: Flow<'d>,
}
/// The pins of the flow control, and what they are
#[derive(Default)]
struct Flow<'d> {
    /// CTS, or DE
    tx: Option<Peri<'d, AnyPin>>,
    /// RTS
    rx: Option<Peri<'d, AnyPin>>,
    /// Their bits in CR3
    mode: u32,
}
impl<'d> Flow<'d> {
    fn rts<T: Instance>(mut self, pin: Peri<'d, impl RtsPin<T>>) -> Self {
        pin.set_as_af(pin.af(), OutputType::PushPull, Speed::Medium, Pull::None);
        self.rx = Some(pin.into());
        self.mode |= RTSE;
        self
    }
    fn cts<T: Instance>(mut self, pin: Peri<'d, impl CtsPin<T>>, pull: Pull) -> Self {
        pin.set_as_af(pin.af(), OutputType::PushPull, Speed::Low, pull);
        self.tx = Some(pin.into());
        self.mode |= CTSE;
        self
    }
    fn de<T: Instance>(mut self, pin: Peri<'d, impl DePin<T>>) -> Self {
        pin.set_as_af(pin.af(), OutputType::PushPull, Speed::Medium, Pull::None);
        self.tx = Some(pin.into());
        self.mode |= DEM;
        self
    }
}
/// The reception, not started yet
struct RxParts<'d> {
    /// None on a single wire
    pin: Option<Peri<'d, AnyPin>>,
    channel: Peri<'d, dma::AnyChannel>,
    buffer: &'d mut [u8],
}
/// The halves asked for
type Halves<'d> = (Option<UartTx<'d, Async>>, Option<UartRx<'d, Async>>);

/// Starts an instance in either mode, with these bits of CR1 and CR3. `start_dma` runs before it is enabled
fn start(
    info: &'static Info,
    state: &'static State,
    config: &Config,
    (cr1, cr3): (u32, u32),
    start_dma: impl FnOnce() -> Result<(), ConfigError>,
) -> Result<(), ConfigError> {
    let format = info.format(config)?;
    info.start_clock();
    info.reg(BRR).write(format.divider);
    info.reg(CR2).write(format.cr2);
    info.reg(CR3).write(cr3 | format.cr3);
    let cr1 = cr1 | format.cr1;
    let halves = (cr1 & TE != 0) as u8 + (cr1 & RE != 0) as u8;
    state.reset(halves, cr3 & HDSEL != 0);
    state.mask.store(format.mask, Ordering::Relaxed);
    start_dma()?;
    info.reg(CR1).write(FIFOEN | format.cr1);
    info.reg(CR1).write(FIFOEN | UE | cr1);
    info.reg(ICR).write(ERRORS | IDLE | TC);
    Ok(())
}

/// Starts an instance in the async mode, whose interrupts are bound (the signatures of the constructors
/// prove it)
fn start_async<'d>(
    info: &'static Info,
    state: &'static State,
    parts: AsyncParts<'d>,
    config: &Config,
    mode: u32,
) -> Result<Halves<'d>, ConfigError> {
    let AsyncParts { tx, rx, flow } = parts;
    let mode = mode | flow.mode;
    if let Some((_, dma)) = &tx
        && (dma.buffer.is_empty() || !dma::is_reachable(dma.buffer))
    {
        return Err(ConfigError::Buffer);
    }
    if let Some(rx) = &rx
        && (!rx.buffer.len().is_power_of_two() || !dma::is_reachable(rx.buffer))
    {
        return Err(ConfigError::Buffer);
    }
    let cr1 = if tx.is_some() { TE } else { 0 } | if rx.is_some() { RE | IDLE } else { 0 };
    let cr3 = mode | if tx.is_some() { DMAT } else { 0 } | if rx.is_some() { DMAR } else { 0 };
    let mut receiver = None;
    start(info, state, config, (cr1, cr3), || {
        if let Some(number) = info.etzpc {
            dma::open_peripheral(number);
        }
        if let Some(RxParts { pin, channel, buffer }) = rx {
            // SAFETY: the interrupt of the stream is bound and enabled, and this is the data register of
            // the peripheral of the request
            let ring = unsafe { dma::RingReceiver::new(channel, info.dma.0, info.base + RDR, buffer) }
                .map_err(|_| ConfigError::Buffer)?;
            state.rx_stream.store(ring.id(), Ordering::Relaxed);
            receiver = Some(UartRx {
                info,
                state,
                pin,
                flow: flow.rx,
                ring: Some(ring),
                owned: true,
                _mode: PhantomData,
            });
        }
        Ok(())
    })?;
    info.interrupt.unpend();
    // SAFETY: its handler is bound
    unsafe { info.interrupt.enable() };
    let transmitter = tx.map(|(pin, dma)| UartTx {
        info,
        state,
        pin,
        flow: flow.tx,
        dma: Some(dma),
        owned: true,
        _mode: PhantomData,
    });
    Ok((transmitter, receiver))
}

/// Enables the interrupts of both streams
///
/// # Safety
/// They are bound
unsafe fn enable_dma<Tx: dma::ChannelInstance, Rx: dma::ChannelInstance>() {
    // SAFETY: as documented
    unsafe {
        dma::enable_interrupt::<Tx>();
        dma::enable_interrupt::<Rx>();
    }
}

impl<'d> Uart<'d, Async> {
    /// Two wires, by DMA. The buffers: of [dma_buffer!](crate::dma_buffer), the one of the reception of a
    /// power of two bytes
    #[allow(clippy::too_many_arguments)]
    pub fn new<T: Instance, D1: dma::ChannelInstance, D2: dma::ChannelInstance>(
        peri: Peri<'d, T>,
        tx: Peri<'d, impl TxPin<T>>,
        rx: Peri<'d, impl RxPin<T>>,
        tx_dma: Peri<'d, D1>,
        rx_dma: Peri<'d, D2>,
        _irq: impl Binding<T::Interrupt, InterruptHandler<T>>
        + Binding<D1::Interrupt, dma::InterruptHandler<D1>>
        + Binding<D2::Interrupt, dma::InterruptHandler<D2>>
        + 'd,
        tx_buffer: &'d mut [u8],
        rx_buffer: &'d mut [u8],
        config: Config,
    ) -> Result<Self, ConfigError> {
        T::info().format(&config)?;
        setup_tx(&*tx, tx.af());
        setup_rx(&*rx, rx.af(), config.rx_pull);
        // SAFETY: bound (proved by the binding)
        unsafe { enable_dma::<D1, D2>() };
        Self::new_inner(
            peri,
            tx.into(),
            Some(rx.into()),
            Flow::default(),
            tx_dma.into(),
            rx_dma.into(),
            tx_buffer,
            rx_buffer,
            config,
            0,
        )
    }

    /// As [Self::new], with the hardware flow control
    #[allow(clippy::too_many_arguments)]
    pub fn new_with_rtscts<T: Instance, D1: dma::ChannelInstance, D2: dma::ChannelInstance>(
        peri: Peri<'d, T>,
        tx: Peri<'d, impl TxPin<T>>,
        rx: Peri<'d, impl RxPin<T>>,
        rts: Peri<'d, impl RtsPin<T>>,
        cts: Peri<'d, impl CtsPin<T>>,
        tx_dma: Peri<'d, D1>,
        rx_dma: Peri<'d, D2>,
        _irq: impl Binding<T::Interrupt, InterruptHandler<T>>
        + Binding<D1::Interrupt, dma::InterruptHandler<D1>>
        + Binding<D2::Interrupt, dma::InterruptHandler<D2>>
        + 'd,
        tx_buffer: &'d mut [u8],
        rx_buffer: &'d mut [u8],
        config: Config,
    ) -> Result<Self, ConfigError> {
        T::info().format(&config)?;
        setup_tx(&*tx, tx.af());
        setup_rx(&*rx, rx.af(), config.rx_pull);
        // SAFETY: bound (proved by the binding)
        unsafe { enable_dma::<D1, D2>() };
        Self::new_inner(
            peri,
            tx.into(),
            Some(rx.into()),
            Flow::default().rts(rts).cts(cts, config.cts_pull),
            tx_dma.into(),
            rx_dma.into(),
            tx_buffer,
            rx_buffer,
            config,
            0,
        )
    }

    /// As [Self::new], with a pin that enables the driver of the line (RS-485)
    #[allow(clippy::too_many_arguments)]
    pub fn new_with_de<T: Instance, D1: dma::ChannelInstance, D2: dma::ChannelInstance>(
        peri: Peri<'d, T>,
        tx: Peri<'d, impl TxPin<T>>,
        rx: Peri<'d, impl RxPin<T>>,
        de: Peri<'d, impl DePin<T>>,
        tx_dma: Peri<'d, D1>,
        rx_dma: Peri<'d, D2>,
        _irq: impl Binding<T::Interrupt, InterruptHandler<T>>
        + Binding<D1::Interrupt, dma::InterruptHandler<D1>>
        + Binding<D2::Interrupt, dma::InterruptHandler<D2>>
        + 'd,
        tx_buffer: &'d mut [u8],
        rx_buffer: &'d mut [u8],
        config: Config,
    ) -> Result<Self, ConfigError> {
        T::info().format(&config)?;
        setup_tx(&*tx, tx.af());
        setup_rx(&*rx, rx.af(), config.rx_pull);
        // SAFETY: bound (proved by the binding)
        unsafe { enable_dma::<D1, D2>() };
        Self::new_inner(
            peri,
            tx.into(),
            Some(rx.into()),
            Flow::default().de(de),
            tx_dma.into(),
            rx_dma.into(),
            tx_buffer,
            rx_buffer,
            config,
            0,
        )
    }

    /// Both directions on the TX pin, open drain with its pull-up (the TMC2209), by DMA. What is sent is
    /// not received
    #[allow(clippy::too_many_arguments)]
    pub fn new_half_duplex<T: Instance, D1: dma::ChannelInstance, D2: dma::ChannelInstance>(
        peri: Peri<'d, T>,
        tx: Peri<'d, impl TxPin<T>>,
        tx_dma: Peri<'d, D1>,
        rx_dma: Peri<'d, D2>,
        _irq: impl Binding<T::Interrupt, InterruptHandler<T>>
        + Binding<D1::Interrupt, dma::InterruptHandler<D1>>
        + Binding<D2::Interrupt, dma::InterruptHandler<D2>>
        + 'd,
        tx_buffer: &'d mut [u8],
        rx_buffer: &'d mut [u8],
        config: Config,
    ) -> Result<Self, ConfigError> {
        T::info().format(&config)?;
        tx.set_as_af(tx.af(), OutputType::OpenDrain, Speed::Medium, Pull::Up);
        // SAFETY: bound (proved by the binding)
        unsafe { enable_dma::<D1, D2>() };
        Self::new_inner(
            peri,
            tx.into(),
            None,
            Flow::default(),
            tx_dma.into(),
            rx_dma.into(),
            tx_buffer,
            rx_buffer,
            config,
            HDSEL,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn new_inner<T: Instance>(
        _peri: Peri<'d, T>,
        tx: Peri<'d, AnyPin>,
        rx: Option<Peri<'d, AnyPin>>,
        flow: Flow<'d>,
        tx_dma: Peri<'d, dma::AnyChannel>,
        rx_dma: Peri<'d, dma::AnyChannel>,
        tx_buffer: &'d mut [u8],
        rx_buffer: &'d mut [u8],
        config: Config,
        mode: u32,
    ) -> Result<Self, ConfigError> {
        let parts = AsyncParts {
            tx: Some((
                tx,
                TxDma {
                    channel: tx_dma,
                    buffer: tx_buffer,
                },
            )),
            rx: Some(RxParts {
                pin: rx,
                channel: rx_dma,
                buffer: rx_buffer,
            }),
            flow,
        };
        match start_async(T::info(), T::state(), parts, &config, mode)? {
            (Some(tx), Some(rx)) => Ok(Self { tx, rx }),
            // Not reached: both were given
            _ => Err(ConfigError::Buffer),
        }
    }

    /// Fills `buffer`. See [UartRx::read]
    pub async fn read(&mut self, buffer: &mut [u8]) -> Result<(), Error> {
        self.rx.read(buffer).await
    }
    /// A message. See [UartRx::read_until_idle]
    pub async fn read_until_idle(&mut self, buffer: &mut [u8]) -> Result<usize, Error> {
        self.rx.read_until_idle(buffer).await
    }
    /// Sends it all. See [UartTx::write]
    pub async fn write(&mut self, buffer: &[u8]) -> Result<(), Error> {
        self.tx.write(buffer).await
    }
    /// Waits until the last bit is on the line
    pub async fn flush(&mut self) -> Result<(), Error> {
        self.tx.flush().await
    }
}

impl<'d> Uart<'d, Blocking> {
    /// Two wires, without interrupts nor DMA. Only the FIFO (16 characters) holds what comes between two reads
    pub fn new_blocking<T: Instance>(
        peri: Peri<'d, T>,
        tx: Peri<'d, impl TxPin<T>>,
        rx: Peri<'d, impl RxPin<T>>,
        config: Config,
    ) -> Result<Self, ConfigError> {
        T::info().format(&config)?;
        let flow = Flow::default();
        setup_tx(&*tx, tx.af());
        setup_rx(&*rx, rx.af(), config.rx_pull);
        Self::new_blocking_inner(peri, tx.into(), Some(rx.into()), flow, config, 0)
    }
    /// As [Self::new_blocking], with the hardware flow control: nothing is lost between two reads
    pub fn new_blocking_with_rtscts<T: Instance>(
        peri: Peri<'d, T>,
        tx: Peri<'d, impl TxPin<T>>,
        rx: Peri<'d, impl RxPin<T>>,
        rts: Peri<'d, impl RtsPin<T>>,
        cts: Peri<'d, impl CtsPin<T>>,
        config: Config,
    ) -> Result<Self, ConfigError> {
        T::info().format(&config)?;
        let flow = Flow::default().rts(rts).cts(cts, config.cts_pull);
        setup_tx(&*tx, tx.af());
        setup_rx(&*rx, rx.af(), config.rx_pull);
        Self::new_blocking_inner(peri, tx.into(), Some(rx.into()), flow, config, 0)
    }
    /// As [Self::new_blocking], with a pin that enables the driver of the line (RS-485)
    pub fn new_blocking_with_de<T: Instance>(
        peri: Peri<'d, T>,
        tx: Peri<'d, impl TxPin<T>>,
        rx: Peri<'d, impl RxPin<T>>,
        de: Peri<'d, impl DePin<T>>,
        config: Config,
    ) -> Result<Self, ConfigError> {
        T::info().format(&config)?;
        let flow = Flow::default().de(de);
        setup_tx(&*tx, tx.af());
        setup_rx(&*rx, rx.af(), config.rx_pull);
        Self::new_blocking_inner(peri, tx.into(), Some(rx.into()), flow, config, 0)
    }
    /// Both directions on the TX pin, open drain with its pull-up. What is sent is not received
    pub fn new_blocking_half_duplex<T: Instance>(
        peri: Peri<'d, T>,
        tx: Peri<'d, impl TxPin<T>>,
        config: Config,
    ) -> Result<Self, ConfigError> {
        T::info().format(&config)?;
        tx.set_as_af(tx.af(), OutputType::OpenDrain, Speed::Medium, Pull::Up);
        Self::new_blocking_inner(peri, tx.into(), None, Flow::default(), config, HDSEL)
    }
    fn new_blocking_inner<T: Instance>(
        _peri: Peri<'d, T>,
        tx: Peri<'d, AnyPin>,
        rx: Option<Peri<'d, AnyPin>>,
        flow: Flow<'d>,
        config: Config,
        mode: u32,
    ) -> Result<Self, ConfigError> {
        let (info, state) = (T::info(), T::state());
        start(info, state, &config, (TE | RE, mode | flow.mode), || Ok(()))?;
        Ok(Self {
            tx: UartTx {
                info,
                state,
                pin: tx,
                flow: flow.tx,
                dma: None,
                owned: true,
                _mode: PhantomData,
            },
            rx: UartRx {
                info,
                state,
                pin: rx,
                flow: flow.rx,
                ring: None,
                owned: true,
                _mode: PhantomData,
            },
        })
    }
}

impl<'d, M: Mode> Uart<'d, M> {
    /// Fills `buffer`
    pub fn blocking_read(&mut self, buffer: &mut [u8]) -> Result<(), Error> {
        self.rx.blocking_read(buffer)
    }
    /// Sends it all: the last characters are in the FIFO when it returns (see [Self::blocking_flush])
    pub fn blocking_write(&mut self, buffer: &[u8]) -> Result<(), Error> {
        self.tx.blocking_write(buffer)
    }
    /// Waits until the last bit is on the line
    pub fn blocking_flush(&mut self) -> Result<(), Error> {
        self.tx.blocking_flush()
    }

    /// Whether there is something to read
    pub fn read_ready(&mut self) -> Result<bool, Error> {
        self.rx.read_ready()
    }
    /// As [Self::blocking_read], with the 9 bits of [DataBits::DataBits9]. See [UartRx::blocking_read_words]
    pub fn blocking_read_words(&mut self, buffer: &mut [u16]) -> Result<(), Error> {
        self.rx.blocking_read_words(buffer)
    }
    /// As [Self::blocking_write], with the 9 bits of [DataBits::DataBits9]
    pub fn blocking_write_words(&mut self, buffer: &[u16]) -> Result<(), Error> {
        self.tx.blocking_write_words(buffer)
    }

    /// Splits it in transmitter and receiver
    pub fn split(self) -> (UartTx<'d, M>, UartRx<'d, M>) {
        (self.tx, self.rx)
    }
    /// Splits it in transmitter and receiver for a while
    pub fn split_ref(&mut self) -> (UartTx<'_, M>, UartRx<'_, M>) {
        (self.tx.reborrow(), self.rx.reborrow())
    }

    /// Changes the configuration. What is being sent or received is lost
    pub fn set_config(&mut self, config: &Config) -> Result<(), ConfigError> {
        self.rx.set_config(config)
    }
    /// Changes the baud rate. What is being sent or received is lost
    pub fn set_baudrate(&mut self, baudrate: u32) -> Result<(), ConfigError> {
        self.tx.set_baudrate(baudrate)
    }
    /// Sends a break: the line low for a character
    pub fn send_break(&mut self) {
        self.tx.send_break()
    }
    /// Whether it is sending
    pub fn busy(&self) -> bool {
        self.tx.busy()
    }

    /// Loops the transmitter back to the receiver inside of the MCU, for a test: nothing connected
    #[doc(hidden)]
    pub fn loop_back(&mut self) {
        let (cr1, cr3) = (self.tx.info.reg(CR1), self.tx.info.reg(CR3));
        cr1.clear(UE);
        cr3.set(HDSEL);
        cr1.set(UE);
    }
}

impl<'d> UartTx<'d, Async> {
    /// Only the transmitter, by DMA. The buffer: of [dma_buffer!](crate::dma_buffer)
    #[allow(clippy::too_many_arguments)]
    pub fn new<T: Instance, D: dma::ChannelInstance>(
        _peri: Peri<'d, T>,
        tx: Peri<'d, impl TxPin<T>>,
        tx_dma: Peri<'d, D>,
        _irq: impl Binding<T::Interrupt, InterruptHandler<T>> + Binding<D::Interrupt, dma::InterruptHandler<D>> + 'd,
        tx_buffer: &'d mut [u8],
        config: Config,
    ) -> Result<Self, ConfigError> {
        T::info().format(&config)?;
        setup_tx(&*tx, tx.af());
        // SAFETY: bound (proved by the binding)
        unsafe { dma::enable_interrupt::<D>() };
        let dma = TxDma {
            channel: tx_dma.into(),
            buffer: tx_buffer,
        };
        let parts = AsyncParts {
            tx: Some((tx.into(), dma)),
            rx: None,
            flow: Flow::default(),
        };
        start_async(T::info(), T::state(), parts, &config, 0)?
            .0
            .ok_or(ConfigError::Buffer)
    }
    /// As [Self::new], sending only while the CTS is low
    #[allow(clippy::too_many_arguments)]
    pub fn new_with_cts<T: Instance, D: dma::ChannelInstance>(
        _peri: Peri<'d, T>,
        tx: Peri<'d, impl TxPin<T>>,
        cts: Peri<'d, impl CtsPin<T>>,
        tx_dma: Peri<'d, D>,
        _irq: impl Binding<T::Interrupt, InterruptHandler<T>> + Binding<D::Interrupt, dma::InterruptHandler<D>> + 'd,
        tx_buffer: &'d mut [u8],
        config: Config,
    ) -> Result<Self, ConfigError> {
        T::info().format(&config)?;
        setup_tx(&*tx, tx.af());
        // SAFETY: bound (proved by the binding)
        unsafe { dma::enable_interrupt::<D>() };
        let dma = TxDma {
            channel: tx_dma.into(),
            buffer: tx_buffer,
        };
        let parts = AsyncParts {
            tx: Some((tx.into(), dma)),
            rx: None,
            flow: Flow::default().cts(cts, config.cts_pull),
        };
        start_async(T::info(), T::state(), parts, &config, 0)?
            .0
            .ok_or(ConfigError::Buffer)
    }

    /// Sends it all: ready when the DMA has given it to the USART (see [Self::flush])
    pub async fn write(&mut self, buffer: &[u8]) -> Result<(), Error> {
        let info = self.info;
        let single_wire = self.state.single_wire.load(Ordering::Relaxed);
        let Some(dma) = &mut self.dma else {
            return Err(Error::Dma);
        };
        for chunk in buffer.chunks(dma.buffer.len()) {
            if single_wire {
                critical_section::with(|_| info.reg(CR1).clear(RE));
            }
            let part = &mut dma.buffer[..chunk.len()];
            part.copy_from_slice(chunk);
            info.reg(ICR).write(TC);
            // SAFETY: as in the constructor
            let transfer =
                unsafe { dma::Transfer::new_write(dma.channel.reborrow(), info.dma.1, part, info.base + TDR) }
                    .map_err(|_| Error::Dma)?;
            if single_wire {
                // The interrupt of the last bit turns the receiver on again, however late this task is
                critical_section::with(|_| info.reg(CR1).set(TC));
            }
            transfer.await.map_err(|_| Error::Dma)?;
        }
        if single_wire && !buffer.is_empty() {
            // The receiver is on again at the end of the last bit, by the interrupt
            self.flush().await?;
        }
        Ok(())
    }
    /// Waits until the last bit is on the line
    pub async fn flush(&mut self) -> Result<(), Error> {
        flush(self.info, self.state).await
    }
}

/// Waits for the last bit, by the interrupt. On a single wire the receiver is on then
async fn flush(info: &Info, state: &State) -> Result<(), Error> {
    let receiver = if state.single_wire.load(Ordering::Relaxed) {
        RE
    } else {
        0
    };
    poll_fn(|cx| {
        state.tx_waker.register(cx.waker());
        critical_section::with(|_| {
            let cr1 = info.reg(CR1);
            if info.reg(ISR).any(TC) {
                cr1.modify(TC, receiver);
                return Poll::Ready(Ok(()));
            }
            cr1.set(TC);
            Poll::Pending
        })
    })
    .await
}

impl<'d> UartTx<'d, Blocking> {
    /// Only the transmitter, without interrupts nor DMA
    pub fn new_blocking<T: Instance>(
        _peri: Peri<'d, T>,
        tx: Peri<'d, impl TxPin<T>>,
        config: Config,
    ) -> Result<Self, ConfigError> {
        let (info, state) = (T::info(), T::state());
        info.format(&config)?;
        let flow = Flow::default();
        setup_tx(&*tx, tx.af());
        start(info, state, &config, (TE, flow.mode), || Ok(()))?;
        Ok(Self {
            info,
            state,
            pin: tx.into(),
            flow: flow.tx,
            dma: None,
            owned: true,
            _mode: PhantomData,
        })
    }
    /// As [Self::new_blocking], sending only while the CTS is low
    pub fn new_blocking_with_cts<T: Instance>(
        _peri: Peri<'d, T>,
        tx: Peri<'d, impl TxPin<T>>,
        cts: Peri<'d, impl CtsPin<T>>,
        config: Config,
    ) -> Result<Self, ConfigError> {
        let (info, state) = (T::info(), T::state());
        info.format(&config)?;
        let flow = Flow::default().cts(cts, config.cts_pull);
        setup_tx(&*tx, tx.af());
        start(info, state, &config, (TE, flow.mode), || Ok(()))?;
        Ok(Self {
            info,
            state,
            pin: tx.into(),
            flow: flow.tx,
            dma: None,
            owned: true,
            _mode: PhantomData,
        })
    }
}

impl<M: Mode> UartTx<'_, M> {
    fn reborrow(&mut self) -> UartTx<'_, M> {
        UartTx {
            info: self.info,
            state: self.state,
            pin: self.pin.reborrow(),
            flow: self.flow.as_mut().map(|pin| pin.reborrow()),
            dma: self.dma.as_mut().map(|dma| TxDma {
                channel: dma.channel.reborrow(),
                buffer: dma.buffer,
            }),
            owned: false,
            _mode: PhantomData,
        }
    }

    /// Sends it all: the last characters are in the FIFO when it returns (see [Self::blocking_flush])
    pub fn blocking_write(&mut self, buffer: &[u8]) -> Result<(), Error> {
        self.blocking_send(buffer.iter().map(|byte| *byte as u32))
    }
    /// As [Self::blocking_write], with the 9 bits of [DataBits::DataBits9]
    pub fn blocking_write_words(&mut self, buffer: &[u16]) -> Result<(), Error> {
        self.blocking_send(buffer.iter().map(|word| *word as u32 & 0x1FF))
    }
    fn blocking_send(&mut self, words: impl ExactSizeIterator<Item = u32>) -> Result<(), Error> {
        if words.len() == 0 {
            return Ok(());
        }
        let single_wire = self.state.single_wire.load(Ordering::Relaxed);
        if single_wire {
            critical_section::with(|_| self.info.reg(CR1).clear(RE));
        }
        for word in words {
            while !self.info.reg(ISR).any(TXE) {}
            self.info.reg(TDR).write(word);
        }
        if single_wire { self.blocking_flush() } else { Ok(()) }
    }
    /// Waits until the last bit is on the line
    pub fn blocking_flush(&mut self) -> Result<(), Error> {
        while !self.info.reg(ISR).any(TC) {}
        if self.state.single_wire.load(Ordering::Relaxed) {
            critical_section::with(|_| self.info.reg(CR1).set(RE));
        }
        Ok(())
    }
    /// Whether it is sending
    pub fn busy(&self) -> bool {
        !self.info.reg(ISR).any(TC)
    }
    /// Sends a break: the line low for a character
    pub fn send_break(&mut self) {
        self.info.reg(RQR).write(1 << 1);
    }
    /// Changes the baud rate, which is also that of the receiver. What is being sent or received is lost
    pub fn set_baudrate(&mut self, baudrate: u32) -> Result<(), ConfigError> {
        self.info.set_baudrate(baudrate)
    }
    /// Changes the configuration, which is also that of the receiver. What is being sent or received is lost
    pub fn set_config(&mut self, config: &Config) -> Result<(), ConfigError> {
        self.info.set_format(self.state, config)
    }
}

impl<M: Mode> Drop for UartTx<'_, M> {
    fn drop(&mut self) {
        if !self.owned {
            return;
        }
        critical_section::with(|_| self.info.reg(CR1).clear(TE | TC));
        self.pin.set_as_analog();
        if let Some(pin) = &self.flow {
            pin.set_as_analog();
        }
        if self.state.release() {
            self.info.stop();
        }
    }
}

impl<'d> UartRx<'d, Async> {
    /// Only the receiver, by DMA. The buffer: of [dma_buffer!](crate::dma_buffer), of a power of two bytes
    #[allow(clippy::too_many_arguments)]
    pub fn new<T: Instance, D: dma::ChannelInstance>(
        _peri: Peri<'d, T>,
        rx: Peri<'d, impl RxPin<T>>,
        rx_dma: Peri<'d, D>,
        _irq: impl Binding<T::Interrupt, InterruptHandler<T>> + Binding<D::Interrupt, dma::InterruptHandler<D>> + 'd,
        rx_buffer: &'d mut [u8],
        config: Config,
    ) -> Result<Self, ConfigError> {
        T::info().format(&config)?;
        setup_rx(&*rx, rx.af(), config.rx_pull);
        // SAFETY: bound (proved by the binding)
        unsafe { dma::enable_interrupt::<D>() };
        let parts = AsyncParts {
            tx: None,
            rx: Some(RxParts {
                pin: Some(rx.into()),
                channel: rx_dma.into(),
                buffer: rx_buffer,
            }),
            flow: Flow::default(),
        };
        start_async(T::info(), T::state(), parts, &config, 0)?
            .1
            .ok_or(ConfigError::Buffer)
    }
    /// As [Self::new], asking the other side to wait (RTS) while the FIFO is full: only while the DMA is late
    #[allow(clippy::too_many_arguments)]
    pub fn new_with_rts<T: Instance, D: dma::ChannelInstance>(
        _peri: Peri<'d, T>,
        rx: Peri<'d, impl RxPin<T>>,
        rts: Peri<'d, impl RtsPin<T>>,
        rx_dma: Peri<'d, D>,
        _irq: impl Binding<T::Interrupt, InterruptHandler<T>> + Binding<D::Interrupt, dma::InterruptHandler<D>> + 'd,
        rx_buffer: &'d mut [u8],
        config: Config,
    ) -> Result<Self, ConfigError> {
        T::info().format(&config)?;
        setup_rx(&*rx, rx.af(), config.rx_pull);
        // SAFETY: bound (proved by the binding)
        unsafe { dma::enable_interrupt::<D>() };
        let parts = AsyncParts {
            tx: None,
            rx: Some(RxParts {
                pin: Some(rx.into()),
                channel: rx_dma.into(),
                buffer: rx_buffer,
            }),
            flow: Flow::default().rts(rts),
        };
        start_async(T::info(), T::state(), parts, &config, 0)?
            .1
            .ok_or(ConfigError::Buffer)
    }

    /// Whatever has been received, at least a byte
    async fn read_some(&mut self, buffer: &mut [u8]) -> Result<usize, Error> {
        if buffer.is_empty() {
            return Ok(0);
        }
        poll_fn(|cx| {
            if let Some(ring) = &self.ring {
                ring.register(cx.waker());
            }
            match self.try_read(buffer) {
                Ok(0) => Poll::Pending,
                result => Poll::Ready(result),
            }
        })
        .await
    }
    /// Fills `buffer`. An error is told after what was received before it has been read. Dropped before
    /// its end, what it had taken is lost: [RingBufferedUartRx] never loses it
    pub async fn read(&mut self, buffer: &mut [u8]) -> Result<(), Error> {
        let mut n = 0;
        while n < buffer.len() {
            n += self.read_some(&mut buffer[n..]).await?;
        }
        Ok(())
    }
    /// A message: from its first byte until the line stays idle for two characters, or `buffer` is full
    pub async fn read_until_idle(&mut self, buffer: &mut [u8]) -> Result<usize, Error> {
        let mut n = self.read_some(buffer).await?;
        let idle = self.info.character() * 2;
        while n < buffer.len() {
            // Without an error of the line: it is for the next read
            match embassy_time::with_timeout(idle, self.wait_ready()).await {
                Err(_) if self.info.reg(ISR).any(BUSY) => {}
                // Also what came with the timeout
                result => match self.ring.as_mut().map_or(Ok(0), |ring| ring.read(&mut buffer[n..])) {
                    Ok(0) if result.is_err() => break,
                    Ok(more) => {
                        self.state.trim(&mut buffer[n..n + more]);
                        n += more
                    }
                    Err(dma::Overrun) => return Err(Error::Overrun),
                },
            }
        }
        Ok(n)
    }
    /// Waits for something to read
    async fn wait_ready(&self) {
        poll_fn(|cx| match &self.ring {
            Some(ring) => {
                ring.register(cx.waker());
                if ring.is_ready() {
                    Poll::Ready(())
                } else {
                    Poll::Pending
                }
            }
            None => Poll::Ready(()),
        })
        .await
    }

    /// The same reception, as a stream of bytes. It already goes to a circular buffer, that of the
    /// constructor: there is no other to give
    pub fn into_ring_buffered(self) -> RingBufferedUartRx<'d> {
        RingBufferedUartRx { rx: self }
    }
}

impl<'d> UartRx<'d, Blocking> {
    /// Only the receiver, without interrupts nor DMA. Only the FIFO (16 characters) holds what comes
    /// between two reads
    pub fn new_blocking<T: Instance>(
        _peri: Peri<'d, T>,
        rx: Peri<'d, impl RxPin<T>>,
        config: Config,
    ) -> Result<Self, ConfigError> {
        let (info, state) = (T::info(), T::state());
        info.format(&config)?;
        let flow = Flow::default();
        setup_rx(&*rx, rx.af(), config.rx_pull);
        start(info, state, &config, (RE, flow.mode), || Ok(()))?;
        Ok(Self {
            info,
            state,
            pin: Some(rx.into()),
            flow: flow.rx,
            ring: None,
            owned: true,
            _mode: PhantomData,
        })
    }
    /// As [Self::new_blocking], asking the other side to wait (RTS) while the FIFO is full
    pub fn new_blocking_with_rts<T: Instance>(
        _peri: Peri<'d, T>,
        rx: Peri<'d, impl RxPin<T>>,
        rts: Peri<'d, impl RtsPin<T>>,
        config: Config,
    ) -> Result<Self, ConfigError> {
        let (info, state) = (T::info(), T::state());
        info.format(&config)?;
        let flow = Flow::default().rts(rts);
        setup_rx(&*rx, rx.af(), config.rx_pull);
        start(info, state, &config, (RE, flow.mode), || Ok(()))?;
        Ok(Self {
            info,
            state,
            pin: Some(rx.into()),
            flow: flow.rx,
            ring: None,
            owned: true,
            _mode: PhantomData,
        })
    }
}

impl<M: Mode> UartRx<'_, M> {
    fn reborrow(&mut self) -> UartRx<'_, M> {
        UartRx {
            info: self.info,
            state: self.state,
            pin: self.pin.as_mut().map(|pin| pin.reborrow()),
            flow: self.flow.as_mut().map(|pin| pin.reborrow()),
            ring: self.ring.as_mut().map(|ring| ring.reborrow()),
            owned: false,
            _mode: PhantomData,
        }
    }

    /// A character, by polling. The one with a framing or parity error is lost, and it is told
    fn poll_word(&mut self) -> Result<Option<u32>, Error> {
        // These flags are of the character that is about to be read
        let isr = self.info.reg(ISR).read();
        if isr & RXNE == 0 {
            return take_error(self.info, self.state).map(|()| None);
        }
        let word = self.info.reg(RDR).read();
        if isr & (FE | PE) != 0 {
            self.info.reg(ICR).write(isr & (FE | PE | NE));
            return Err(if isr & FE != 0 { Error::Framing } else { Error::Parity });
        }
        Ok(Some(word))
    }
    /// What there is, or the error that came after it
    fn try_read(&mut self, buffer: &mut [u8]) -> Result<usize, Error> {
        let n = match &mut self.ring {
            Some(ring) => ring.read(buffer).map_err(|dma::Overrun| Error::Overrun)?,
            None => {
                let mut n = 0;
                while n < buffer.len() {
                    // The good ones before a wrong one, whose error is for the next time
                    if n > 0 && self.info.reg(ISR).any(FE | PE) {
                        break;
                    }
                    let Some(word) = self.poll_word()? else { break };
                    buffer[n] = word as u8;
                    n += 1;
                }
                n
            }
        };
        if n == 0 && !buffer.is_empty() {
            take_error(self.info, self.state)?;
        }
        self.state.trim(&mut buffer[..n]);
        Ok(n)
    }
    /// At least a byte
    fn blocking_read_some(&mut self, buffer: &mut [u8]) -> Result<usize, Error> {
        if buffer.is_empty() {
            return Ok(0);
        }
        loop {
            match self.try_read(buffer)? {
                0 => {}
                n => return Ok(n),
            }
        }
    }
    /// Fills `buffer`
    pub fn blocking_read(&mut self, buffer: &mut [u8]) -> Result<(), Error> {
        let mut n = 0;
        while n < buffer.len() {
            n += self.blocking_read_some(&mut buffer[n..])?;
        }
        Ok(())
    }
    /// Fills `buffer` with the 9 bits of [DataBits::DataBits9]. Only in the blocking mode: an [Error::Dma] in the other
    pub fn blocking_read_words(&mut self, buffer: &mut [u16]) -> Result<(), Error> {
        if self.ring.is_some() {
            return Err(Error::Dma);
        }
        for word in buffer {
            *word = loop {
                if let Some(word) = self.poll_word()? {
                    break word as u16 & 0x1FF;
                }
            };
        }
        Ok(())
    }
    /// Whether there is something to read
    pub fn read_ready(&mut self) -> Result<bool, Error> {
        let ready = match &self.ring {
            Some(ring) => ring.is_ready(),
            None => self.info.reg(ISR).any(RXNE),
        };
        if !ready {
            take_error(self.info, self.state)?;
        }
        Ok(ready)
    }
    /// Forgets what has been received and not read, and its errors
    pub fn clear(&mut self) {
        match &mut self.ring {
            Some(ring) => ring.clear(),
            None => {
                while self.info.reg(ISR).any(RXNE) {
                    self.info.reg(RDR).read();
                }
            }
        }
        let _ = take_error(self.info, self.state);
    }
    /// Changes the baud rate, which is also that of the transmitter. What is being sent or received is lost
    pub fn set_baudrate(&mut self, baudrate: u32) -> Result<(), ConfigError> {
        self.info.set_baudrate(baudrate)
    }
    /// Changes the configuration, which is also that of the transmitter. What is being sent or received
    /// is lost
    pub fn set_config(&mut self, config: &Config) -> Result<(), ConfigError> {
        self.info.set_format(self.state, config)?;
        if let Some(pin) = &self.pin {
            pin.set_pull(config.rx_pull);
        }
        Ok(())
    }
}

impl<M: Mode> Drop for UartRx<'_, M> {
    fn drop(&mut self) {
        if !self.owned {
            return;
        }
        critical_section::with(|_| self.info.reg(CR1).clear(RE | IDLE));
        // Its stream, before the USART
        self.ring = None;
        for pin in [&self.pin, &self.flow].into_iter().flatten() {
            pin.set_as_analog();
        }
        if self.state.release() {
            self.info.stop();
        }
    }
}

/// The receiver by DMA as a stream of bytes: nothing is lost between two reads, nor when one is dropped.
/// From [UartRx::into_ring_buffered]
pub struct RingBufferedUartRx<'d> {
    rx: UartRx<'d, Async>,
}
impl RingBufferedUartRx<'_> {
    /// Whatever has been received, at least a byte
    pub async fn read(&mut self, buffer: &mut [u8]) -> Result<usize, Error> {
        self.rx.read_some(buffer).await
    }
    /// Whatever has been received, at least a byte
    pub fn blocking_read(&mut self, buffer: &mut [u8]) -> Result<usize, Error> {
        self.rx.blocking_read_some(buffer)
    }
    /// Whether there is something to read
    pub fn read_ready(&mut self) -> Result<bool, Error> {
        self.rx.read_ready()
    }
    /// Forgets what has been received and not read, and its errors
    pub fn clear(&mut self) {
        self.rx.clear()
    }
    /// Changes the configuration, which is also that of the transmitter
    pub fn set_config(&mut self, config: &Config) -> Result<(), ConfigError> {
        self.rx.set_config(config)
    }
}

//#endregion

//#region "By interrupts"

/// The interrupt of the [BufferedUart]
pub struct BufferedInterruptHandler<T: Instance>(PhantomData<T>);
impl<T: Instance> typelevel::Handler<T::Interrupt> for BufferedInterruptHandler<T> {
    unsafe fn on_interrupt() {
        let (info, state) = (T::info(), T::state());
        let isr = info.reg(ISR);
        let errors = isr.read() & ERRORS;
        if errors != 0 {
            info.reg(ICR).write(errors);
            state.errors.fetch_or(errors as u8, Ordering::Relaxed);
        }
        // SAFETY: the only writer of the RX buffer and the only reader of the TX one
        let (mut rx, mut tx) = unsafe { (state.rx.writer(), state.tx.reader()) };
        let mut received = errors != 0;
        let mask = state.mask.load(Ordering::Relaxed);
        while isr.any(RXNE) {
            let byte = info.reg(RDR).read() as u8 & mask;
            if !rx.push_one(byte) {
                state.errors.fetch_or(ORE as u8, Ordering::Relaxed);
            }
            received = true;
        }
        if received {
            state.rx_waker.wake();
        }
        let cr1 = info.reg(CR1);
        let mut sent = false;
        if cr1.any(TXE) {
            while isr.any(TXE) {
                match tx.pop_one() {
                    Some(byte) => info.reg(TDR).write(byte as u32),
                    None => {
                        cr1.clear(TXE);
                        break;
                    }
                }
                sent = true;
            }
        }
        if cr1.any(TC) && isr.any(TC) {
            cr1.clear(TC);
            sent = true;
        }
        if sent {
            state.tx_waker.wake();
        }
    }
}

/// Both directions, with ring buffers that the interrupt fills and drains
pub struct BufferedUart<'d> {
    tx: BufferedUartTx<'d>,
    rx: BufferedUartRx<'d>,
}
/// The transmitter of a [BufferedUart]
pub struct BufferedUartTx<'d> {
    info: &'static Info,
    state: &'static State,
    pin: Peri<'d, AnyPin>,
    /// CTS or DE in the transmitter, RTS in the receiver
    flow: Option<Peri<'d, AnyPin>>,
    owned: bool,
}
/// The receiver of a [BufferedUart]
pub struct BufferedUartRx<'d> {
    info: &'static Info,
    state: &'static State,
    pin: Peri<'d, AnyPin>,
    /// CTS or DE in the transmitter, RTS in the receiver
    flow: Option<Peri<'d, AnyPin>>,
    owned: bool,
}

impl<'d> BufferedUart<'d> {
    /// Two wires, with these buffers, of any memory
    #[allow(clippy::too_many_arguments)]
    pub fn new<T: Instance>(
        peri: Peri<'d, T>,
        tx: Peri<'d, impl TxPin<T>>,
        rx: Peri<'d, impl RxPin<T>>,
        _irq: impl Binding<T::Interrupt, BufferedInterruptHandler<T>> + 'd,
        tx_buffer: &'d mut [u8],
        rx_buffer: &'d mut [u8],
        config: Config,
    ) -> Result<Self, ConfigError> {
        T::info().format(&config)?;
        let flow = Flow::default();
        setup_tx(&*tx, tx.af());
        setup_rx(&*rx, rx.af(), config.rx_pull);
        Self::new_inner(peri, tx.into(), rx.into(), flow, tx_buffer, rx_buffer, config)
    }
    /// As [Self::new], with the hardware flow control
    #[allow(clippy::too_many_arguments)]
    pub fn new_with_rtscts<T: Instance>(
        peri: Peri<'d, T>,
        tx: Peri<'d, impl TxPin<T>>,
        rx: Peri<'d, impl RxPin<T>>,
        rts: Peri<'d, impl RtsPin<T>>,
        cts: Peri<'d, impl CtsPin<T>>,
        _irq: impl Binding<T::Interrupt, BufferedInterruptHandler<T>> + 'd,
        tx_buffer: &'d mut [u8],
        rx_buffer: &'d mut [u8],
        config: Config,
    ) -> Result<Self, ConfigError> {
        T::info().format(&config)?;
        let flow = Flow::default().rts(rts).cts(cts, config.cts_pull);
        setup_tx(&*tx, tx.af());
        setup_rx(&*rx, rx.af(), config.rx_pull);
        Self::new_inner(peri, tx.into(), rx.into(), flow, tx_buffer, rx_buffer, config)
    }
    /// As [Self::new], with a pin that enables the driver of the line (RS-485)
    #[allow(clippy::too_many_arguments)]
    pub fn new_with_de<T: Instance>(
        peri: Peri<'d, T>,
        tx: Peri<'d, impl TxPin<T>>,
        rx: Peri<'d, impl RxPin<T>>,
        de: Peri<'d, impl DePin<T>>,
        _irq: impl Binding<T::Interrupt, BufferedInterruptHandler<T>> + 'd,
        tx_buffer: &'d mut [u8],
        rx_buffer: &'d mut [u8],
        config: Config,
    ) -> Result<Self, ConfigError> {
        T::info().format(&config)?;
        let flow = Flow::default().de(de);
        setup_tx(&*tx, tx.af());
        setup_rx(&*rx, rx.af(), config.rx_pull);
        Self::new_inner(peri, tx.into(), rx.into(), flow, tx_buffer, rx_buffer, config)
    }
    /// Its handler is bound: the constructors prove it
    fn new_inner<T: Instance>(
        _peri: Peri<'d, T>,
        tx: Peri<'d, AnyPin>,
        rx: Peri<'d, AnyPin>,
        flow: Flow<'d>,
        tx_buffer: &'d mut [u8],
        rx_buffer: &'d mut [u8],
        config: Config,
    ) -> Result<Self, ConfigError> {
        let (info, state) = (T::info(), T::state());
        if tx_buffer.is_empty() || rx_buffer.is_empty() {
            return Err(ConfigError::Buffer);
        }
        start(info, state, &config, (TE | RE, flow.mode), || {
            // SAFETY: the buffers live as long as both halves, and the interrupt is disabled when they end
            unsafe {
                state.tx.init(tx_buffer.as_mut_ptr(), tx_buffer.len());
                state.rx.init(rx_buffer.as_mut_ptr(), rx_buffer.len());
            }
            Ok(())
        })?;
        info.reg(CR1).set(RXNE);
        T::Interrupt::unpend();
        // SAFETY: bound, as said above
        unsafe { T::Interrupt::enable() };
        Ok(Self {
            tx: BufferedUartTx {
                info,
                state,
                pin: tx,
                flow: flow.tx,
                owned: true,
            },
            rx: BufferedUartRx {
                info,
                state,
                pin: rx,
                flow: flow.rx,
                owned: true,
            },
        })
    }

    /// Whatever has been received, at least a byte
    pub async fn read(&mut self, buffer: &mut [u8]) -> Result<usize, Error> {
        self.rx.read(buffer).await
    }
    /// What has been received, at least a byte, left where it is until [Self::consume]
    pub async fn fill_buf(&mut self) -> Result<&[u8], Error> {
        self.rx.fill_buf().await
    }
    /// Takes `amt` bytes of those of [Self::fill_buf]
    pub fn consume(&mut self, amt: usize) {
        self.rx.consume(amt)
    }
    /// Whether there is something to read
    pub fn read_ready(&mut self) -> Result<bool, Error> {
        self.rx.read_ready()
    }
    /// Queues some of the data: how much
    pub async fn write(&mut self, buffer: &[u8]) -> Result<usize, Error> {
        self.tx.write(buffer).await
    }
    /// Waits until the last bit is on the line
    pub async fn flush(&mut self) -> Result<(), Error> {
        self.tx.flush().await
    }
    /// Whatever has been received, at least a byte
    pub fn blocking_read(&mut self, buffer: &mut [u8]) -> Result<usize, Error> {
        self.rx.blocking_read(buffer)
    }
    /// Queues some of the data: how much
    pub fn blocking_write(&mut self, buffer: &[u8]) -> Result<usize, Error> {
        self.tx.blocking_write(buffer)
    }
    /// Waits until the last bit is on the line
    pub fn blocking_flush(&mut self) -> Result<(), Error> {
        self.tx.blocking_flush()
    }

    /// Splits it in transmitter and receiver
    pub fn split(self) -> (BufferedUartTx<'d>, BufferedUartRx<'d>) {
        (self.tx, self.rx)
    }
    /// Splits it in transmitter and receiver for a while
    pub fn split_ref(&mut self) -> (BufferedUartTx<'_>, BufferedUartRx<'_>) {
        let (tx, rx) = (&mut self.tx, &mut self.rx);
        (
            BufferedUartTx {
                info: tx.info,
                state: tx.state,
                pin: tx.pin.reborrow(),
                flow: tx.flow.as_mut().map(|pin| pin.reborrow()),
                owned: false,
            },
            BufferedUartRx {
                info: rx.info,
                state: rx.state,
                pin: rx.pin.reborrow(),
                flow: rx.flow.as_mut().map(|pin| pin.reborrow()),
                owned: false,
            },
        )
    }
    /// Changes the configuration. What is being sent or received is lost
    pub fn set_config(&mut self, config: &Config) -> Result<(), ConfigError> {
        self.rx.set_config(config)
    }
    /// Changes the baud rate. What is being sent or received is lost
    pub fn set_baudrate(&mut self, baudrate: u32) -> Result<(), ConfigError> {
        self.tx.set_baudrate(baudrate)
    }
    /// Sends a break: the line low for a character
    pub fn send_break(&mut self) {
        self.tx.send_break()
    }
    /// Whether it is sending
    pub fn busy(&self) -> bool {
        self.tx.busy()
    }
}

impl BufferedUartRx<'_> {
    /// Whatever has been received, at least a byte
    pub async fn read(&mut self, buffer: &mut [u8]) -> Result<usize, Error> {
        if buffer.is_empty() {
            return Ok(0);
        }
        let data = self.fill_buf().await?;
        let n = data.len().min(buffer.len());
        buffer[..n].copy_from_slice(&data[..n]);
        self.consume(n);
        Ok(n)
    }
    /// What has been received, at least a byte, left where it is until [Self::consume]. An error is told
    /// after what was received before it has been read
    pub async fn fill_buf(&mut self) -> Result<&[u8], Error> {
        let (info, state) = (self.info, self.state);
        poll_fn(|cx| {
            state.rx_waker.register(cx.waker());
            // SAFETY: the only reader of the RX buffer
            let (data, len) = unsafe { state.rx.reader() }.pop_buf();
            if len > 0 {
                // SAFETY: received, and the interrupt does not write there until it is consumed, which
                // takes the driver
                return Poll::Ready(Ok(unsafe { core::slice::from_raw_parts(data, len) }));
            }
            match take_error(info, state) {
                Ok(()) => Poll::Pending,
                Err(e) => Poll::Ready(Err(e)),
            }
        })
        .await
    }
    /// Takes `amt` bytes of those of [Self::fill_buf]
    pub fn consume(&mut self, amt: usize) {
        // SAFETY: the only reader of the RX buffer
        let mut reader = unsafe { self.state.rx.reader() };
        let (_, len) = reader.pop_buf();
        reader.pop_done(amt.min(len));
    }
    /// Whether there is something to read
    pub fn read_ready(&mut self) -> Result<bool, Error> {
        let ready = !self.state.rx.is_empty();
        if !ready {
            take_error(self.info, self.state)?;
        }
        Ok(ready)
    }
    /// Whatever has been received, at least a byte
    pub fn blocking_read(&mut self, buffer: &mut [u8]) -> Result<usize, Error> {
        block_on(self.read(buffer))
    }
    /// Changes the baud rate, which is also that of the transmitter. What is being sent or received is lost
    pub fn set_baudrate(&mut self, baudrate: u32) -> Result<(), ConfigError> {
        self.info.set_baudrate(baudrate)
    }
    /// Changes the configuration, which is also that of the transmitter. What is being sent or received
    /// is lost
    pub fn set_config(&mut self, config: &Config) -> Result<(), ConfigError> {
        self.info.set_format(self.state, config)?;
        self.pin.set_pull(config.rx_pull);
        Ok(())
    }
}

impl BufferedUartTx<'_> {
    /// Queues some of the data: how much
    pub async fn write(&mut self, buffer: &[u8]) -> Result<usize, Error> {
        if buffer.is_empty() {
            return Ok(0);
        }
        let state = self.state;
        poll_fn(|cx| {
            state.tx_waker.register(cx.waker());
            // SAFETY: the only writer of the TX buffer
            let n = unsafe { state.tx.writer() }.push(|room| {
                let n = room.len().min(buffer.len());
                room[..n].copy_from_slice(&buffer[..n]);
                n
            });
            if n == 0 {
                return Poll::Pending;
            }
            critical_section::with(|_| self.info.reg(CR1).set(TXE));
            Poll::Ready(Ok(n))
        })
        .await
    }
    /// Waits until the last bit is on the line
    pub async fn flush(&mut self) -> Result<(), Error> {
        let state = self.state;
        poll_fn(|cx| {
            state.tx_waker.register(cx.waker());
            if state.tx.is_empty() {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;
        flush(self.info, state).await
    }
    /// Queues some of the data: how much
    pub fn blocking_write(&mut self, buffer: &[u8]) -> Result<usize, Error> {
        block_on(self.write(buffer))
    }
    /// Waits until the last bit is on the line
    pub fn blocking_flush(&mut self) -> Result<(), Error> {
        block_on(self.flush())
    }
    /// Whether there is room to write
    pub fn write_ready(&mut self) -> Result<bool, Error> {
        Ok(!self.state.tx.is_full())
    }
    /// Whether it is sending
    pub fn busy(&self) -> bool {
        !self.state.tx.is_empty() || !self.info.reg(ISR).any(TC)
    }
    /// Sends a break: the line low for a character
    pub fn send_break(&mut self) {
        self.info.reg(RQR).write(1 << 1);
    }
    /// Changes the baud rate, which is also that of the receiver. What is being sent or received is lost
    pub fn set_baudrate(&mut self, baudrate: u32) -> Result<(), ConfigError> {
        self.info.set_baudrate(baudrate)
    }
    /// Changes the configuration, which is also that of the receiver. What is being sent or received is lost
    pub fn set_config(&mut self, config: &Config) -> Result<(), ConfigError> {
        self.info.set_format(self.state, config)
    }
}

/// The last half dropped ends the driver: the buffers may go too
fn release_buffered(info: &Info, state: &State) {
    if state.release() {
        info.stop();
        // SAFETY: the interrupt is disabled: nothing uses them any more
        unsafe {
            state.tx.deinit();
            state.rx.deinit();
        }
    }
}
impl Drop for BufferedUartTx<'_> {
    fn drop(&mut self) {
        if self.owned {
            critical_section::with(|_| self.info.reg(CR1).clear(TE | TXE | TC));
            self.pin.set_as_analog();
            if let Some(pin) = &self.flow {
                pin.set_as_analog();
            }
            release_buffered(self.info, self.state);
        }
    }
}
impl Drop for BufferedUartRx<'_> {
    fn drop(&mut self) {
        if self.owned {
            critical_section::with(|_| self.info.reg(CR1).clear(RE | RXNE));
            self.pin.set_as_analog();
            if let Some(pin) = &self.flow {
                pin.set_as_analog();
            }
            release_buffered(self.info, self.state);
        }
    }
}

//#endregion

//#region "Traits"

macro_rules! common_traits {
    ($([$($generics:tt)*] $name:ty),* $(,)?) => {$(
        impl<$($generics)*> embedded_io::ErrorType for $name {
            type Error = Error;
        }
        impl<$($generics)*> SetConfig for $name {
            type Config = Config;
            type ConfigError = ConfigError;
            fn set_config(&mut self, config: &Config) -> Result<(), ConfigError> {
                self.set_config(config)
            }
        }
    )*};
}
common_traits!(
    [M: Mode] Uart<'_, M>, [M: Mode] UartTx<'_, M>, [M: Mode] UartRx<'_, M>, [] RingBufferedUartRx<'_>,
    [] BufferedUart<'_>, [] BufferedUartTx<'_>, [] BufferedUartRx<'_>,
);

/// Those of the drivers whose blocking write takes it all
macro_rules! write_all_traits {
    ($($name:ident),*) => {$(
        impl<M: Mode> embedded_io::Write for $name<'_, M> {
            fn write(&mut self, buffer: &[u8]) -> Result<usize, Error> {
                self.blocking_write(buffer).map(|()| buffer.len())
            }
            fn flush(&mut self) -> Result<(), Error> {
                self.blocking_flush()
            }
        }
        impl embedded_io_async::Write for $name<'_, Async> {
            async fn write(&mut self, buffer: &[u8]) -> Result<usize, Error> {
                self.write(buffer).await.map(|()| buffer.len())
            }
            async fn flush(&mut self) -> Result<(), Error> {
                self.flush().await
            }
        }
        impl<M: Mode> embedded_hal_02::blocking::serial::Write<u8> for $name<'_, M> {
            type Error = Error;
            fn bwrite_all(&mut self, buffer: &[u8]) -> Result<(), Error> {
                self.blocking_write(buffer)
            }
            fn bflush(&mut self) -> Result<(), Error> {
                self.blocking_flush()
            }
        }
    )*};
}
write_all_traits!(Uart, UartTx);

impl<M: Mode> embedded_io::Read for UartRx<'_, M> {
    fn read(&mut self, buffer: &mut [u8]) -> Result<usize, Error> {
        self.blocking_read_some(buffer)
    }
}
impl<M: Mode> embedded_io::ReadReady for UartRx<'_, M> {
    fn read_ready(&mut self) -> Result<bool, Error> {
        self.read_ready()
    }
}
impl<M: Mode> embedded_io::Read for Uart<'_, M> {
    fn read(&mut self, buffer: &mut [u8]) -> Result<usize, Error> {
        self.rx.blocking_read_some(buffer)
    }
}
impl<M: Mode> embedded_io::ReadReady for Uart<'_, M> {
    fn read_ready(&mut self) -> Result<bool, Error> {
        self.rx.read_ready()
    }
}

/// Those of the drivers that read a stream of bytes
macro_rules! stream_read_traits {
    ($($name:ident),*) => {$(
        impl embedded_io::Read for $name<'_> {
            fn read(&mut self, buffer: &mut [u8]) -> Result<usize, Error> {
                self.blocking_read(buffer)
            }
        }
        impl embedded_io::ReadReady for $name<'_> {
            fn read_ready(&mut self) -> Result<bool, Error> {
                self.read_ready()
            }
        }
        impl embedded_io_async::Read for $name<'_> {
            async fn read(&mut self, buffer: &mut [u8]) -> Result<usize, Error> {
                self.read(buffer).await
            }
        }
    )*};
}
stream_read_traits!(RingBufferedUartRx, BufferedUartRx, BufferedUart);

macro_rules! buffered_traits {
    (read: $($rx:ident),*; write: $($tx:ident),*) => {
        $(impl embedded_io_async::BufRead for $rx<'_> {
            async fn fill_buf(&mut self) -> Result<&[u8], Error> {
                self.fill_buf().await
            }
            fn consume(&mut self, amt: usize) {
                self.consume(amt)
            }
        })*
        $(impl embedded_io::Write for $tx<'_> {
            fn write(&mut self, buffer: &[u8]) -> Result<usize, Error> {
                self.blocking_write(buffer)
            }
            fn flush(&mut self) -> Result<(), Error> {
                self.blocking_flush()
            }
        }
        impl embedded_io_async::Write for $tx<'_> {
            async fn write(&mut self, buffer: &[u8]) -> Result<usize, Error> {
                self.write(buffer).await
            }
            async fn flush(&mut self) -> Result<(), Error> {
                self.flush().await
            }
        }
        impl embedded_hal_02::blocking::serial::Write<u8> for $tx<'_> {
            type Error = Error;
            fn bwrite_all(&mut self, mut buffer: &[u8]) -> Result<(), Error> {
                while !buffer.is_empty() {
                    let n = self.blocking_write(buffer)?;
                    buffer = &buffer[n..];
                }
                Ok(())
            }
            fn bflush(&mut self) -> Result<(), Error> {
                self.blocking_flush()
            }
        })*
    };
}
buffered_traits!(read: BufferedUartRx, BufferedUart; write: BufferedUartTx, BufferedUart);

impl embedded_io::WriteReady for BufferedUartTx<'_> {
    fn write_ready(&mut self) -> Result<bool, Error> {
        self.write_ready()
    }
}
impl embedded_io::WriteReady for BufferedUart<'_> {
    fn write_ready(&mut self) -> Result<bool, Error> {
        self.tx.write_ready()
    }
}

//#endregion
