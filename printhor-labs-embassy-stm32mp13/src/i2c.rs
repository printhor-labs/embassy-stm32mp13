//! I2C, in the async mode (by DMA, or with a wake per byte) or by polling ([Blocking]).
//!
//! It is a controller. With [I2c::into_slave_multimaster] it is a target too: [I2c::listen] waits until another
//! controller calls one of its addresses, and [I2c::respond_to_write] and [I2c::respond_to_read] attend it. The bus waits
//! for the program meanwhile (it holds SCL).
//!
//! For the SMBus: the packet error code of a controller ([I2c::write_with_pec] and those that follow), the one of a target
//! ([pec]), and the limits of the clock ([Config::smbus_timeouts]). The alert line needs nothing of the peripheral: it is
//! an [ExtiInput](crate::exti::ExtiInput) of the host, which then reads the address 0x0C.
use core::future::poll_fn;
use core::marker::PhantomData;
use core::task::Poll;

use embassy_embedded_hal::SetConfig;
use embassy_hal_internal::drop::OnDrop;
use embassy_hal_internal::{Peri, PeripheralType};
use embassy_sync::waitqueue::AtomicWaker;
use embassy_time::{Duration, with_timeout};
pub use embedded_hal::i2c::Operation;
use embedded_hal::i2c::TenBitAddress;

use crate::gpio::{AnyPin, OutputType, Pull, SealedPin as _, Speed};
use crate::interrupt::typelevel::{self, Binding, Interrupt as _};
use crate::interrupt::{Interrupt, InterruptExt as _};
use crate::mode::{Async, Blocking, Mode, block_on};
use crate::reg::Reg;
use crate::time::{Hertz, khz};
use crate::{cpu, dma, map, peripherals, rcc};

const CR1: u32 = 0x00;
const CR2: u32 = 0x04;
const OAR1: u32 = 0x08;
const OAR2: u32 = 0x0C;
const TIMINGR: u32 = 0x10;
const TIMEOUTR: u32 = 0x14;
const ISR: u32 = 0x18;
const ICR: u32 = 0x1C;
const RXDR: u32 = 0x24;
const TXDR: u32 = 0x28;

const TXE: u32 = 1 << 0;
const TXIS: u32 = 1 << 1;
const RXNE: u32 = 1 << 2;
/// Called by another controller
const ADDR: u32 = 1 << 3;
const NACKF: u32 = 1 << 4;
const STOPF: u32 = 1 << 5;
const TC: u32 = 1 << 6;
const TCR: u32 = 1 << 7;
const BERR: u32 = 1 << 8;
const ARLO: u32 = 1 << 9;
/// SCL was low for longer than the SMBus lets
const TIMEOUT: u32 = 1 << 12;
const BUSY: u32 = 1 << 15;
/// Reception and transmission by DMA (CR1)
const TXDMAEN: u32 = 1 << 14;
const RXDMAEN: u32 = 1 << 15;
/// The interrupt enables (CR1) of a controller: TX, RX, NACK, STOP, TC and errors
const INTERRUPTS: u32 = 1 << 1 | 1 << 2 | 1 << 4 | 1 << 5 | 1 << 6 | 1 << 7;
/// Every one: also the one of the address
const EVERY_INTERRUPT: u32 = INTERRUPTS | 1 << 3;
/// Every flag that is cleared by hand (ICR)
const FLAGS: u32 = 0x3F38;

/// Why a transaction failed
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error {
    /// A start or a stop out of its place
    Bus,
    /// Another controller took the bus, or is calling this one as a target
    Arbitration,
    /// Nobody answered, or the target refused a byte
    Nack,
    /// It did not end in its time ([Config::timeout], or [Config::smbus_timeouts])
    Timeout,
    /// A read of no bytes, which the bus cannot do
    ZeroLengthTransfer,
    /// The DMA failed
    Dma,
    /// The packet error code is not the one of the data
    Pec,
}
impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Bus => "bus error",
            Self::Arbitration => "arbitration lost",
            Self::Nack => "not acknowledged",
            Self::Timeout => "timeout",
            Self::ZeroLengthTransfer => "read of no bytes",
            Self::Dma => "DMA error",
            Self::Pec => "wrong packet error code",
        })
    }
}
impl core::error::Error for Error {}
impl embedded_hal::i2c::Error for Error {
    fn kind(&self) -> embedded_hal::i2c::ErrorKind {
        use embedded_hal::i2c::{ErrorKind, NoAcknowledgeSource};
        match self {
            Self::Bus => ErrorKind::Bus,
            Self::Arbitration => ErrorKind::ArbitrationLoss,
            Self::Nack => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Unknown),
            _ => ErrorKind::Other,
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
    /// Below 10 kHz, or too low for its kernel clock
    FrequencyTooLow,
    /// Above 1 MHz, or too high for its kernel clock
    FrequencyTooHigh,
    /// A buffer that is not one of the DMA
    Buffer,
}
impl core::fmt::Display for ConfigError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Clock => "its clock does not run",
            Self::FrequencyTooLow => "frequency too low",
            Self::FrequencyTooHigh => "frequency too high",
            Self::Buffer => "not a buffer of the DMA",
        })
    }
}
impl core::error::Error for ConfigError {}

/// The configuration
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// The clock: from 10 kHz to 1 MHz
    pub frequency: Hertz,
    /// The internal pull-up of the SDA pin
    pub sda_pullup: bool,
    /// The internal pull-up of the SCL pin
    pub scl_pullup: bool,
    /// Of a whole transaction. As a target, since it is called
    pub timeout: Duration,
    /// The limits of the SMBus: SCL low up to 30 ms, and up to 10 ms in a byte (25 ms as a target)
    pub smbus_timeouts: bool,
}
impl Default for Config {
    fn default() -> Self {
        Self {
            frequency: khz(100),
            sda_pullup: false,
            scl_pullup: false,
            timeout: Duration::from_millis(1000),
            smbus_timeouts: false,
        }
    }
}

/// The address of a target
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Address {
    /// Of 7 bits
    SevenBit(u8),
    /// Of 10 bits
    TenBit(u16),
}
impl From<u8> for Address {
    fn from(address: u8) -> Self {
        Self::SevenBit(address)
    }
}
impl From<u16> for Address {
    fn from(address: u16) -> Self {
        Self::TenBit(address)
    }
}
impl Address {
    /// The address, of whatever bits
    pub fn addr(&self) -> u16 {
        match self {
            Self::SevenBit(address) => *address as u16,
            Self::TenBit(address) => *address,
        }
    }
    /// In CR2
    fn bits(self) -> u32 {
        match self {
            Self::SevenBit(address) => (address as u32 & 0x7F) << 1,
            Self::TenBit(address) => address as u32 & 0x3FF | 1 << 11,
        }
    }
}
/// The lowest bits of a second address that do not count
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum AddrMask {
    /// None
    NOMASK = 0,
    /// 1
    MASK1 = 1,
    /// 2
    MASK2 = 2,
    /// 3
    MASK3 = 3,
    /// 4
    MASK4 = 4,
    /// 5
    MASK5 = 5,
    /// 6
    MASK6 = 6,
    /// All: it answers to every address, but the reserved ones
    MASK7 = 7,
}
/// The second address of a target, of 7 bits
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct OA2 {
    /// The address
    pub addr: u8,
    /// Its bits that do not count
    pub mask: AddrMask,
}
/// The addresses of a target
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum OwnAddresses {
    /// The first one
    OA1(Address),
    /// The second one, which can be several
    OA2(OA2),
    /// Both
    Both {
        /// The first one
        oa1: Address,
        /// The second one
        oa2: OA2,
    },
}
/// The configuration of a target
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SlaveAddrConfig {
    /// Its addresses
    pub addr: OwnAddresses,
    /// It also answers to the general call, the address 0
    pub general_call: bool,
}
impl SlaveAddrConfig {
    /// A single address, of 7 bits
    pub fn basic(addr: u8) -> Self {
        Self {
            addr: OwnAddresses::OA1(Address::SevenBit(addr)),
            general_call: false,
        }
    }
}
/// What a controller wants from this target
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SlaveCommandKind {
    /// To read: see [I2c::respond_to_read]
    Read,
    /// To write: see [I2c::respond_to_write]
    Write,
}
/// The call of a controller
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SlaveCommand {
    /// What it wants
    pub kind: SlaveCommandKind,
    /// The address it called
    pub address: Address,
}
/// How a read of a controller ended
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SendStatus {
    /// It read everything
    Done,
    /// It did not read these last bytes
    LeftoverBytes(usize),
}

/// What an I2C can be
pub mod mode {
    trait SealedMode {}
    /// What an I2C can be
    #[allow(private_bounds)]
    pub trait MasterMode: SealedMode {}
    /// Only a controller
    pub struct Master;
    /// A controller, and a target of the others
    pub struct MultiMaster;
    impl SealedMode for Master {}
    impl SealedMode for MultiMaster {}
    impl MasterMode for Master {}
    impl MasterMode for MultiMaster {}
}
use mode::{Master, MasterMode, MultiMaster};

/// The packet error code of the SMBus: of every byte of the message, with those of the address (the address times two,
/// plus one if it is a read)
pub fn pec(bytes: impl IntoIterator<Item = u8>) -> u8 {
    bytes.into_iter().fold(0, |crc, byte| {
        (0..8).fold(
            crc ^ byte,
            |crc, _| if crc & 0x80 != 0 { crc << 1 ^ 0x07 } else { crc << 1 },
        )
    })
}

/// The timing register at the 64 MHz of the HSI: the SCL low time 2/3 of the period from 400 kHz (as
/// the fast modes of the I2C specification ask), half of it below
fn timing(clock: u32, frequency: Hertz) -> Result<u32, ConfigError> {
    if clock == 0 {
        return Err(ConfigError::Clock);
    }
    let frequency = match frequency.0 {
        0..10_000 => return Err(ConfigError::FrequencyTooLow),
        1_000_001.. => return Err(ConfigError::FrequencyTooHigh),
        frequency => frequency,
    };
    // The prescaler that fits the low time in 8 bits, to 16 MHz at the most: the data setup and hold
    let prescaler = (clock / frequency / 400).max(clock.div_ceil(16_000_000) - 1).min(15);
    // The rise time and the synchronization of SCL (~250 ns) are not counted by the peripheral
    let step = clock / (prescaler + 1);
    let period = (step / frequency).saturating_sub(step / 4_000_000);
    let low = if frequency >= 400_000 {
        period * 2 / 3
    } else {
        period / 2
    };
    let high = period - low;
    if period < 6 {
        return Err(ConfigError::FrequencyTooHigh);
    }
    if low.max(high) > 256 {
        return Err(ConfigError::FrequencyTooLow);
    }
    // Data setup, 250 ns up to 100 kHz and 100 ns above
    let setup = if frequency > 100_000 {
        step / 8_000_000
    } else {
        step / 3_000_000
    };
    Ok(prescaler << 28 | setup.min(15) << 20 | 1 << 16 | (high - 1) << 8 | (low - 1))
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
    /// Of the events and of the errors
    interrupts: [Interrupt; 2],
}
impl Info {
    fn reg(&self, offset: u32) -> Reg {
        Reg(self.base + offset)
    }
}
/// What an instance does
struct State {
    waker: AtomicWaker,
}
impl State {
    const fn new() -> Self {
        Self {
            waker: AtomicWaker::new(),
        }
    }
}

trait SealedInstance {
    fn info() -> &'static Info;
    fn state() -> &'static State;
}
/// An I2C
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static {
    /// The interrupt of its events
    type EventInterrupt: typelevel::Interrupt;
    /// The interrupt of its errors
    type ErrorInterrupt: typelevel::Interrupt;
}
pin_traits! {
    /// The clock of the I2C `T`
    SclPin: SealedSclPin,
    /// The data of the I2C `T`
    SdaPin: SealedSdaPin,
}

macro_rules! i2cs {
    ($($name:ident $ev:ident $er:ident $base:expr, $clock:expr, $reset:expr, $kernel:expr, $dma:expr, $etzpc:expr, scl $scl:tt sda $sda:tt;)*) => {$(
        impl SealedInstance for peripherals::$name {
            fn info() -> &'static Info {
                static INFO: Info = Info {
                    base: $base,
                    clock: $clock,
                    reset: $reset,
                    kernel: $kernel,
                    dma: $dma,
                    etzpc: $etzpc,
                    interrupts: [Interrupt::$ev, Interrupt::$er],
                };
                &INFO
            }
            fn state() -> &'static State {
                static STATE: State = State::new();
                &STATE
            }
        }
        impl Instance for peripherals::$name {
            type EventInterrupt = typelevel::$ev;
            type ErrorInterrupt = typelevel::$er;
        }
        impl_pins!(SclPin: SealedSclPin, $name, $scl);
        impl_pins!(SdaPin: SealedSdaPin, $name, $sda);
    )*};
}
// The pins, from reference/gen/pins.json
i2cs! {
    I2C1 I2C1_EV I2C1_ER map::APB1 + 0x1_2000, (rcc::APB1, 1 << 21), rcc::APB1_RST, rcc::mux::i2c12, (33, 34), None,
        scl[PB8 4, PC10 5, PD12 5]
        sda[PC11 4, PD3 5, PE8 5];
    I2C2 I2C2_EV I2C2_ER map::APB1 + 0x1_3000, (rcc::APB1, 1 << 22), rcc::APB1_RST, rcc::mux::i2c12, (35, 36), None,
        scl[PD7 4, PF2 4]
        sda[PF1 4, PG3 4, PG9 4];
    I2C3 I2C3_EV I2C3_ER map::APB6 + 0x4000, (rcc::APB6, 1 << 4), rcc::APB6_RST, rcc::mux::i2c3, (73, 74), Some(20),
        scl[PB8 5, PH3 4, PH12 4]
        sda[PD7 5, PD14 4, PH7 5, PH8 4, PH14 4];
    I2C4 I2C4_EV I2C4_ER map::APB6 + 0x5000, (rcc::APB6, 1 << 5), rcc::APB6_RST, rcc::mux::i2c4, (75, 76), Some(21),
        scl[PB13 6, PE2 4, PE15 6, PH11 6]
        sda[PA8 4, PB7 6, PB9 6];
    I2C5 I2C5_EV I2C5_ER map::APB6 + 0x6000, (rcc::APB6, 1 << 6), rcc::APB6_RST, rcc::mux::i2c5, (115, 116), Some(22),
        scl[PA11 4, PD1 4, PH13 4]
        sda[PE13 4, PF3 4, PH6 4];
}

fn on_interrupt<T: Instance>() {
    // The task clears the cause: until it runs, no more interrupts
    T::info().reg(CR1).clear(EVERY_INTERRUPT);
    T::state().waker.wake();
}
/// The handler of the events
pub struct EventInterruptHandler<T: Instance>(PhantomData<T>);
impl<T: Instance> typelevel::Handler<T::EventInterrupt> for EventInterruptHandler<T> {
    unsafe fn on_interrupt() {
        on_interrupt::<T>()
    }
}
/// The handler of the errors
pub struct ErrorInterruptHandler<T: Instance>(PhantomData<T>);
impl<T: Instance> typelevel::Handler<T::ErrorInterrupt> for ErrorInterruptHandler<T> {
    unsafe fn on_interrupt() {
        on_interrupt::<T>()
    }
}

/// An I2C: a controller, or ([MultiMaster]) also a target
pub struct I2c<'d, M: Mode, IM: MasterMode = Master> {
    info: &'static Info,
    state: &'static State,
    /// SCL and SDA
    pins: [Peri<'d, AnyPin>; 2],
    timeout: Duration,
    dma: Option<DmaParts<'d>>,
    /// CR1 while it runs, and [TARGET]
    enabled: u32,
    smbus_timeouts: bool,
    _mode: PhantomData<(M, IM)>,
}

struct DmaParts<'d> {
    tx: Peri<'d, dma::AnyChannel>,
    rx: Peri<'d, dma::AnyChannel>,
    buffer: &'d mut [u8; DMA_LEN],
}
/// The longest transfer of the peripheral without a reload
pub const DMA_LEN: usize = 255;

/// An operation of either version of embedded-hal
trait AnyOperation {
    /// Whether it is a read, and its length
    fn shape(&self) -> (bool, usize);
    fn view(&mut self) -> Operation<'_>;
}
macro_rules! any_operation {
    ($($operation:ty)*) => {$(
        impl AnyOperation for $operation {
            fn shape(&self) -> (bool, usize) {
                match self {
                    Self::Read(data) => (true, data.len()),
                    Self::Write(data) => (false, data.len()),
                }
            }
            fn view(&mut self) -> Operation<'_> {
                match self {
                    Self::Read(data) => Operation::Read(data),
                    Self::Write(data) => Operation::Write(data),
                }
            }
        }
    )*};
}
any_operation!(Operation<'_> embedded_hal_02::blocking::i2c::Operation<'_>);

/// How a transaction waits for the hardware
#[derive(Clone, Copy)]
enum Waiting {
    /// On its interrupts
    Interrupts,
    /// Looking at it, up to this count of [cpu::counter]
    Polling(u64),
}

impl<'d> I2c<'d, Async> {
    /// The data by DMA, through `buffer` (of [dma_buffer!](crate::dma_buffer))
    #[allow(clippy::too_many_arguments)]
    pub fn new<T: Instance, D1: dma::ChannelInstance, D2: dma::ChannelInstance>(
        peri: Peri<'d, T>,
        scl: Peri<'d, impl SclPin<T>>,
        sda: Peri<'d, impl SdaPin<T>>,
        tx_dma: Peri<'d, D1>,
        rx_dma: Peri<'d, D2>,
        _irq: impl Binding<T::EventInterrupt, EventInterruptHandler<T>>
        + Binding<T::ErrorInterrupt, ErrorInterruptHandler<T>>
        + Binding<D1::Interrupt, dma::InterruptHandler<D1>>
        + Binding<D2::Interrupt, dma::InterruptHandler<D2>>
        + 'd,
        buffer: &'d mut [u8; DMA_LEN],
        config: Config,
    ) -> Result<Self, ConfigError> {
        if !dma::is_reachable(buffer) {
            return Err(ConfigError::Buffer);
        }
        let mut i2c = Self::new_inner(peri, scl, sda, config)?;
        if let Some(number) = i2c.info.etzpc {
            dma::open_peripheral(number);
        }
        // SAFETY: bound (proved by the binding)
        unsafe {
            dma::enable_interrupt::<D1>();
            dma::enable_interrupt::<D2>();
            T::EventInterrupt::enable();
            T::ErrorInterrupt::enable();
        }
        i2c.dma = Some(DmaParts {
            tx: tx_dma.into(),
            rx: rx_dma.into(),
            buffer,
        });
        Ok(i2c)
    }

    /// The data by the CPU, with an interrupt per byte: for when there are no streams of the DMA left
    pub fn new_without_dma<T: Instance>(
        peri: Peri<'d, T>,
        scl: Peri<'d, impl SclPin<T>>,
        sda: Peri<'d, impl SdaPin<T>>,
        _irq: impl Binding<T::EventInterrupt, EventInterruptHandler<T>>
        + Binding<T::ErrorInterrupt, ErrorInterruptHandler<T>>
        + 'd,
        config: Config,
    ) -> Result<Self, ConfigError> {
        let i2c = Self::new_inner(peri, scl, sda, config)?;
        // SAFETY: their handlers are bound (proved by the binding)
        unsafe {
            T::EventInterrupt::enable();
            T::ErrorInterrupt::enable();
        }
        Ok(i2c)
    }
}

impl<'d, IM: MasterMode> I2c<'d, Async, IM> {
    /// Reads from a target
    pub async fn read(&mut self, address: u8, read: &mut [u8]) -> Result<(), Error> {
        self.transaction(address, &mut [Operation::Read(read)]).await
    }
    /// Writes to a target
    pub async fn write(&mut self, address: u8, write: &[u8]) -> Result<(), Error> {
        self.transaction(address, &mut [Operation::Write(write)]).await
    }
    /// Writes to a target and reads from it, without a stop in between
    pub async fn write_read(&mut self, address: u8, write: &[u8], read: &mut [u8]) -> Result<(), Error> {
        self.transaction(address, &mut [Operation::Write(write), Operation::Read(read)])
            .await
    }
    /// A transaction: the operations in a row, and a stop
    pub async fn transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), Error> {
        self.transaction_to(address.into(), operations).await
    }
    /// As [Self::transaction], also with addresses of 10 bits
    pub async fn transaction_to(&mut self, address: Address, operations: &mut [Operation<'_>]) -> Result<(), Error> {
        let info = self.info;
        // Also if it is dropped before its end
        let on_drop = OnDrop::new(|| {
            if request_stop(info) {
                cpu::delay_us(100);
            }
            restart(info);
        });
        let result = match with_timeout(self.timeout, self.run(address, operations, Waiting::Interrupts)).await {
            Ok(result) => result,
            Err(_) => Err(Error::Timeout),
        };
        if result == Err(Error::Arbitration) {
            on_drop.defuse();
            yield_bus(info);
            return result;
        }
        if result.is_err() && request_stop(info) {
            embassy_time::Timer::after_micros(100).await;
        }
        on_drop.defuse();
        if result.is_err() {
            restart(info);
        }
        result
    }

    /// As [Self::write], with the packet error code of the SMBus at the end
    pub async fn write_with_pec(&mut self, address: u8, write: &[u8]) -> Result<(), Error> {
        let code = [pec_of(address, Some(write), None)];
        self.transaction(address, &mut [Operation::Write(write), Operation::Write(&code)])
            .await
    }
    /// As [Self::read], and checks the packet error code of the SMBus that comes after
    pub async fn read_with_pec(&mut self, address: u8, read: &mut [u8]) -> Result<(), Error> {
        let mut code = [0];
        self.transaction(address, &mut [Operation::Read(read), Operation::Read(&mut code)])
            .await?;
        check_pec(code[0], pec_of(address, None, Some(read)))
    }
    /// As [Self::write_read], and checks the packet error code of the SMBus that comes after
    pub async fn write_read_with_pec(&mut self, address: u8, write: &[u8], read: &mut [u8]) -> Result<(), Error> {
        let mut code = [0];
        let mut operations = [
            Operation::Write(write),
            Operation::Read(read),
            Operation::Read(&mut code),
        ];
        self.transaction(address, &mut operations).await?;
        check_pec(code[0], pec_of(address, Some(write), Some(read)))
    }
}
/// The packet error code of a write, of a read, or of both in a row
fn pec_of(address: u8, write: Option<&[u8]>, read: Option<&[u8]>) -> u8 {
    let write_call = write.map(|_| address << 1);
    let read_call = read.map(|_| address << 1 | 1);
    pec(write_call
        .into_iter()
        .chain(write.unwrap_or(&[]).iter().copied())
        .chain(read_call)
        .chain(read.unwrap_or(&[]).iter().copied()))
}
fn check_pec(received: u8, expected: u8) -> Result<(), Error> {
    if received == expected { Ok(()) } else { Err(Error::Pec) }
}
/// Another controller has the bus: leaves it, still ready to be called as a target
fn yield_bus(info: &Info) {
    critical_section::with(|_| info.reg(CR1).clear(EVERY_INTERRUPT | TXDMAEN | RXDMAEN));
    info.reg(ICR).write(FLAGS & !ADDR);
}

/// Frees the bus after an error (a NACK sends the stop by itself only with the automatic end): whether
/// it has to be waited for
fn request_stop(info: &Info) -> bool {
    let busy = info.reg(ISR).any(BUSY);
    if busy {
        info.reg(CR2).set(1 << 14);
    }
    busy
}
/// Restarts the peripheral, which forgets everything but its configuration
fn restart(info: &Info) {
    critical_section::with(|_| info.reg(CR1).clear(1 | EVERY_INTERRUPT | TXDMAEN | RXDMAEN));
    info.reg(CR1).read();
    info.reg(ICR).write(FLAGS);
    critical_section::with(|_| info.reg(CR1).set(1));
}

impl<'d> I2c<'d, Blocking> {
    /// By polling, without interrupts nor DMA
    pub fn new_blocking<T: Instance>(
        peri: Peri<'d, T>,
        scl: Peri<'d, impl SclPin<T>>,
        sda: Peri<'d, impl SdaPin<T>>,
        config: Config,
    ) -> Result<Self, ConfigError> {
        Self::new_inner(peri, scl, sda, config)
    }
}

impl<'d, M: Mode> I2c<'d, M> {
    fn new_inner<T: Instance>(
        _peri: Peri<'d, T>,
        scl: Peri<'d, impl SclPin<T>>,
        sda: Peri<'d, impl SdaPin<T>>,
        config: Config,
    ) -> Result<Self, ConfigError> {
        let info = T::info();
        timing((info.kernel)(), config.frequency)?;
        critical_section::with(|_| {
            rcc::enable(info.clock.0, info.clock.1);
            rcc::reset(info.reset, info.clock.1);
        });
        scl.set_as_af(scl.af(), OutputType::OpenDrain, Speed::Medium, pull(config.scl_pullup));
        sda.set_as_af(sda.af(), OutputType::OpenDrain, Speed::Medium, pull(config.sda_pullup));
        let mut i2c = Self {
            info,
            state: T::state(),
            pins: [scl.into(), sda.into()],
            timeout: config.timeout,
            dma: None,
            enabled: 1,
            smbus_timeouts: false,
            _mode: PhantomData,
        };
        i2c.set_config(&config)?;
        Ok(i2c)
    }
}

impl<'d, M: Mode, IM: MasterMode> I2c<'d, M, IM> {
    /// Changes the configuration
    pub fn set_config(&mut self, config: &Config) -> Result<(), ConfigError> {
        let clock = (self.info.kernel)();
        let timing = timing(clock, config.frequency)?;
        self.smbus_timeouts = config.smbus_timeouts;
        // Only while it is disabled
        self.info.reg(CR1).write(0);
        self.info.reg(CR1).read();
        self.info.reg(TIMINGR).write(timing);
        self.info.reg(TIMEOUTR).write(0);
        if config.smbus_timeouts {
            // In groups of 2048 cycles of the kernel clock
            let groups = |ms: u32| (clock / 1000 * ms / 2048).clamp(1, 4096) - 1;
            // As a target, the bus is held by this side: 25 ms
            let byte = if self.enabled & TARGET != 0 { 25 } else { 10 };
            self.info
                .reg(TIMEOUTR)
                .write(groups(30) | 1 << 15 | groups(byte) << 16 | 1 << 31);
        }
        self.info.reg(CR1).write(self.enabled & !TARGET);
        self.pins[0].set_pull(pull(config.scl_pullup));
        self.pins[1].set_pull(pull(config.sda_pullup));
        self.timeout = config.timeout;
        Ok(())
    }

    /// Reads from a target
    pub fn blocking_read(&mut self, address: u8, read: &mut [u8]) -> Result<(), Error> {
        self.blocking_transaction(address, &mut [Operation::Read(read)])
    }
    /// Writes to a target
    pub fn blocking_write(&mut self, address: u8, write: &[u8]) -> Result<(), Error> {
        self.blocking_transaction(address, &mut [Operation::Write(write)])
    }
    /// Writes to a target and reads from it, without a stop in between
    pub fn blocking_write_read(&mut self, address: u8, write: &[u8], read: &mut [u8]) -> Result<(), Error> {
        self.blocking_transaction(address, &mut [Operation::Write(write), Operation::Read(read)])
    }
    /// A transaction: the operations in a row, and a stop. By the CPU
    pub fn blocking_transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), Error> {
        self.blocking_run(address.into(), operations)
    }
    /// As [Self::blocking_transaction], also with addresses of 10 bits
    pub fn blocking_transaction_to(&mut self, address: Address, operations: &mut [Operation<'_>]) -> Result<(), Error> {
        self.blocking_run(address, operations)
    }
    /// As [Self::blocking_write], with the packet error code of the SMBus at the end
    pub fn blocking_write_with_pec(&mut self, address: u8, write: &[u8]) -> Result<(), Error> {
        let code = [pec_of(address, Some(write), None)];
        self.blocking_transaction(address, &mut [Operation::Write(write), Operation::Write(&code)])
    }
    /// As [Self::blocking_read], and checks the packet error code of the SMBus that comes after
    pub fn blocking_read_with_pec(&mut self, address: u8, read: &mut [u8]) -> Result<(), Error> {
        let mut code = [0];
        self.blocking_transaction(address, &mut [Operation::Read(read), Operation::Read(&mut code)])?;
        check_pec(code[0], pec_of(address, None, Some(read)))
    }
    /// As [Self::blocking_write_read], and checks the packet error code of the SMBus that comes after
    pub fn blocking_write_read_with_pec(&mut self, address: u8, write: &[u8], read: &mut [u8]) -> Result<(), Error> {
        let mut code = [0];
        let mut operations = [
            Operation::Write(write),
            Operation::Read(read),
            Operation::Read(&mut code),
        ];
        self.blocking_transaction(address, &mut operations)?;
        check_pec(code[0], pec_of(address, Some(write), Some(read)))
    }
    /// The count of [cpu::counter] when the time ends
    fn limit(&self) -> u64 {
        cpu::counter()
            + self
                .timeout
                .as_micros()
                .saturating_mul((rcc::HSE_HZ / 1_000_000) as u64)
    }
    fn blocking_run(&mut self, address: Address, operations: &mut [impl AnyOperation]) -> Result<(), Error> {
        let info = self.info;
        let limit = self.limit();
        let result = block_on(self.run(address, operations, Waiting::Polling(limit)));
        if result == Err(Error::Arbitration) {
            yield_bus(info);
        } else if result.is_err() {
            if request_stop(info) {
                cpu::delay_us(100);
            }
            restart(info);
        }
        result
    }

    /// Moves a chunk by DMA, up to the end of the count of the peripheral
    async fn move_by_dma(
        info: &'static Info,
        state: &'static State,
        dma: &mut DmaParts<'d>,
        operation: Operation<'_>,
        range: core::ops::Range<usize>,
    ) -> Result<(), Error> {
        let cr1 = info.reg(CR1);
        let set = |bit| critical_section::with(|_| cr1.modify(TXDMAEN | RXDMAEN, bit));
        let buffer = &mut dma.buffer[..range.len()];
        let result = match operation {
            Operation::Read(data) => {
                // SAFETY: the interrupt of the stream is bound, and this is the data register of the
                // peripheral of the request
                let transfer =
                    unsafe { dma::Transfer::new_read(dma.rx.reborrow(), info.dma.0, info.base + RXDR, &mut *buffer) };
                let moved = async {
                    let transfer = transfer.map_err(|_| Error::Dma)?;
                    set(RXDMAEN);
                    Self::wait(info, state, TC | TCR, Waiting::Interrupts).await?;
                    transfer.await.map_err(|_| Error::Dma)
                }
                .await;
                if moved.is_ok() {
                    data[range].copy_from_slice(buffer);
                }
                moved
            }
            Operation::Write(data) => {
                buffer.copy_from_slice(&data[range]);
                // SAFETY: as above
                let transfer =
                    unsafe { dma::Transfer::new_write(dma.tx.reborrow(), info.dma.1, buffer, info.base + TXDR) };
                match transfer {
                    Ok(_transfer) => {
                        set(TXDMAEN);
                        Self::wait(info, state, TC | TCR, Waiting::Interrupts).await
                    }
                    Err(_) => Err(Error::Dma),
                }
            }
        };
        set(0);
        result
    }

    /// Waits for one of `flags`, or for an error
    async fn wait(info: &'static Info, state: &'static State, flags: u32, waiting: Waiting) -> Result<(), Error> {
        poll_fn(|cx| {
            state.waker.register(cx.waker());
            let isr = info.reg(ISR).read();
            if isr & BERR != 0 {
                return Poll::Ready(Err(Error::Bus));
            }
            // Called as a target: the start of this side is forgotten
            if isr & (ARLO | ADDR) != 0 {
                return Poll::Ready(Err(Error::Arbitration));
            }
            if isr & TIMEOUT != 0 {
                return Poll::Ready(Err(Error::Timeout));
            }
            if isr & NACKF != 0 {
                return Poll::Ready(Err(Error::Nack));
            }
            if isr & flags != 0 {
                return Poll::Ready(Ok(()));
            }
            if let Waiting::Polling(limit) = waiting {
                return if cpu::counter() > limit {
                    Poll::Ready(Err(Error::Timeout))
                } else {
                    Poll::Pending
                };
            }
            // Those of the data only when the CPU moves them
            let data = if flags & (TXIS | RXNE) != 0 {
                INTERRUPTS
            } else {
                INTERRUPTS & !(1 << 1 | 1 << 2)
            };
            critical_section::with(|_| info.reg(CR1).set(data));
            Poll::Pending
        })
        .await
    }

    async fn run(
        &mut self,
        address: Address,
        operations: &mut [impl AnyOperation],
        waiting: Waiting,
    ) -> Result<(), Error> {
        if operations.is_empty() {
            return Ok(());
        }
        let (info, state) = (self.info, self.state);
        let cr2 = info.reg(CR2);
        // Of what it did as a target
        info.reg(ICR).write(NACKF | STOPF);
        let last = operations.len().saturating_sub(1);
        for i in 0..operations.len() {
            // Operations of the same kind in a row are one transfer, without a start between them:
            // the byte counter goes on through its reload
            let (read, len) = operations[i].shape();
            let same_before = i > 0 && operations[i - 1].shape().0 == read;
            let same_after = i < last && operations[i + 1].shape().0 == read;
            if read && len == 0 && !same_before && !same_after {
                return Err(Error::ZeroLengthTransfer);
            }
            let mut done = 0;
            loop {
                let chunk = (len - done).min(255);
                let reload = same_after || done + chunk < len;
                let count = (chunk as u32) << 16 | (reload as u32) << 24;
                if done == 0 && !same_before {
                    cr2.write(address.bits() | (read as u32) << 10 | count | 1 << 13);
                } else if chunk > 0 {
                    cr2.modify(0xFF << 16 | 1 << 24, count);
                }
                // A byte or two (a register, an address) are not worth a stream
                if chunk > 2
                    && let (Waiting::Interrupts, Some(dma)) = (waiting, &mut self.dma)
                {
                    Self::move_by_dma(info, state, dma, operations[i].view(), done..done + chunk).await?;
                    done += chunk;
                    if done >= len {
                        break;
                    }
                    continue;
                }
                for n in done..done + chunk {
                    match operations[i].view() {
                        Operation::Read(data) => {
                            Self::wait(info, state, RXNE, waiting).await?;
                            data[n] = info.reg(RXDR).read() as u8;
                        }
                        Operation::Write(data) => {
                            Self::wait(info, state, TXIS, waiting).await?;
                            info.reg(TXDR).write(data[n] as u32);
                        }
                    }
                }
                if chunk > 0 || !same_before {
                    Self::wait(info, state, TC | TCR, waiting).await?;
                }
                done += chunk;
                if done >= len {
                    break;
                }
            }
        }
        cr2.set(1 << 14);
        Self::wait(info, state, STOPF, waiting).await?;
        info.reg(ICR).write(STOPF);
        Ok(())
    }
}

/// In [I2c::enabled], out of the bits of CR1: it is also a target
const TARGET: u32 = 1 << 31;

impl<'d, M: Mode> I2c<'d, M> {
    /// Makes it also a target, with these addresses
    pub fn into_slave_multimaster(mut self, config: SlaveAddrConfig) -> I2c<'d, M, MultiMaster> {
        let info = self.info;
        // SAFETY: the clock and the pins go to the new one, and this one is forgotten: they are used once
        let pins = unsafe { [self.pins[0].clone_unchecked(), self.pins[1].clone_unchecked()] };
        let i2c = I2c {
            info,
            state: self.state,
            pins,
            timeout: self.timeout,
            dma: self.dma.take(),
            enabled: 1 | (config.general_call as u32) << 19 | TARGET,
            smbus_timeouts: self.smbus_timeouts,
            _mode: PhantomData,
        };
        core::mem::forget(self);
        info.reg(CR1).write(0);
        info.reg(CR1).read();
        if i2c.smbus_timeouts {
            // This side holds the bus as a target: 25 ms instead of 10
            let timeouts = info.reg(TIMEOUTR);
            let byte = (timeouts.read() >> 16 & 0xFFF) + 1;
            timeouts.clear(1 << 31);
            timeouts.modify(0xFFF << 16, ((byte * 5 / 2).min(4096) - 1) << 16);
            timeouts.set(1 << 31);
        }
        i2c.reconfigure_addresses(config.addr);
        info.reg(CR1).write(i2c.enabled & !TARGET);
        i2c
    }
}

impl<M: Mode> I2c<'_, M, MultiMaster> {
    /// Changes its addresses as a target
    pub fn reconfigure_addresses(&self, addresses: OwnAddresses) {
        let (first, second) = match addresses {
            OwnAddresses::OA1(first) => (Some(first), None),
            OwnAddresses::OA2(second) => (None, Some(second)),
            OwnAddresses::Both { oa1, oa2 } => (Some(oa1), Some(oa2)),
        };
        let (oar1, oar2) = (self.info.reg(OAR1), self.info.reg(OAR2));
        // They only change while they are disabled
        oar1.write(0);
        oar2.write(0);
        if let Some(address) = first {
            let bits = match address {
                Address::SevenBit(address) => (address as u32 & 0x7F) << 1,
                Address::TenBit(address) => address as u32 & 0x3FF | 1 << 10,
            };
            oar1.write(bits);
            oar1.write(bits | 1 << 15);
        }
        if let Some(second) = second {
            let bits = (second.addr as u32 & 0x7F) << 1 | (second.mask as u32) << 8;
            oar2.write(bits);
            oar2.write(bits | 1 << 15);
        }
    }

    /// Waits for some of `flags`, as a target: the status
    async fn wait_target(&self, flags: u32, waiting: Option<Waiting>) -> Result<u32, Error> {
        let (info, state) = (self.info, self.state);
        poll_fn(|cx| {
            state.waker.register(cx.waker());
            let isr = info.reg(ISR).read();
            for (flag, error) in [
                (BERR, Error::Bus),
                (ARLO, Error::Arbitration),
                (TIMEOUT, Error::Timeout),
            ] {
                if isr & flag != 0 {
                    info.reg(ICR).write(flag);
                    return Poll::Ready(Err(error));
                }
            }
            if isr & flags != 0 {
                return Poll::Ready(Ok(isr));
            }
            match waiting {
                Some(Waiting::Polling(limit)) if cpu::counter() > limit => return Poll::Ready(Err(Error::Timeout)),
                // The enables of these flags have their same bits. And the one of the errors
                Some(Waiting::Interrupts) => critical_section::with(|_| info.reg(CR1).set(flags | 1 << 7)),
                _ => {}
            }
            Poll::Pending
        })
        .await
    }
    /// Waits for a call. It holds the bus until it is answered
    async fn listen_with(&self, waiting: Option<Waiting>) -> Result<SlaveCommand, Error> {
        let isr = self.wait_target(ADDR, waiting).await?;
        let kind = if isr & 1 << 16 != 0 {
            SlaveCommandKind::Read
        } else {
            SlaveCommandKind::Write
        };
        let address = match (isr >> 17 & 0x7F) as u8 {
            // The start of an address of 10 bits, reserved among those of 7
            0x78..=0x7B => Address::TenBit(self.info.reg(OAR1).read() as u16 & 0x3FF),
            address => Address::SevenBit(address),
        };
        Ok(SlaveCommand { kind, address })
    }
    /// Takes what the controller writes, until it stops or starts again
    async fn receive(&self, buffer: &mut [u8], waiting: Waiting) -> Result<usize, Error> {
        let info = self.info;
        // Refuses the byte after those it has read
        let refuse = || info.reg(CR2).set(1 << 15);
        // Those of the message before: this one has not begun, since the bus is held
        info.reg(ICR).write(NACKF | STOPF);
        if info.reg(ISR).any(RXNE) {
            info.reg(RXDR).read();
        }
        if buffer.is_empty() {
            refuse();
        }
        info.reg(ICR).write(ADDR);
        let mut n = 0;
        loop {
            let isr = self.wait_target(RXNE | STOPF | ADDR, Some(waiting)).await?;
            if isr & RXNE != 0 {
                if n + 1 >= buffer.len() {
                    refuse();
                }
                let byte = info.reg(RXDR).read() as u8;
                if let Some(place) = buffer.get_mut(n) {
                    *place = byte;
                    n += 1;
                }
            } else {
                // Another call, if it is not a stop, is for the next `listen`
                info.reg(ICR).write(STOPF);
                return Ok(n);
            }
        }
    }
    /// Gives `write`, and 0xFF after it, until the controller has enough
    async fn send(&self, write: &[u8], waiting: Waiting) -> Result<SendStatus, Error> {
        let info = self.info;
        info.reg(ICR).write(NACKF | STOPF);
        // Forgets what the message before did not take
        info.reg(ISR).write(TXE);
        info.reg(ICR).write(ADDR);
        let mut n = 0;
        loop {
            let isr = self.wait_target(TXIS | NACKF | STOPF | ADDR, Some(waiting)).await?;
            if isr & (NACKF | STOPF | ADDR) != 0 {
                // One is still in the register
                let sent = if isr & TXE == 0 { n - 1 } else { n };
                info.reg(ISR).write(TXE);
                info.reg(ICR).write(NACKF);
                return Ok(match write.len().saturating_sub(sent) {
                    0 => SendStatus::Done,
                    left => SendStatus::LeftoverBytes(left),
                });
            }
            info.reg(TXDR).write(write.get(n).copied().unwrap_or(0xFF) as u32);
            n += 1;
        }
    }

    /// As [Self::listen], by polling, for ever
    pub fn blocking_listen(&mut self) -> Result<SlaveCommand, Error> {
        block_on(self.listen_with(None))
    }
    /// As [Self::respond_to_write], by polling
    pub fn blocking_respond_to_write(&mut self, buffer: &mut [u8]) -> Result<usize, Error> {
        let result = block_on(self.receive(buffer, Waiting::Polling(self.limit())));
        if result == Err(Error::Timeout) {
            restart(self.info);
        }
        result
    }
    /// As [Self::respond_to_read], by polling
    pub fn blocking_respond_to_read(&mut self, write: &[u8]) -> Result<SendStatus, Error> {
        let result = block_on(self.send(write, Waiting::Polling(self.limit())));
        if result == Err(Error::Timeout) {
            restart(self.info);
        }
        result
    }
}
impl I2c<'_, Async, MultiMaster> {
    /// Waits, for ever, until a controller calls one of its addresses. The bus is held until it is answered
    pub async fn listen(&mut self) -> Result<SlaveCommand, Error> {
        self.listen_with(Some(Waiting::Interrupts)).await
    }
    /// Takes what the controller writes after a [SlaveCommandKind::Write]: how many bytes, until it stops or calls again.
    /// Those that do not fit in `buffer` are refused
    pub async fn respond_to_write(&mut self, buffer: &mut [u8]) -> Result<usize, Error> {
        self.answer(self.receive(buffer, Waiting::Interrupts)).await
    }
    /// Gives `write` to the controller after a [SlaveCommandKind::Read]. If it wants more, it reads 0xFF
    pub async fn respond_to_read(&mut self, write: &[u8]) -> Result<SendStatus, Error> {
        self.answer(self.send(write, Waiting::Interrupts)).await
    }
    /// In its time. If not, or if it is dropped, it lets the bus go
    async fn answer<T>(&self, answer: impl Future<Output = Result<T, Error>>) -> Result<T, Error> {
        let on_drop = OnDrop::new(|| restart(self.info));
        let result = with_timeout(self.timeout, answer).await.unwrap_or(Err(Error::Timeout));
        if !matches!(result, Err(Error::Timeout)) {
            on_drop.defuse();
        }
        result
    }
}

fn pull(up: bool) -> Pull {
    if up { Pull::Up } else { Pull::None }
}

impl<M: Mode, IM: MasterMode> Drop for I2c<'_, M, IM> {
    fn drop(&mut self) {
        for interrupt in self.info.interrupts {
            interrupt.disable();
        }
        self.info.reg(CR1).write(0);
        for pin in &self.pins {
            pin.set_as_analog();
        }
        critical_section::with(|_| rcc::disable(self.info.clock.0, self.info.clock.1));
    }
}

//#region "Traits"

impl<M: Mode, IM: MasterMode> SetConfig for I2c<'_, M, IM> {
    type Config = Config;
    type ConfigError = ConfigError;
    fn set_config(&mut self, config: &Config) -> Result<(), ConfigError> {
        self.set_config(config)
    }
}
impl<M: Mode, IM: MasterMode> embedded_hal::i2c::ErrorType for I2c<'_, M, IM> {
    type Error = Error;
}
impl<M: Mode, IM: MasterMode> embedded_hal::i2c::I2c for I2c<'_, M, IM> {
    fn transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), Error> {
        self.blocking_transaction(address, operations)
    }
}
impl<IM: MasterMode> embedded_hal_async::i2c::I2c for I2c<'_, Async, IM> {
    async fn transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), Error> {
        self.transaction(address, operations).await
    }
}
impl<M: Mode, IM: MasterMode> embedded_hal::i2c::I2c<TenBitAddress> for I2c<'_, M, IM> {
    fn transaction(&mut self, address: u16, operations: &mut [Operation<'_>]) -> Result<(), Error> {
        self.blocking_transaction_to(address.into(), operations)
    }
}
impl<IM: MasterMode> embedded_hal_async::i2c::I2c<TenBitAddress> for I2c<'_, Async, IM> {
    async fn transaction(&mut self, address: u16, operations: &mut [Operation<'_>]) -> Result<(), Error> {
        self.transaction_to(address.into(), operations).await
    }
}
impl<M: Mode, IM: MasterMode> embedded_hal_02::blocking::i2c::Read for I2c<'_, M, IM> {
    type Error = Error;
    fn read(&mut self, address: u8, buffer: &mut [u8]) -> Result<(), Error> {
        self.blocking_read(address, buffer)
    }
}
impl<M: Mode, IM: MasterMode> embedded_hal_02::blocking::i2c::Write for I2c<'_, M, IM> {
    type Error = Error;
    fn write(&mut self, address: u8, bytes: &[u8]) -> Result<(), Error> {
        self.blocking_write(address, bytes)
    }
}
impl<M: Mode, IM: MasterMode> embedded_hal_02::blocking::i2c::WriteRead for I2c<'_, M, IM> {
    type Error = Error;
    fn write_read(&mut self, address: u8, bytes: &[u8], buffer: &mut [u8]) -> Result<(), Error> {
        self.blocking_write_read(address, bytes, buffer)
    }
}
impl<M: Mode, IM: MasterMode> embedded_hal_02::blocking::i2c::Transactional for I2c<'_, M, IM> {
    type Error = Error;
    fn exec(
        &mut self,
        address: u8,
        operations: &mut [embedded_hal_02::blocking::i2c::Operation<'_>],
    ) -> Result<(), Error> {
        self.blocking_run(address.into(), operations)
    }
}

//#endregion
