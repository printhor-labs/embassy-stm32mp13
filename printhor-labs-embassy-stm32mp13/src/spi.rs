//! SPI, by DMA ([Async]) or by polling ([Blocking]), with words of 4 to 32 bits ([Word]).
//!
//! As a controller ([mode::Master], the default) it is a bus: the chip select is an [Output](crate::gpio::Output) of the
//! program. It has the four wires, or only one direction (`new_txonly`, `new_rxonly`), or both directions on a single
//! wire (`new_bidi`).
//!
//! As a peripheral ([mode::Slave], `new_slave`) its chip select is a pin of the SPI: each transfer waits for it to go
//! active, and for as many words as it has.
use core::marker::PhantomData;

use embassy_embedded_hal::SetConfig;
use embassy_hal_internal::drop::OnDrop;
use embassy_hal_internal::{Peri, PeripheralType};
use embassy_time::{Duration, Timer, with_timeout};
pub use embedded_hal::spi::{MODE_0, MODE_1, MODE_2, MODE_3, Mode, Phase, Polarity};

use crate::gpio::{AnyPin, OutputType, Pull, SealedPin as _, Speed};
use crate::interrupt::typelevel::Binding;
use crate::mode::{Async, Blocking, Mode as PeriMode};
use crate::reg::Reg;
use crate::time::{Hertz, mhz};
use crate::{cpu, dma, map, peripherals, rcc};

const CR1: u32 = 0x00;
const CR2: u32 = 0x04;
const CFG1: u32 = 0x08;
const CFG2: u32 = 0x0C;
const SR: u32 = 0x14;
const IFCR: u32 = 0x18;
const TXDR: u32 = 0x20;
const RXDR: u32 = 0x30;

const SPE: u32 = 1 << 0;
const CSTART: u32 = 1 << 9;
/// Stops the clock while the FIFO of the reception is full
const MASRX: u32 = 1 << 8;
/// The single wire sends
const HDDIR: u32 = 1 << 11;
/// Something received, and room to send
const RXP: u32 = 1 << 0;
const TXP: u32 = 1 << 1;
const EOT: u32 = 1 << 3;
const SUSP: u32 = 1 << 11;
/// Underrun, overrun and mode fault
const ERRORS: u32 = 1 << 5 | 1 << 6 | 1 << 9;
/// Reception and transmission by DMA (CFG1)
const RXDMAEN: u32 = 1 << 14;
const TXDMAEN: u32 = 1 << 15;
/// The other bits of CFG1 at their reset value: no CRC
const CFG1_RESET: u32 = 0b111 << 16;

/// Why a transfer failed
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error {
    /// The DMA failed
    Dma,
    /// The peripheral lost or repeated a word
    Overrun,
    /// It did not end in its time
    Timeout,
    /// What this SPI cannot do: a direction that its constructor did not give, or, on the SPI5, a word of more than 16
    /// bits
    Unsupported,
    /// As a peripheral, a transfer longer than its buffers, or than 65535 words: it cannot go in several
    TooLong,
}
impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Dma => "DMA error",
            Self::Overrun => "a word lost or repeated",
            Self::Timeout => "timeout",
            Self::Unsupported => "not possible in this SPI",
            Self::TooLong => "too long for a single transfer",
        })
    }
}
impl core::error::Error for Error {}
impl embedded_hal::spi::Error for Error {
    fn kind(&self) -> embedded_hal::spi::ErrorKind {
        match self {
            Self::Overrun => embedded_hal::spi::ErrorKind::Overrun,
            _ => embedded_hal::spi::ErrorKind::Other,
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
    /// Below the slowest clock, a 256th of the kernel clock
    FrequencyTooLow,
    /// A buffer that is not one of the DMA, or with no room for a word of 32 bits
    Buffer,
}
impl core::fmt::Display for ConfigError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Clock => "its clock does not run",
            Self::FrequencyTooLow => "frequency too low",
            Self::Buffer => "not a buffer of the DMA",
        })
    }
}
impl core::error::Error for ConfigError {}

/// The bit of a word that goes first
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BitOrder {
    /// The least significant
    LsbFirst,
    /// The most significant
    MsbFirst,
}

/// The level that selects a peripheral
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SlaveSelectPolarity {
    /// High
    ActiveHigh,
    /// Low
    ActiveLow,
}

/// The configuration
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// The polarity and the phase of the clock
    pub mode: Mode,
    /// The bit that goes first
    pub bit_order: BitOrder,
    /// At most: the clock is the kernel clock over a power of two, from 2 to 256. A peripheral does not use it
    pub frequency: Hertz,
    /// The pull resistor of the MISO pin
    pub miso_pull: Pull,
    /// The level of the chip select that selects a peripheral. A controller does not use it
    pub nss_polarity: SlaveSelectPolarity,
}
impl Default for Config {
    fn default() -> Self {
        Self {
            mode: MODE_0,
            bit_order: BitOrder::MsbFirst,
            frequency: mhz(1),
            miso_pull: Pull::None,
            nss_polarity: SlaveSelectPolarity::ActiveLow,
        }
    }
}

/// The words of a transfer: `u8`, `u16`, `u32`, and those of any other length from 4 to 32 bits, as [word::U12]
#[allow(private_bounds)]
pub trait Word: SealedWord + Copy + 'static {}
trait SealedWord {
    /// What holds it, in the lowest bits
    type Raw: dma::Word + Default;
    const BITS: u32;
    fn raw(self) -> Self::Raw;
    fn from_raw(raw: Self::Raw) -> Self;
}
macro_rules! native_words {
    ($($word:ty),*) => {$(
        impl SealedWord for $word {
            type Raw = $word;
            const BITS: u32 = <$word>::BITS;
            fn raw(self) -> $word {
                self
            }
            fn from_raw(raw: $word) -> Self {
                raw
            }
        }
        impl Word for $word {}
    )*};
}
native_words!(u8, u16, u32);

/// The words of the lengths that Rust does not have
pub mod word {
    macro_rules! words {
        ($($name:ident $raw:ty, $bits:literal;)*) => {$(
            #[doc = concat!("A word of ", $bits, " bits: the lowest ones. The rest are not sent, and are 0 when received")]
            #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
            #[cfg_attr(feature = "defmt", derive(defmt::Format))]
            pub struct $name(pub $raw);
            impl super::SealedWord for $name {
                type Raw = $raw;
                const BITS: u32 = $bits;
                fn raw(self) -> $raw {
                    self.0
                }
                fn from_raw(raw: $raw) -> Self {
                    Self(raw)
                }
            }
            impl super::Word for $name {}
        )*};
    }
    words! {
        U4 u8, 4; U5 u8, 5; U6 u8, 6; U7 u8, 7; U9 u16, 9; U10 u16, 10; U11 u16, 11; U12 u16, 12; U13 u16, 13; U14 u16, 14; U15 u16, 15; U17 u32, 17; U18 u32, 18; U19 u32, 19; U20 u32, 20; U21 u32, 21; U22 u32, 22; U23 u32, 23; U24 u32, 24; U25 u32, 25; U26 u32, 26; U27 u32, 27; U28 u32, 28; U29 u32, 29; U30 u32, 30; U31 u32, 31;
    }
}

/// The two sides of the bus
pub mod mode {
    pub(super) trait SealedMode {
        const MASTER: bool;
    }
    /// A side of the bus
    #[allow(private_bounds)]
    pub trait CommunicationMode: SealedMode {}
    /// The controller, which gives the clock
    pub struct Master;
    /// The peripheral
    pub struct Slave;
    impl SealedMode for Master {
        const MASTER: bool = true;
    }
    impl SealedMode for Slave {
        const MASTER: bool = false;
    }
    impl CommunicationMode for Master {}
    impl CommunicationMode for Slave {}
}
use mode::{CommunicationMode, Master, Slave};

/// What an instance is
pub(crate) struct Info {
    pub base: u32,
    pub clock: (u32, u32),
    pub reset: u32,
    /// Selects its kernel clock: the frequency, 0 if it does not run
    pub kernel: fn() -> u32,
    /// The requests of the DMA: reception and transmission
    pub dma: (dma::Request, dma::Request),
    /// Its number in the ETZPC, if it has one
    pub etzpc: Option<u32>,
    /// The bytes of each FIFO
    pub fifo: usize,
}
impl Info {
    pub fn reg(&self, offset: u32) -> Reg {
        Reg(self.base + offset)
    }
    pub fn start_clock(&self) {
        critical_section::with(|_| {
            rcc::enable(self.clock.0, self.clock.1);
            rcc::reset(self.reset, self.clock.1);
        });
    }
    pub fn stop_clock(&self) {
        critical_section::with(|_| rcc::disable(self.clock.0, self.clock.1));
    }
}

pub(crate) trait SealedInstance {
    fn info() -> &'static Info;
}
/// A SPI
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static {}

pin_traits! {
    /// The clock of the SPI `T`
    SckPin: SealedSckPin,
    /// The output of the controller, for the SPI `T`. Of the I2S: its output
    MosiPin: SealedMosiPin,
    /// The input of the controller, for the SPI `T`. Of the I2S: its input
    MisoPin: SealedMisoPin,
    /// The chip select of the SPI `T` as a peripheral
    CsPin: SealedCsPin,
}

macro_rules! spis {
    ($($name:ident $base:expr, $clock:expr, $reset:expr, $kernel:expr, $dma:expr, $etzpc:expr, $fifo:literal,
        sck $sck:tt mosi $mosi:tt miso $miso:tt cs $cs:tt;)*) => {$(
        impl SealedInstance for peripherals::$name {
            fn info() -> &'static Info {
                static INFO: Info = Info {
                    base: $base,
                    clock: $clock,
                    reset: $reset,
                    kernel: $kernel,
                    dma: $dma,
                    etzpc: $etzpc,
                    fifo: $fifo,
                };
                &INFO
            }
        }
        impl Instance for peripherals::$name {}
        impl_pins!(SckPin: SealedSckPin, $name, $sck);
        impl_pins!(MosiPin: SealedMosiPin, $name, $mosi);
        impl_pins!(MisoPin: SealedMisoPin, $name, $miso);
        impl_pins!(CsPin: SealedCsPin, $name, $cs);
    )*};
}
// The pins, from reference/gen/pins.json
spis! {
    SPI1 map::APB2 + 0x4000, (rcc::APB2, 1 << 8), rcc::APB2_RST, rcc::mux::spi1, (37, 38), None, 16,
        sck[PA7 5, PB1 5, PC3 6]
        mosi[PA3 5, PC0 6]
        miso[PA6 5, PC3 5]
        cs[PA4 5, PA5 5, PC2 5, PF12 5];
    SPI2 map::APB1 + 0xB000, (rcc::APB1, 1 << 11), rcc::APB1_RST, rcc::mux::spi23, (39, 40), None, 16,
        sck[PB10 6, PH6 5]
        mosi[PA8 8, PH10 6]
        miso[PB5 5, PG1 5]
        cs[PA11 5, PB13 5, PH11 5];
    SPI3 map::APB1 + 0xC000, (rcc::APB1, 1 << 12), rcc::APB1_RST, rcc::mux::spi23, (61, 62), None, 16,
        sck[PC10 6, PH13 6]
        mosi[PC11 6, PF1 5]
        miso[PC8 5, PD4 5, PG7 5]
        cs[PD2 5, PF3 6];
    SPI4 map::APB6 + 0x2000, (rcc::APB6, 1 << 2), rcc::APB6_RST, rcc::mux::spi4, (83, 84), Some(18), 16,
        sck[PB4 5, PE12 5, PH9 5]
        mosi[PB15 5, PD1 5, PE11 5]
        miso[PE3 5, PE13 5, PF3 5]
        cs[PB3 5, PB10 5, PD10 5];
    SPI5 map::APB6 + 0x3000, (rcc::APB6, 1 << 3), rcc::APB6_RST, rcc::mux::spi5, (85, 86), Some(19), 8,
        sck[PG10 5, PH7 6]
        mosi[PE2 5, PH3 5, PH12 5]
        miso[PA8 5, PE4 1, PG8 5]
        cs[PC2 1, PF6 5, PF10 5, PH11 1];
}

/// The bits of the divider: the fastest clock up to `frequency`
fn divider(clock: u32, frequency: Hertz) -> Result<u32, ConfigError> {
    if clock == 0 {
        return Err(ConfigError::Clock);
    }
    (0..8)
        .find(|d| clock >> (d + 1) <= frequency.0)
        .ok_or(ConfigError::FrequencyTooLow)
}

/// The data wires (`COMM`)
#[derive(Clone, Copy, PartialEq, Eq)]
enum Wires {
    Both = 0b00,
    Output = 0b01,
    Input = 0b10,
    /// One, for both directions
    Shared = 0b11,
}

/// What a transfer does
#[derive(Clone, Copy)]
struct Way {
    sends: bool,
    receives: bool,
}

/// A SPI: a controller, or ([Slave]) a peripheral
pub struct Spi<'d, M: PeriMode, CM: CommunicationMode = Master> {
    info: &'static Info,
    pins: Pins<'d>,
    wires: Wires,
    /// Transmission and reception
    tx: Option<DmaPart<'d>>,
    rx: Option<DmaPart<'d>>,
    frequency: Hertz,
    _mode: PhantomData<(M, CM)>,
}
#[derive(Default)]
struct Pins<'d> {
    sck: Option<Peri<'d, AnyPin>>,
    mosi: Option<Peri<'d, AnyPin>>,
    miso: Option<Peri<'d, AnyPin>>,
    cs: Option<Peri<'d, AnyPin>>,
}
/// A stream of the DMA, and its buffer
struct DmaPart<'d> {
    channel: Peri<'d, dma::AnyChannel>,
    buffer: &'d mut [u8],
}
impl<'d> DmaPart<'d> {
    /// The interrupt of the channel is bound: the constructors prove it
    fn new<D: dma::ChannelInstance>(channel: Peri<'d, D>, buffer: &'d mut [u8]) -> Result<Self, ConfigError> {
        if !dma::is_reachable(buffer) || words::<u32>(buffer).is_empty() {
            return Err(ConfigError::Buffer);
        }
        // SAFETY: bound, as said above
        unsafe { dma::enable_interrupt::<D>() };
        Ok(Self {
            channel: channel.into(),
            buffer,
        })
    }
}
/// The aligned words inside of a buffer
fn words<W: dma::Word>(buffer: &mut [u8]) -> &mut [W] {
    // SAFETY: the words of the DMA are integers, which have no invalid value
    unsafe { buffer.align_to_mut().1 }
}

/// The outputs and the inputs of either side
fn output<'d>(pin: Peri<'d, impl crate::gpio::Pin>, af: u8) -> Option<Peri<'d, AnyPin>> {
    pin.set_as_af(af, OutputType::PushPull, Speed::High, Pull::None);
    Some(pin.into())
}
fn input<'d>(pin: Peri<'d, impl crate::gpio::Pin>, af: u8, pull: Pull) -> Option<Peri<'d, AnyPin>> {
    pin.set_as_af(af, OutputType::PushPull, Speed::Low, pull);
    Some(pin.into())
}

impl<'d> Spi<'d, Async> {
    /// By DMA. The buffers: of [dma_buffer!](crate::dma_buffer). A longer transfer goes in several
    #[allow(clippy::too_many_arguments)]
    pub fn new<T: Instance, D1: dma::ChannelInstance, D2: dma::ChannelInstance>(
        peri: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T>>,
        mosi: Peri<'d, impl MosiPin<T>>,
        miso: Peri<'d, impl MisoPin<T>>,
        tx_dma: Peri<'d, D1>,
        rx_dma: Peri<'d, D2>,
        _irq: impl Binding<D1::Interrupt, dma::InterruptHandler<D1>>
        + Binding<D2::Interrupt, dma::InterruptHandler<D2>>
        + 'd,
        tx_buffer: &'d mut [u8],
        rx_buffer: &'d mut [u8],
        config: Config,
    ) -> Result<Self, ConfigError> {
        Self::check(T::info(), &config)?;
        let tx = Some(DmaPart::new(tx_dma, tx_buffer)?);
        let rx = Some(DmaPart::new(rx_dma, rx_buffer)?);
        let sck_af = sck.af();
        let mosi_af = mosi.af();
        let miso_af = miso.af();
        let pins = || Pins {
            sck: output(sck, sck_af),
            mosi: output(mosi, mosi_af),
            miso: input(miso, miso_af, config.miso_pull),
            ..Default::default()
        };
        Self::new_inner(peri, pins, Wires::Both, (tx, rx), config)
    }
    /// As [Self::new], without the input. The buffer: of [dma_buffer!](crate::dma_buffer). A longer transfer goes in several
    pub fn new_txonly<T: Instance, D: dma::ChannelInstance>(
        peri: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T>>,
        mosi: Peri<'d, impl MosiPin<T>>,
        tx_dma: Peri<'d, D>,
        _irq: impl Binding<D::Interrupt, dma::InterruptHandler<D>> + 'd,
        tx_buffer: &'d mut [u8],
        config: Config,
    ) -> Result<Self, ConfigError> {
        Self::check(T::info(), &config)?;
        let tx = Some(DmaPart::new(tx_dma, tx_buffer)?);
        let rx = None;
        let sck_af = sck.af();
        let mosi_af = mosi.af();
        let pins = || Pins {
            sck: output(sck, sck_af),
            mosi: output(mosi, mosi_af),
            ..Default::default()
        };
        Self::new_inner(peri, pins, Wires::Output, (tx, rx), config)
    }
    /// As [Self::new_txonly], without the clock either: for what has its own, as the WS2812
    pub fn new_txonly_nosck<T: Instance, D: dma::ChannelInstance>(
        peri: Peri<'d, T>,
        mosi: Peri<'d, impl MosiPin<T>>,
        tx_dma: Peri<'d, D>,
        _irq: impl Binding<D::Interrupt, dma::InterruptHandler<D>> + 'd,
        tx_buffer: &'d mut [u8],
        config: Config,
    ) -> Result<Self, ConfigError> {
        Self::check(T::info(), &config)?;
        let tx = Some(DmaPart::new(tx_dma, tx_buffer)?);
        let rx = None;
        let mosi_af = mosi.af();
        let pins = || Pins {
            mosi: output(mosi, mosi_af),
            ..Default::default()
        };
        Self::new_inner(peri, pins, Wires::Output, (tx, rx), config)
    }
    /// As [Self::new], without the output. The buffer: of [dma_buffer!](crate::dma_buffer). A longer transfer goes in several
    pub fn new_rxonly<T: Instance, D: dma::ChannelInstance>(
        peri: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T>>,
        miso: Peri<'d, impl MisoPin<T>>,
        rx_dma: Peri<'d, D>,
        _irq: impl Binding<D::Interrupt, dma::InterruptHandler<D>> + 'd,
        rx_buffer: &'d mut [u8],
        config: Config,
    ) -> Result<Self, ConfigError> {
        Self::check(T::info(), &config)?;
        let tx = None;
        let rx = Some(DmaPart::new(rx_dma, rx_buffer)?);
        let sck_af = sck.af();
        let miso_af = miso.af();
        let pins = || Pins {
            sck: output(sck, sck_af),
            miso: input(miso, miso_af, config.miso_pull),
            ..Default::default()
        };
        Self::new_inner(peri, pins, Wires::Input, (tx, rx), config)
    }
    /// As [Self::new], with both directions on the MOSI pin: it writes or reads, not both at once
    #[allow(clippy::too_many_arguments)]
    pub fn new_bidi<T: Instance, D1: dma::ChannelInstance, D2: dma::ChannelInstance>(
        peri: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T>>,
        sdio: Peri<'d, impl MosiPin<T>>,
        tx_dma: Peri<'d, D1>,
        rx_dma: Peri<'d, D2>,
        _irq: impl Binding<D1::Interrupt, dma::InterruptHandler<D1>>
        + Binding<D2::Interrupt, dma::InterruptHandler<D2>>
        + 'd,
        tx_buffer: &'d mut [u8],
        rx_buffer: &'d mut [u8],
        config: Config,
    ) -> Result<Self, ConfigError> {
        Self::check(T::info(), &config)?;
        let tx = Some(DmaPart::new(tx_dma, tx_buffer)?);
        let rx = Some(DmaPart::new(rx_dma, rx_buffer)?);
        let sck_af = sck.af();
        let sdio_af = sdio.af();
        let pins = || Pins {
            sck: output(sck, sck_af),
            mosi: output(sdio, sdio_af),
            ..Default::default()
        };
        Self::new_inner(peri, pins, Wires::Shared, (tx, rx), config)
    }
}

impl<'d> Spi<'d, Blocking> {
    /// By polling, without interrupts nor DMA
    pub fn new_blocking<T: Instance>(
        peri: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T>>,
        mosi: Peri<'d, impl MosiPin<T>>,
        miso: Peri<'d, impl MisoPin<T>>,
        config: Config,
    ) -> Result<Self, ConfigError> {
        Self::check(T::info(), &config)?;
        let tx = None;
        let rx = None;
        let sck_af = sck.af();
        let mosi_af = mosi.af();
        let miso_af = miso.af();
        let pins = || Pins {
            sck: output(sck, sck_af),
            mosi: output(mosi, mosi_af),
            miso: input(miso, miso_af, config.miso_pull),
            ..Default::default()
        };
        Self::new_inner(peri, pins, Wires::Both, (tx, rx), config)
    }
    /// As [Self::new_blocking], without the input
    pub fn new_blocking_txonly<T: Instance>(
        peri: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T>>,
        mosi: Peri<'d, impl MosiPin<T>>,
        config: Config,
    ) -> Result<Self, ConfigError> {
        Self::check(T::info(), &config)?;
        let tx = None;
        let rx = None;
        let sck_af = sck.af();
        let mosi_af = mosi.af();
        let pins = || Pins {
            sck: output(sck, sck_af),
            mosi: output(mosi, mosi_af),
            ..Default::default()
        };
        Self::new_inner(peri, pins, Wires::Output, (tx, rx), config)
    }
    /// As [Self::new_blocking_txonly], without the clock either: for what has its own, as the WS2812
    pub fn new_blocking_txonly_nosck<T: Instance>(
        peri: Peri<'d, T>,
        mosi: Peri<'d, impl MosiPin<T>>,
        config: Config,
    ) -> Result<Self, ConfigError> {
        Self::check(T::info(), &config)?;
        let tx = None;
        let rx = None;
        let mosi_af = mosi.af();
        let pins = || Pins {
            mosi: output(mosi, mosi_af),
            ..Default::default()
        };
        Self::new_inner(peri, pins, Wires::Output, (tx, rx), config)
    }
    /// As [Self::new_blocking], without the output
    pub fn new_blocking_rxonly<T: Instance>(
        peri: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T>>,
        miso: Peri<'d, impl MisoPin<T>>,
        config: Config,
    ) -> Result<Self, ConfigError> {
        Self::check(T::info(), &config)?;
        let tx = None;
        let rx = None;
        let sck_af = sck.af();
        let miso_af = miso.af();
        let pins = || Pins {
            sck: output(sck, sck_af),
            miso: input(miso, miso_af, config.miso_pull),
            ..Default::default()
        };
        Self::new_inner(peri, pins, Wires::Input, (tx, rx), config)
    }
    /// As [Self::new_blocking], with both directions on the MOSI pin: it writes or reads, not both at once
    pub fn new_blocking_bidi<T: Instance>(
        peri: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T>>,
        sdio: Peri<'d, impl MosiPin<T>>,
        config: Config,
    ) -> Result<Self, ConfigError> {
        Self::check(T::info(), &config)?;
        let tx = None;
        let rx = None;
        let sck_af = sck.af();
        let sdio_af = sdio.af();
        let pins = || Pins {
            sck: output(sck, sck_af),
            mosi: output(sdio, sdio_af),
            ..Default::default()
        };
        Self::new_inner(peri, pins, Wires::Shared, (tx, rx), config)
    }
}

impl<'d> Spi<'d, Async, Slave> {
    /// A peripheral, by DMA. The buffers, of [dma_buffer!](crate::dma_buffer), hold the longest transfer.
    ///
    /// A transfer has to be waiting when the controller selects it: what comes before is lost. It ends with its last
    /// word, however long the controller takes. Dropped before, nothing of it is known
    #[allow(clippy::too_many_arguments)]
    pub fn new_slave<T: Instance, D1: dma::ChannelInstance, D2: dma::ChannelInstance>(
        peri: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T>>,
        mosi: Peri<'d, impl MosiPin<T>>,
        miso: Peri<'d, impl MisoPin<T>>,
        cs: Peri<'d, impl CsPin<T>>,
        tx_dma: Peri<'d, D1>,
        rx_dma: Peri<'d, D2>,
        _irq: impl Binding<D1::Interrupt, dma::InterruptHandler<D1>>
        + Binding<D2::Interrupt, dma::InterruptHandler<D2>>
        + 'd,
        tx_buffer: &'d mut [u8],
        rx_buffer: &'d mut [u8],
        config: Config,
    ) -> Result<Self, ConfigError> {
        Self::check(T::info(), &config)?;
        let tx = Some(DmaPart::new(tx_dma, tx_buffer)?);
        let rx = Some(DmaPart::new(rx_dma, rx_buffer)?);
        let sck_af = sck.af();
        let mosi_af = mosi.af();
        let miso_af = miso.af();
        let cs_af = cs.af();
        let pins = || Pins {
            sck: input(sck, sck_af, Pull::None),
            mosi: input(mosi, mosi_af, Pull::None),
            miso: output(miso, miso_af),
            cs: input(cs, cs_af, Pull::None),
        };
        Self::new_inner(peri, pins, Wires::Both, (tx, rx), config)
    }
}

impl<'d> Spi<'d, Blocking, Slave> {
    /// A peripheral, by polling: for a slow controller, since the CPU has a FIFO (16 bytes, 8 in the SPI5) of
    /// margin. A transfer waits for the controller for ever
    pub fn new_blocking_slave<T: Instance>(
        peri: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T>>,
        mosi: Peri<'d, impl MosiPin<T>>,
        miso: Peri<'d, impl MisoPin<T>>,
        cs: Peri<'d, impl CsPin<T>>,
        config: Config,
    ) -> Result<Self, ConfigError> {
        Self::check(T::info(), &config)?;
        let tx = None;
        let rx = None;
        let sck_af = sck.af();
        let mosi_af = mosi.af();
        let miso_af = miso.af();
        let cs_af = cs.af();
        let pins = || Pins {
            sck: input(sck, sck_af, Pull::None),
            mosi: input(mosi, mosi_af, Pull::None),
            miso: output(miso, miso_af),
            cs: input(cs, cs_af, Pull::None),
        };
        Self::new_inner(peri, pins, Wires::Both, (tx, rx), config)
    }
}

impl<'d, CM: CommunicationMode> Spi<'d, Async, CM> {
    /// `n` words of the buffers
    async fn exchange<W: Word>(&mut self, n: usize, way: Way) -> Result<(), Error> {
        let info = self.info;
        self.prepare::<W>(n, way)?;
        let cfg1 = info.reg(CFG1);
        // Ended, or dropped before: nothing goes on
        let _stop = OnDrop::new(|| {
            info.reg(CR1).clear(SPE);
            cfg1.clear(RXDMAEN | TXDMAEN);
        });
        // The order of RM0475: the stream of the reception, the requests, the one of the transmission
        let rx = match &mut self.rx {
            Some(part) if way.receives => {
                cfg1.set(RXDMAEN);
                let buffer = &mut words::<W::Raw>(part.buffer)[..n];
                // SAFETY: the interrupts of the streams are bound, and these are the data registers of the
                // peripheral of the requests
                let transfer =
                    unsafe { dma::Transfer::new_read(part.channel.reborrow(), info.dma.0, info.base + RXDR, buffer) };
                Some(transfer.map_err(|_| Error::Dma)?)
            }
            _ => None,
        };
        let tx = match &mut self.tx {
            Some(part) if way.sends => {
                let buffer = &words::<W::Raw>(part.buffer)[..n];
                // SAFETY: as above
                let transfer =
                    unsafe { dma::Transfer::new_write(part.channel.reborrow(), info.dma.1, buffer, info.base + TXDR) };
                cfg1.set(TXDMAEN);
                Some(transfer.map_err(|_| Error::Dma)?)
            }
            _ => None,
        };
        info.reg(CR1).set(SPE);
        if CM::MASTER {
            info.reg(CR1).set(CSTART);
        }
        let moved = async {
            if let Some(tx) = tx {
                tx.await.map_err(|_| Error::Dma)?;
            }
            if let Some(rx) = rx {
                rx.await.map_err(|_| Error::Dma)?;
            }
            Ok(())
        };
        if !CM::MASTER {
            moved.await?;
            return finish(info, 1_000);
        }
        let time = |bits: usize| bits as u64 * 1_000_000 / self.frequency.0 as u64;
        // Twice its time, and the latency of the executor
        let limit = Duration::from_micros(2 * time(n * W::BITS as usize) + 10_000);
        with_timeout(limit, moved).await.unwrap_or(Err(Error::Timeout))?;
        if !way.receives {
            // What the FIFO and the shift register still hold
            let left = time((n * W::BITS as usize).min(info.fifo * 8 + W::BITS as usize));
            if left > 20 {
                Timer::after_micros(left).await;
            }
        }
        // The last word is here: its end is at most half a cycle away
        finish(info, 100)
    }

    /// The words that fit in the buffers
    fn room<W: Word>(&mut self, way: Way) -> usize {
        let mut room = 0xFFFF;
        for (part, used) in [(&mut self.tx, way.sends), (&mut self.rx, way.receives)] {
            if used {
                room = room.min(part.as_mut().map_or(0, |part| words::<W::Raw>(part.buffer).len()));
            }
        }
        room
    }
    /// Leaves `n` words to send in the buffer: those of `data`, then zeros
    fn fill<W: Word>(&mut self, data: &[W], n: usize) {
        if let Some(part) = &mut self.tx {
            let data = data
                .iter()
                .map(|word| word.raw())
                .chain(core::iter::repeat(W::Raw::default()));
            words::<W::Raw>(part.buffer)[..n]
                .iter_mut()
                .zip(data)
                .for_each(|(place, word)| *place = word);
        }
    }
    /// Takes the words received
    fn take<W: Word>(&mut self, data: &mut [W]) {
        if let Some(part) = &mut self.rx {
            let received = words::<W::Raw>(part.buffer).iter();
            data.iter_mut()
                .zip(received)
                .for_each(|(place, word)| *place = W::from_raw(*word));
        }
    }

    /// Sends `write` (then zeros) and receives `read` (what is beyond is dropped)
    async fn run<W: Word>(&mut self, mut read: &mut [W], mut write: &[W]) -> Result<(), Error> {
        let way = self.way(!read.is_empty(), !write.is_empty())?;
        let room = self.room::<W>(way);
        if !CM::MASTER && read.len().max(write.len()) > room {
            return Err(Error::TooLong);
        }
        while !read.is_empty() || !write.is_empty() {
            let n = read.len().max(write.len()).min(room);
            let (sent, received) = (write.len().min(n), read.len().min(n));
            self.fill(&write[..sent], n);
            self.exchange::<W>(n, way).await?;
            self.take(&mut read[..received]);
            write = &write[sent..];
            read = &mut read[received..];
        }
        Ok(())
    }

    /// Reads, sending zeros
    pub async fn read<W: Word>(&mut self, data: &mut [W]) -> Result<(), Error> {
        self.run(data, &[]).await
    }
    /// Writes. What it receives is dropped
    pub async fn write<W: Word>(&mut self, data: &[W]) -> Result<(), Error> {
        self.run(&mut [], data).await
    }
    /// Reads and writes at once: if `read` is the longest, it sends zeros at the end
    pub async fn transfer<W: Word>(&mut self, read: &mut [W], write: &[W]) -> Result<(), Error> {
        self.run(read, write).await
    }
    /// Writes `data`, and leaves there what it reads
    pub async fn transfer_in_place<W: Word>(&mut self, data: &mut [W]) -> Result<(), Error> {
        let way = self.way(true, true)?;
        let room = self.room::<W>(way);
        if !CM::MASTER && data.len() > room {
            return Err(Error::TooLong);
        }
        for chunk in data.chunks_mut(room.max(1)) {
            self.fill(chunk, chunk.len());
            self.exchange::<W>(chunk.len(), way).await?;
            self.take(chunk);
        }
        Ok(())
    }
}

/// Waits for the end of a transfer whose data has moved: up to `limit` us
fn finish(info: &Info, limit: u64) -> Result<(), Error> {
    let start = cpu::counter();
    let limit = limit * (rcc::HSE_HZ / 1_000_000) as u64;
    while !info.reg(SR).any(EOT) && cpu::counter() - start < limit {}
    match info.reg(SR).read() {
        status if status & ERRORS != 0 => Err(Error::Overrun),
        status if status & EOT == 0 => Err(Error::Timeout),
        _ => Ok(()),
    }
}

impl<'d, M: PeriMode, CM: CommunicationMode> Spi<'d, M, CM> {
    /// Before a pin moves
    fn check(info: &Info, config: &Config) -> Result<(), ConfigError> {
        match (info.kernel)() {
            0 => Err(ConfigError::Clock),
            clock if CM::MASTER => divider(clock, config.frequency).map(|_| ()),
            _ => Ok(()),
        }
    }
    fn new_inner<T: Instance>(
        _peri: Peri<'d, T>,
        pins: impl FnOnce() -> Pins<'d>,
        wires: Wires,
        (tx, rx): (Option<DmaPart<'d>>, Option<DmaPart<'d>>),
        config: Config,
    ) -> Result<Self, ConfigError> {
        let info = T::info();
        info.start_clock();
        if let (Some(number), true) = (info.etzpc, tx.is_some() || rx.is_some()) {
            dma::open_peripheral(number);
        }
        let mut spi = Self {
            info,
            pins: Pins::default(),
            wires,
            tx,
            rx,
            frequency: config.frequency,
            _mode: PhantomData,
        };
        spi.set_config(&config)?;
        // The clock is already at its idle level
        spi.pins = pins();
        Ok(spi)
    }

    /// Changes the configuration
    pub fn set_config(&mut self, config: &Config) -> Result<(), ConfigError> {
        Self::check(self.info, config)?;
        if CM::MASTER {
            self.write_frequency(config.frequency)?;
        } else {
            self.info.reg(CFG1).write(CFG1_RESET | 7);
        }
        let high = config.mode.polarity == Polarity::IdleHigh;
        let phase = config.mode.phase == Phase::CaptureOnSecondTransition;
        let lsb = config.bit_order == BitOrder::LsbFirst;
        let side = if CM::MASTER {
            // The chip select by software, always selected (`SSI`). Between transfers the clock stays at its idle
            // level: the peripheral keeps the pins
            self.info.reg(CR1).write(1 << 12);
            1 << 22 | 1 << 26 | 1 << 31
        } else {
            ((config.nss_polarity == SlaveSelectPolarity::ActiveHigh) as u32) << 28
        };
        self.info
            .reg(CFG2)
            .write(side | (self.wires as u32) << 17 | (lsb as u32) << 23 | (phase as u32) << 24 | (high as u32) << 25);
        if let (Some(miso), true) = (&self.pins.miso, CM::MASTER) {
            miso.set_pull(config.miso_pull);
        }
        Ok(())
    }

    /// What a transfer with something to `read` and to `write` does, if it can be
    fn way(&self, read: bool, write: bool) -> Result<Way, Error> {
        match self.wires {
            Wires::Both => Ok(Way {
                sends: true,
                receives: true,
            }),
            Wires::Output if read => Err(Error::Unsupported),
            Wires::Input if write => Err(Error::Unsupported),
            Wires::Shared if read && write => Err(Error::Unsupported),
            _ => Ok(Way {
                sends: write,
                receives: read,
            }),
        }
    }
    /// Sets up a transfer of `n` words, still stopped
    fn prepare<W: Word>(&self, n: usize, way: Way) -> Result<(), Error> {
        let info = self.info;
        if W::BITS as usize > info.fifo * 2 {
            return Err(Error::Unsupported);
        }
        info.reg(IFCR).write(0xFF8);
        info.reg(CR2).write(n as u32);
        info.reg(CFG1).modify(0x1F, W::BITS - 1);
        info.reg(CR1).modify(MASRX | HDDIR, if way.sends { HDDIR } else { 0 });
        Ok(())
    }

    /// `n` words, by the CPU: `next(i)` gives each one to send, and `take(i, word)` takes the received
    fn blocking_run<W: Word>(
        &mut self,
        n: usize,
        way: Way,
        mut access: impl FnMut(usize, Option<W>) -> Option<W>,
    ) -> Result<(), Error> {
        let info = self.info;
        // The counter of the peripheral has 16 bits
        const LONGEST: usize = 0xFFFF;
        if !CM::MASTER && n > LONGEST {
            return Err(Error::TooLong);
        }
        // Never more in flight than the FIFO holds, however long an interrupt takes
        let depth = info.fifo / size_of::<W::Raw>();
        for first in (0..n).step_by(LONGEST) {
            let len = (n - first).min(LONGEST);
            self.prepare::<W>(len, way)?;
            if CM::MASTER && !way.sends {
                info.reg(CR1).set(MASRX);
            }
            info.reg(CR1).set(SPE);
            if CM::MASTER {
                info.reg(CR1).set(CSTART);
            }
            let (mut sent, mut received) = (0, 0);
            let mut result = Ok(());
            let mut last = cpu::counter();
            while (way.sends && sent < len) || (way.receives && received < len) {
                let status = info.reg(SR).read();
                if status & ERRORS != 0 {
                    result = Err(Error::Overrun);
                    break;
                }
                let mut moved = false;
                if way.sends && sent < len && status & TXP != 0 && (!way.receives || sent - received < depth) {
                    let word = access(first + sent, None).map_or(W::Raw::default(), W::raw);
                    // SAFETY: the data register, a word at a time
                    unsafe { ((info.base + TXDR) as *mut W::Raw).write_volatile(word) };
                    sent += 1;
                    moved = true;
                }
                if way.receives && status & RXP != 0 {
                    // SAFETY: as above
                    let word = unsafe { ((info.base + RXDR) as *const W::Raw).read_volatile() };
                    access(first + received, Some(W::from_raw(word)));
                    received += 1;
                    moved = true;
                } else if status & SUSP != 0 {
                    // The FIFO was full, and is empty now: the clock goes on
                    info.reg(IFCR).write(SUSP);
                }
                if moved {
                    last = cpu::counter();
                } else if CM::MASTER && cpu::counter() - last > (rcc::HSE_HZ / 100) as u64 {
                    // 10 ms: a word takes much less
                    result = Err(Error::Timeout);
                    break;
                }
            }
            // Without the reception, the FIFO still has words to send
            let result = result.and_then(|()| finish(info, if way.receives && CM::MASTER { 100 } else { 10_000 }));
            info.reg(CR1).clear(SPE);
            result?;
        }
        Ok(())
    }

    /// Reads, sending zeros
    pub fn blocking_read<W: Word>(&mut self, data: &mut [W]) -> Result<(), Error> {
        self.blocking_transfer(data, &[])
    }
    /// Writes. What it receives is dropped
    pub fn blocking_write<W: Word>(&mut self, data: &[W]) -> Result<(), Error> {
        self.blocking_transfer(&mut [], data)
    }
    /// Reads and writes at once: if `read` is the longest, it sends zeros at the end
    pub fn blocking_transfer<W: Word>(&mut self, read: &mut [W], write: &[W]) -> Result<(), Error> {
        let way = self.way(!read.is_empty(), !write.is_empty())?;
        self.blocking_run(read.len().max(write.len()), way, |i, received| match received {
            None => write.get(i).copied(),
            Some(word) => {
                if let Some(place) = read.get_mut(i) {
                    *place = word;
                }
                None
            }
        })
    }
    /// Writes `data`, and leaves there what it reads
    pub fn blocking_transfer_in_place<W: Word>(&mut self, data: &mut [W]) -> Result<(), Error> {
        let way = self.way(true, true)?;
        self.blocking_run(data.len(), way, |i, received| match received {
            None => Some(data[i]),
            Some(word) => {
                data[i] = word;
                None
            }
        })
    }
    /// Nothing to wait for: every transfer ends before its method returns
    pub fn blocking_flush(&mut self) -> Result<(), Error> {
        Ok(())
    }
}

impl<M: PeriMode> Spi<'_, M> {
    /// The fastest clock up to `frequency`: [Self::frequency] tells which
    pub fn set_frequency(&mut self, frequency: Hertz) -> Result<(), ConfigError> {
        self.write_frequency(frequency)
    }
    /// The frequency of the clock
    pub fn frequency(&self) -> Hertz {
        self.frequency
    }
}
impl<M: PeriMode, CM: CommunicationMode> Spi<'_, M, CM> {
    fn write_frequency(&mut self, frequency: Hertz) -> Result<(), ConfigError> {
        let clock = (self.info.kernel)();
        let divider = divider(clock, frequency)?;
        self.frequency = Hertz(clock >> (divider + 1));
        self.info.reg(CFG1).write(divider << 28 | CFG1_RESET | 7);
        Ok(())
    }
}

impl<M: PeriMode, CM: CommunicationMode> Drop for Spi<'_, M, CM> {
    fn drop(&mut self) {
        self.info.reg(CR1).clear(SPE);
        let pins = &self.pins;
        for pin in [&pins.sck, &pins.mosi, &pins.miso, &pins.cs].into_iter().flatten() {
            pin.set_as_analog();
        }
        self.info.stop_clock();
    }
}

//#region "Traits"

impl<M: PeriMode> SetConfig for Spi<'_, M> {
    type Config = Config;
    type ConfigError = ConfigError;
    fn set_config(&mut self, config: &Config) -> Result<(), ConfigError> {
        self.set_config(config)
    }
}
impl<M: PeriMode> embedded_hal::spi::ErrorType for Spi<'_, M> {
    type Error = Error;
}
impl<M: PeriMode, W: Word> embedded_hal::spi::SpiBus<W> for Spi<'_, M> {
    fn read(&mut self, words: &mut [W]) -> Result<(), Error> {
        self.blocking_read(words)
    }
    fn write(&mut self, words: &[W]) -> Result<(), Error> {
        self.blocking_write(words)
    }
    fn transfer(&mut self, read: &mut [W], write: &[W]) -> Result<(), Error> {
        self.blocking_transfer(read, write)
    }
    fn transfer_in_place(&mut self, words: &mut [W]) -> Result<(), Error> {
        self.blocking_transfer_in_place(words)
    }
    fn flush(&mut self) -> Result<(), Error> {
        self.blocking_flush()
    }
}
impl<W: Word> embedded_hal_async::spi::SpiBus<W> for Spi<'_, Async> {
    async fn read(&mut self, words: &mut [W]) -> Result<(), Error> {
        self.read(words).await
    }
    async fn write(&mut self, words: &[W]) -> Result<(), Error> {
        self.write(words).await
    }
    async fn transfer(&mut self, read: &mut [W], write: &[W]) -> Result<(), Error> {
        self.transfer(read, write).await
    }
    async fn transfer_in_place(&mut self, words: &mut [W]) -> Result<(), Error> {
        self.transfer_in_place(words).await
    }
    async fn flush(&mut self) -> Result<(), Error> {
        self.blocking_flush()
    }
}
impl<M: PeriMode> embedded_hal_02::blocking::spi::Transfer<u8> for Spi<'_, M> {
    type Error = Error;
    fn transfer<'w>(&mut self, words: &'w mut [u8]) -> Result<&'w [u8], Error> {
        self.blocking_transfer_in_place(words)?;
        Ok(words)
    }
}
impl<M: PeriMode> embedded_hal_02::blocking::spi::Write<u8> for Spi<'_, M> {
    type Error = Error;
    fn write(&mut self, words: &[u8]) -> Result<(), Error> {
        self.blocking_write(words)
    }
}

//#endregion
