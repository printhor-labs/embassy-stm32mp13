//! I2S and PCM: sound, by DMA, on the SPI1 to the SPI4.
//!
//! The buffers are circular: a program writes or reads them in time, by pieces of any size. The samples of the left and
//! the right channels alternate, the left first
use core::future::poll_fn;
use core::marker::PhantomData;
use core::task::Poll;

use embassy_hal_internal::Peri;
use embassy_time::Timer;

use crate::gpio::{AnyPin, OutputType, Pull, SealedPin as _, Speed};
use crate::interrupt::typelevel::Binding;
pub use crate::spi::{MisoPin, MosiPin};
use crate::time::{Hertz, khz};
use crate::{dma, spi};

const CR1: u32 = 0x00;
const CFG1: u32 = 0x08;
const CFG2: u32 = 0x0C;
const SR: u32 = 0x14;
const IFCR: u32 = 0x18;
const TXDR: u32 = 0x20;
const RXDR: u32 = 0x30;
const I2SCFGR: u32 = 0x50;

const SPE: u32 = 1 << 0;
const CSTART: u32 = 1 << 9;
const CSUSP: u32 = 1 << 10;
const UDR: u32 = 1 << 5;
const OVR: u32 = 1 << 6;

/// Which side gives the clocks
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Mode {
    /// This one
    Master,
    /// The other
    Slave,
}
/// Where the bits of a sample go
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Standard {
    /// I2S of Philips
    Philips,
    /// Left justified
    MsbFirst,
    /// Right justified
    LsbFirst,
    /// PCM, with a long synchronization. A single channel
    PcmLongSync,
    /// PCM, with a short synchronization. A single channel
    PcmShortSync,
}
/// The bits of a sample, and those of its channel
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Format {
    /// 16 bits in 16: with samples of `u16`
    Data16Channel16,
    /// 16 bits in 32: with samples of `u16`
    Data16Channel32,
    /// 24 bits in 32: with samples of `u32`, in the lowest bits
    Data24Channel32,
    /// 32 bits: with samples of `u32`
    Data32Channel32,
}
impl Format {
    /// The bits of the data, those of the channel, and `CHLEN` and `DATLEN`
    fn shape(self) -> (u32, u32, u32) {
        match self {
            Self::Data16Channel16 => (16, 16, 0),
            Self::Data16Channel32 => (16, 32, 1 << 10),
            Self::Data24Channel32 => (24, 32, 1 << 10 | 0b01 << 8),
            Self::Data32Channel32 => (32, 32, 1 << 10 | 0b10 << 8),
        }
    }
}
/// The level of the bit clock when it is idle
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ClockPolarity {
    /// Low
    IdleLow,
    /// High
    IdleHigh,
}

/// The configuration
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// The samples per second of each channel. The nearest one that the kernel clock gives: see
    /// [I2S::sample_rate]. For the exact ones of the sound, configure a PLL
    pub frequency: Hertz,
    /// Which side gives the clocks
    pub mode: Mode,
    /// Where the bits of a sample go
    pub standard: Standard,
    /// The bits of a sample
    pub format: Format,
    /// The level of the bit clock when it is idle
    pub clock_polarity: ClockPolarity,
}
impl Default for Config {
    fn default() -> Self {
        Self {
            frequency: khz(48),
            mode: Mode::Master,
            standard: Standard::Philips,
            format: Format::Data16Channel16,
            clock_polarity: ClockPolarity::IdleLow,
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
    /// Below what the kernel clock can give
    FrequencyTooLow,
    /// Above what the kernel clock can give
    FrequencyTooHigh,
    /// The word of the buffers is not the one of the format
    Format,
    /// A buffer that is not one of the DMA, or not of an even length from 4 to 65534 samples
    Buffer,
}
impl core::fmt::Display for ConfigError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Clock => "its clock does not run",
            Self::FrequencyTooLow => "frequency too low",
            Self::FrequencyTooHigh => "frequency too high",
            Self::Format => "the samples are not those of the format",
            Self::Buffer => "not a buffer of the DMA, or not of an even length",
        })
    }
}
impl core::error::Error for ConfigError {}

/// Why it failed
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error {
    /// It only receives
    NotATransmitter,
    /// It only sends
    NotAReceiver,
    /// The program was late: samples were lost, or repeated. It goes on
    Overrun,
}
impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::NotATransmitter => "it only receives",
            Self::NotAReceiver => "it only sends",
            Self::Overrun => "samples lost or repeated",
        })
    }
}
impl core::error::Error for Error {}

/// A sample: `u16` or `u32`, as the [Format] tells
#[allow(private_bounds)]
pub trait Word: dma::Word + SealedWord + Default {}
trait SealedWord {
    const BITS: u32;
}
impl SealedWord for u16 {
    const BITS: u32 = 16;
}
impl SealedWord for u32 {
    const BITS: u32 = 32;
}
impl Word for u16 {}
impl Word for u32 {}

trait SealedInstance {}
/// A SPI with I2S: all but the SPI5
#[allow(private_bounds)]
pub trait Instance: spi::Instance + SealedInstance {}
pin_traits! {
    /// The bit clock of the I2S `T`
    CkPin: SealedCkPin,
    /// The channel (word select) of the I2S `T`
    WsPin: SealedWsPin,
    /// The master clock of the I2S `T`
    MckPin: SealedMckPin,
}
macro_rules! i2ss {
    ($name:ident ck $ck:tt ws $ws:tt mck $mck:tt) => {
        impl SealedInstance for crate::peripherals::$name {}
        impl Instance for crate::peripherals::$name {}
        impl_pins!(CkPin: SealedCkPin, $name, $ck);
        impl_pins!(WsPin: SealedWsPin, $name, $ws);
        impl_pins!(MckPin: SealedMckPin, $name, $mck);
    };
}
// The pins, from reference/gen/pins.json
i2ss!(SPI1 ck[PA7 5, PB1 5, PC3 6] ws[PA4 5, PA5 5, PC2 5, PF12 5] mck[PB0 5, PC0 5, PC4 5]);
i2ss!(SPI2 ck[PB10 6, PH6 5] ws[PA11 5, PB13 5, PH11 5] mck[PC7 6, PG11 5]);
i2ss!(SPI3 ck[PC10 6, PH13 6] ws[PD2 5, PF3 6] mck[PC6 5, PH10 5]);
i2ss!(SPI4 ck[PB4 5, PB7 5, PE12 5, PH9 5] ws[PB3 5, PB10 5, PD8 5, PD10 5] mck[PA15 5]);

/// The directions (`I2SCFG` of a slave: a master adds 2, and 1 with both)
#[derive(Clone, Copy, PartialEq, Eq)]
enum Way {
    Tx,
    Rx,
    Both,
}

/// `I2SDIV` and `ODD`, and the samples per second they give
fn check<W: Word>(info: &spi::Info, config: &Config, master_clock: bool) -> Result<(u32, u32), ConfigError> {
    let (bits, channel, _) = config.format.shape();
    if (bits > 16) != (W::BITS > 16) {
        return Err(ConfigError::Format);
    }
    let clock = (info.kernel)();
    if clock == 0 {
        return Err(ConfigError::Clock);
    }
    if config.mode == Mode::Slave {
        return Ok((0, config.frequency.0));
    }
    let mut clocks = if master_clock { 256 } else { 2 * channel };
    if matches!(config.standard, Standard::PcmLongSync | Standard::PcmShortSync) {
        clocks /= 2;
    }
    let wanted = clocks.saturating_mul(config.frequency.0).max(1);
    let divider = match (clock + wanted / 2) / wanted {
        0 => return Err(ConfigError::FrequencyTooHigh),
        512.. => return Err(ConfigError::FrequencyTooLow),
        // The peripheral cannot divide by 3
        3 if clock > 3 * wanted => 4,
        3 => 2,
        divider => divider,
    };
    // By 1: I2SDIV and ODD at 0
    let register = if divider == 1 {
        0
    } else {
        (divider / 2) << 16 | (divider % 2) << 24
    };
    Ok((register, clock / divider / clocks))
}

/// The interrupt of the channel is bound: the constructors prove it
fn sender<'d, T: Instance, D: dma::ChannelInstance, W: Word>(
    channel: Peri<'d, D>,
    buffer: &'d mut [W],
) -> Result<dma::RingSender<'d, W>, ConfigError> {
    let info = T::info();
    // SAFETY: bound, as said above, and the data register of the peripheral of the request
    unsafe {
        dma::enable_interrupt::<D>();
        dma::RingSender::new(channel, info.dma.1, info.base + TXDR, buffer)
    }
    .map_err(|_| ConfigError::Buffer)
}
/// As [sender]. It waits for the requests, which the I2S only makes since [I2S::start]
fn receiver<'d, T: Instance, D: dma::ChannelInstance, W: Word>(
    channel: Peri<'d, D>,
    buffer: &'d mut [W],
) -> Result<dma::RingReceiver<'d, W>, ConfigError> {
    let info = T::info();
    if buffer.len() < 4 || !buffer.len().is_multiple_of(2) {
        return Err(ConfigError::Buffer);
    }
    // SAFETY: as in `sender`
    unsafe {
        dma::enable_interrupt::<D>();
        dma::RingReceiver::new(channel, info.dma.0, info.base + RXDR, buffer)
    }
    .map_err(|_| ConfigError::Buffer)
}
fn wire<'d>(pin: Peri<'d, impl crate::gpio::Pin>, af: u8, output: bool) -> Option<Peri<'d, AnyPin>> {
    let speed = if output { Speed::High } else { Speed::Low };
    pin.set_as_af(af, OutputType::PushPull, speed, Pull::None);
    Some(pin.into())
}

/// An I2S. It is stopped until [Self::start]
pub struct I2S<'d, W: Word> {
    info: &'static spi::Info,
    /// WS, CK, MCK and the data
    pins: [Option<Peri<'d, AnyPin>>; 5],
    tx: Option<dma::RingSender<'d, W>>,
    rx: Option<dma::RingReceiver<'d, W>>,
    master: bool,
    running: bool,
    sample_rate: u32,
}
/// The half that sends, from [I2S::split]
pub struct Writer<'s, 'd, W: Word> {
    info: &'static spi::Info,
    ring: &'s mut dma::RingSender<'d, W>,
    running: bool,
}
/// The half that receives, from [I2S::split]
pub struct Reader<'s, 'd, W: Word> {
    info: &'static spi::Info,
    ring: &'s mut dma::RingReceiver<'d, W>,
    _word: PhantomData<W>,
}

impl<'d, W: Word> I2S<'d, W> {
    /// Only sends, with a master clock. The buffer: of [dma_buffer!](crate::dma_buffer)
    #[allow(clippy::too_many_arguments)]
    pub fn new_txonly<T: Instance, D: dma::ChannelInstance>(
        peri: Peri<'d, T>,
        sd: Peri<'d, impl MosiPin<T>>,
        ws: Peri<'d, impl WsPin<T>>,
        ck: Peri<'d, impl CkPin<T>>,
        mck: Peri<'d, impl MckPin<T>>,
        tx_dma: Peri<'d, D>,
        tx_buffer: &'d mut [W],
        _irq: impl Binding<D::Interrupt, dma::InterruptHandler<D>> + 'd,
        config: Config,
    ) -> Result<Self, ConfigError> {
        let (divider, sample_rate) = check::<W>(T::info(), &config, true)?;
        let tx = Some(sender::<T, _, _>(tx_dma, tx_buffer)?);
        let rx = None;
        let master = config.mode == Mode::Master;
        let mut i2s = Self::new_inner(peri, &config, Way::Tx, divider, sample_rate, true);
        (i2s.tx, i2s.rx) = (tx, rx);
        let (ws_af, ck_af) = (ws.af(), ck.af());
        let mck_af = mck.af();
        let sd_af = sd.af();
        i2s.pins = [
            wire(ws, ws_af, master),
            wire(ck, ck_af, master),
            wire(mck, mck_af, master),
            wire(sd, sd_af, true),
            None,
        ];
        Ok(i2s)
    }

    /// Only sends, without a master clock. The buffer: of [dma_buffer!](crate::dma_buffer)
    #[allow(clippy::too_many_arguments)]
    pub fn new_txonly_nomck<T: Instance, D: dma::ChannelInstance>(
        peri: Peri<'d, T>,
        sd: Peri<'d, impl MosiPin<T>>,
        ws: Peri<'d, impl WsPin<T>>,
        ck: Peri<'d, impl CkPin<T>>,
        tx_dma: Peri<'d, D>,
        tx_buffer: &'d mut [W],
        _irq: impl Binding<D::Interrupt, dma::InterruptHandler<D>> + 'd,
        config: Config,
    ) -> Result<Self, ConfigError> {
        let (divider, sample_rate) = check::<W>(T::info(), &config, false)?;
        let tx = Some(sender::<T, _, _>(tx_dma, tx_buffer)?);
        let rx = None;
        let master = config.mode == Mode::Master;
        let mut i2s = Self::new_inner(peri, &config, Way::Tx, divider, sample_rate, false);
        (i2s.tx, i2s.rx) = (tx, rx);
        let (ws_af, ck_af) = (ws.af(), ck.af());
        let sd_af = sd.af();
        i2s.pins = [
            wire(ws, ws_af, master),
            wire(ck, ck_af, master),
            None,
            wire(sd, sd_af, true),
            None,
        ];
        Ok(i2s)
    }

    /// Only receives, with a master clock. The buffer: of [dma_buffer!](crate::dma_buffer)
    #[allow(clippy::too_many_arguments)]
    pub fn new_rxonly<T: Instance, D: dma::ChannelInstance>(
        peri: Peri<'d, T>,
        sd: Peri<'d, impl MisoPin<T>>,
        ws: Peri<'d, impl WsPin<T>>,
        ck: Peri<'d, impl CkPin<T>>,
        mck: Peri<'d, impl MckPin<T>>,
        rx_dma: Peri<'d, D>,
        rx_buffer: &'d mut [W],
        _irq: impl Binding<D::Interrupt, dma::InterruptHandler<D>> + 'd,
        config: Config,
    ) -> Result<Self, ConfigError> {
        let (divider, sample_rate) = check::<W>(T::info(), &config, true)?;
        let tx = None;
        let rx = Some(receiver::<T, _, _>(rx_dma, rx_buffer)?);
        let master = config.mode == Mode::Master;
        let mut i2s = Self::new_inner(peri, &config, Way::Rx, divider, sample_rate, true);
        (i2s.tx, i2s.rx) = (tx, rx);
        let (ws_af, ck_af) = (ws.af(), ck.af());
        let mck_af = mck.af();
        let sd_af = sd.af();
        i2s.pins = [
            wire(ws, ws_af, master),
            wire(ck, ck_af, master),
            wire(mck, mck_af, master),
            None,
            wire(sd, sd_af, false),
        ];
        Ok(i2s)
    }

    /// Only receives, without a master clock. The buffer: of [dma_buffer!](crate::dma_buffer)
    #[allow(clippy::too_many_arguments)]
    pub fn new_rxonly_nomck<T: Instance, D: dma::ChannelInstance>(
        peri: Peri<'d, T>,
        sd: Peri<'d, impl MisoPin<T>>,
        ws: Peri<'d, impl WsPin<T>>,
        ck: Peri<'d, impl CkPin<T>>,
        rx_dma: Peri<'d, D>,
        rx_buffer: &'d mut [W],
        _irq: impl Binding<D::Interrupt, dma::InterruptHandler<D>> + 'd,
        config: Config,
    ) -> Result<Self, ConfigError> {
        let (divider, sample_rate) = check::<W>(T::info(), &config, false)?;
        let tx = None;
        let rx = Some(receiver::<T, _, _>(rx_dma, rx_buffer)?);
        let master = config.mode == Mode::Master;
        let mut i2s = Self::new_inner(peri, &config, Way::Rx, divider, sample_rate, false);
        (i2s.tx, i2s.rx) = (tx, rx);
        let (ws_af, ck_af) = (ws.af(), ck.af());
        let sd_af = sd.af();
        i2s.pins = [
            wire(ws, ws_af, master),
            wire(ck, ck_af, master),
            None,
            None,
            wire(sd, sd_af, false),
        ];
        Ok(i2s)
    }

    /// Sends and receives, with a master clock. The buffers: of [dma_buffer!](crate::dma_buffer)
    #[allow(clippy::too_many_arguments)]
    pub fn new_full_duplex<T: Instance, D1: dma::ChannelInstance, D2: dma::ChannelInstance>(
        peri: Peri<'d, T>,
        txsd: Peri<'d, impl MosiPin<T>>,
        rxsd: Peri<'d, impl MisoPin<T>>,
        ws: Peri<'d, impl WsPin<T>>,
        ck: Peri<'d, impl CkPin<T>>,
        mck: Peri<'d, impl MckPin<T>>,
        tx_dma: Peri<'d, D1>,
        tx_buffer: &'d mut [W],
        rx_dma: Peri<'d, D2>,
        rx_buffer: &'d mut [W],
        _irq: impl Binding<D1::Interrupt, dma::InterruptHandler<D1>>
        + Binding<D2::Interrupt, dma::InterruptHandler<D2>>
        + 'd,
        config: Config,
    ) -> Result<Self, ConfigError> {
        let (divider, sample_rate) = check::<W>(T::info(), &config, true)?;
        let tx = Some(sender::<T, _, _>(tx_dma, tx_buffer)?);
        let rx = Some(receiver::<T, _, _>(rx_dma, rx_buffer)?);
        let master = config.mode == Mode::Master;
        let mut i2s = Self::new_inner(peri, &config, Way::Both, divider, sample_rate, true);
        (i2s.tx, i2s.rx) = (tx, rx);
        let (ws_af, ck_af) = (ws.af(), ck.af());
        let mck_af = mck.af();
        let (tx_af, rx_af) = (txsd.af(), rxsd.af());
        i2s.pins = [
            wire(ws, ws_af, master),
            wire(ck, ck_af, master),
            wire(mck, mck_af, master),
            wire(txsd, tx_af, true),
            wire(rxsd, rx_af, false),
        ];
        Ok(i2s)
    }

    /// Sends and receives, without a master clock. The buffers: of [dma_buffer!](crate::dma_buffer)
    #[allow(clippy::too_many_arguments)]
    pub fn new_full_duplex_nomck<T: Instance, D1: dma::ChannelInstance, D2: dma::ChannelInstance>(
        peri: Peri<'d, T>,
        txsd: Peri<'d, impl MosiPin<T>>,
        rxsd: Peri<'d, impl MisoPin<T>>,
        ws: Peri<'d, impl WsPin<T>>,
        ck: Peri<'d, impl CkPin<T>>,
        tx_dma: Peri<'d, D1>,
        tx_buffer: &'d mut [W],
        rx_dma: Peri<'d, D2>,
        rx_buffer: &'d mut [W],
        _irq: impl Binding<D1::Interrupt, dma::InterruptHandler<D1>>
        + Binding<D2::Interrupt, dma::InterruptHandler<D2>>
        + 'd,
        config: Config,
    ) -> Result<Self, ConfigError> {
        let (divider, sample_rate) = check::<W>(T::info(), &config, false)?;
        let tx = Some(sender::<T, _, _>(tx_dma, tx_buffer)?);
        let rx = Some(receiver::<T, _, _>(rx_dma, rx_buffer)?);
        let master = config.mode == Mode::Master;
        let mut i2s = Self::new_inner(peri, &config, Way::Both, divider, sample_rate, false);
        (i2s.tx, i2s.rx) = (tx, rx);
        let (ws_af, ck_af) = (ws.af(), ck.af());
        let (tx_af, rx_af) = (txsd.af(), rxsd.af());
        i2s.pins = [
            wire(ws, ws_af, master),
            wire(ck, ck_af, master),
            None,
            wire(txsd, tx_af, true),
            wire(rxsd, rx_af, false),
        ];
        Ok(i2s)
    }

    fn new_inner<T: Instance>(
        _peri: Peri<'d, T>,
        config: &Config,
        way: Way,
        divider: u32,
        sample_rate: u32,
        master_clock: bool,
    ) -> Self {
        let info = T::info();
        info.start_clock();
        if let Some(number) = info.etzpc {
            dma::open_peripheral(number);
        }
        let master = config.mode == Mode::Master;
        let side = match (way, master) {
            (Way::Tx, false) => 0b000,
            (Way::Rx, false) => 0b001,
            (Way::Tx, true) => 0b010,
            (Way::Rx, true) => 0b011,
            (Way::Both, false) => 0b100,
            (Way::Both, true) => 0b101,
        };
        let standard = match config.standard {
            Standard::Philips => 0b00,
            Standard::MsbFirst => 0b01,
            Standard::LsbFirst => 0b10,
            Standard::PcmShortSync => 0b11,
            Standard::PcmLongSync => 0b11 | 1 << 3,
        };
        let format = config.format.shape().2;
        let polarity = (config.clock_polarity == ClockPolarity::IdleHigh) as u32;
        // FIXCH: a slave expects the channels of the format
        info.reg(I2SCFGR).write(
            1 | side << 1
                | standard << 4
                | format
                | polarity << 11
                | 1 << 12
                | divider
                | ((master_clock && master) as u32) << 25,
        );
        // The requests: of the transmission, and of the reception
        let requests = ((way != Way::Rx) as u32) << 15 | ((way != Way::Tx) as u32) << 14;
        info.reg(CFG1).write(0b111 << 16 | 0b111 | requests);
        // A master keeps the clocks at their idle level while it is stopped
        // As a slave, the peripheral sends by MISO and receives by MOSI, as a SPI does. IOSWP: by the pins of the master
        info.reg(CFG2).write((master as u32) << 31 | (!master as u32) << 15);
        Self {
            info,
            pins: [const { None }; 5],
            tx: None,
            rx: None,
            master,
            running: false,
            sample_rate,
        }
    }

    /// The samples per second of each channel. As a slave: those of the configuration
    pub fn sample_rate(&self) -> Hertz {
        Hertz(self.sample_rate)
    }

    /// Starts. It sends first what was written before, up to a buffer, then silence until there is more
    pub fn start(&mut self) {
        if self.running {
            return;
        }
        let info = self.info;
        info.reg(IFCR).write(0xFF8);
        if let Some(rx) = &mut self.rx {
            rx.restart();
        }
        if let Some(tx) = &mut self.tx {
            tx.start();
        }
        info.reg(CR1).write(SPE);
        if self.tx.is_some() {
            // The FIFO has something before the clock starts: a few cycles of the bus
            let start = crate::cpu::counter();
            while info.reg(SR).any(1 << 1) && crate::cpu::counter() - start < 24 * 10 {}
        }
        info.reg(CR1).write(SPE | CSTART);
        self.running = true;
    }
    /// Stops, at the end of a pair of samples as a master. What was not sent yet is lost
    pub async fn stop(&mut self) {
        if !self.running {
            return;
        }
        if self.master {
            self.info.reg(CR1).set(CSUSP);
            // A pair of samples, and the synchronization of the clocks: three are plenty
            let pair = 1_000_000 / self.sample_rate.max(1) as u64 + 1;
            for _ in 0..3 {
                if !self.info.reg(CR1).any(CSTART) {
                    break;
                }
                Timer::after_micros(pair).await;
            }
        }
        self.halt();
    }
    fn halt(&mut self) {
        self.info.reg(CR1).write(0);
        if let Some(tx) = &mut self.tx {
            tx.stop();
        }
        self.running = false;
    }

    /// Both halves, of an I2S that sends and receives
    pub fn split<'s>(&'s mut self) -> Result<(Reader<'s, 'd, W>, Writer<'s, 'd, W>), Error> {
        let (info, running) = (self.info, self.running);
        let rx = self.rx.as_mut().ok_or(Error::NotAReceiver)?;
        let tx = self.tx.as_mut().ok_or(Error::NotATransmitter)?;
        Ok((
            Reader {
                info,
                ring: rx,
                _word: PhantomData,
            },
            Writer {
                info,
                ring: tx,
                running,
            },
        ))
    }
    /// Fills `data`. Waits for ever if it is stopped
    pub async fn read(&mut self, data: &mut [W]) -> Result<(), Error> {
        let ring = self.rx.as_mut().ok_or(Error::NotAReceiver)?;
        Reader {
            info: self.info,
            ring,
            _word: PhantomData,
        }
        .read(data)
        .await
    }
    /// Writes it all: ready when the last sample is in the buffer. Before [Self::start], more than a buffer waits for
    /// ever
    pub async fn write(&mut self, data: &[W]) -> Result<(), Error> {
        let ring = self.tx.as_mut().ok_or(Error::NotATransmitter)?;
        Writer {
            info: self.info,
            ring,
            running: self.running,
        }
        .write(data)
        .await
    }
}
/// Clears an error of the FIFO: whether there was
fn failed(info: &spi::Info, flag: u32) -> bool {
    let failed = info.reg(SR).any(flag);
    if failed {
        info.reg(IFCR).write(flag);
    }
    failed
}
impl<W: Word> Reader<'_, '_, W> {
    /// Fills `data`. Waits for ever if it is stopped
    pub async fn read(&mut self, data: &mut [W]) -> Result<(), Error> {
        let mut n = 0;
        poll_fn(|cx| {
            self.ring.register(cx.waker());
            match self.ring.read(&mut data[n..]) {
                _ if failed(self.info, OVR) => return Poll::Ready(Err(Error::Overrun)),
                Err(dma::Overrun) => {
                    // The next sample is of the left channel
                    self.ring.clear_to_group(2);
                    return Poll::Ready(Err(Error::Overrun));
                }
                Ok(more) => n += more,
            }
            if n == data.len() {
                Poll::Ready(Ok(()))
            } else {
                Poll::Pending
            }
        })
        .await
    }
}
impl<W: Word> Writer<'_, '_, W> {
    /// Writes it all: ready when the last sample is in the buffer
    pub async fn write(&mut self, data: &[W]) -> Result<(), Error> {
        let mut n = 0;
        poll_fn(|cx| {
            self.ring.register(cx.waker());
            match self.ring.write(&data[n..], self.running) {
                Err(dma::Overrun) => return Poll::Ready(Err(Error::Overrun)),
                Ok(_) if self.running && failed(self.info, UDR) => return Poll::Ready(Err(Error::Overrun)),
                Ok(more) => n += more,
            }
            if n == data.len() {
                Poll::Ready(Ok(()))
            } else {
                Poll::Pending
            }
        })
        .await
    }
}

impl<W: Word> Drop for I2S<'_, W> {
    fn drop(&mut self) {
        self.halt();
        for pin in self.pins.iter().flatten() {
            pin.set_as_analog();
        }
        self.rx = None;
        self.tx = None;
        self.info.stop_clock();
    }
}
