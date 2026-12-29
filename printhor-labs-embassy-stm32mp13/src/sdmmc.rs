//! SD card on the SDMMC1, 4 data lines. Every method is blocking, and says so in its name: those of an
//! async mode are not there yet. The data go by the DMA of the SDMMC
//! ([Sdmmc::with_dma]), or the CPU fills and drains the FIFO (the first stage boot loader). With the
//! hardware flow control: the clock of the card stops while the FIFO is not served, so a long
//! interrupt loses nothing
use embassy_hal_internal::Peri;

use crate::gpio::{AnyPin, OutputType, Pin, Pull, SealedPin as _, Speed};
use crate::reg::Reg;
use crate::time::{Hertz, khz};
use crate::{cpu, dma, map, peripherals, rcc};

const POWER: Reg = Reg(map::SDMMC1);
const CLKCR: Reg = Reg(map::SDMMC1 + 0x04);
const ARG: Reg = Reg(map::SDMMC1 + 0x08);
const CMD: Reg = Reg(map::SDMMC1 + 0x0C);
const RESP: u32 = map::SDMMC1 + 0x14;
const DTIMER: Reg = Reg(map::SDMMC1 + 0x24);
const DLEN: Reg = Reg(map::SDMMC1 + 0x28);
const DCTRL: Reg = Reg(map::SDMMC1 + 0x2C);
const STA: Reg = Reg(map::SDMMC1 + 0x34);
const ICR: Reg = Reg(map::SDMMC1 + 0x38);
const IDMACTRL: Reg = Reg(map::SDMMC1 + 0x50);
const IDMABASER: Reg = Reg(map::SDMMC1 + 0x58);
const FIFO: Reg = Reg(map::SDMMC1 + 0x80);

const CCRCFAIL: u32 = 1 << 0;
const DCRCFAIL: u32 = 1 << 1;
const CTIMEOUT: u32 = 1 << 2;
const DTIMEOUT: u32 = 1 << 3;
const TXUNDERR: u32 = 1 << 4;
const RXOVERR: u32 = 1 << 5;
const CMDREND: u32 = 1 << 6;
const CMDSENT: u32 = 1 << 7;
const DATAEND: u32 = 1 << 8;
/// Room for 8 words at least
const TXFIFOHE: u32 = 1 << 14;
/// 8 words at least
const RXFIFOHF: u32 = 1 << 15;
const BUSYD0: u32 = 1 << 20;
/// The DMA was refused an access
const IDMATE: u32 = 1 << 27;
const DATA_ERRORS: u32 = DCRCFAIL | DTIMEOUT | TXUNDERR | RXOVERR | IDMATE;

/// The bytes of a block
pub const BLOCK_SIZE: usize = 512;
/// The words of the FIFO served at once
const BURST: usize = 8;

/// Why an access to the card failed
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error {
    /// No answer: usually no card
    Timeout,
    /// Damaged on its way
    Crc,
    /// The FIFO was not served in time
    Fifo,
    /// The card refused a command, with its status
    Card(u32),
    /// No card identified (see [Sdmmc::blocking_init_card])
    NoCard,
    /// The card does not work at 3.3 V or is not an SD card
    Unsupported,
}
impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        core::fmt::Debug::fmt(self, f)
    }
}
impl core::error::Error for Error {}

#[derive(Clone, Copy)]
enum Response {
    None,
    /// With its CRC
    Short,
    /// R3: without one
    ShortNoCrc,
    Long,
}

/// A card identified
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Card {
    /// In blocks
    pub blocks: u32,
    /// Addressed by blocks (SDHC, SDXC), not by bytes
    high_capacity: bool,
    relative_address: u32,
}

fn expired(start: u64, ms: u32) -> bool {
    cpu::counter() - start > ms as u64 * (rcc::HSE_HZ / 1000) as u64
}

/// The card and its bus
pub struct Sdmmc<'d> {
    _peri: Peri<'d, peripherals::SDMMC1>,
    pins: [Peri<'d, AnyPin>; 6],
    card: Option<Card>,
    dma: Option<&'d mut [u8]>,
    /// The transfer does not wait for the card (see [Sdmmc::blocking_start_write])
    posted: bool,
}

impl<'d> Sdmmc<'d> {
    /// The pins of the SDMMC1: CK PC12, CMD PD2, D0-D3 PC8-PC11
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        peri: Peri<'d, peripherals::SDMMC1>,
        ck: Peri<'d, peripherals::PC12>,
        cmd: Peri<'d, peripherals::PD2>,
        d0: Peri<'d, peripherals::PC8>,
        d1: Peri<'d, peripherals::PC9>,
        d2: Peri<'d, peripherals::PC10>,
        d3: Peri<'d, peripherals::PC11>,
    ) -> Self {
        fn af<'d>(pin: Peri<'d, impl Pin>, pull: Pull) -> Peri<'d, AnyPin> {
            pin.set_as_af(12, OutputType::PushPull, Speed::High, pull);
            pin.into()
        }
        let pins = [
            af(ck, Pull::None),
            af(cmd, Pull::Up),
            af(d0, Pull::Up),
            af(d1, Pull::Up),
            af(d2, Pull::Up),
            af(d3, Pull::Up),
        ];
        rcc::mux::sdmmc1();
        critical_section::with(|_| {
            rcc::enable(rcc::AHB6, 1 << 16);
            rcc::reset(rcc::AHB6_RST, 1 << 16);
        });
        Self {
            _peri: peri,
            pins,
            card: None,
            dma: None,
            posted: false,
        }
    }
    /// The data by the DMA of the SDMMC, through `buffer`: whole blocks, of
    /// [dma_buffer!](crate::dma_buffer) (this DMA is not in the secure world either: no DDR). With
    /// another buffer the CPU goes on moving them
    pub fn with_dma(mut self, buffer: &'d mut [u8]) -> Self {
        if dma::is_reachable(buffer)
            && buffer.as_ptr().addr().is_multiple_of(8)
            && !buffer.is_empty()
            && buffer.len().is_multiple_of(BLOCK_SIZE)
        {
            dma::open_memory();
            self.dma = Some(buffer);
        }
        self
    }

    /// At most `frequency`: the kernel clock over an even divider
    fn set_clock(wide: bool, frequency: Hertz) {
        let divider = rcc::mux::sdmmc1().div_ceil(2 * frequency.0.max(1)).clamp(1, 1023);
        CLKCR.write(divider | (wide as u32) << 14 | 1 << 17);
        cpu::delay_us(20);
    }

    /// Sends a command (`flags`: bits of the command register)
    fn command_with(index: u32, argument: u32, response: Response, flags: u32) -> Result<u32, Error> {
        ICR.write(0x1FE0_0FFF);
        ARG.write(argument);
        let (wait, done) = match response {
            Response::None => (0, CMDSENT),
            Response::Short => (0b01, CMDREND | CCRCFAIL | CTIMEOUT),
            Response::ShortNoCrc => (0b10, CMDREND | CCRCFAIL | CTIMEOUT),
            Response::Long => (0b11, CMDREND | CCRCFAIL | CTIMEOUT),
        };
        CMD.write(index | flags | wait << 8 | 1 << 12);
        let start = cpu::counter();
        let status = loop {
            let status = STA.read();
            if status & done != 0 {
                break status;
            }
            if expired(start, 100) {
                return Err(Error::Timeout);
            }
        };
        CMD.write(0);
        if status & CTIMEOUT != 0 {
            return Err(Error::Timeout);
        }
        if status & CCRCFAIL != 0 {
            return Err(Error::Crc);
        }
        Ok(Reg(RESP).read())
    }
    /// A command answered with the card status (R1): its error bits checked
    fn command(index: u32, argument: u32, flags: u32) -> Result<u32, Error> {
        let status = Self::command_with(index, argument, Response::Short, flags)?;
        if status & 0xFDF9_8008 != 0 {
            Err(Error::Card(status))
        } else {
            Ok(status)
        }
    }
    fn wait_ready(ms: u32) -> Result<(), Error> {
        let start = cpu::counter();
        while STA.any(BUSYD0) {
            if expired(start, ms) {
                return Err(Error::Timeout);
            }
        }
        Ok(())
    }

    /// Identifies the card and sets the bus at 4 lines and at `frequency` at most (25 MHz: the
    /// default speed of the SD cards)
    pub fn blocking_init_card(&mut self, frequency: Hertz) -> Result<Card, Error> {
        self.card = None;
        POWER.write(0b10); // power cycle: the lines low
        cpu::delay_us(2_000);
        POWER.write(0);
        cpu::delay_us(1_000);
        Self::set_clock(false, khz(400));
        POWER.write(0b11);
        cpu::delay_us(2_000); // 74 cycles at least
        Self::command_with(0, 0, Response::None, 0)?;
        // Version 2 cards echo the pattern; the older ones do not answer
        let version2 = matches!(Self::command_with(8, 0x1AA, Response::Short, 0), Ok(r) if r & 0xFFF == 0x1AA);
        let start = cpu::counter();
        let ocr = loop {
            Self::command_with(55, 0, Response::Short, 0)?;
            let ocr = Self::command_with(41, 0x00FF_8000 | (version2 as u32) << 30, Response::ShortNoCrc, 0)?;
            if ocr & 1 << 31 != 0 {
                break ocr;
            }
            if expired(start, 1000) {
                return Err(Error::Unsupported);
            }
            cpu::delay_us(5_000);
        };
        let high_capacity = ocr & 1 << 30 != 0;
        Self::command_with(2, 0, Response::Long, 0)?;
        let relative_address = Self::command_with(3, 0, Response::Short, 0)? & 0xFFFF_0000;
        Self::command_with(9, relative_address, Response::Long, 0)?;
        let csd = [0, 1, 2, 3].map(|i| Reg(RESP + 4 * i).read());
        let blocks = match csd[0] >> 30 {
            0 => {
                let size = (csd[1] & 0x3FF) << 2 | csd[2] >> 30;
                let multiplier = csd[2] >> 15 & 0b111;
                let block_len = csd[1] >> 16 & 0xF;
                (size + 1) << (multiplier + 2 + block_len.max(9) - 9)
            }
            1 => (((csd[1] & 0x3F) << 16 | csd[2] >> 16) + 1) * 1024,
            _ => return Err(Error::Unsupported),
        };
        Self::command(7, relative_address, 0)?;
        Self::wait_ready(500)?;
        Self::command(55, relative_address, 0)?;
        Self::command(6, 0b10, 0)?; // ACMD6: 4 lines
        Self::command(16, BLOCK_SIZE as u32, 0)?;
        Self::set_clock(true, Hertz(frequency.0.min(25_000_000)));
        let card = Card {
            blocks,
            high_capacity,
            relative_address,
        };
        self.card = Some(card);
        Ok(card)
    }

    /// The card identified
    pub fn card(&self) -> Option<Card> {
        self.card
    }
    /// Forgets the card: [Self::blocking_init_card] before the next access
    pub fn reset_card(&mut self) {
        self.card = None;
    }

    /// Reads whole blocks (`data`: a multiple of [BLOCK_SIZE] bytes) from the block `first`
    pub fn blocking_read_blocks(&mut self, first: u32, data: &mut [u8]) -> Result<(), Error> {
        if let Some(buffer) = self.dma.take() {
            let mut result = Ok(());
            let room = buffer.len();
            for (i, chunk) in data.chunks_mut(room).enumerate() {
                result = self.dma_transfer(first + (i * room / BLOCK_SIZE) as u32, chunk.len(), true, buffer);
                if result.is_err() {
                    break;
                }
                chunk.copy_from_slice(&buffer[..chunk.len()]);
            }
            self.dma = Some(buffer);
            return result;
        }
        self.transfer(first, data.len(), true, |at| {
            for chunk in data[at..at + BURST * 4].as_chunks_mut::<4>().0 {
                *chunk = FIFO.read().to_le_bytes();
            }
        })
    }
    /// Writes whole blocks (`data`: a multiple of [BLOCK_SIZE] bytes) from the block `first`
    pub fn blocking_write_blocks(&mut self, first: u32, data: &[u8]) -> Result<(), Error> {
        if let Some(buffer) = self.dma.take() {
            let mut result = Ok(());
            let room = buffer.len();
            for (i, chunk) in data.chunks(room).enumerate() {
                buffer[..chunk.len()].copy_from_slice(chunk);
                result = self.dma_transfer(first + (i * room / BLOCK_SIZE) as u32, chunk.len(), false, buffer);
                if result.is_err() {
                    break;
                }
            }
            self.dma = Some(buffer);
            return result;
        }
        self.transfer(first, data.len(), false, |at| {
            for chunk in data[at..at + BURST * 4].as_chunks::<4>().0 {
                FIFO.write(u32::from_le_bytes(*chunk));
            }
        })
    }

    /// As [Self::blocking_write_blocks], without waiting for the card to program the last ones, which may take
    /// up to 250 ms: [Self::blocking_finish_write] once it [is not busy](Self::busy). Another access
    /// meanwhile waits for it
    pub fn blocking_start_write(&mut self, first: u32, data: &[u8]) -> Result<(), Error> {
        self.posted = true;
        let result = self.blocking_write_blocks(first, data);
        self.posted = false;
        result
    }
    /// Whether the card is programming what it received
    pub fn busy(&self) -> bool {
        STA.any(BUSYD0)
    }
    /// How the last write ended
    pub fn blocking_finish_write(&mut self) -> Result<(), Error> {
        let card = self.card.ok_or(Error::NoCard)?;
        Self::wait_ready(500)?;
        Self::command(13, card.relative_address, 0).map(|_| ())
    }

    /// `len` bytes of `buffer` by the DMA
    fn dma_transfer(&mut self, first: u32, len: usize, read: bool, buffer: &[u8]) -> Result<(), Error> {
        IDMABASER.write(buffer.as_ptr() as u32);
        cpu::dsb();
        IDMACTRL.write(1);
        // Nothing for the CPU to move
        let result = self.transfer(first, len, read, |_| {});
        IDMACTRL.write(0);
        result
    }

    /// `burst(offset)` moves [BURST] words of the data at that offset
    fn transfer(&mut self, first: u32, len: usize, read: bool, burst: impl FnMut(usize)) -> Result<(), Error> {
        let card = self.card.ok_or(Error::NoCard)?;
        if len == 0 {
            return Ok(());
        }
        let several = len > BLOCK_SIZE;
        let result = Self::transfer_data(card, first, len, read, burst);
        DCTRL.write(0);
        if several || result.is_err() {
            // CMD12 ends the transfer, also a broken one
            let stopped = Self::command_with(12, 0, Response::Short, 1 << 7);
            if result.is_ok() {
                stopped?;
            }
        }
        if result.is_err() {
            DCTRL.write(1 << 13); // empties the FIFO
        }
        ICR.write(0x1FE0_0FFF);
        result?;
        if self.posted && !read {
            return Ok(());
        }
        // The card programs what it received
        Self::wait_ready(500)?;
        if !read {
            Self::command(13, card.relative_address, 0)?;
        }
        Ok(())
    }

    fn transfer_data(
        card: Card,
        first: u32,
        len: usize,
        read: bool,
        mut burst: impl FnMut(usize),
    ) -> Result<(), Error> {
        let address = if card.high_capacity {
            first
        } else {
            first * BLOCK_SIZE as u32
        };
        Self::wait_ready(500)?;
        DTIMER.write(25_000_000); // 1 s
        DLEN.write(len as u32);
        DCTRL.write(9 << 4 | (read as u32) << 1);
        let index = match (read, len > BLOCK_SIZE) {
            (true, false) => 17,
            (true, true) => 18,
            (false, false) => 24,
            (false, true) => 25,
        };
        // The command starts the data (CMDTRANS)
        Self::command(index, address, 1 << 6)?;
        let ready = if read { RXFIFOHF } else { TXFIFOHE };
        let start = cpu::counter();
        let mut done = if IDMACTRL.any(1) { len } else { 0 };
        loop {
            let status = STA.read();
            if status & DATA_ERRORS != 0 {
                return Err(match status {
                    s if s & DCRCFAIL != 0 => Error::Crc,
                    s if s & DTIMEOUT != 0 => Error::Timeout,
                    _ => Error::Fifo,
                });
            }
            // A block is a whole number of bursts: none is left short at the end
            if done < len && (status & ready != 0 || (read && status & DATAEND != 0)) {
                burst(done);
                done += BURST * 4;
            } else if done >= len && status & DATAEND != 0 {
                return Ok(());
            } else if expired(start, 5000) {
                return Err(Error::Timeout);
            }
        }
    }
}

impl Drop for Sdmmc<'_> {
    fn drop(&mut self) {
        POWER.write(0);
        for pin in &self.pins {
            pin.set_as_analog();
        }
        critical_section::with(|_| rcc::disable(rcc::AHB6, 1 << 16));
    }
}
