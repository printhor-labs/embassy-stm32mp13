//! The unit that calculates CRCs
use embassy_hal_internal::Peri;

use crate::peripherals::CRC1;
use crate::reg::Reg;
use crate::{map, rcc};

const DR: Reg = Reg(map::CRC1);
const CR: Reg = Reg(map::CRC1 + 0x08);
const INIT: Reg = Reg(map::CRC1 + 0x10);
const POL: Reg = Reg(map::CRC1 + 0x14);
const CLOCK: u32 = 1 << 20;

/// How the bits of the input are reversed
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum InputReverseConfig {
    /// They are not
    #[default]
    None = 0,
    /// In each byte
    Byte = 1,
    /// In each half word
    Halfword = 2,
    /// In each word
    Word = 3,
}

/// The size of the polynomial, and of the result
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PolySize {
    /// 7 bits
    Width7 = 3,
    /// 8 bits
    Width8 = 2,
    /// 16 bits
    Width16 = 1,
    /// 32 bits
    #[default]
    Width32 = 0,
}

/// The configuration of a [Crc]. By default, that of the CRC-32/MPEG-2
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// How the input is reversed
    pub reverse_in: InputReverseConfig,
    /// Whether the result is reversed
    pub reverse_out: bool,
    /// The size of the polynomial
    pub poly_size: PolySize,
    /// The polynomial. It has to be odd
    pub poly: u32,
    /// The initial value
    pub init: u32,
}
impl Default for Config {
    fn default() -> Self {
        Self {
            reverse_in: InputReverseConfig::None,
            reverse_out: false,
            poly_size: PolySize::Width32,
            poly: 0x04C1_1DB7,
            init: 0xFFFF_FFFF,
        }
    }
}

/// A configuration that cannot be
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ConfigError {
    /// The unit does not support even polynomials
    EvenPolynomial,
}
impl core::fmt::Display for ConfigError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("the polynomial is even")
    }
}
impl core::error::Error for ConfigError {}

/// The CRC unit
pub struct Crc<'d> {
    _peri: Peri<'d, CRC1>,
}
impl<'d> Crc<'d> {
    /// Starts it, with the initial value
    pub fn new(peri: Peri<'d, CRC1>, config: Config) -> Result<Self, ConfigError> {
        if config.poly & 1 == 0 {
            return Err(ConfigError::EvenPolynomial);
        }
        critical_section::with(|_| {
            rcc::enable(rcc::AHB6, CLOCK);
            rcc::reset(rcc::AHB6_RST, CLOCK);
        });
        POL.write(config.poly);
        INIT.write(config.init);
        CR.write((config.poly_size as u32) << 3 | (config.reverse_in as u32) << 5 | (config.reverse_out as u32) << 7);
        let mut crc = Self { _peri: peri };
        crc.reset();
        Ok(crc)
    }
    /// Back to the initial value
    pub fn reset(&mut self) {
        CR.set(1);
    }
    /// Adds a byte: the result until now
    pub fn feed_byte(&mut self, byte: u8) -> u32 {
        self.feed_bytes(&[byte])
    }
    /// Adds bytes: the result until now
    pub fn feed_bytes(&mut self, bytes: &[u8]) -> u32 {
        for byte in bytes {
            // SAFETY: the data register, which takes a byte as such
            unsafe { core::ptr::write_volatile(DR.0 as *mut u8, *byte) };
        }
        self.read()
    }
    /// Adds a word: the result until now
    pub fn feed_word(&mut self, word: u32) -> u32 {
        self.feed_words(&[word])
    }
    /// Adds words, the most significant bit of each first: the result until now
    pub fn feed_words(&mut self, words: &[u32]) -> u32 {
        for word in words {
            DR.write(*word);
        }
        self.read()
    }
    /// The result
    pub fn read(&self) -> u32 {
        DR.read()
    }
}
impl Drop for Crc<'_> {
    fn drop(&mut self) {
        critical_section::with(|_| rcc::disable(rcc::AHB6, CLOCK));
    }
}
