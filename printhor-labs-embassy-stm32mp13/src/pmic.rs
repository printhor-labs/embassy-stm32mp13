//! The STPMIC1 that supplies the board, on the I2C4: what its regulators do in the low power modes.
//!
//! It is wired as on the ODYSSEY-STM32MP135D and on ST's boards: the pin PWR_ON of the MCU to its PWRCTRL. It only
//! follows that pin after [Pmic::set_low_power_supplies].
use core::marker::PhantomData;
use core::sync::atomic::{AtomicU8, Ordering};

use crate::Peri;
use crate::gpio::{AnyPin, OutputType, Pull, SealedPin as _, Speed};
use crate::peripherals::{I2C4, PB7, PE15};
use crate::reg::Reg;
use crate::{cpu, rcc};

const I2C: u32 = 0x4C00_5000;
const ADDRESS: u32 = 0x33;
const CR1: Reg = Reg(I2C);
const CR2: Reg = Reg(I2C + 0x04);
const TIMINGR: Reg = Reg(I2C + 0x10);
const ISR: Reg = Reg(I2C + 0x18);
const ICR: Reg = Reg(I2C + 0x1C);
const RXDR: Reg = Reg(I2C + 0x24);
const TXDR: Reg = Reg(I2C + 0x28);

const VERSION: u8 = 0x06;
const MAIN_CONTROL: u8 = 0x10;
/// Whether it follows PWRCTRL, in [MAIN_CONTROL]
const PWRCTRL_VALID: u8 = 1 << 2;
/// The control registers of the BUCK1 to 4, of the reference of the DDR and of the LDO1 to 6. Those that apply
/// while PWR_ON is low are [ALTERNATE] further
const REGULATORS: core::ops::RangeInclusive<u8> = 0x20..=0x2A;
const ALTERNATE: u8 = 0x10;
const VDDCPU: u8 = 0x20;
const VDD: u8 = 0x22;
const VDDCORE: u8 = 0x23;
/// 0.9 V in the BUCK1 and in the BUCK4
const V0_9: u8 = 12;

/// The PMIC does not work
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The bus does not move
    Timeout,
    /// It does not acknowledge
    Nack,
}
impl Error {
    pub(crate) const fn message(self) -> &'static str {
        match self {
            Self::Timeout => "PMIC: I2C timeout",
            Self::Nack => "PMIC: no acknowledge",
        }
    }
}
impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(self.message())
    }
}
impl core::error::Error for Error {}

/// What the regulators do while the MCU holds PWR_ON low
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum LowPowerSupplies {
    /// The same as always
    Unchanged = 0,
    /// VDDCORE and VDDCPU go down to 0.9 V: for [StopMode::LplvStop](crate::low_power::StopMode::LplvStop)
    Lowered = 1,
    /// All off but VDD, which keeps the backup domain: for [standby](crate::low_power::standby)
    Off = 2,
}

static SUPPLIES: AtomicU8 = AtomicU8::new(LowPowerSupplies::Unchanged as u8);
/// Whether they are as `supplies` says
#[cfg(feature = "rt")]
pub(crate) fn supplies_are(supplies: LowPowerSupplies) -> bool {
    SUPPLIES.load(Ordering::Relaxed) == supplies as u8
}

/// The PMIC
pub struct Pmic<'d> {
    _peri: PhantomData<&'d mut I2C4>,
}
impl<'d> Pmic<'d> {
    /// Checks that it answers
    pub fn new(_peri: Peri<'d, I2C4>, _scl: Peri<'d, PE15>, _sda: Peri<'d, PB7>) -> Result<Self, Error> {
        init();
        read(VERSION)?;
        Ok(Self { _peri: PhantomData })
    }

    /// Its version
    pub fn version(&mut self) -> Result<u8, Error> {
        read(VERSION)
    }

    /// Says what the regulators do in the low power modes. It lasts until the PMIC is reset
    pub fn set_low_power_supplies(&mut self, supplies: LowPowerSupplies) -> Result<(), Error> {
        // Whatever fails, the MCU does not count on it
        SUPPLIES.store(LowPowerSupplies::Unchanged as u8, Ordering::Relaxed);
        for regulator in REGULATORS {
            let run = read(regulator)?;
            let value = match (supplies, regulator) {
                (LowPowerSupplies::Lowered, VDDCPU | VDDCORE) => run & 0b11 | V0_9 << 2,
                (LowPowerSupplies::Off, VDD) => run,
                (LowPowerSupplies::Off, _) => run & !1,
                _ => run,
            };
            write(regulator + ALTERNATE, value)?;
        }
        // Low is low power: its polarity after a reset
        write(MAIN_CONTROL, read(MAIN_CONTROL)? | PWRCTRL_VALID)?;
        SUPPLIES.store(supplies as u8, Ordering::Relaxed);
        Ok(())
    }
}

/// Its I2C
pub(crate) fn init() {
    rcc::enable(rcc::APB6, 1 << 5);
    rcc::reg(0x604).modify(0b111 << 3, 0b010 << 3); // its kernel clock: HSI
    rcc::reset(rcc::APB6_RST, 1 << 5);
    for pin in [4 * 16 + 15, 16 + 7] {
        // SAFETY: the pins of the PMIC, which only this module uses
        unsafe { AnyPin::steal(pin) }.set_as_af(6, OutputType::OpenDrain, Speed::Low, Pull::None);
    }
    // 100 kHz: 250 ns steps, SCL low 5 us and high 4 us
    TIMINGR.write(0xF031_0F13);
    CR1.write(1);
}

fn wait(flag: u32) -> Result<(), Error> {
    let start = cpu::counter();
    loop {
        let isr = ISR.read();
        if isr & (1 << 4 | 1 << 8 | 1 << 9) != 0 {
            CR2.write(1 << 14);
            cpu::delay_us(100);
            ICR.write(0x3F38);
            return Err(Error::Nack);
        }
        if isr & flag != 0 {
            return Ok(());
        }
        if cpu::counter() - start > 10 * (rcc::HSE_HZ / 1000) as u64 {
            return Err(Error::Timeout);
        }
    }
}

/// Reads a register
pub(crate) fn read(register: u8) -> Result<u8, Error> {
    CR2.write(ADDRESS << 1 | 1 << 16 | 1 << 13);
    wait(1 << 1)?;
    TXDR.write(register as u32);
    wait(1 << 6)?;
    CR2.write(ADDRESS << 1 | 1 << 10 | 1 << 16 | 1 << 25 | 1 << 13);
    wait(1 << 2)?;
    let value = RXDR.read() as u8;
    wait(1 << 5)?;
    ICR.write(1 << 5);
    Ok(value)
}

/// Writes a register
pub(crate) fn write(register: u8, value: u8) -> Result<(), Error> {
    CR2.write(ADDRESS << 1 | 2 << 16 | 1 << 25 | 1 << 13);
    wait(1 << 1)?;
    TXDR.write(register as u32);
    wait(1 << 1)?;
    TXDR.write(value as u32);
    wait(1 << 5)?;
    ICR.write(1 << 5);
    Ok(())
}
