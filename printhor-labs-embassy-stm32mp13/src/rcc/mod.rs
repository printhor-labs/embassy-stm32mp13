//! Reset and clock control. The first stage boot loader (see `boot`) sets up the CPU, the buses and the
//! DDR. An application changes the rest with its [Config]: the oscillators, the PLL4, the outputs of the
//! PLL3, the frequency of the CPU, and the clock of each peripheral ([mux])
use crate::cpu::counter;
use crate::map::{PWR, RCC, STGENC, TAMP};
use crate::reg::Reg;
use crate::time::Hertz;

mod mco;
pub mod mux;
pub use mco::{Mco, Mco1Pin, Mco1Source, Mco2Pin, Mco2Source, McoPrescaler};

/// The crystal of the board, HSE: the ROM needs it to boot from USB, which takes a few frequencies
/// only, 24 MHz among them
pub const HSE_HZ: u32 = 24_000_000;
/// The internal oscillator, the kernel clock of the USARTs and the I2Cs
pub const HSI_HZ: u32 = 64_000_000;

/// The low power internal oscillator
pub const CSI_HZ: u32 = 4_000_000;
/// The low speed crystal, LSE
pub const LSE_HZ: u32 = 32_768;
/// The low speed internal oscillator, nominal: that of the watchdogs
pub const LSI_HZ: u32 = 32_000;

/// The clock enable registers (their "set" one: 1 enables, 0 leaves as it is), as offsets
pub(crate) const APB1: u32 = 0x700;
pub(crate) const APB2: u32 = 0x708;
pub(crate) const APB4: u32 = 0x728;
pub(crate) const APB3: u32 = 0x710;
pub(crate) const APB5: u32 = 0x740;
pub(crate) const APB6: u32 = 0x748;
pub(crate) const AHB2: u32 = 0x750;
pub(crate) const S_AHB4: u32 = 0x768;
/// The ports whose pins are open to the DMA (see `dma::open_pins`)
pub(crate) const NS_AHB4: u32 = 0x770;
pub(crate) const AHB5: u32 = 0x778;
pub(crate) const AHB6: u32 = 0x780;

/// The reset registers (set: assert; +4: release)
pub(crate) const APB1_RST: u32 = 0x6A0;
pub(crate) const APB2_RST: u32 = 0x6A8;
#[cfg(feature = "usb-otg")]
pub(crate) const APB4_RST: u32 = 0x6B8;
pub(crate) const APB3_RST: u32 = 0x6B0;
pub(crate) const APB6_RST: u32 = 0x6C8;
pub(crate) const AHB2_RST: u32 = 0x6D0;
pub(crate) const AHB5_RST: u32 = 0x6E8;
pub(crate) const AHB6_RST: u32 = 0x6F0;

pub(crate) const fn reg(offset: u32) -> Reg {
    Reg(RCC + offset)
}

/// Enables a peripheral clock
#[inline]
pub(crate) fn enable(register: u32, bits: u32) {
    reg(register).write(bits);
    // Two cycles of its clock before the first access: a read back is longer
    reg(register).read();
}

/// Disables a peripheral clock
pub(crate) fn disable(register: u32, bits: u32) {
    // Whatever was written to the peripheral gets there first
    crate::cpu::dsb();
    reg(register + 4).write(bits);
    reg(register + 4).read();
}

/// Resets a peripheral
pub(crate) fn reset(register: u32, bits: u32) {
    reg(register).write(bits);
    reg(register).read();
    reg(register + 4).write(bits);
    reg(register + 4).read();
}

/// Resets the MPU: the boot ROM starts again
pub fn system_reset() -> ! {
    crate::cpu::dsb();
    reg(0x114).write(1); // MP_GRSTCSETR.MPSYSRST
    loop {
        crate::cpu::wfi();
    }
}

/// Lets the backup registers be written (they outlive the resets)
pub(crate) fn enable_backup_domain() {
    enable(APB5, 1 << 8); // RTCAPBEN
    let cr1 = Reg(PWR);
    cr1.set(1 << 8); // DBP
    while !cr1.any(1 << 8) {}
}

/// The system counter of the generic timer on the crystal, whatever clock the ROM left it on
pub(crate) fn init_system_counter() {
    // The ROM starts the crystal to boot from the USB, not always from a card: without it the counter
    // would stand still, and every wait with it. Nothing to fall back on: the board needs its crystal
    reg(0x420).write(1 << 8); // HSEON
    while !reg(0x428).any(1 << 8) {}
    enable(APB5, 1 << 20); // STGENC
    let (cr, frequency, selector) = (Reg(STGENC), Reg(STGENC + 0x20), reg(0x660));
    if selector.read() & 0b11 != 1 || frequency.read() != HSE_HZ || !cr.any(1) {
        cr.clear(1);
        selector.write(1);
        frequency.write(HSE_HZ);
        cr.set(1);
    }
    // SAFETY: only a record of the frequency
    unsafe { crate::cpu::set_cntfrq(HSE_HZ) };
    crate::cpu::isb();
}

/// The frequency of a PLL output (`output`: 0 P, 1 Q, 2 R), from its registers
fn pll_output(cr: u32, source_hz: u32, output: u32) -> u32 {
    let (cfgr1, cfgr2, fracr) = (reg(cr + 4).read(), reg(cr + 8).read(), reg(cr + 0xC).read());
    let m = (cfgr1 >> 16 & 0x3F) + 1;
    let n = (cfgr1 & 0x1FF) + 1;
    let frac = if fracr & (1 << 16) != 0 { fracr >> 3 & 0x1FFF } else { 0 };
    let divider = (cfgr2 >> (8 * output) & 0x7F) + 1;
    let vco = source_hz as u64 * (n as u64 * 8192 + frac as u64) / (m as u64 * 8192);
    // The PLL1 and the PLL2 (2 GHz) double it, and halve it on their way out
    (vco / divider as u64) as u32
}

/// Whether an output of a PLL is on
fn pll_runs(cr: u32, output: u32) -> bool {
    reg(cr).all(1 << 1 | 1 << (4 + output))
}

const PLL1: u32 = 0x4A0;
const PLL2: u32 = 0x4D0;
const PLL3: u32 = 0x500;
const PLL4: u32 = 0x520;

/// Where a clock comes from
#[derive(Clone, Copy, PartialEq, Eq)]
enum Source {
    Hsi,
    Csi,
    Hse,
    Lse,
    Lsi,
    Per,
    Pclk1,
    Pclk2,
    Pclk3,
    Pclk6,
    Axi,
    Pll2Q,
    Pll3Q,
    Pll3R,
    Pll4P,
    Pll4Q,
    Pll4R,
}
impl Source {
    /// In hertz, 0 if it does not run
    fn frequency(self) -> u32 {
        let oscillator = |ready: bool, hz: u32| if ready { hz } else { 0 };
        let pll = |cr: u32, output: u32| {
            if pll_runs(cr, output) {
                pll_output(cr, pll_source(cr), output)
            } else {
                0
            }
        };
        match self {
            Source::Hsi => oscillator(reg(OCRDYR).any(1), HSI_HZ),
            Source::Csi => oscillator(reg(OCRDYR).any(1 << 4), CSI_HZ),
            Source::Hse => oscillator(reg(OCRDYR).any(1 << 8), HSE_HZ),
            Source::Lse => oscillator(reg(BDCR).any(1 << 2), LSE_HZ),
            Source::Lsi => oscillator(reg(RDLSICR).any(1 << 1), LSI_HZ),
            Source::Per => mux::per(),
            Source::Pclk1 => clocks().pclk1,
            Source::Pclk2 => clocks().pclk2,
            Source::Pclk3 => clocks().pclk3,
            Source::Pclk6 => clocks().pclk6,
            Source::Axi => clocks().axi,
            Source::Pll2Q => pll(PLL2, 1),
            Source::Pll3Q => pll(PLL3, 1),
            Source::Pll3R => pll(PLL3, 2),
            Source::Pll4P => pll(PLL4, 0),
            Source::Pll4Q => pll(PLL4, 1),
            Source::Pll4R => pll(PLL4, 2),
        }
    }
}

/// The reference of a PLL, before its own divider
fn pll_source(cr: u32) -> u32 {
    let selector = match cr {
        PLL3 => 0x484,
        PLL4 => 0x488,
        _ => 0x480,
    };
    match reg(selector).read() & 3 {
        1 => HSE_HZ,
        2 => CSI_HZ,
        _ => HSI_HZ,
    }
}

/// The clocks, in hertz
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Clocks {
    /// The core
    pub mpu: u32,
    /// The AXI bus: the DDR, the SYSRAM
    pub axi: u32,
    /// The bus of the DMA, of the SRAM and of the APBs
    pub mlahb: u32,
    /// The APB1
    pub pclk1: u32,
    /// The APB2
    pub pclk2: u32,
    /// The APB3
    pub pclk3: u32,
    /// The APB4
    pub pclk4: u32,
    /// The APB5
    pub pclk5: u32,
    /// The APB6
    pub pclk6: u32,
    /// The timers of the APB1
    pub timg1: u32,
    /// The timers of the APB2
    pub timg2: u32,
    /// The timers of the APB6
    pub timg3: u32,
    /// The output Q of the PLL3, 0 if it is off
    pub pll3_q: u32,
    /// The output R of the PLL3, 0 if it is off
    pub pll3_r: u32,
    /// The output P of the PLL4, 0 if it is off
    pub pll4_p: u32,
    /// The output Q of the PLL4, 0 if it is off
    pub pll4_q: u32,
    /// The output R of the PLL4, 0 if it is off
    pub pll4_r: u32,
}

/// The clocks as they are configured, read from the registers
pub fn clocks() -> Clocks {
    let hse = HSE_HZ;
    let oscillator = |sel| if sel == 1 { hse } else { HSI_HZ };
    let pll1 = pll_output(PLL1, pll_source(PLL1), 0);
    let mpu = match reg(MPCKSELR).read() & 3 {
        2 => pll1,
        // MPUDIV: 1 is /2, 2 is /3... up to /16
        3 => pll1 / ((reg(0x564).read() & 0xF) + 1),
        sel => oscillator(sel),
    };
    let axi = match reg(0x544).read() & 7 {
        2 => pll_output(PLL2, pll_source(PLL2), 0),
        sel => oscillator(sel),
    } / ((reg(0x568).read() & 7).min(3) + 1);
    let mlahb = match reg(0x548).read() & 3 {
        3 => pll_output(PLL3, pll_source(PLL3), 0),
        2 => CSI_HZ,
        sel => oscillator(sel),
    } >> (reg(0x56C).read() & 0xF).min(9);
    let shift = |offset: u32| (reg(offset).read() & 7).min(4);
    let divided = |offset: u32| {
        let shift = shift(offset);
        // The timers: the clock of the MLAHB up to a prescaler of 2, twice that of the APB from there
        (mlahb >> shift, if shift <= 1 { mlahb } else { (mlahb >> shift) * 2 })
    };
    let ((pclk1, timg1), (pclk2, timg2), (pclk6, timg3)) = (divided(0x570), divided(0x574), divided(0x584));
    Clocks {
        mpu,
        axi,
        mlahb,
        pclk1,
        pclk2,
        pclk3: mlahb >> shift(0x578),
        pclk4: axi >> shift(0x57C),
        pclk5: axi >> shift(0x580),
        pclk6,
        timg1,
        timg2,
        timg3,
        pll3_q: Source::Pll3Q.frequency(),
        pll3_r: Source::Pll3R.frequency(),
        pll4_p: Source::Pll4P.frequency(),
        pll4_q: Source::Pll4Q.frequency(),
        pll4_r: Source::Pll4R.frequency(),
    }
}

//#region "Configuration"

const BDCR: u32 = 0x400;
const RDLSICR: u32 = 0x404;
const OCENSETR: u32 = 0x420;
const OCENCLRR: u32 = 0x424;
const OCRDYR: u32 = 0x428;
const MPCKSELR: u32 = 0x540;

/// A clock that cannot be set up
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The oscillator does not start
    OscillatorNotReady,
    /// The PLL does not lock, or does not stop
    PllNotReady,
    /// The switch of a clock does not end
    SwitchNotReady,
    /// The reference of a PLL is not between 4 and 16 MHz
    PllReference,
    /// The VCO of a PLL is out of its range: 400 to 800 MHz in the PLL4
    PllVco,
    /// A divider out of its range
    Divider,
    /// The PLL1 cannot give that frequency to the CPU
    CpuFrequency,
}
impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::OscillatorNotReady => "the oscillator does not start",
            Self::PllNotReady => "the PLL does not lock",
            Self::SwitchNotReady => "the clock does not switch",
            Self::PllReference => "the reference of the PLL is out of 4 to 16 MHz",
            Self::PllVco => "the VCO of the PLL is out of range",
            Self::Divider => "a divider is out of range",
            Self::CpuFrequency => "the PLL1 cannot give that frequency",
        })
    }
}
impl core::error::Error for Error {}

/// How the low speed crystal is driven
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum LseDrive {
    /// The least current
    Low = 0,
    /// Medium low
    #[default]
    MediumLow = 1,
    /// Medium high
    MediumHigh = 2,
    /// The most current
    High = 3,
}

/// The low speed external clock
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Lse {
    /// A crystal of 32.768 kHz, as that of the ODYSSEY-STM32MP135D
    Oscillator(LseDrive),
    /// A square signal on PC14
    Bypass,
}

/// The reference of the PLL4
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PllSource {
    /// The internal oscillator, 64 MHz
    Hsi = 0,
    /// The crystal, 24 MHz
    Hse = 1,
    /// The low power internal oscillator, 4 MHz
    Csi = 2,
}

/// The PLL4. Its outputs: `source / m * (n + frac / 8192)`, divided by `p`, `q` and `r`. The limits of each
/// output are those of the peripherals that use it, in the datasheet
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Pll {
    /// The reference
    pub source: PllSource,
    /// The divider of the reference, 1 to 64: 4 to 16 MHz after it
    pub m: u8,
    /// The multiplier, 25 to 200: 400 to 800 MHz after it
    pub n: u16,
    /// The fraction of the multiplier, in 1/8192
    pub frac: u16,
    /// The divider of the output P, 1 to 128: the SD cards, the Ethernet, the SPI1 to 3
    pub p: Option<u8>,
    /// The divider of the output Q, 1 to 128: the pixels of the display, the USARTs, the FDCAN
    pub q: Option<u8>,
    /// The divider of the output R, 1 to 128: the random numbers, the ADC, the I2Cs, the FDCAN
    pub r: Option<u8>,
}

/// The clocks an application changes. By default none: those of the boot loader stay
///
/// The PLL2 feeds the DDR, where the application runs, and the output P of the PLL3 all the buses of the
/// peripherals: only the boot loader sets them
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// Starts the low speed external clock
    pub lse: Option<Lse>,
    /// Starts the low speed internal oscillator
    pub lsi: bool,
    /// Starts the low power internal oscillator
    pub csi: bool,
    /// The divider of the output Q of the PLL3 (its VCO: 416 MHz)
    pub pll3_q: Option<u8>,
    /// The divider of the output R of the PLL3 (its VCO: 416 MHz)
    pub pll3_r: Option<u8>,
    /// The PLL4
    pub pll4: Option<Pll>,
    /// The frequency of the CPU, up to 1 GHz
    pub cpu: Option<Hertz>,
    /// The kernel clock of each peripheral
    pub mux: mux::ClockMux,
}

/// Waits for a condition, up to a time
fn wait(timeout_us: u32, error: Error, mut done: impl FnMut() -> bool) -> Result<(), Error> {
    let start = counter();
    while !done() {
        if counter() - start > timeout_us as u64 * (HSE_HZ / 1_000_000) as u64 {
            return Err(error);
        }
    }
    Ok(())
}

/// Sets the clocks of an application up, in the order they need each other
pub(crate) fn init(config: Config) -> Result<(), Error> {
    if let Some(lse) = config.lse {
        enable_lse(lse)?;
    }
    if config.lsi {
        enable_lsi()?;
    }
    if config.csi {
        enable_csi()?;
    }
    for (output, divider) in [(1, config.pll3_q), (2, config.pll3_r)] {
        if let Some(divider) = divider {
            set_pll_divider(PLL3, output, divider)?;
        }
    }
    if let Some(pll) = config.pll4 {
        set_pll4(pll)?;
    }
    if let Some(cpu) = config.cpu {
        set_cpu_frequency(cpu)?;
    }
    mux::configure(config.mux);
    Ok(())
}

/// Starts the low speed external clock, which outlives the resets. A crystal takes up to 2 s the first time
pub fn enable_lse(lse: Lse) -> Result<(), Error> {
    enable_backup_domain();
    let bdcr = reg(BDCR);
    // LSEDRV and LSEBYP only change while it is off
    if !bdcr.any(1 << 2) {
        bdcr.clear(1);
        wait(1_000, Error::OscillatorNotReady, || !bdcr.any(1 << 2))?;
        match lse {
            Lse::Oscillator(drive) => bdcr.modify(1 << 1 | 1 << 3 | 0b11 << 4, (drive as u32) << 4),
            // Digital: a square signal
            Lse::Bypass => bdcr.set(1 << 1 | 1 << 3),
        }
        bdcr.set(1);
    }
    wait(3_000_000, Error::OscillatorNotReady, || bdcr.any(1 << 2))
}

/// Whether the low speed external clock runs
pub(crate) fn lse_is_ready() -> bool {
    reg(BDCR).any(1 << 2)
}

/// Starts the low speed internal oscillator
pub fn enable_lsi() -> Result<(), Error> {
    reg(RDLSICR).set(1);
    wait(10_000, Error::OscillatorNotReady, || reg(RDLSICR).any(1 << 1))
}

/// Starts the low power internal oscillator
pub fn enable_csi() -> Result<(), Error> {
    reg(OCENSETR).write(1 << 4);
    wait(10_000, Error::OscillatorNotReady, || reg(OCRDYR).any(1 << 4))
}

/// Changes an output of a PLL that runs. `output`: 0 P, 1 Q, 2 R
fn set_pll_divider(cr: u32, output: u32, divider: u8) -> Result<(), Error> {
    if !(1..=128).contains(&divider) {
        return Err(Error::Divider);
    }
    critical_section::with(|_| {
        reg(cr).clear(1 << (4 + output));
        reg(cr + 8).modify(0x7F << (8 * output), (divider as u32 - 1) << (8 * output));
        reg(cr).set(1 << (4 + output));
    });
    Ok(())
}

/// Stops a PLL, and its outputs before
fn stop_pll(cr: u32) -> Result<(), Error> {
    reg(cr).clear(0b111 << 4);
    reg(cr).clear(1);
    wait(1_000, Error::PllNotReady, || !reg(cr).any(1 << 1))
}

/// Starts a stopped PLL without its outputs: `source / m * (n + frac / 8192)`
fn start_pll(cr: u32, m: u32, n: u32, frac: u32, range: u32) -> Result<(), Error> {
    reg(cr + 0x4).write((n - 1) | (m - 1) << 16 | range << 24);
    reg(cr + 0xC).write(0);
    reg(cr + 0xC).write(frac << 3);
    reg(cr + 0xC).set(1 << 16);
    reg(cr).set(1);
    wait(1_000, Error::PllNotReady, || reg(cr).any(1 << 1))
}

/// Sets the PLL4 up. What uses it must be stopped
fn set_pll4(pll: Pll) -> Result<(), Error> {
    let source = match pll.source {
        PllSource::Hsi => HSI_HZ,
        PllSource::Hse => HSE_HZ,
        PllSource::Csi => CSI_HZ,
    };
    let dividers = [pll.p, pll.q, pll.r];
    if !(1..=64).contains(&pll.m)
        || !(25..=200).contains(&pll.n)
        || pll.frac > 0x1FFF
        || dividers.iter().flatten().any(|divider| !(1..=128).contains(divider))
    {
        return Err(Error::Divider);
    }
    let reference = source / pll.m as u32;
    if !(4_000_000..=16_000_000).contains(&reference) {
        return Err(Error::PllReference);
    }
    let vco = reference as u64 * (pll.n as u64 * 8192 + pll.frac as u64) / 8192;
    if !(400_000_000..=800_000_000).contains(&vco) {
        return Err(Error::PllVco);
    }
    if pll.source == PllSource::Csi {
        enable_csi()?;
    }
    stop_pll(PLL4)?;
    reg(0x488).write(pll.source as u32);
    wait(1_000, Error::SwitchNotReady, || reg(0x488).any(1 << 31))?;
    reg(PLL4 + 8).write(0);
    let range = (reference >= 8_000_000) as u32;
    start_pll(PLL4, pll.m as u32, pll.n as u32, pll.frac as u32, range)?;
    for (output, divider) in dividers.into_iter().enumerate() {
        if let Some(divider) = divider {
            set_pll_divider(PLL4, output as u32, divider)?;
        }
    }
    Ok(())
}

/// Changes the frequency of the CPU, from 25 MHz to 1 GHz: `8 MHz * n / p` for a whole `n`, or an error.
/// Above 650 MHz it needs the 1.35 V that the boot loader gives it. The system counter, the timers and the
/// buses do not change
pub fn set_cpu_frequency(frequency: Hertz) -> Result<(), Error> {
    const REFERENCE: u32 = 8_000_000;
    if !(25_000_000..=1_000_000_000).contains(&frequency.0) {
        return Err(Error::CpuFrequency);
    }
    // The VCO, halved: 496 MHz to 1 GHz (DS13874)
    let (p, n) = (1..=20u32)
        .map(|p| (p, frequency.0 as u64 * p as u64))
        .find(|(_, vco)| (496_000_000..=1_000_000_000).contains(vco) && vco % REFERENCE as u64 == 0)
        .map(|(p, vco)| (p, (vco / REFERENCE as u64) as u32))
        .ok_or(Error::CpuFrequency)?;
    critical_section::with(|_| {
        // The crystal runs always: the system counter uses it
        reg(MPCKSELR).write(1);
        wait(1_000, Error::SwitchNotReady, || reg(MPCKSELR).any(1 << 31))?;
        stop_pll(PLL1)?;
        // The PLL1 and the PLL2 share their source, the crystal
        reg(PLL1 + 8).write(p - 1);
        start_pll(PLL1, HSE_HZ / REFERENCE, n, 0, 0)?;
        reg(PLL1).set(1 << 4);
        reg(MPCKSELR).write(2);
        wait(1_000, Error::SwitchNotReady, || reg(MPCKSELR).any(1 << 31))
    })
}

/// The CPU as it was in its overdrive mode
#[cfg(feature = "rt")]
pub(crate) struct Overdrive {
    selector: u32,
}
/// The CPU to the crystal, and its memories to the mode of a lower VDDCPU. `None`: they were in it already
#[cfg(feature = "rt")]
pub(crate) fn leave_overdrive() -> Result<Option<Overdrive>, Error> {
    const LOWSPEED: u32 = 1 << 9;
    let selector = reg(MPCKSELR).read() & 0b11;
    if Reg(PWR).any(LOWSPEED) {
        return Ok(None);
    }
    reg(MPCKSELR).write(1);
    wait(1_000, Error::SwitchNotReady, || reg(MPCKSELR).any(1 << 31))?;
    Reg(PWR).set(LOWSPEED);
    Ok(Some(Overdrive { selector }))
}
#[cfg(feature = "rt")]
impl Overdrive {
    /// With VDDCPU back
    pub(crate) fn restore(self) -> Result<(), Error> {
        Reg(PWR).clear(1 << 9);
        reg(MPCKSELR).write(self.selector);
        wait(1_000, Error::SwitchNotReady, || reg(MPCKSELR).any(1 << 31))
    }
}

/// What the Stop modes leave off, as it was before: the PLL3 and the PLL4, and the MLAHB on the first. The
/// hardware brings the rest back
#[cfg(feature = "rt")]
pub(crate) struct StoppedClocks {
    plls: [(u32, u32); 2],
    mlahb: (u32, u32),
}
#[cfg(feature = "rt")]
impl StoppedClocks {
    pub(crate) fn save() -> Self {
        Self {
            plls: [PLL3, PLL4].map(|cr| (cr, reg(cr).read() & (0b111 << 4 | 1))),
            mlahb: (reg(0x548).read() & 0b11, reg(0x56C).read() & 0xF),
        }
    }
    pub(crate) fn restore(self) -> Result<(), Error> {
        for (cr, on) in self.plls {
            if on & 1 != 0 && !reg(cr).any(1 << 1) {
                reg(cr).set(1);
                wait(1_000, Error::PllNotReady, || reg(cr).any(1 << 1))?;
            }
            reg(cr).set(on & 0b111 << 4);
        }
        // The divider first: the bus never goes faster than it did
        for (register, value) in [(0x56C, self.mlahb.1), (0x548, self.mlahb.0)] {
            reg(register).write(value);
            wait(1_000, Error::SwitchNotReady, || reg(register).any(1 << 31))?;
        }
        Ok(())
    }
}

/// Stops the oscillators nothing uses here, to spend less: the CSI
pub fn disable_csi() {
    reg(OCENCLRR).write(1 << 4);
}

/// The clock of the RTC
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum RtcClockSource {
    /// The low speed external clock: the only one exact that runs in every mode
    Lse = 1,
    /// The low speed internal oscillator
    Lsi = 2,
    /// The crystal of 24 MHz, divided by 24: 1 MHz
    Hse = 3,
}

/// Gives the RTC its clock. Its source only changes with a reset of the backup domain: it loses the date, and
/// keeps the backup registers (the boot ROM reads some of them)
pub(crate) fn select_rtc_clock(source: RtcClockSource) -> Result<Hertz, Error> {
    enable_backup_domain();
    let bdcr = reg(BDCR);
    let selected = bdcr.read() >> 16 & 0b11;
    if selected != 0 && selected != source as u32 {
        let backup: [Reg; 32] = core::array::from_fn(|n| Reg(TAMP + 0x100 + 4 * n as u32));
        let saved = backup.map(Reg::read);
        let lse = bdcr.read() & (0b11 << 4 | 1 << 3 | 1 << 1);
        bdcr.set(1 << 31);
        bdcr.clear(1 << 31);
        bdcr.set(lse);
        for (register, value) in backup.into_iter().zip(saved) {
            register.write(value);
        }
    }
    let frequency = match source {
        RtcClockSource::Lse => {
            let bypass = bdcr.any(1 << 1);
            let drive = [LseDrive::Low, LseDrive::MediumLow, LseDrive::MediumHigh, LseDrive::High]
                [(bdcr.read() >> 4 & 0b11) as usize];
            enable_lse(if bypass { Lse::Bypass } else { Lse::Oscillator(drive) })?;
            LSE_HZ
        }
        RtcClockSource::Lsi => {
            enable_lsi()?;
            LSI_HZ
        }
        RtcClockSource::Hse => {
            reg(0x560).write(HSE_HZ / 1_000_000 - 1);
            1_000_000
        }
    };
    bdcr.modify(0b11 << 16, (source as u32) << 16);
    bdcr.set(1 << 20);
    Ok(Hertz(frequency))
}

//#endregion

//#region "Reset"

/// What reset the MPU: several at once, for a supply that comes up sets most of them
#[derive(Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ResetFlags(u32);
impl ResetFlags {
    /// The supply came up
    pub fn power_on(self) -> bool {
        self.0 & 1 != 0
    }
    /// The supply went too low
    pub fn brown_out(self) -> bool {
        self.0 & 1 << 1 != 0
    }
    /// The pin NRST
    pub fn pin(self) -> bool {
        self.0 & 1 << 2 != 0
    }
    /// The crystal failed
    pub fn hse_failure(self) -> bool {
        self.0 & 1 << 3 != 0
    }
    /// The program asked for it: [system_reset]
    pub fn software(self) -> bool {
        self.0 & 1 << 6 != 0
    }
    /// The watchdog IWDG1
    pub fn iwdg1(self) -> bool {
        self.0 & 1 << 8 != 0
    }
    /// The watchdog IWDG2
    pub fn iwdg2(self) -> bool {
        self.0 & 1 << 9 != 0
    }
    /// The wake-up from the Standby mode
    pub fn standby(self) -> bool {
        self.0 & 1 << 11 != 0
    }
    /// All of them, as in the register RCC_MP_RSTSCLRR
    pub fn bits(self) -> u32 {
        self.0
    }
}
impl core::fmt::Debug for ResetFlags {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "ResetFlags({:#x})", self.0)
    }
}

/// What reset the MPU since the last [clear_reset_flags]
pub fn reset_flags() -> ResetFlags {
    ResetFlags(reg(0x120).read() & 0x3FFF)
}
/// Forgets what reset the MPU
pub fn clear_reset_flags() {
    reg(0x120).write(0x3FFF);
}

//#endregion
