//! What the first stage boot loader sets up, once: the supplies (the PMIC), the clock tree and the
//! DDR. Everything here waits busily: nothing else runs yet. A failure is an `Err` with its cause
use crate::cpu::{counter, delay_us};
use crate::map::{DDRCTRL, DDRPHYC, IWDG1, PWR, TZC};
use crate::rcc::{self, HSE_HZ, reg};
use crate::reg::Reg;

/// Waits for a condition, up to a time
fn wait(timeout_us: u32, error: &'static str, mut done: impl FnMut() -> bool) -> Result<(), &'static str> {
    let start = counter();
    let ticks = timeout_us as u64 * (HSE_HZ / 1_000_000) as u64;
    while !done() {
        if counter() - start > ticks {
            return Err(error);
        }
    }
    Ok(())
}

/// The STPMIC1D of the board, on the I2C4 (PE15 SCL, PB7 SDA)
pub mod pmic {
    use crate::cpu::delay_us;
    use crate::map::PWR;
    use crate::pmic;
    use crate::reg::Reg;

    /// The register of its version
    pub const VERSION: u8 = 0x06;
    /// The control register of VDDCPU
    pub const BUCK1: u8 = 0x20;
    /// The control register of the supply of the DDR
    pub const BUCK2: u8 = 0x21;
    /// The control register of VDDCORE
    pub const BUCK4: u8 = 0x23;
    /// The control register of the reference of the DDR
    pub const VREF_DDR: u8 = 0x24;
    /// The control register of the supply of the ADC
    pub const LDO1: u8 = 0x25;
    /// The code of 1.35 V in the control register of the BUCK2
    const BUCK2_1V35: u8 = 30;

    /// The control register of what a reset of the MCU does to the BUCK1 to 4
    const BUCKS_MASK_RESET: u8 = 0x18;

    /// Its I2C
    pub fn init() {
        pmic::init();
    }
    /// Reads a register
    pub fn read(register: u8) -> Result<u8, &'static str> {
        pmic::read(register).map_err(pmic::Error::message)
    }
    /// Writes a register
    pub fn write(register: u8, value: u8) -> Result<(), &'static str> {
        pmic::write(register, value).map_err(pmic::Error::message)
    }

    /// VDD (BUCK3) stays through the resets of the MCU, which make the PMIC restart its regulators: the date, the
    /// backup registers and the cause of the reset outlive them
    pub fn keep_vdd() -> Result<(), &'static str> {
        write(BUCKS_MASK_RESET, read(BUCKS_MASK_RESET)? | 1 << 2)
    }

    /// The core supplies, before the clocks go up (the PMIC starts them at 1.20 V): VDDCORE (BUCK4) at
    /// 1.25 V, and VDDCPU (BUCK1) at the 1.35 V of the overdrive mode, which the CPU needs above 650 MHz
    /// (1.32 to 1.38 V: DS13874, table 13). Then its memories leave their low speed mode, that of the reset
    pub fn set_core_voltage() -> Result<(), &'static str> {
        const V1_25: u8 = 26;
        const V1_35: u8 = 30;
        for (buck, code) in [(BUCK4, V1_25), (BUCK1, V1_35)] {
            write(buck, read(buck)? & 0b11 | code << 2)?;
        }
        delay_us(500);
        Reg(PWR).clear(1 << 9); // CR1 MPU_RAM_LOWSPEED
        Ok(())
    }

    /// The analog supply of the ADCs, VDDA and VREF+ (LDO1), at 1.8 V: the analog inputs measure up
    /// to that, not up to 3.3 V
    pub fn enable_adc() -> Result<(), &'static str> {
        const V1_8: u8 = 9;
        write(LDO1, read(LDO1)? & 0b10 | V1_8 << 2 | 1)
    }

    /// The DDR3L supplies: VREF, then VDD_DDR (BUCK2) at 1.35 V
    pub fn enable_ddr() -> Result<(), &'static str> {
        let buck2 = read(BUCK2)?;
        write(BUCK2, buck2 & 0b11 | BUCK2_1V35 << 2)?;
        write(VREF_DDR, read(VREF_DDR)? | 1)?;
        write(BUCK2, buck2 & 0b10 | BUCK2_1V35 << 2 | 1)?;
        delay_us(2_000); // its soft start
        Ok(())
    }
}

/// Programs a PLL and waits for its lock. `m`, `n`, `p`, `q`, `r`: the dividers less one
fn pll(cr: u32, (m, n, frac): (u32, u32, u32), (p, q, r): (u32, u32, u32), ifrge: u32) -> Result<(), &'static str> {
    let control = reg(cr);
    control.clear(0b111 << 4);
    control.clear(1);
    wait(200, "PLL: does not stop", || !control.any(1 << 1))?;
    reg(cr + 0x4).write(n | m << 16 | ifrge << 24);
    reg(cr + 0x8).write(p | q << 8 | r << 16);
    reg(cr + 0xC).write(0);
    reg(cr + 0xC).write(frac << 3);
    reg(cr + 0xC).set(1 << 16);
    control.set(1);
    wait(200, "PLL: no lock", || control.any(1 << 1))?;
    control.set(0b111 << 4);
    Ok(())
}

/// Writes a clock selector or divider and waits until it is taken (bit 31)
fn select(offset: u32, value: u32) -> Result<(), &'static str> {
    reg(offset).write(value);
    wait(200, "RCC: selector not ready", || reg(offset).any(1 << 31))
}

/// The clock tree, from the 24 MHz crystal: MPU 1 GHz (overdrive), AXI 266 MHz,
/// DDR 533 MHz, MLAHB 208 MHz, the APB buses 104 MHz and their timers 208 MHz (exact: a step of the
/// step engine is a whole number of its cycles), SDMMC 50 MHz
pub fn init_clocks() -> Result<(), &'static str> {
    reg(0x420).write(1 | 1 << 8); // HSI, HSE
    wait(100_000, "HSE: not ready", || reg(0x428).all(1 | 1 << 8))?;
    // Everything on the HSI while the PLLs change
    select(0x540, 0)?;
    select(0x544, 0)?;
    select(0x548, 0)?;
    for pll in [0x4A0, 0x4D0] {
        reg(pll).clear(0b111 << 4);
        reg(pll).clear(1);
        wait(200, "PLL: does not stop", || !reg(pll).any(1 << 1))?;
    }
    for source in [0x480, 0x484, 0x488] {
        select(source, 1)?;
    }
    select(0x568, 0)?; // AXI
    select(0x56C, 0)?; // MLAHB
    for (divider, value) in [(0x570, 1), (0x574, 1), (0x578, 1), (0x57C, 1), (0x580, 2), (0x584, 1)] {
        select(divider, value)?;
    }
    pll(0x4A0, (2, 124, 0), (0, 0, 0), 0)?; // 8 MHz · 125
    pll(0x4D0, (2, 65, 0x1400), (1, 1, 0), 0)?;
    pll(0x500, (2, 51, 0), (1, 16, 1), 1)?; // 8 MHz · 52 / 2
    pll(0x520, (1, 49, 0), (11, 59, 5), 1)?;
    select(0x548, 3)?;
    select(0x544, 2)?;
    select(0x540, 2)
}

/// The DDR3L of the board, a 4 Gbit x16 at 533 MHz: the timings of ST for a DDR3-1066 of speed bin F
/// (`stm32mp13-ddr3-1x4Gb-1066-binF.dtsi` of Trusted Firmware-A, STMicroelectronics, BSD-3-Clause),
/// and the initialization sequence of its driver (`stm32mp1_ddr.c`)
mod ddr_config {
    pub const STATIC: &[(u32, u32)] = &[
        (0x000, 0x0004_0401),
        (0x010, 0x0000_0010),
        (0x014, 0),
        (0x020, 0),
        (0x024, 0x0080_0000),
        (0x030, 0),
        (0x034, 0x0040_0010),
        (0x038, 0),
        (0x050, 0x0021_0000),
        (0x060, 0),
        (0x0C0, 0),
        (0x180, 0xC200_0040),
        (0x190, 0x0205_0105),
        (0x194, 0x0000_0202),
        (0x198, 0x0700_0000),
        (0x1A0, 0xC040_0003),
        (0x1A4, 0),
        (0x1A8, 0),
        (0x1C4, 0),
        (0x244, 0x0000_0001),
        (0x300, 0),
        (0x304, 0),
        (0x30C, 0),
        (0x36C, 0),
        (0x400, 0x0000_0010),
    ];
    pub const TIMING: &[(u32, u32)] = &[
        (0x064, 0x0081_008B),
        (0x100, 0x121B_2414),
        (0x104, 0x000A_041B),
        (0x108, 0x0607_080F),
        (0x10C, 0x0050_400C),
        (0x110, 0x0704_0607),
        (0x114, 0x0606_0403),
        (0x118, 0x0202_0002),
        (0x11C, 0x0000_0202),
        (0x120, 0x0000_1005),
        (0x138, 0x0000_00A0),
        (0x240, 0x0600_0600),
    ];
    pub const MAP: &[(u32, u32)] = &[
        (0x204, 0x0008_0808),
        (0x208, 0),
        (0x20C, 0),
        (0x210, 0x0000_1F1F),
        (0x214, 0x0707_0707),
        (0x218, 0x0F07_0707),
        (0x224, 0),
        (0x228, 0),
        (0x22C, 0),
    ];
    pub const PERFORMANCE: &[(u32, u32)] = &[
        (0x250, 0x0000_0F01),
        (0x254, 0),
        (0x25C, 0x0000_0001),
        (0x264, 0x0400_0200),
        (0x26C, 0x0800_0400),
        (0x404, 0),
        (0x408, 0),
        (0x494, 0x0010_0009),
        (0x498, 0x0000_0020),
        (0x49C, 0x0110_0B03),
        (0x4A0, 0x0100_0200),
    ];
    pub const PHY: &[(u32, u32)] = &[
        (0x008, 0x0144_2E02),
        (0x024, 0x1040_0812),
        (0x028, 0x0000_0C40),
        (0x02C, 0xF200_011F),
        (0x030, 0x0000_000B),
        (0x050, 0x0001_0000),
        (0x184, 0x0000_0038),
        (0x1C0, 0x0000_CE81),
        (0x200, 0x0000_CE81),
        (0x018, 0x0022_AA5B),
        (0x01C, 0x0484_1104),
        (0x020, 0x042D_A068),
        (0x034, 0x36D4_77D0),
        (0x038, 0x098B_00D8),
        (0x03C, 0x1002_3600),
        (0x040, 0x0000_0830),
        (0x044, 0),
        (0x048, 0x0000_0208),
        (0x04C, 0),
    ];
}

fn write_all(base: u32, registers: &[(u32, u32)]) {
    for (offset, value) in registers {
        Reg(base + offset).write(*value);
    }
}

/// Waits for the PHY to finish its initialization or training
fn phy_done() -> Result<(), &'static str> {
    let pgsr = Reg(DDRPHYC + 0x0C);
    let mut status = 0;
    wait(1_000_000, "DDR: PHY timeout", || {
        status = pgsr.read();
        status & (1 | 0x3E0) != 0
    })?;
    if status & 0x3E0 != 0 {
        Err("DDR: PHY training error")
    } else {
        Ok(())
    }
}

fn phy_run(steps: u32) -> Result<(), &'static str> {
    Reg(DDRPHYC + 0x04).write(steps | 1);
    delay_us(10);
    phy_done()?;
    // The impedance calibration: done (31), without error (30)
    if Reg(DDRPHYC + 0x188).read() >> 30 != 0b10 {
        return Err("DDR: impedance calibration");
    }
    Ok(())
}

/// Changes quasi-dynamic registers of the controller, in the window it gives for it
fn quasi_dynamic(change: impl FnOnce()) -> Result<(), &'static str> {
    Reg(DDRCTRL + 0x320).clear(1);
    change();
    Reg(DDRCTRL + 0x320).set(1);
    wait(1_000_000, "DDR: controller update", || Reg(DDRCTRL + 0x324).any(1))
}

/// Starts the DDR (the supplies and the clocks must be up), and maps it
pub fn init_ddr() -> Result<(), &'static str> {
    let itf = reg(0x5C0);
    let dfimisc = Reg(DDRCTRL + 0x1B0);
    let (refresh, power) = (Reg(DDRCTRL + 0x60), Reg(DDRCTRL + 0x30));

    // A reset in a Stop mode leaves the pads held
    Reg(PWR + 0x0C).clear(1 << 12); // CR3 DDRRETEN
    itf.clear(1 << 8 | 0b111 << 20); // no AXI clock gating meanwhile, self refresh by software
    itf.set(0b11_1111 << 14); // resets of the controller and of the PHY
    itf.set(1 | 1 << 4 | 1 << 6 | 1 << 9); // clocks
    itf.clear(1 << 18 | 1 << 19);
    itf.clear(1 << 14);
    delay_us(2);

    dfimisc.clear(1);
    write_all(DDRCTRL, ddr_config::STATIC);
    write_all(DDRCTRL, ddr_config::TIMING);
    write_all(DDRCTRL, ddr_config::MAP);
    Reg(DDRCTRL + 0xD0).modify(0b11 << 30, 0b01 << 30); // the PHY initializes the memory
    write_all(DDRCTRL, ddr_config::PERFORMANCE);
    itf.clear(1 << 16);
    itf.clear(1 << 15);
    itf.clear(1 << 17);

    write_all(DDRPHYC, ddr_config::PHY);
    phy_done()?;
    // DLL reset and lock, calibration, ITM reset, memory reset and initialization
    phy_run(1 << 1 | 1 << 2 | 1 << 3 | 1 << 4 | 1 << 5 | 1 << 6 | 1 << 16)?;
    quasi_dynamic(|| dfimisc.set(1))?;
    wait(1_000_000, "DDR: controller not in normal mode", || {
        let stat = Reg(DDRCTRL + 0x04).read();
        stat & 0b111 == 1 || stat & 0b11_0111 == 0b11_0011
    })?;

    // The training of the read strobes, without refreshes
    quasi_dynamic(|| {
        refresh.set(1);
        power.clear(1 << 1);
        dfimisc.clear(1);
    })?;
    phy_run(1 << 7)?;
    phy_done()?;
    quasi_dynamic(|| {
        refresh.clear(1);
        dfimisc.set(1);
    })?;
    Reg(DDRCTRL + 0x490).set(1); // its AXI port
    itf.set(1 << 8);

    // The firewall: the secure world reads and writes all of it
    rcc::enable(rcc::APB5, 1 << 11);
    Reg(TZC + 0x110).write(0b11 << 30);
    Reg(TZC + 0x114).write(0);
    Reg(TZC + 0x004).write(1); // a violation is a bus error
    Reg(TZC + 0x008).set(1);
    wait(1_000, "TZC: filter not open", || Reg(TZC + 0x008).any(1 << 16))?;

    // SAFETY: it works
    unsafe { crate::mmu::map_ddr() };
    Ok(())
}

/// Supplies, clocks and DDR: everything the boot loader has to start
pub fn start() -> Result<(), &'static str> {
    pmic::init();
    pmic::keep_vdd()?;
    pmic::set_core_voltage()?;
    pmic::enable_adc()?;
    init_clocks()?;
    pmic::enable_ddr()?;
    init_ddr()
}

/// Checks the DDR: every data line, every address line, and `megabytes` of a pattern that depends on
/// the address, twice (the second one inverted). Destroys its contents. The address of the failure
/// `alive`: called every megabyte (512 MB take 11 s: the watchdog has to be fed)
pub fn test_ddr(megabytes: u32, alive: impl Fn()) -> Result<(), u32> {
    use crate::mmu::{DDR_BASE, DDR_SIZE};
    let sync = |address: u32| {
        // Out of the caches and back: the memory itself answers
        crate::cpu::clean_invalidate_dcache(address as usize, 4);
    };
    let word = Reg(DDR_BASE);
    for bit in 0..32 {
        word.write(1 << bit);
        sync(DDR_BASE);
        if word.read() != 1 << bit {
            return Err(DDR_BASE);
        }
    }
    let lines = || (2..DDR_SIZE.trailing_zeros()).map(|line| DDR_BASE + (1 << line));
    word.write(0xAAAA_AAAA);
    sync(DDR_BASE);
    for address in lines() {
        Reg(address).write(address);
        sync(address);
    }
    if word.read() != 0xAAAA_AAAA {
        return Err(DDR_BASE);
    }
    for address in lines() {
        if Reg(address).read() != address {
            return Err(address);
        }
    }
    let end = DDR_BASE + (megabytes << 20).min(DDR_SIZE);
    for invert in [0, !0] {
        for address in (DDR_BASE..end).step_by(4) {
            if address & 0xF_FFFF == 0 {
                alive();
            }
            Reg(address).write(address.wrapping_mul(0x9E37_79B1) ^ invert);
        }
        for address in (DDR_BASE..end).step_by(4) {
            if address & 0xF_FFFF == 0 {
                alive();
            }
            if Reg(address).read() != address.wrapping_mul(0x9E37_79B1) ^ invert {
                return Err(address);
            }
        }
    }
    Ok(())
}

/// Starts the watchdog of the secure world, 8 s, or feeds it. It cannot be stopped
pub fn watchdog(start: bool) {
    if start {
        rcc::enable(rcc::APB5, 1 << 15);
        Reg(IWDG1).write(0xCCCC);
        Reg(IWDG1).write(0x5555);
        Reg(IWDG1 + 0x4).write(6); // 32 kHz / 256
        Reg(IWDG1 + 0x8).write(1000);
    }
    Reg(IWDG1).write(0xAAAA);
}
