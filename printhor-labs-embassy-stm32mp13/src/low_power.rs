//! The low power modes of the whole MCU: Stop, with its clocks off and the DDR in self-refresh.
//!
//! While the executor has nothing to do the core already sleeps (`WFE`), with everything else running. In
//! [stop] nothing runs but the low speed clocks, and the contents of every memory and register stay. An event of
//! the EXTI ends it: the alarms and the wake-up of the [Rtc], or a pin that an
//! [ExtiInput](crate::exti::ExtiInput) waits for. The clocks come back as they were, and the time of embassy
//! goes forward what the RTC says it lasted.
//!
//! In [standby] the supplies go off, all but that of the backup domain. An alarm or the wake-up of the RTC, or a
//! [WakeupPin], ends it as a reset does.
//!
//! The rest of the peripherals stand still: a transfer that goes on is lost, and the USB leaves its host without
//! an answer. The last 4 KB of the SYSRAM are of this module, for what runs while the DDR sleeps. The watchdogs do not stop: they count, and reset the MCU if nothing feeds them.
use core::convert::Infallible;

use embassy_time::Duration;

use crate::Peri;
use crate::gpio::{Pin, Pull};
use crate::map::{DDRCTRL, DDRPHYC, EXTI, PWR, STGENC};
use crate::peripherals;
use crate::pmic::{self, LowPowerSupplies};
use crate::reg::Reg;
use crate::rtc::Rtc;
use crate::{cpu, gic, rcc};

const PWR_CR1: Reg = Reg(PWR);
const PWR_CR3: Reg = Reg(PWR + 0x0C);
const PWR_MPUCR: Reg = Reg(PWR + 0x10);
const PWR_WKUPCR: Reg = Reg(PWR + 0x20);
const PWR_WKUPFR: Reg = Reg(PWR + 0x24);
const PWR_MPUWKUPENR: Reg = Reg(PWR + 0x28);
const LPDS: u32 = 1;
const LPCFG: u32 = 1 << 1;
const LVDS: u32 = 1 << 2;
const STOP2: u32 = 1 << 3;
const DDRRETEN: u32 = 1 << 12;
const PDDS: u32 = 1;
const STOPF: u32 = 1 << 5;
const CSSF: u32 = 1 << 9;

const MP_SREQSETR: Reg = rcc::reg(0x100);
const MP_SREQCLRR: Reg = rcc::reg(0x104);
const MP_CIER: Reg = rcc::reg(0x200);
const MP_CIFR: Reg = rcc::reg(0x204);
const PWRLPDLYCR: Reg = rcc::reg(0x110);
/// What the regulators have to go up to their voltage, over what the hardware waits: 1 ms of the HSI
const REGULATORS_DELAY: u32 = rcc::HSI_HZ / 1000;
const WKUP: u32 = 1 << 20;
const RCC_WAKEUP: u16 = crate::interrupt::Interrupt::RCC_WAKEUP as u16;

/// How deep [stop] goes
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum StopMode {
    /// The supplies stay as they are: the fastest to leave
    #[default]
    Stop,
    /// The pin PWR_LP tells the regulators that they can go to their low power mode
    LpStop,
    /// As [Self::LpStop], and VDDCORE and VDDCPU can go down to 0.9 V meanwhile: they do if the
    /// [Pmic](crate::pmic::Pmic) has its supplies [Lowered](LowPowerSupplies::Lowered)
    LplvStop,
}

/// Why [stop] did not stop
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The clock of the RTC would stop too: it needs the LSE or the LSI
    RtcClock,
    /// An interrupt was waiting, or came at that moment: it is served first
    InterruptPending,
    /// A clock did not come back: it runs from the internal oscillator
    Clock(rcc::Error),
}
impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::RtcClock => f.write_str("the clock of the RTC does not run in the Stop mode"),
            Self::InterruptPending => f.write_str("an interrupt is pending"),
            Self::Clock(error) => write!(f, "a clock did not come back: {error}"),
        }
    }
}
impl core::error::Error for Error {}

/// Stops the MCU until an event wakes it, and says how long it was. Nothing else runs meanwhile, the
/// interrupts included: those of the events are served when it returns.
///
/// The peripherals must be idle, and nothing but the core can be using the DDR.
pub fn stop(rtc: &mut Rtc<'_>, mode: StopMode) -> Result<Duration, Error> {
    if !rtc.runs_in_stop() {
        return Err(Error::RtcClock);
    }
    critical_section::with(|_| {
        if gic::any_pending() {
            return Err(Error::InterruptPending);
        }
        // The supplies go down with PWR_ON. The CPU leaves its overdrive before, and comes back to it when they
        // are up again: it wakes on the crystal
        let lowered = mode == StopMode::LplvStop && pmic::supplies_are(LowPowerSupplies::Lowered);
        let overdrive = if lowered {
            rcc::leave_overdrive().map_err(Error::Clock)?
        } else {
            None
        };
        let (start, counter) = (rtc.elapsed_micros(), cpu::counter());
        let clocks = rcc::StoppedClocks::save();

        // Only the RCC wakes the core: when its clocks are back
        let interrupts = gic::disable_all();
        gic::unpend(RCC_WAKEUP);
        MP_CIFR.write(WKUP);
        MP_CIER.set(WKUP);
        gic::enable(RCC_WAKEUP);

        PWRLPDLYCR.write(if lowered { REGULATORS_DELAY } else { 4 });

        PWR_CR1.modify(
            LPDS | LPCFG | LVDS | STOP2,
            match mode {
                StopMode::Stop => 0,
                StopMode::LpStop => LPDS,
                StopMode::LplvStop if lowered => LPDS | LVDS | LPCFG,
                StopMode::LplvStop => LPDS | LVDS,
            },
        );
        PWR_MPUCR.modify(PDDS, CSSF);
        MP_SREQSETR.write(1);
        // SAFETY: the interrupts are masked, and the table is that of this DDR
        unsafe { sleep_without_ddr(true) };
        MP_SREQCLRR.write(1);
        let stopped = PWR_MPUCR.any(STOPF);
        PWR_CR1.clear(LPDS | LVDS | LPCFG);

        MP_CIER.clear(WKUP);
        MP_CIFR.write(WKUP);
        gic::disable(RCC_WAKEUP);
        gic::unpend(RCC_WAKEUP);
        let restored = clocks.restore().and(overdrive.map_or(Ok(()), rcc::Overdrive::restore));
        let slept = rtc.elapsed_micros().saturating_sub(start);
        advance_counter(counter + slept * (rcc::HSE_HZ / 1_000_000) as u64);
        gic::restore(interrupts);
        restored.map_err(Error::Clock)?;
        if stopped {
            Ok(Duration::from_micros(slept))
        } else {
            Err(Error::InterruptPending)
        }
    })
}

/// Turns the MCU off until an alarm or the wake-up of the RTC, or a [WakeupPin]: then it starts as after a reset,
/// and [ResetFlags::standby](crate::rcc::ResetFlags::standby) tells it. Only the RTC and its backup registers
/// stay. It returns only if it could not.
///
/// The regulators go off if the [Pmic](crate::pmic::Pmic) has its supplies [Off](LowPowerSupplies::Off).
pub fn standby() -> Result<Infallible, Error> {
    critical_section::with(|_| {
        if gic::any_pending() {
            return Err(Error::InterruptPending);
        }
        let interrupts = gic::disable_all();
        // At least 10 ms off: the supplies get to zero
        PWR_CR3.modify(0b1_1111 << 17, 10 << 17);
        PWR_WKUPCR.set(0b11_1111);
        PWR_CR1.clear(LPDS | LPCFG | LVDS | STOP2);
        PWR_MPUCR.modify(0, CSSF | PDDS);
        MP_SREQSETR.write(1);
        // SAFETY: as in `stop`. Something woke it if it comes back
        unsafe { sleep_without_ddr(false) };
        MP_SREQCLRR.write(1);
        PWR_MPUCR.clear(PDDS);
        gic::restore(interrupts);
        Err(Error::InterruptPending)
    })
}

/// The edge that wakes the MCU
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum WakeupEdge {
    /// From low to high
    Rising = 0,
    /// From high to low
    Falling = 1,
}

trait SealedWkupPin {
    const NUMBER: u32;
}
/// A pin that can wake the MCU from [standby]
#[allow(private_bounds)]
pub trait WkupPin: Pin + SealedWkupPin {}
macro_rules! wkup_pins {
    ($($pin:ident $number:literal),*) => {$(
        impl SealedWkupPin for peripherals::$pin {
            const NUMBER: u32 = $number;
        }
        impl WkupPin for peripherals::$pin {}
    )*};
}
wkup_pins!(PF8 1, PI3 2, PC13 3, PI1 4, PI2 5, PA3 6);

/// A pin that wakes the MCU from [standby]. Dropped, it does not any more
pub struct WakeupPin<'d> {
    bit: u32,
    _pin: core::marker::PhantomData<&'d mut ()>,
}
impl<'d> WakeupPin<'d> {
    /// Waits for this edge, with this pull resistor
    pub fn new<P: WkupPin>(_pin: Peri<'d, P>, edge: WakeupEdge, pull: Pull) -> Self {
        let n = P::NUMBER - 1;
        let pull_bits = match pull {
            Pull::None => 0,
            Pull::Up => 0b01,
            Pull::Down => 0b10,
        };
        critical_section::with(|_| {
            PWR_MPUWKUPENR.clear(1 << n);
            PWR_WKUPCR.modify(
                1 << (8 + n) | 0b11 << (16 + 2 * n),
                (edge as u32) << (8 + n) | pull_bits << (16 + 2 * n),
            );
            PWR_MPUWKUPENR.set(1 << n);
        });
        // The resistor may move it: that does not count
        cpu::delay_us(100);
        PWR_WKUPCR.set(1 << n);
        Self {
            bit: 1 << n,
            _pin: core::marker::PhantomData,
        }
    }
    /// Whether the edge came since it was created
    pub fn is_triggered(&self) -> bool {
        PWR_WKUPFR.any(self.bit)
    }
}
impl Drop for WakeupPin<'_> {
    fn drop(&mut self) {
        critical_section::with(|_| PWR_MPUWKUPENR.clear(self.bit));
        PWR_WKUPCR.set(self.bit);
    }
}
/// Whether the pin WKUP`n`, 1 to 6, woke the MCU from [standby]: before its [WakeupPin] is created again
pub fn woken_by_pin(n: u8) -> bool {
    (1..=6).contains(&n) && PWR_WKUPFR.any(1 << (n - 1))
}

/// Lets an event of the EXTI that is not of a pin (a "direct" one) wake the MCU
pub(crate) fn wake_by(event: u32) {
    critical_section::with(|_| Reg(EXTI + 0x80 + 0x10 * (event / 32)).set(1 << (event % 32)));
}

/// Moves the system counter, which stood still, forward to `count`. Never back
fn advance_counter(count: u64) {
    if count <= cpu::counter() {
        return;
    }
    let control = Reg(STGENC);
    control.clear(1);
    Reg(STGENC + 0x08).write(count as u32);
    Reg(STGENC + 0x0C).write((count >> 32) as u32);
    control.set(1);
}

//#region "Without the DDR"

/// The end of the SYSRAM, which an application does not use: the code that runs while the DDR sleeps, its
/// steps and, at the top, what it needs to come back
const SCRATCH: u32 = 0x2FFF_F000;
const SCRATCH_STEPS: u32 = SCRATCH + 0x200;
const SCRATCH_TOP: u32 = SCRATCH + 0x1000;

unsafe extern "C" {
    fn _low_power_run(code: u32, steps: u32, top: u32);
    static _low_power_code: u32;
    static _low_power_code_end: u32;
}

core::arch::global_asm!(
    r#"
    .section .text._low_power_run, "ax"
    .arm
    .global _low_power_run
    .type _low_power_run, %function
    @ _low_power_run(code, steps, top): runs the steps with the MMU and the caches off, so that nothing
    @ reaches the DDR: neither a walk of the MMU table, nor a line of the cache, nor a speculative access
_low_power_run:
    push    {{r4-r11, lr}}
    mrs     r3, cpsr
    push    {{r3}}
    cpsid   aif
    mrc     p15, 0, r3, c1, c0, 0
    str     sp, [r2, #-4]
    str     r3, [r2, #-8]
    str     r1, [r2, #-12]
    str     r0, [r2, #-16]
    mov     r12, r2
    bic     r3, r3, #(1 << 2)           @ data cache off first: nothing gets dirty from here
    mcr     p15, 0, r3, c1, c0, 0
    isb
    bl      _dcache_clean_invalidate_all
    mrc     p15, 0, r3, c1, c0, 0
    bic     r3, r3, #(1 << 0)           @ MMU
    bic     r3, r3, #(1 << 12)          @ instruction cache
    bic     r3, r3, #(1 << 11)          @ branch prediction
    mcr     p15, 0, r3, c1, c0, 0
    isb
    mov     r0, #0
    mcr     p15, 0, r0, c8, c7, 0       @ TLBIALL
    mcr     p15, 0, r0, c7, c5, 0       @ ICIALLU
    mcr     p15, 0, r0, c7, c5, 6       @ BPIALL
    dsb
    isb
    ldr     r1, [r12, #-12]
    ldr     r0, [r12, #-16]
    bx      r0

    @ What is copied to the SYSRAM. r1: the steps, of 4 words: what, address, mask and value
    .global _low_power_code
_low_power_code:
1:  ldm     r1!, {{r3, r4, r5, r6}}
    cmp     r3, #1
    blo     9f
    beq     2f
    cmp     r3, #3
    blo     3f
    beq     5f
    dsb                                 @ 4: sleeps
    wfi
    isb
    b       1b
2:  ldr     r7, [r4]                    @ 1: changes the bits of the mask
    bic     r7, r7, r5
    orr     r7, r7, r6
    str     r7, [r4]
    dsb
    b       1b
3:  mov     r8, #(1 << 22)              @ 2: waits for the value of the bits of the mask
4:  ldr     r7, [r4]
    and     r7, r7, r5
    cmp     r7, r6
    beq     1b
    subs    r8, r8, #1
    bne     4b
    movw    r4, #0x0114                 @ the DDR does not answer, and the program is there: a reset
    movt    r4, #0x5000
    mov     r5, #1
    str     r5, [r4]
    dsb
    b       .
5:  isb                                 @ 3: waits some cycles of the system counter
    mrrc    p15, 0, r7, r8, c14
6:  isb
    mrrc    p15, 0, r9, r10, c14
    sub     r9, r9, r7
    cmp     r9, r6
    blo     6b
    b       1b
9:  mov     r0, #0                      @ 0: the end. The DDR is back: so are the MMU and the caches
    mcr     p15, 0, r0, c8, c7, 0
    mcr     p15, 0, r0, c7, c5, 0
    mcr     p15, 0, r0, c7, c5, 6
    dsb
    isb
    ldr     r3, [r12, #-8]
    ldr     sp, [r12, #-4]
    mcr     p15, 0, r3, c1, c0, 0
    isb
    pop     {{r3}}
    msr     cpsr_cxsf, r3
    pop     {{r4-r11, pc}}
    .global _low_power_code_end
_low_power_code_end:
    .size _low_power_run, . - _low_power_run
"#
);

/// Writes the steps of the code of the SYSRAM
struct Steps(u32);
impl Steps {
    fn step(&mut self, what: u32, address: u32, mask: u32, value: u32) {
        for word in [what, address, mask, value] {
            Reg(self.0).write(word);
            self.0 += 4;
        }
    }
    fn modify(&mut self, register: Reg, mask: u32, value: u32) {
        self.step(1, register.0, mask, value);
    }
    fn set(&mut self, register: Reg, bits: u32) {
        self.modify(register, bits, bits);
    }
    fn clear(&mut self, register: Reg, bits: u32) {
        self.modify(register, bits, 0);
    }
    /// Until the bits of the mask have this value
    fn wait(&mut self, register: Reg, mask: u32, value: u32) {
        self.step(2, register.0, mask, value);
    }
    fn delay_us(&mut self, us: u32) {
        self.step(3, 0, 0, us * (rcc::HSE_HZ / 1_000_000));
    }
    fn wait_for_interrupt(&mut self) {
        self.step(4, 0, 0, 0);
    }
    fn end(&mut self) {
        self.step(0, 0, 0, 0);
    }
}

/// Puts the DDR in self-refresh, with its pads held if they have to outlive it, waits for an interrupt and brings the DDR back
///
/// # Safety
/// With the interrupts masked, and nothing but the core on the DDR
unsafe fn sleep_without_ddr(retention: bool) {
    const ITF: Reg = rcc::reg(0x5C0); // DDRITFCR
    const AXIDCGEN: u32 = 1 << 8;
    const GSKPCTRL: u32 = 1 << 24;
    const CLOCKS: u32 = 1 | 1 << 6 | 1 << 9; // of the controller and of the registers
    const STAT: Reg = Reg(DDRCTRL + 0x04);
    const PWRCTL: Reg = Reg(DDRCTRL + 0x30);
    const SELFREF_SW: u32 = 1 << 5;
    const DFIMISC: Reg = Reg(DDRCTRL + 0x1B0);
    const SWCTL: Reg = Reg(DDRCTRL + 0x320);
    const SWSTAT: Reg = Reg(DDRCTRL + 0x324);
    const PSTAT: Reg = Reg(DDRCTRL + 0x3FC);
    const PCTRL_0: Reg = Reg(DDRCTRL + 0x490);
    const PIR: Reg = Reg(DDRPHYC + 0x04);
    const PGSR: Reg = Reg(DDRPHYC + 0x0C);
    const ACDLLCR: Reg = Reg(DDRPHYC + 0x14);
    const ACIOCR: Reg = Reg(DDRPHYC + 0x24);
    const DXCCR: Reg = Reg(DDRPHYC + 0x28);
    const DSGCR: Reg = Reg(DDRPHYC + 0x2C);
    const CKOE: u32 = 1 << 28;
    const ACOE: u32 = 1 << 1;
    const ZQ0CR0: Reg = Reg(DDRPHYC + 0x180);
    const DLLS: [Reg; 3] = [ACDLLCR, Reg(DDRPHYC + 0x1CC), Reg(DDRPHYC + 0x20C)];
    const DLLDIS: u32 = 1 << 31;
    const DLLSRST: u32 = 1 << 30;

    let mut steps = Steps(SCRATCH_STEPS);
    // The sequence of ST's firmware. No more accesses, then self-refresh, and only by the program
    steps.clear(ITF, AXIDCGEN);
    steps.clear(PCTRL_0, 1);
    steps.wait(PSTAT, 1 | 1 << 16, 0);
    steps.set(PWRCTL, SELFREF_SW);
    steps.wait(STAT, 0b111 | 0b11 << 4 | 1 << 12, 3 | 0b10 << 4);
    // The pads off, and what they drive held
    let (address, data, control) = (ACIOCR.read(), DXCCR.read(), DSGCR.read());
    steps.modify(
        ACIOCR,
        0b11 << 3 | 0b111 << 8 | 0b111 << 11 | 0b1111 << 18,
        0b11 << 3 | 1 << 8 | 1 << 11 | 1 << 18,
    );
    steps.clear(ACIOCR, ACOE);
    steps.set(DXCCR, 0b11 << 2);
    steps.set(DSGCR, 1 << 16 | 1 << 20 | 1 << 24);
    steps.set(ZQ0CR0, 1 << 31);
    steps.clear(DSGCR, CKOE);
    steps.delay_us(10);
    // It outlives the Standby mode, where the DDR has no supply
    if retention {
        steps.set(PWR_CR3, DDRRETEN);
    }
    // The DLLs off, with the clock of the controller out of them meanwhile
    steps.set(ITF, GSKPCTRL);
    for dll in DLLS {
        steps.set(dll, DLLDIS);
    }
    steps.clear(ITF, GSKPCTRL);
    steps.clear(ITF, CLOCKS);

    steps.wait_for_interrupt();

    steps.set(ITF, CLOCKS);
    steps.clear(SWCTL, 1);
    steps.clear(DFIMISC, 1);
    steps.set(SWCTL, 1);
    steps.wait(SWSTAT, 1, 1);
    steps.set(ITF, GSKPCTRL);
    for dll in DLLS {
        steps.clear(dll, DLLDIS);
    }
    steps.delay_us(50);
    steps.clear(ITF, GSKPCTRL);
    steps.clear(ACDLLCR, DLLSRST);
    steps.delay_us(10);
    steps.set(ACDLLCR, DLLSRST);
    // Reset and lock of the DLLs, and reset of the ITMs. The training is kept
    steps.modify(PIR, !0, 1 | 1 << 1 | 1 << 2 | 1 << 4);
    steps.delay_us(1);
    steps.wait(PGSR, 1, 1);
    steps.clear(SWCTL, 1);
    steps.set(DFIMISC, 1);
    steps.set(SWCTL, 1);
    steps.wait(SWSTAT, 1, 1);
    // The pads back
    steps.clear(PWR_CR3, DDRRETEN);
    steps.clear(ZQ0CR0, 1 << 31);
    steps.modify(ACIOCR, !0, address);
    steps.modify(DXCCR, !0, data);
    steps.modify(DSGCR, !0, control & !CKOE);
    steps.modify(DSGCR, !0, control);
    steps.clear(PWRCTL, SELFREF_SW);
    steps.wait(STAT, 0b111 | 0b11 << 4, 1);
    steps.set(PCTRL_0, 1);
    steps.set(ITF, AXIDCGEN);
    steps.end();

    // SAFETY: symbols of the code above, which does not depend on where it is. Its copy is written back to
    // the memory, with the rest of the cache, before it runs
    unsafe {
        let code = &raw const _low_power_code;
        for i in 0..(&raw const _low_power_code_end).offset_from_unsigned(code) {
            Reg(SCRATCH + 4 * i as u32).write(code.add(i).read_volatile());
        }
        _low_power_run(SCRATCH, SCRATCH_STEPS, SCRATCH_TOP);
    }
}

//#endregion
