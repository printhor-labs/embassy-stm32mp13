//! The interrupt controller (GIC-400) and the dispatch of the interrupts. The program runs in the
//! secure world: every interrupt is of the group 0, delivered as an IRQ

use crate::cpu;
use crate::map::{GICC, GICD};
use crate::reg::Reg;

const ICENABLER: u32 = GICD + 0x180;
const ISENABLER: u32 = GICD + 0x100;
const ISPENDR: u32 = GICD + 0x200;
const ICPENDR: u32 = GICD + 0x280;
const ICACTIVER: u32 = GICD + 0x380;
const LINES: u32 = 192;

/// # Safety
/// At the start-up, with the interrupts masked
pub(crate) unsafe fn init() {
    Reg(GICD).write(0);
    for i in 0..LINES / 32 {
        Reg(ICENABLER + 4 * i).write(!0);
        Reg(ICPENDR + 4 * i).write(!0);
        Reg(ICACTIVER + 4 * i).write(!0);
        Reg(GICD + 0x080 + 4 * i).write(0); // group 0
    }
    for i in 0..LINES / 4 {
        Reg(GICD + 0x400 + 4 * i).write(0xF0F0_F0F0); // the lowest priority
        if i >= 8 {
            Reg(GICD + 0x800 + 4 * i).write(0x0101_0101); // to this core
        }
    }
    Reg(GICC + 0x4).write(0xFF); // every priority goes through
    Reg(GICC + 0x8).write(0); // every priority level preempts
    Reg(GICC).write(1);
    Reg(GICD).write(1);
    cpu::dsb();
}

pub(crate) fn enable(irq: u16) {
    cpu::dmb();
    Reg(ISENABLER + 4 * (irq as u32 / 32)).write(1 << (irq % 32));
}
pub(crate) fn disable(irq: u16) {
    Reg(ICENABLER + 4 * (irq as u32 / 32)).write(1 << (irq % 32));
    cpu::dsb();
    cpu::isb();
}
pub(crate) fn is_enabled(irq: u16) -> bool {
    Reg(ISENABLER + 4 * (irq as u32 / 32)).any(1 << (irq % 32))
}
pub(crate) fn pend(irq: u16) {
    if irq < 16 {
        Reg(GICD + 0xF00).write((0b10 << 24) | irq as u32); // a software interrupt, to this core
    } else {
        Reg(ISPENDR + 4 * (irq as u32 / 32)).write(1 << (irq % 32));
    }
}
pub(crate) fn unpend(irq: u16) {
    Reg(ICPENDR + 4 * (irq as u32 / 32)).write(1 << (irq % 32));
}
pub(crate) fn is_pending(irq: u16) -> bool {
    Reg(ISPENDR + 4 * (irq as u32 / 32)).any(1 << (irq % 32))
}
/// Whether an enabled interrupt is waiting
#[cfg(feature = "rt")]
pub(crate) fn any_pending() -> bool {
    (0..LINES / 32).any(|i| Reg(ISPENDR + 4 * i).any(Reg(ISENABLER + 4 * i).read()))
}
/// Disables all of them, and says which were enabled
#[cfg(feature = "rt")]
pub(crate) fn disable_all() -> [u32; (LINES / 32) as usize] {
    let enabled = core::array::from_fn(|i| Reg(ISENABLER + 4 * i as u32).read());
    for i in 0..LINES / 32 {
        Reg(ICENABLER + 4 * i).write(!0);
    }
    cpu::dsb();
    enabled
}
/// Enables those that [disable_all] disabled
#[cfg(feature = "rt")]
pub(crate) fn restore(enabled: [u32; (LINES / 32) as usize]) {
    cpu::dmb();
    for (i, bits) in enabled.into_iter().enumerate() {
        Reg(ISENABLER + 4 * i as u32).write(bits);
    }
}
fn priority_register(irq: u16) -> *mut u8 {
    (GICD + 0x400 + irq as u32) as *mut u8
}
pub(crate) fn set_priority(irq: u16, priority: u8) {
    // SAFETY: the priority of an interrupt, a byte wide register
    unsafe { priority_register(irq).write_volatile(priority) }
}
pub(crate) fn priority(irq: u16) -> u8 {
    // SAFETY: as in `set_priority`
    unsafe { priority_register(irq).read_volatile() }
}

/// Serves the interrupts pending. While a handler runs, only those of a higher priority interrupt it
#[unsafe(no_mangle)]
extern "C" fn _mp13_irq() {
    loop {
        let ack = Reg(GICC + 0xC).read();
        let irq = (ack & 0x3FF) as usize;
        if irq >= 1020 {
            return; // none (left)
        }
        cpu::dsb();
        if let Some(handler) = crate::interrupt::HANDLERS.get(irq) {
            // SAFETY: the context is saved (see rt.rs), and the handlers are those of the vector table
            unsafe {
                cpu::enable_interrupts();
                handler();
            }
            cpu::disable_interrupts();
        }
        cpu::dsb();
        Reg(GICC + 0x10).write(ack);
    }
}
