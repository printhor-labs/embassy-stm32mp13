//! The time driver of embassy-time: the physical timer of the Cortex-A7 (secure) on the system
//! counter (STGEN), a 64-bit counter that never overflows. No peripheral timer is taken
use core::cell::{Cell, RefCell};
use core::task::Waker;

use critical_section::{CriticalSection, Mutex};
use embassy_time_driver::{Driver, TICK_HZ};
use embassy_time_queue_utils::Queue;

use crate::cpu;
use crate::interrupt::{Interrupt, InterruptExt, Priority};

struct TimeDriver {
    queue: Mutex<RefCell<Queue>>,
    /// The counter ticks of an embassy tick (the counter runs at a multiple of it)
    divider: Mutex<Cell<u32>>,
}

embassy_time_driver::time_driver_impl!(static DRIVER: TimeDriver = TimeDriver {
    queue: Mutex::new(RefCell::new(Queue::new())),
    divider: Mutex::new(Cell::new(1)),
});

impl TimeDriver {
    fn divider(&self) -> u32 {
        // SAFETY: written once, at the init, before anything asks for the time
        self.divider.borrow(unsafe { CriticalSection::new() }).get()
    }

    /// Sets the timer to `at` (embassy ticks). Already past, it fires at once: the compare is a
    /// "not before", not an equality
    fn set_alarm(&self, at: u64) {
        cpu::set_cntp_cval(at.saturating_mul(self.divider() as u64));
        // SAFETY: only this driver uses this timer
        unsafe { cpu::set_cntp_ctl(if at == u64::MAX { 0 } else { 1 }) };
        cpu::isb();
    }

    fn on_interrupt(&self) {
        critical_section::with(|cs| {
            let mut queue = self.queue.borrow(cs).borrow_mut();
            let next = queue.next_expiration(self.now());
            self.set_alarm(next);
        })
    }
}

impl Driver for TimeDriver {
    #[inline]
    fn now(&self) -> u64 {
        let count = cpu::counter();
        match self.divider() {
            24 => count / 24, // the usual one: a constant, no division routine
            divider => count / divider as u64,
        }
    }

    fn schedule_wake(&self, at: u64, waker: &Waker) {
        critical_section::with(|cs| {
            let mut queue = self.queue.borrow(cs).borrow_mut();
            if queue.schedule_wake(at, waker) {
                let next = queue.next_expiration(self.now());
                self.set_alarm(next);
            }
        })
    }
}

#[allow(non_snake_case)]
#[unsafe(no_mangle)]
extern "C" fn SECURE_PHYS_TIMER() {
    DRIVER.on_interrupt()
}

pub(crate) fn init(priority: Priority) {
    critical_section::with(|cs| DRIVER.divider.borrow(cs).set((cpu::cntfrq() / TICK_HZ as u32).max(1)));
    Interrupt::SECURE_PHYS_TIMER.set_priority(priority);
    // SAFETY: the driver is ready
    unsafe { Interrupt::SECURE_PHYS_TIMER.enable() };
}
