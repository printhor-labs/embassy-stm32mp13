//! The executors of embassy: the main one, and others of a higher priority, each run by an interrupt.
//!
//! The Cortex-A platform of embassy-executor has only the first (and no way to add the other: its
//! `__pender` is fixed), so both are here: `embassy-executor` goes without its platform, and the main
//! function says which executor runs it:
//! `#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]`
use core::cell::UnsafeCell;
use core::marker::PhantomData;
use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicBool, Ordering};

use embassy_executor::{SendSpawner, Spawner, raw};

use crate::interrupt::{Interrupt, InterruptExt, Priority};

/// The context of the main executor: any other is the number of an interrupt
const THREAD: usize = usize::MAX;

#[unsafe(export_name = "__pender")]
fn pender(context: *mut ()) {
    let context = context as usize;
    if context == THREAD {
        // SAFETY: the event wakes the WFE of [Executor::run]
        unsafe { core::arch::asm!("dsb", "sev", options(nostack, preserves_flags)) }
    } else {
        crate::gic::pend(context as u16);
    }
}

/// The main executor: out of the interrupts, asleep (`WFE`) without work
pub struct Executor {
    inner: raw::Executor,
    not_send: PhantomData<*mut ()>,
}
impl Executor {
    /// One of the program: it lives for ever, in a static
    #[allow(clippy::new_without_default)]
    pub fn new() -> Self {
        Self {
            inner: raw::Executor::new(THREAD as *mut ()),
            not_send: PhantomData,
        }
    }
    /// Spawns the first tasks (`init`) and runs, for ever
    pub fn run(&'static mut self, init: impl FnOnce(Spawner)) -> ! {
        init(self.inner.spawner());
        loop {
            // SAFETY: the only poll of this executor, never from itself
            unsafe {
                self.inner.poll();
                core::arch::asm!("wfe", options(nostack, preserves_flags));
            }
        }
    }
}

/// An executor run by a software interrupt (`SGI0`...`SGI15`): its tasks preempt those of the main one
/// and are preempted by the interrupts of a higher priority. On the stack of what it interrupts
pub struct InterruptExecutor {
    started: AtomicBool,
    executor: UnsafeCell<MaybeUninit<raw::Executor>>,
}
// SAFETY: written once, by `start`, before its interrupt can use it
unsafe impl Sync for InterruptExecutor {}
unsafe impl Send for InterruptExecutor {}
impl InterruptExecutor {
    /// Not started
    #[allow(clippy::new_without_default)]
    pub const fn new() -> Self {
        Self {
            started: AtomicBool::new(false),
            executor: UnsafeCell::new(MaybeUninit::uninit()),
        }
    }

    /// Starts it on `irq`, with the first tasks (`init`, before it polls any). `None`: it is already
    /// running
    pub fn start_with(
        &'static self,
        irq: Interrupt,
        priority: Priority,
        init: impl FnOnce(Spawner),
    ) -> Option<SendSpawner> {
        if self.started.swap(true, Ordering::AcqRel) {
            return None;
        }
        // SAFETY: only here, once, with its interrupt disabled
        let executor: &'static raw::Executor = unsafe {
            (*self.executor.get()).write(raw::Executor::new(irq.number() as usize as *mut ()));
            (*self.executor.get()).assume_init_ref()
        };
        irq.disable();
        irq.set_priority(priority);
        let spawner = executor.spawner();
        init(spawner);
        // SAFETY: the executor is ready
        unsafe { irq.enable() };
        irq.pend();
        Some(spawner.make_send())
    }

    /// Polls its tasks
    ///
    /// # Safety
    /// Only from the handler of the interrupt it was started on
    pub unsafe fn on_interrupt(&'static self) {
        // SAFETY: the interrupt is enabled once the executor is written
        unsafe { (*self.executor.get()).assume_init_ref().poll() }
    }
}
