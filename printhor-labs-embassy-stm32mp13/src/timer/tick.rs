//! A periodic interrupt: what the SysTick is to a Cortex-M
use core::marker::PhantomData;

use embassy_hal_internal::Peri;

use super::{ARR, CNT, CR1, DIER, EGR, InterruptInstance, MasterInstance, MasterMode, PSC, SR};
use crate::interrupt::Priority;
use crate::interrupt::typelevel::Interrupt as _;
use crate::time::Hertz;

/// A timer that interrupts at every period. A handle without state: every copy is the same timer
pub struct TickTimer<T: InterruptInstance>(PhantomData<T>);
impl<T: InterruptInstance> Clone for TickTimer<T> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<T: InterruptInstance> Copy for TickTimer<T> {}

impl<T: InterruptInstance> TickTimer<T> {
    /// Stopped, with a period of `cycles` of its clock. The interrupt (its symbol is the name of the
    /// timer, `TIM1_UP` and `TIM8_UP` for those two) has to call [Self::clear]
    pub fn new(_peri: Peri<'static, T>, cycles: u32, priority: Priority) -> Self {
        T::start();
        T::regs(CR1).write(1 << 7 | 1 << 2); // ARR preloaded, only the overflow interrupts
        let timer = Self(PhantomData);
        timer.set_period(cycles);
        T::regs(EGR).write(1);
        T::regs(SR).write(0);
        T::regs(DIER).write(1);
        T::Interrupt::set_priority(priority);
        timer
    }
    /// The timer already set up, from its interrupt
    ///
    /// # Safety
    /// [Self::new] must have been called
    pub const unsafe fn steal() -> Self {
        Self(PhantomData)
    }
    /// The clock of the timer
    pub fn clock(self) -> Hertz {
        Hertz(T::frequency())
    }
    /// Of the next periods
    #[inline]
    pub fn set_period(self, cycles: u32) {
        T::set_period(cycles);
    }
    /// The period, in cycles of the clock of the timer
    #[inline(always)]
    pub fn period(self) -> u32 {
        (T::regs(ARR).read() + 1) * (T::regs(PSC).read() + 1)
    }
    /// The cycles since the last tick
    #[inline(always)]
    pub fn elapsed(self) -> u32 {
        T::regs(CNT).read() * (T::regs(PSC).read() + 1)
    }
    /// Starts, from the beginning of a period
    #[inline]
    pub fn resume(self) {
        T::regs(CNT).write(0);
        T::regs(SR).write(0);
        T::Interrupt::unpend();
        // SAFETY: the symbol of the interrupt is the handler
        unsafe { T::Interrupt::enable() };
        critical_section::with(|_| T::regs(CR1).set(1));
    }
    /// Stops, and its interrupt with it
    #[inline]
    pub fn pause(self) {
        critical_section::with(|_| T::regs(CR1).clear(1));
        T::Interrupt::disable();
    }
    /// Acknowledges the interrupt: the first thing its handler does
    #[inline(always)]
    pub fn clear(self) {
        T::regs(SR).write(0);
        // The write reaches the timer before the handler ends: it would run again otherwise
        T::regs(SR).read();
    }
}
impl<T: MasterInstance + InterruptInstance> TickTimer<T> {
    /// What it sends to the other timers and to the ADC (`TRGO`)
    pub fn set_master_mode(self, mode: MasterMode) {
        T::set_master_mode(mode)
    }
}
