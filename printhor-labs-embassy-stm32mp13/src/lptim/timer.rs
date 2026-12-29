//! A periodic event of a low power timer
use core::future::poll_fn;
use core::marker::PhantomData;
use core::task::Poll;

use embassy_hal_internal::Peri;

use super::{ARR, ARROK, CFGR, CNTSTRT, CR, ConfigError, ENABLE, ICR, IER, ISR, Instance, period};
use crate::interrupt::typelevel::{Binding, Handler, Interrupt as _};
use crate::time::Hertz;

const ARRM: u32 = 1 << 1;

/// The handler of a low power timer
pub struct InterruptHandler<T: Instance>(PhantomData<T>);
impl<T: Instance> Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        // The task clears its flag: until then, no more
        T::Interrupt::disable();
        T::waker().wake();
    }
}

/// A timer with a periodic event
pub struct Timer<'d, T: Instance> {
    _peri: Peri<'d, T>,
    frequency: Hertz,
}
impl<'d, T: Instance> Timer<'d, T> {
    /// It runs from now on. `frequency`: the closest the timer has
    pub fn new(
        peri: Peri<'d, T>,
        _irq: impl Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        frequency: Hertz,
    ) -> Result<Self, ConfigError> {
        let clock = T::kernel();
        if clock == 0 {
            return Err(ConfigError::Clock);
        }
        let (prescaler, cycles) = period(clock, frequency)?;
        T::start()?;
        T::reg(CFGR).write(prescaler << 9);
        T::reg(IER).write(ARRM);
        T::reg(CR).write(ENABLE);
        T::load(ARR, ARROK, cycles - 1);
        T::reg(ICR).write(ARRM);
        T::reg(CR).write(ENABLE | CNTSTRT);
        Ok(Self {
            _peri: peri,
            frequency: Hertz((clock >> prescaler) / cycles),
        })
    }
    /// The frequency it has
    pub fn frequency(&self) -> Hertz {
        self.frequency
    }
    /// Waits for the end of a period: that of now, or one that went by since the last time
    pub async fn wait(&mut self) {
        poll_fn(|cx| {
            T::waker().register(cx.waker());
            if T::reg(ISR).any(ARRM) {
                T::reg(ICR).write(ARRM);
                T::reg(ISR).read();
                T::Interrupt::unpend();
                return Poll::Ready(());
            }
            // SAFETY: its handler is bound
            unsafe { T::Interrupt::enable() };
            Poll::Pending
        })
        .await
    }
}
impl<T: Instance> Drop for Timer<'_, T> {
    fn drop(&mut self) {
        T::Interrupt::disable();
        T::stop();
    }
}
