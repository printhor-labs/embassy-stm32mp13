//! The independent watchdogs, IWDG1 and IWDG2: on their own oscillator (LSI, 32 kHz nominal), they reset the
//! MPU unless they are fed
use core::future::poll_fn;
use core::marker::PhantomData;
use core::task::Poll;

use embassy_hal_internal::{Peri, PeripheralType};
use embassy_sync::waitqueue::AtomicWaker;

use crate::interrupt::typelevel::{self, Binding, Interrupt as _};
use crate::reg::Reg;
use crate::{map, rcc};

const KR: u32 = 0x00;
const PR: u32 = 0x04;
const RLR: u32 = 0x08;
const SR: u32 = 0x0C;
const WINR: u32 = 0x10;
const EWCR: u32 = 0x14;

const EWIC: u32 = 1 << 14;
const EWIE: u32 = 1 << 15;
const EWIF: u32 = 1 << 14;

trait SealedInstance {
    const BASE: u32;
    const CLOCK: (u32, u32);
    fn waker() -> &'static AtomicWaker;
    fn reg(offset: u32) -> Reg {
        Reg(Self::BASE + offset)
    }
}
/// An independent watchdog
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static {
    /// Its interrupt
    type Interrupt: typelevel::Interrupt;
}
macro_rules! watchdogs {
    ($($name:ident $clock:expr;)*) => {$(
        impl SealedInstance for crate::peripherals::$name {
            const BASE: u32 = map::$name;
            const CLOCK: (u32, u32) = $clock;
            fn waker() -> &'static AtomicWaker {
                static WAKER: AtomicWaker = AtomicWaker::new();
                &WAKER
            }
        }
        impl Instance for crate::peripherals::$name {
            type Interrupt = typelevel::$name;
        }
    )*};
}
watchdogs! {
    IWDG1 (rcc::APB5, 1 << 15);
    IWDG2 (rcc::APB4, 1 << 15);
}

/// The handler of the early interrupt
pub struct InterruptHandler<T: Instance>(PhantomData<T>);
impl<T: Instance> typelevel::Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        // The task clears its flag: until then, no more
        T::Interrupt::disable();
        T::waker().wake();
    }
}

/// The LSI ticks of a time, as [IndependentWatchdog] counts them
fn ticks(us: u32) -> u32 {
    (us as u64 * (rcc::LSI_HZ / 1000) as u64 / 1000) as u32
}

/// An independent watchdog
pub struct IndependentWatchdog<'d, T: Instance> {
    _peri: Peri<'d, T>,
    prescaler: u32,
    reload: u32,
    window: u32,
}

impl<'d, T: Instance> IndependentWatchdog<'d, T> {
    /// `timeout_us`: up to 131 s, which is also what a longer one gets. It does not run until [Self::unleash]
    pub fn new(peri: Peri<'d, T>, timeout_us: u32) -> Self {
        // The smallest prescaler (4 to 1024) that fits the ticks in 12 bits
        let ticks = ticks(timeout_us);
        let prescaler = (0..8).find(|p| ticks >> (p + 2) <= 4095).unwrap_or(8);
        Self {
            _peri: peri,
            prescaler,
            reload: (ticks >> (prescaler + 2)).clamp(1, 4095),
            window: 0xFFF,
        }
    }

    /// It also resets the MPU when it is fed too early: before `closed_us` after the last time. Before
    /// [Self::unleash]
    pub fn set_window(&mut self, closed_us: u32) {
        self.window = self.reload.saturating_sub(ticks(closed_us) >> (self.prescaler + 2));
    }

    /// Starts it. It cannot be stopped
    pub fn unleash(&mut self) {
        critical_section::with(|_| rcc::enable(T::CLOCK.0, T::CLOCK.1));
        T::reg(KR).write(0xCCCC);
        T::reg(KR).write(0x5555);
        T::reg(PR).write(self.prescaler);
        T::reg(RLR).write(self.reload);
        Self::settle();
        if self.window < self.reload {
            // It reloads the counter too: feeding it now would be too early
            T::reg(WINR).write(self.window);
            Self::settle();
        } else {
            self.pet();
        }
    }
    /// The values cross to the LSI domain in 6 of its cycles. A bounded wait
    fn settle() {
        for _ in 0..1000 {
            if !T::reg(SR).any(0b1111) {
                break;
            }
            crate::cpu::delay_us(1);
        }
    }

    /// Feeds it
    pub fn pet(&mut self) {
        T::reg(KR).write(0xAAAA);
    }

    /// Waits until `before_us` before it resets the MPU, a last chance to save something. Once started.
    /// This call feeds the watchdog: any write to the register of the interrupt does
    pub async fn wait_early_wakeup(&mut self, _irq: impl Binding<T::Interrupt, InterruptHandler<T>>, before_us: u32) {
        let position = (ticks(before_us) >> (self.prescaler + 2)).clamp(2, 4095);
        T::reg(KR).write(0x5555);
        T::reg(EWCR).write(EWIE | EWIC | position);
        Self::settle();
        poll_fn(|cx| {
            T::waker().register(cx.waker());
            // The flag stays: to clear it would feed the watchdog
            if T::reg(SR).any(EWIF) {
                return Poll::Ready(());
            }
            // SAFETY: its handler is bound
            unsafe { T::Interrupt::enable() };
            Poll::Pending
        })
        .await
    }
}
