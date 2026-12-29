//! What the self-tests share: the pins seen and moved by the program, without wires. The pull resistors move an input
//! (in some 2 us), also of a peripheral, and the level of a pin can be read whoever drives it
#![allow(dead_code)]
use core::future::poll_fn;
use core::pin::Pin;
use core::task::Poll;
use embassy_time::{Duration, Instant};

#[macro_export]
macro_rules! check {
    ($ok:expr, $($arg:tt)*) => {
        log::info!("{} {}", if $ok { "ok  " } else { "FAIL" }, format_args!($($arg)*))
    };
}

/// A pin: its port (0 is A), and its number
#[derive(Clone, Copy)]
pub struct Pad(pub u32, pub u32);
impl Pad {
    /// The level, whatever drives it
    #[inline(always)]
    pub fn level(self) -> bool {
        // SAFETY: the input register of a clocked port
        unsafe { core::ptr::read_volatile((0x5000_2010 + 0x1000 * self.0) as *const u32) >> self.1 & 1 != 0 }
    }
    /// Moves it by its pull resistor
    #[inline(always)]
    pub fn pull(self, high: bool) {
        let register = (0x5000_200C + 0x1000 * self.0) as *mut u32;
        critical_section::with(|_| {
            // SAFETY: the register of the pull resistors of a clocked port, with no other access meanwhile
            unsafe {
                let value = register.read_volatile() & !(0b11 << (2 * self.1));
                register.write_volatile(value | if high { 0b01 } else { 0b10 } << (2 * self.1));
            }
        })
    }
    /// Waits for a level: whether it came in 200 us
    #[inline(always)]
    pub fn wait(self, high: bool) -> bool {
        let start = Instant::now();
        while self.level() != high {
            if start.elapsed() > Duration::from_micros(200) {
                return false;
            }
        }
        true
    }
}
pub fn delay_us(us: u64) {
    until(Instant::now() + Duration::from_micros(us));
}
pub fn until(end: Instant) {
    while Instant::now() < end {}
}
/// Something to send, different in each place
pub fn pattern(i: usize) -> u32 {
    (i as u32 + 1).wrapping_mul(0x9E37_79B9)
}
/// Starts a future: the program plays the other side before it goes on. With the waker of the task, the only one that the
/// timers take
pub async fn first_poll<F: Future>(mut future: Pin<&mut F>) -> Poll<F::Output> {
    poll_fn(|cx| Poll::Ready(future.as_mut().poll(cx))).await
}
