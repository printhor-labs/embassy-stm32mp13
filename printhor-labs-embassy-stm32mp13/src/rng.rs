//! The random number generator
use core::future::poll_fn;
use core::marker::PhantomData;
use core::task::Poll;

use embassy_hal_internal::{Peri, PeripheralType};
use embassy_sync::waitqueue::AtomicWaker;

use crate::interrupt::typelevel::{self, Binding, Interrupt as _};
use crate::mode::block_on;
use crate::reg::Reg;
use crate::{cpu, map, rcc};

const CR: u32 = 0x00;
const SR: u32 = 0x04;
const DR: u32 = 0x08;
const HTCR: u32 = 0x10;

const RNGEN: u32 = 1 << 2;
const IE: u32 = 1 << 3;
const CONDRST: u32 = 1 << 30;
const DRDY: u32 = 1;
const CECS: u32 = 1 << 1;
const SECS: u32 = 1 << 2;
const CEIS: u32 = 1 << 5;
const SEIS: u32 = 1 << 6;

static WAKER: AtomicWaker = AtomicWaker::new();

/// Why there are no random numbers
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// Its clock is too slow, or does not run
    Clock,
    /// The source of noise failed its tests, again after a restart
    Seed,
}
impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Clock => "the clock of the generator is too slow",
            Self::Seed => "the source of noise failed its tests",
        })
    }
}
impl core::error::Error for Error {}

trait SealedInstance {
    const BASE: u32;
    const CLOCK: u32;
    fn reg(offset: u32) -> Reg {
        Reg(Self::BASE + offset)
    }
}
/// A random number generator
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static {
    /// Its interrupt
    type Interrupt: typelevel::Interrupt;
}
impl SealedInstance for crate::peripherals::RNG1 {
    const BASE: u32 = map::RNG1;
    const CLOCK: u32 = 1 << 6;
}
impl Instance for crate::peripherals::RNG1 {
    type Interrupt = typelevel::RNG1;
}

/// The handler of the generator
pub struct InterruptHandler<T: Instance>(PhantomData<T>);
impl<T: Instance> typelevel::Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        T::reg(CR).clear(IE);
        T::reg(CR).read();
        WAKER.wake();
    }
}

/// The random number generator, with the configuration C of the reference manual (its table 272)
pub struct Rng<'d, T: Instance> {
    _peri: Peri<'d, T>,
}

impl<'d, T: Instance> Rng<'d, T> {
    /// Starts it, on the clock of [ClockMux::rng](crate::rcc::mux::ClockMux::rng)
    pub fn new(peri: Peri<'d, T>, _irq: impl Binding<T::Interrupt, InterruptHandler<T>> + 'd) -> Result<Self, Error> {
        let clock = rcc::mux::rng();
        if clock == 0 {
            return Err(Error::Clock);
        }
        critical_section::with(|_| {
            rcc::enable(rcc::AHB5, T::CLOCK);
            rcc::reset(rcc::AHB5_RST, T::CLOCK);
        });
        // The noise is sampled at 48 MHz at most
        let divider = (0..16u32).find(|d| clock >> d <= 48_000_000).unwrap_or(15);
        let config = 0x0F << 20 | divider << 16 | 0xD << 8;
        T::reg(CR).write(config | CONDRST);
        T::reg(HTCR).write(0xAAC7);
        T::reg(CR).write(config);
        let start = cpu::counter();
        while T::reg(CR).any(CONDRST) {
            if cpu::counter() - start > (rcc::HSE_HZ / 1000) as u64 {
                critical_section::with(|_| rcc::disable(rcc::AHB5, T::CLOCK));
                return Err(Error::Clock);
            }
        }
        T::reg(CR).write(config | RNGEN);
        // SAFETY: its handler is bound
        unsafe { T::Interrupt::enable() };
        Ok(Self { _peri: peri })
    }

    /// A word, when there is one
    async fn word(&mut self) -> Result<u32, Error> {
        let mut failures = 0;
        poll_fn(|cx| {
            WAKER.register(cx.waker());
            let status = T::reg(SR).read();
            if status & CECS != 0 {
                T::reg(SR).clear(CEIS);
                return Poll::Ready(Err(Error::Clock));
            }
            if status & (SECS | SEIS) != 0 {
                // It restarts by itself, once the flag is cleared
                failures += 1;
                if failures > 8 {
                    return Poll::Ready(Err(Error::Seed));
                }
                T::reg(SR).clear(SEIS);
            } else if status & DRDY != 0 {
                let word = T::reg(DR).read();
                // Zero: the error came between both reads
                if word != 0 {
                    return Poll::Ready(Ok(word));
                }
                cx.waker().wake_by_ref();
            }
            T::reg(CR).set(IE);
            Poll::Pending
        })
        .await
    }

    /// Fills a buffer with random bytes
    pub async fn async_fill_bytes(&mut self, dest: &mut [u8]) -> Result<(), Error> {
        for chunk in dest.chunks_mut(4) {
            let word = self.word().await?.to_ne_bytes();
            chunk.copy_from_slice(&word[..chunk.len()]);
        }
        Ok(())
    }
    /// As [Self::async_fill_bytes], without the executor
    pub fn blocking_fill_bytes(&mut self, dest: &mut [u8]) -> Result<(), Error> {
        block_on(self.async_fill_bytes(dest))
    }
}

impl<T: Instance> Drop for Rng<'_, T> {
    fn drop(&mut self) {
        T::Interrupt::disable();
        T::reg(CR).clear(RNGEN | IE);
        critical_section::with(|_| rcc::disable(rcc::AHB5, T::CLOCK));
    }
}

impl<T: Instance> rand_core_06::RngCore for Rng<'_, T> {
    fn next_u32(&mut self) -> u32 {
        rand_core_06::impls::next_u32_via_fill(self)
    }
    fn next_u64(&mut self) -> u64 {
        rand_core_06::impls::next_u64_via_fill(self)
    }
    /// Panics if the generator fails: `try_fill_bytes` does not
    fn fill_bytes(&mut self, dest: &mut [u8]) {
        if let Err(error) = self.blocking_fill_bytes(dest) {
            // UNAVOIDABLE-PANIC: the trait has no error here, and numbers that are not random are worse
            panic!("RNG: {error}")
        }
    }
    fn try_fill_bytes(&mut self, dest: &mut [u8]) -> Result<(), rand_core_06::Error> {
        self.blocking_fill_bytes(dest).map_err(|error| {
            let code = rand_core_06::Error::CUSTOM_START + error as u32;
            // CUSTOM_START is not zero
            core::num::NonZeroU32::new(code)
                .unwrap_or(core::num::NonZeroU32::MIN)
                .into()
        })
    }
}
impl<T: Instance> rand_core_06::CryptoRng for Rng<'_, T> {}

impl<T: Instance> rand_core_09::TryRngCore for Rng<'_, T> {
    type Error = Error;
    fn try_next_u32(&mut self) -> Result<u32, Error> {
        block_on(self.word())
    }
    fn try_next_u64(&mut self) -> Result<u64, Error> {
        Ok((self.try_next_u32()? as u64) << 32 | self.try_next_u32()? as u64)
    }
    fn try_fill_bytes(&mut self, dest: &mut [u8]) -> Result<(), Error> {
        self.blocking_fill_bytes(dest)
    }
}
impl<T: Instance> rand_core_09::TryCryptoRng for Rng<'_, T> {}
