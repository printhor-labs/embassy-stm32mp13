//! A timer whose periods the DMA loads: at each update a burst writes `ARR`, `RCR` and `CCR1` to `CCR4`
//! of the period after the next, and the compares 2 to 4 are requests of the DMA too (to write ports).
//! The compare 1 interrupts
use core::marker::PhantomData;

use embassy_hal_internal::Peri;

use super::{ARR, CCMR1, CCR1, CNT, CR1, CR2, DIER, EGR, Instance, RCR, SR};
use crate::dma::{Channel as DmaChannel, Priority as DmaPriority, Request, RingPlayer};
use crate::interrupt::Priority;
use crate::interrupt::typelevel::{self, Interrupt as _};
use crate::peripherals;
use crate::time::Hertz;

const DCR: u32 = 0x48;
const DMAR: u32 = 0x4C;

/// The registers of a burst: `ARR`, `RCR`, `CCR1`, `CCR2`, `CCR3`, `CCR4`
pub const BURST: usize = 6;
/// The update and the compares 2 to 4 as requests of the DMA (`DIER`)
const REQUESTS: u32 = 1 << 8 | 0b111 << 10;
const CC1: u32 = 1 << 1;

/// The timers with a repetition counter and an interrupt of their compares
#[allow(private_bounds)]
pub trait BurstInstance: Instance {
    /// The interrupt of the compares
    type CompareInterrupt: typelevel::Interrupt;
    /// The requests of the update and of the compares 2 to 4
    #[doc(hidden)]
    const UPDATE: Request;
    #[doc(hidden)]
    const COMPARES: [Request; 3];
}
impl BurstInstance for peripherals::TIM8 {
    type CompareInterrupt = typelevel::TIM8_CC;
    const UPDATE: Request = 51;
    const COMPARES: [Request; 3] = [48, 49, 50];
}

/// A handle without state: every copy is the same timer
pub struct BurstTimer<T: BurstInstance>(PhantomData<T>);

impl<T: BurstInstance> BurstTimer<T> {
    /// Stopped. The interrupt of the compares (its symbol: the name of the timer and `_CC`) calls
    /// [Self::take_event]
    pub fn new(_peri: Peri<'static, T>, priority: Priority) -> Self {
        T::start();
        T::regs(CR1).write(1 << 7); // ARR preloaded
        T::regs(CR2).write(0); // the requests of the compares: at the compares
        // Every channel frozen (its flag and its request, no output) and preloaded
        T::regs(CCMR1).write(1 << 3 | 1 << 11);
        T::regs(CCMR1 + 4).write(1 << 3 | 1 << 11);
        T::regs(DCR).write(Self::BURST_CONFIG);
        T::regs(SR).write(0);
        T::regs(DIER).write(CC1);
        T::CompareInterrupt::set_priority(priority);
        // SAFETY: the handler exists: the default one, or that of the program
        unsafe { T::CompareInterrupt::enable() };
        Self(PhantomData)
    }
    /// The timer already set up, from its interrupt
    ///
    /// # Safety
    /// [Self::new] must have been called
    pub const unsafe fn steal() -> Self {
        Self(PhantomData)
    }
    const BURST_CONFIG: u32 = (ARR / 4) | ((BURST as u32 - 1) << 8);

    /// The clock of the timer
    pub fn clock(&self) -> Hertz {
        Hertz(T::frequency())
    }
    /// The stream of the bursts
    pub fn burst_player(&self, channel: Peri<'static, impl DmaChannel>) -> RingPlayer<u16> {
        // SAFETY: the register of the bursts of the timer of the request (TIM8 is not a peripheral the
        // ETZPC closes)
        unsafe { RingPlayer::new(channel, T::UPDATE, T::BASE + DMAR, DmaPriority::VeryHigh) }
    }
    /// The stream that writes the `BSRR` of `port` at the compare `n` (2 to 4)
    pub fn port_player(&self, channel: Peri<'static, impl DmaChannel>, n: usize, port: u8) -> RingPlayer<u32> {
        // SAFETY: a register of a port; its pins are opened by the caller (see `dma::open_pins`)
        unsafe {
            RingPlayer::new(
                channel,
                T::COMPARES[n - 2],
                crate::gpio::port_bsrr(port),
                DmaPriority::VeryHigh,
            )
        }
    }

    /// Loads the first period, and the second one, which the first update takes
    pub fn load(&self, first: [u16; BURST], second: [u16; BURST]) {
        let write = |values: [u16; BURST]| {
            for (i, value) in values.iter().enumerate() {
                T::regs(ARR + 4 * i as u32).write(*value as u32);
            }
        };
        write(first);
        T::regs(CNT).write(0);
        T::regs(EGR).write(1);
        write(second);
        T::regs(DCR).write(Self::BURST_CONFIG); // the next burst from its first register
        T::regs(SR).write(0);
    }
    /// Starts, with the streams already waiting
    #[inline]
    pub fn start(&self) {
        T::regs(DIER).write(CC1 | REQUESTS);
        T::regs(CR1).set(1);
    }
    /// Stops the counter
    #[inline(always)]
    pub fn stop_counter(&self) {
        T::regs(CR1).clear(1);
    }
    /// No more requests to the DMA
    #[inline(always)]
    pub fn stop_requests(&self) {
        T::regs(DIER).write(CC1);
    }
    /// The counter
    #[inline(always)]
    pub fn count(&self) -> u32 {
        T::regs(CNT).read()
    }
    /// Raises the interrupt of the compares
    #[inline(always)]
    pub fn pend() {
        T::CompareInterrupt::pend();
    }
    /// Whether the compare 1 has passed since the last time
    #[inline(always)]
    pub fn take_event(&self) -> bool {
        let event = T::regs(SR).any(CC1);
        T::regs(SR).write(!CC1);
        event
    }
}
const _: () = assert!(RCR == ARR + 4 && CCR1 == ARR + 8);
