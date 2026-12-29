//! Low power timers: PWM ([pwm]), a periodic interrupt ([timer]) and a counter of pulses or of an encoder
//! ([counter]). On the LSE or the LSI ([ClockMux](crate::rcc::mux::ClockMux)) they also run in the Stop modes
use embassy_hal_internal::PeripheralType;
use embassy_sync::waitqueue::AtomicWaker;

use crate::interrupt::typelevel;
use crate::reg::Reg;
use crate::time::Hertz;
use crate::{cpu, map, rcc};

pub mod counter;
pub mod pwm;
pub mod timer;

const ISR: u32 = 0x00;
const ICR: u32 = 0x04;
const IER: u32 = 0x08;
const CFGR: u32 = 0x0C;
const CR: u32 = 0x10;
const CMP: u32 = 0x14;
const ARR: u32 = 0x18;
const CNT: u32 = 0x1C;

const CMPOK: u32 = 1 << 3;
const ARROK: u32 = 1 << 4;
const ENABLE: u32 = 1;
const CNTSTRT: u32 = 1 << 2;

/// What a timer cannot do
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ConfigError {
    /// Its clock does not run
    Clock,
    /// The frequency is above half of its clock
    FrequencyTooHigh,
    /// The frequency is too low for its clock, divided by 128 and counted with 16 bits
    FrequencyTooLow,
}
impl core::fmt::Display for ConfigError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Clock => "the clock of the timer does not run",
            Self::FrequencyTooHigh => "the frequency is too high",
            Self::FrequencyTooLow => "the frequency is too low",
        })
    }
}
impl core::error::Error for ConfigError {}

trait SealedInstance {
    const BASE: u32;
    const CLOCK: (u32, u32);
    const RESET: u32;
    fn waker() -> &'static AtomicWaker;
    /// Selects the kernel clock: its frequency
    fn kernel() -> u32;
    #[inline(always)]
    fn reg(offset: u32) -> Reg {
        Reg(Self::BASE + offset)
    }
    /// Clocked and reset: the frequency of its clock
    fn start() -> Result<u32, ConfigError> {
        let clock = Self::kernel();
        if clock == 0 {
            return Err(ConfigError::Clock);
        }
        critical_section::with(|_| {
            rcc::enable(Self::CLOCK.0, Self::CLOCK.1);
            rcc::reset(Self::RESET, Self::CLOCK.1);
        });
        Ok(clock)
    }
    fn stop() {
        Self::reg(CR).write(0);
        critical_section::with(|_| rcc::disable(Self::CLOCK.0, Self::CLOCK.1));
    }
    /// Writes ARR or CMP of an enabled timer: it takes some cycles of its clock, and only one at a time
    fn load(register: u32, done: u32, value: u32) {
        Self::reg(ICR).write(done);
        Self::reg(register).write(value);
        let start = cpu::counter();
        // 10 ms: 300 cycles of the slowest clock
        while !Self::reg(ISR).any(done) && cpu::counter() - start < (rcc::HSE_HZ / 100) as u64 {}
    }
    /// The count: two equal reads
    fn count() -> u16 {
        let mut last = Self::reg(CNT).read();
        loop {
            let count = Self::reg(CNT).read();
            if count == last {
                return count as u16;
            }
            last = count;
        }
    }
}
/// A low power timer
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static {
    /// Its interrupt
    type Interrupt: typelevel::Interrupt;
}
pin_traits! {
    /// The output pin of the timer `T`
    OutputPin: SealedOutputPin,
    /// The first input pin of the timer `T`
    Input1Pin: SealedInput1Pin,
    /// The second input pin of the timer `T`
    Input2Pin: SealedInput2Pin,
}

/// The prescaler (its exponent) and the cycles of a period
fn period(clock: u32, frequency: Hertz) -> Result<(u32, u32), ConfigError> {
    let cycles = clock / frequency.0.max(1);
    if cycles < 2 {
        return Err(ConfigError::FrequencyTooHigh);
    }
    (0..8)
        .map(|prescaler| (prescaler, cycles >> prescaler))
        .find(|(_, cycles)| *cycles <= 0x1_0000)
        .ok_or(ConfigError::FrequencyTooLow)
}

macro_rules! lptims {
    ($($name:ident $base:expr, $clock:expr, $reset:expr, $kernel:path, out $out:tt in1 $in1:tt in2 $in2:tt;)*) => {$(
        impl SealedInstance for crate::peripherals::$name {
            const BASE: u32 = $base;
            const CLOCK: (u32, u32) = $clock;
            const RESET: u32 = $reset;
            fn waker() -> &'static AtomicWaker {
                static WAKER: AtomicWaker = AtomicWaker::new();
                &WAKER
            }
            fn kernel() -> u32 {
                $kernel()
            }
        }
        impl Instance for crate::peripherals::$name {
            type Interrupt = typelevel::$name;
        }
        impl_pins!(OutputPin: SealedOutputPin, $name, $out);
        impl_pins!(Input1Pin: SealedInput1Pin, $name, $in1);
        impl_pins!(Input2Pin: SealedInput2Pin, $name, $in2);
    )*};
}
lptims! {
    LPTIM1 map::LPTIM1, (rcc::APB1, 1 << 9), rcc::APB1_RST, rcc::mux::lptim1, out[PB11 3, PG13 1] in1[PD12 1, PG12 1] in2[PE1 1, PH2 1];
    LPTIM2 map::LPTIM2, (rcc::APB3, 1 << 0), rcc::APB3_RST, rcc::mux::lptim2, out[PB13 4] in1[PB10 3, PE7 4] in2[PD11 3, PF3 3];
    LPTIM3 map::LPTIM2 + 0x1000, (rcc::APB3, 1 << 1), rcc::APB3_RST, rcc::mux::lptim3, out[PA1 3] in1[] in2[];
    LPTIM4 map::LPTIM2 + 0x2000, (rcc::APB3, 1 << 2), rcc::APB3_RST, rcc::mux::lptim45, out[PA2 3] in1[] in2[];
    LPTIM5 map::LPTIM2 + 0x3000, (rcc::APB3, 1 << 3), rcc::APB3_RST, rcc::mux::lptim45, out[PA3 3] in1[] in2[];
}
