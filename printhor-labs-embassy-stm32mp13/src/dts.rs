//! The digital temperature sensor, that of the die
use core::future::poll_fn;
use core::task::Poll;

use embassy_hal_internal::Peri;
use embassy_hal_internal::drop::OnDrop;
use embassy_sync::waitqueue::AtomicWaker;

use crate::interrupt::typelevel::{self, Binding, Interrupt as _};
use crate::mode::block_on;
use crate::peripherals::DTS;
use crate::reg::Reg;
use crate::{cpu, map, rcc};

const CFGR1: Reg = Reg(map::DTS);
const T0VALR1: Reg = Reg(map::DTS + 0x08);
const RAMPVALR: Reg = Reg(map::DTS + 0x10);
const DR: Reg = Reg(map::DTS + 0x1C);
const SR: Reg = Reg(map::DTS + 0x20);
const ITENR: Reg = Reg(map::DTS + 0x24);
const ICIFR: Reg = Reg(map::DTS + 0x28);

const EN: u32 = 1;
const START: u32 = 1 << 4;
const LSE: u32 = 1 << 20;
const READY: u32 = 1 << 15;
const CLOCK: u32 = 1 << 16;

static WAKER: AtomicWaker = AtomicWaker::new();

/// What the frequency of the sensor is measured with
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Reference {
    /// The clock of the APB3
    #[default]
    Pclk,
    /// The low speed external clock, which has to run
    Lse,
}

/// The configuration of a [Dts]
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// The reference
    pub reference: Reference,
    /// The periods each measurement takes, 1 to 15: the more, the finer
    pub sample_time: u8,
}
impl Default for Config {
    fn default() -> Self {
        Self {
            reference: Reference::Pclk,
            sample_time: 15,
        }
    }
}

/// Why there is no temperature
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The sample time is not 1 to 15, or the reference does not run
    Config,
    /// The sensor does not start
    NotReady,
    /// The MCU has no factory calibration
    NoCalibration,
    /// The sensor measured nothing
    NoSignal,
}
impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Config => "the sample time or the reference cannot be",
            Self::NotReady => "the sensor does not start",
            Self::NoCalibration => "there is no factory calibration",
            Self::NoSignal => "the sensor measured nothing",
        })
    }
}
impl core::error::Error for Error {}

/// The handler of the sensor
pub struct InterruptHandler;
impl typelevel::Handler<typelevel::DTS> for InterruptHandler {
    unsafe fn on_interrupt() {
        // The line stays up until its flag is cleared, whatever is enabled
        ITENR.write(0);
        ICIFR.write(0x77);
        ICIFR.read();
        WAKER.wake();
    }
}

/// The temperature sensor
pub struct Dts<'d> {
    _peri: Peri<'d, DTS>,
    /// The frequency of the reference
    clock: u32,
    config: Config,
}
impl<'d> Dts<'d> {
    /// Starts it
    pub fn new(
        peri: Peri<'d, DTS>,
        _irq: impl Binding<typelevel::DTS, InterruptHandler> + 'd,
        config: Config,
    ) -> Result<Self, Error> {
        let clock = match config.reference {
            Reference::Pclk => rcc::clocks().pclk3,
            Reference::Lse if rcc::lse_is_ready() => rcc::LSE_HZ,
            Reference::Lse => 0,
        };
        if clock == 0 || !(1..=15).contains(&config.sample_time) {
            return Err(Error::Config);
        }
        critical_section::with(|_| {
            rcc::enable(rcc::APB3, CLOCK);
            rcc::reset(rcc::APB3_RST, CLOCK);
        });
        let sensor = Self {
            _peri: peri,
            clock,
            config,
        };
        if T0VALR1.read() & 0xFFFF == 0 || RAMPVALR.read() & 0xFFFF == 0 {
            return Err(Error::NoCalibration);
        }
        let reference = match config.reference {
            // Its calibration runs below 1 MHz
            Reference::Pclk => (clock / 1_000_000 + 1).min(127) << 24,
            Reference::Lse => LSE,
        };
        CFGR1.write(reference | (config.sample_time as u32) << 16 | EN);
        let start = cpu::counter();
        while !SR.any(READY) {
            if cpu::counter() - start > (rcc::HSE_HZ / 100) as u64 {
                return Err(Error::NotReady);
            }
        }
        // SAFETY: its handler is bound
        unsafe { typelevel::DTS::enable() };
        Ok(sensor)
    }

    /// The temperature, in degrees Celsius
    pub async fn read(&mut self) -> Result<f32, Error> {
        ICIFR.write(0x77);
        ITENR.write(1);
        CFGR1.set(START);
        let _stop = OnDrop::new(|| {
            ITENR.write(0);
            CFGR1.clear(START);
        });
        poll_fn(|cx| {
            WAKER.register(cx.waker());
            // The flag only shows while its interrupt is enabled: the handler, which disables it, saw it
            if ITENR.read() == 0 || SR.any(1) {
                return Poll::Ready(());
            }
            Poll::Pending
        })
        .await;
        let samples = DR.read() & 0xFFFF;
        if samples == 0 {
            return Err(Error::NoSignal);
        }
        let (clock, periods) = (self.clock as f32, self.config.sample_time as f32);
        let frequency = match self.config.reference {
            Reference::Pclk => clock * periods / samples as f32,
            Reference::Lse => clock * samples as f32 / periods,
        };
        let calibration = T0VALR1.read();
        let t0 = if calibration >> 16 & 0b11 == 0 { 30.0 } else { 130.0 };
        let f0 = (calibration & 0xFFFF) as f32 * 100.0;
        Ok(t0 + (frequency - f0) / (RAMPVALR.read() & 0xFFFF) as f32)
    }
    /// As [Self::read], without the executor
    pub fn blocking_read(&mut self) -> Result<f32, Error> {
        block_on(self.read())
    }
}
impl Drop for Dts<'_> {
    fn drop(&mut self) {
        typelevel::DTS::disable();
        CFGR1.write(0);
        critical_section::with(|_| rcc::disable(rcc::APB3, CLOCK));
    }
}
