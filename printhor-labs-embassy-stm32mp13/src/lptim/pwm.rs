//! PWM on the output of a low power timer
use embassy_hal_internal::Peri;

use super::{ARR, ARROK, CFGR, CMP, CMPOK, CNTSTRT, CR, ConfigError, ENABLE, Instance, OutputPin, period};
use crate::gpio::{AnyPin, Level, OutputType, Pull, SealedPin as _, Speed};
use crate::time::Hertz;

/// PWM on the output of a low power timer
pub struct Pwm<'d, T: Instance> {
    _peri: Peri<'d, T>,
    pin: Peri<'d, AnyPin>,
    af: u8,
    output_type: OutputType,
    clock: u32,
    /// The cycles of a period, and those it is high
    cycles: u32,
    duty: u32,
    enabled: bool,
}

impl<'d, T: Instance> Pwm<'d, T> {
    /// Low until [Self::enable]. `frequency`: the closest the timer has
    pub fn new<P: OutputPin<T>>(
        peri: Peri<'d, T>,
        pin: Peri<'d, P>,
        output_type: OutputType,
        frequency: Hertz,
    ) -> Result<Self, ConfigError> {
        let clock = T::kernel();
        if clock == 0 {
            return Err(ConfigError::Clock);
        }
        period(clock, frequency)?;
        T::start()?;
        let af = pin.af();
        let mut pwm = Self {
            _peri: peri,
            pin: pin.into(),
            af,
            output_type,
            clock,
            cycles: 0,
            duty: 0,
            enabled: false,
        };
        pwm.set_frequency(frequency)?;
        Ok(pwm)
    }
    /// Changes the frequency. The duty goes back to zero: it is a count of the period
    pub fn set_frequency(&mut self, frequency: Hertz) -> Result<(), ConfigError> {
        let (prescaler, cycles) = period(self.clock, frequency)?;
        self.duty = 0;
        self.drive();
        T::reg(CR).write(0);
        T::reg(CFGR).write(prescaler << 9 | 1 << 22); // the changes wait for the end of the period
        T::reg(CR).write(ENABLE);
        T::load(ARR, ARROK, cycles - 1);
        T::load(CMP, CMPOK, cycles - 2);
        T::reg(CR).write(ENABLE | CNTSTRT);
        self.cycles = cycles;
        Ok(())
    }
    /// The frequency
    pub fn frequency(&self) -> Hertz {
        Hertz((self.clock >> (T::reg(CFGR).read() >> 9 & 0b111)) / self.cycles.max(1))
    }
    /// The timer cannot hold its output: at both ends, and when it is disabled, the pin is an output
    fn drive(&self) {
        let level = match self.duty {
            duty if !self.enabled || duty == 0 => Level::Low,
            duty if duty >= self.cycles => Level::High,
            _ => return self.pin.set_as_af(self.af, self.output_type, Speed::Medium, Pull::None),
        };
        match level {
            Level::High => self.pin.set_high(),
            Level::Low => self.pin.set_low(),
        }
        self.pin.configure(0b01, self.output_type, Speed::Medium, Pull::None, 0);
    }
    /// Enables the output
    pub fn enable(&mut self) {
        self.enabled = true;
        self.drive();
    }
    /// Disables the output: it stays low
    pub fn disable(&mut self) {
        self.enabled = false;
        self.drive();
    }
    /// The duty of an output always on
    pub fn max_duty(&self) -> u32 {
        self.cycles
    }
    /// Sets the duty, up to [Self::max_duty]
    pub fn set_duty(&mut self, duty: u32) {
        self.duty = duty.min(self.cycles);
        if (1..self.cycles).contains(&self.duty) {
            // High from the match to the end of the period
            T::load(CMP, CMPOK, self.cycles - 1 - self.duty);
        }
        self.drive();
    }
    /// The duty
    pub fn duty(&self) -> u32 {
        self.duty
    }
}
impl<T: Instance> Drop for Pwm<'_, T> {
    fn drop(&mut self) {
        self.pin.set_as_analog();
        T::stop();
    }
}
impl<T: Instance> embedded_hal::pwm::ErrorType for Pwm<'_, T> {
    type Error = core::convert::Infallible;
}
impl<T: Instance> embedded_hal::pwm::SetDutyCycle for Pwm<'_, T> {
    fn max_duty_cycle(&self) -> u16 {
        self.cycles.min(u16::MAX as u32) as u16
    }
    fn set_duty_cycle(&mut self, duty: u16) -> Result<(), Self::Error> {
        // A period of 65536 cycles has one more than the trait counts
        let full = duty == self.max_duty_cycle();
        self.set_duty(if full { self.cycles } else { duty as u32 });
        Ok(())
    }
}
