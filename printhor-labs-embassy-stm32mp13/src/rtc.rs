//! The real time clock: date and time, two alarms and a periodic wake-up. It goes on through a
//! reset of the MPU, and without the main supply if VBAT has one. On the ODYSSEY-STM32MP135D it has not, and the
//! resets cut the supplies unless the boot loader tells the PMIC to keep VDD, as that of this repository does
use core::future::poll_fn;
use core::sync::atomic::{AtomicU32, Ordering};
use core::task::Poll;

use embassy_hal_internal::Peri;
use embassy_sync::waitqueue::AtomicWaker;

use crate::interrupt::typelevel::{self, Binding, Interrupt as _};
use crate::peripherals::RTC;
pub use crate::rcc::RtcClockSource;
use crate::reg::Reg;
use crate::{cpu, map, rcc};

const TR: Reg = Reg(map::RTC);
const DR: Reg = Reg(map::RTC + 0x04);
const SSR: Reg = Reg(map::RTC + 0x08);
const ICSR: Reg = Reg(map::RTC + 0x0C);
const PRER: Reg = Reg(map::RTC + 0x10);
const WUTR: Reg = Reg(map::RTC + 0x14);
const CR: Reg = Reg(map::RTC + 0x18);
const WPR: Reg = Reg(map::RTC + 0x24);
const CALR: Reg = Reg(map::RTC + 0x28);
const ALRMAR: u32 = map::RTC + 0x40;
const MISR: Reg = Reg(map::RTC + 0x54);
const SCR: Reg = Reg(map::RTC + 0x5C);

const INITS: u32 = 1 << 4;
const INITF: u32 = 1 << 6;
const INIT: u32 = 1 << 7;
const WUTWF: u32 = 1 << 2;
const RECALPF: u32 = 1 << 16;
const BYPSHAD: u32 = 1 << 5;
const WUTE: u32 = 1 << 10;
const WUTIE: u32 = 1 << 14;

/// The flags of the events: alarm A, alarm B, wake-up
const WAKEUP: usize = 2;

static EVENTS: AtomicU32 = AtomicU32::new(0);
static WAKERS: [AtomicWaker; 3] = [const { AtomicWaker::new() }; 3];

/// What the RTC cannot do
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// Its clock does not start
    Clock(rcc::Error),
    /// It does not answer
    NotReady,
    /// Its date was never set, or its supply was lost since
    NotSet,
    /// A date or a time that does not exist, or out of 2000 to 2099
    InvalidDateTime,
    /// A period out of its range
    InvalidPeriod,
}
impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Clock(error) => write!(f, "the clock of the RTC: {error}"),
            Self::NotReady => f.write_str("the RTC does not answer"),
            Self::NotSet => f.write_str("the date is not set"),
            Self::InvalidDateTime => f.write_str("the date or the time does not exist"),
            Self::InvalidPeriod => f.write_str("the period is out of range"),
        }
    }
}
impl core::error::Error for Error {}

/// A day of the week
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[allow(missing_docs)]
pub enum DayOfWeek {
    Monday = 1,
    Tuesday = 2,
    Wednesday = 3,
    Thursday = 4,
    Friday = 5,
    Saturday = 6,
    Sunday = 7,
}

/// A date and a time, from 2000 to 2099
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DateTime {
    year: u16,
    month: u8,
    day: u8,
    hour: u8,
    minute: u8,
    second: u8,
    microsecond: u32,
}
impl DateTime {
    /// An error if it does not exist
    pub fn from(
        year: u16,
        month: u8,
        day: u8,
        hour: u8,
        minute: u8,
        second: u8,
        microsecond: u32,
    ) -> Result<Self, Error> {
        let days = match month {
            4 | 6 | 9 | 11 => 30,
            // Every fourth year of this century
            2 if year.is_multiple_of(4) => 29,
            2 => 28,
            1..=12 => 31,
            _ => 0,
        };
        if !(2000..=2099).contains(&year)
            || !(1..=days).contains(&day)
            || hour > 23
            || minute > 59
            || second > 59
            || microsecond > 999_999
        {
            return Err(Error::InvalidDateTime);
        }
        Ok(Self {
            year,
            month,
            day,
            hour,
            minute,
            second,
            microsecond,
        })
    }
    /// The year
    pub const fn year(&self) -> u16 {
        self.year
    }
    /// The month, 1 to 12
    pub const fn month(&self) -> u8 {
        self.month
    }
    /// The day of the month, 1 to 31
    pub const fn day(&self) -> u8 {
        self.day
    }
    /// The hour, 0 to 23
    pub const fn hour(&self) -> u8 {
        self.hour
    }
    /// The minute
    pub const fn minute(&self) -> u8 {
        self.minute
    }
    /// The second
    pub const fn second(&self) -> u8 {
        self.second
    }
    /// The microsecond, as fine as the clock counts: 1/256 s with a crystal
    pub const fn microsecond(&self) -> u32 {
        self.microsecond
    }
    /// The day of the week
    pub fn day_of_week(&self) -> DayOfWeek {
        // The first of January of 2000 was a Saturday
        match (self.days() + 5) % 7 {
            0 => DayOfWeek::Monday,
            1 => DayOfWeek::Tuesday,
            2 => DayOfWeek::Wednesday,
            3 => DayOfWeek::Thursday,
            4 => DayOfWeek::Friday,
            5 => DayOfWeek::Saturday,
            _ => DayOfWeek::Sunday,
        }
    }
    /// The days since the first of January of 2000
    fn days(&self) -> u32 {
        const BEFORE: [u16; 12] = [0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334];
        let (years, month) = (self.year as u32 - 2000, self.month as usize);
        let leap_day = (self.year.is_multiple_of(4) && month > 2) as u32;
        years * 365 + years.div_ceil(4) + BEFORE[(month - 1) % 12] as u32 + leap_day + self.day as u32 - 1
    }
    /// The seconds since the first of January of 1970, if it is UTC
    pub fn unix_timestamp(&self) -> u32 {
        946_684_800 + self.days() * 86_400 + self.hour as u32 * 3600 + self.minute as u32 * 60 + self.second as u32
    }
}

/// An alarm
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Alarm {
    /// The alarm A
    A = 0,
    /// The alarm B
    B = 1,
}

/// The day of an alarm
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum AlarmDay {
    /// A day of the month, 1 to 31
    Date(u8),
    /// A day of the week
    Weekday(DayOfWeek),
}

/// When an alarm goes off: each `None` is "every one"
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct AlarmMatch {
    /// The day
    pub day: Option<AlarmDay>,
    /// The hour, 0 to 23
    pub hour: Option<u8>,
    /// The minute
    pub minute: Option<u8>,
    /// The second
    pub second: Option<u8>,
}

/// The configuration of a [Rtc]
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// Its clock. A change loses the date
    pub clock: RtcClockSource,
}
impl Default for Config {
    fn default() -> Self {
        Self {
            clock: RtcClockSource::Lse,
        }
    }
}

/// The handler of the alarms and of the wake-up
pub struct InterruptHandler;
impl typelevel::Handler<typelevel::RTC_WKUP_ALARM> for InterruptHandler {
    unsafe fn on_interrupt() {
        let events = MISR.read() & 0b111;
        SCR.write(events);
        EVENTS.fetch_or(events, Ordering::Release);
        for (event, waker) in WAKERS.iter().enumerate() {
            if events & 1 << event != 0 {
                waker.wake();
            }
        }
        MISR.read();
    }
}

fn bcd(value: u8) -> u32 {
    ((value / 10) as u32) << 4 | (value % 10) as u32
}
fn from_bcd(value: u32) -> u8 {
    ((value >> 4) * 10 + (value & 0xF)) as u8
}

fn wait(ms: u32, mut done: impl FnMut() -> bool) -> Result<(), Error> {
    let start = cpu::counter();
    while !done() {
        if cpu::counter() - start > ms as u64 * (rcc::HSE_HZ / 1000) as u64 {
            return Err(Error::NotReady);
        }
    }
    Ok(())
}

/// Changes registers protected against stray writes
fn unprotected<R>(change: impl FnOnce() -> R) -> R {
    WPR.write(0xCA);
    WPR.write(0x53);
    let result = change();
    WPR.write(0xFF);
    result
}

/// The real time clock
pub struct Rtc<'d> {
    _peri: Peri<'d, RTC>,
    clock: u32,
}

impl<'d> Rtc<'d> {
    /// Starts it, or takes it as it is if it already runs with this clock: the date is kept
    pub fn new(
        peri: Peri<'d, RTC>,
        _irq: impl Binding<typelevel::RTC_WKUP_ALARM, InterruptHandler> + 'd,
        config: Config,
    ) -> Result<Self, Error> {
        let clock = rcc::select_rtc_clock(config.clock).map_err(Error::Clock)?.0;
        // ck_apre, then 1 Hz
        let divider = match config.clock {
            RtcClockSource::Hse => 100,
            _ => 128,
        };
        let prescalers = (divider - 1) << 16 | (clock / divider - 1);
        let rtc = Self { _peri: peri, clock };
        unprotected(|| {
            CR.set(BYPSHAD);
            if PRER.read() != prescalers {
                Self::initialize(|| {
                    // In two writes: the synchronous one first
                    PRER.write(PRER.read() & 0x7F << 16 | prescalers & 0x7FFF);
                    PRER.write(prescalers);
                })?;
            }
            Ok(())
        })?;
        EVENTS.store(0, Ordering::Relaxed);
        #[cfg(feature = "rt")]
        crate::low_power::wake_by(19);
        // SAFETY: its handler is bound
        unsafe { typelevel::RTC_WKUP_ALARM::enable() };
        Ok(rtc)
    }
    /// Stops the calendar while `change` runs
    fn initialize(change: impl FnOnce()) -> Result<(), Error> {
        ICSR.set(INIT);
        let ready = wait(10, || ICSR.any(INITF));
        if ready.is_ok() {
            change();
        }
        ICSR.clear(INIT);
        ready
    }

    /// Whether it has a date: not after its supply was lost, until [Self::set_datetime]
    pub fn is_set(&self) -> bool {
        ICSR.any(INITS)
    }

    /// Sets the date and the time. The fraction of the second starts from zero
    pub fn set_datetime(&mut self, datetime: DateTime) -> Result<(), Error> {
        unprotected(|| {
            Self::initialize(|| {
                TR.write(bcd(datetime.hour) << 16 | bcd(datetime.minute) << 8 | bcd(datetime.second));
                DR.write(
                    bcd((datetime.year - 2000) as u8) << 16
                        | (datetime.day_of_week() as u32) << 13
                        | bcd(datetime.month) << 8
                        | bcd(datetime.day),
                );
                CR.clear(1 << 6); // 24 hours
            })
        })
    }

    /// The date and the time. An error if it was never set
    pub fn now(&self) -> Result<DateTime, Error> {
        if !self.is_set() {
            return Err(Error::NotSet);
        }
        self.calendar()
    }
    /// Whether its clock goes on in the Stop modes
    #[cfg(feature = "rt")]
    pub(crate) fn runs_in_stop(&self) -> bool {
        self.clock != 1_000_000
    }
    /// The microseconds that its calendar has counted, whatever its date is
    #[cfg(feature = "rt")]
    pub(crate) fn elapsed_micros(&self) -> u64 {
        self.calendar().map_or(0, |now| {
            now.unix_timestamp() as u64 * 1_000_000 + now.microsecond as u64
        })
    }
    fn calendar(&self) -> Result<DateTime, Error> {
        let read = || (SSR.read(), TR.read(), DR.read());
        // The counters themselves: an edge of the clock may fall between them
        let mut last = read();
        let (sub, time, date) = loop {
            let value = read();
            if value == last {
                break value;
            }
            last = value;
        };
        let second = PRER.read() & 0x7FFF;
        let fraction = second.saturating_sub(sub & 0xFFFF) as u64 * 1_000_000 / (second as u64 + 1);
        DateTime::from(
            2000 + from_bcd(date >> 16 & 0xFF) as u16,
            from_bcd(date >> 8 & 0x1F),
            from_bcd(date & 0x3F),
            from_bcd(time >> 16 & 0x3F),
            from_bcd(time >> 8 & 0x7F),
            from_bcd(time & 0x7F),
            fraction as u32,
        )
    }

    /// Sets an alarm. It goes off at every match, until [Self::cancel_alarm]
    pub fn set_alarm(&mut self, alarm: Alarm, when: AlarmMatch) -> Result<(), Error> {
        let field = |value: Option<u8>, max: u8, shift: u32| match value {
            None => Ok(1 << (shift + 7)),
            Some(value) if value <= max => Ok(bcd(value) << shift),
            Some(_) => Err(Error::InvalidDateTime),
        };
        let day = match when.day {
            None => 1 << 31,
            Some(AlarmDay::Date(day @ 1..=31)) => bcd(day) << 24,
            Some(AlarmDay::Date(_)) => return Err(Error::InvalidDateTime),
            Some(AlarmDay::Weekday(day)) => 1 << 30 | (day as u32) << 24,
        };
        let value = day | field(when.hour, 23, 16)? | field(when.minute, 59, 8)? | field(when.second, 59, 0)?;
        self.cancel_alarm(alarm);
        let n = alarm as u32;
        unprotected(|| {
            Reg(ALRMAR + 8 * n).write(value);
            Reg(ALRMAR + 8 * n + 4).write(0); // at the start of the second
            critical_section::with(|_| CR.set(1 << (8 + n) | 1 << (12 + n)));
        });
        Ok(())
    }
    /// Stops an alarm
    pub fn cancel_alarm(&mut self, alarm: Alarm) {
        let n = alarm as u32;
        unprotected(|| critical_section::with(|_| CR.clear(1 << (8 + n) | 1 << (12 + n))));
        SCR.write(1 << n);
        EVENTS.fetch_and(!(1 << n), Ordering::Relaxed);
    }
    /// Waits until an alarm goes off
    pub async fn wait_for_alarm(&mut self, alarm: Alarm) {
        Self::event(alarm as usize).await
    }

    /// Starts the periodic wake-up. Up to 32 s it is as fine as 8 cycles of its clock; up to 36 h, a second
    pub fn start_wakeup(&mut self, period: embassy_time::Duration) -> Result<(), Error> {
        let us = period.as_micros();
        let cycles = us * self.clock as u64 / 1_000_000;
        // RTCCLK / 2, 4, 8 or 16, or the seconds
        let fine = [(3, 2), (2, 4), (1, 8), (0, 16)]
            .into_iter()
            .map(|(select, divider)| (select, cycles / divider))
            .find(|(_, count)| (1..=0x1_0000).contains(count));
        let (select, count) = match (fine, us / 1_000_000) {
            (Some(fine), _) => fine,
            (None, seconds @ 1..=0x1_0000) => (0b100, seconds),
            (None, seconds @ 0x1_0001..=0x2_0000) => (0b110, seconds - 0x1_0000),
            _ => return Err(Error::InvalidPeriod),
        };
        self.stop_wakeup();
        unprotected(|| {
            wait(10, || ICSR.any(WUTWF))?;
            WUTR.write(count as u32 - 1);
            critical_section::with(|_| {
                CR.modify(0b111, select);
                CR.set(WUTE | WUTIE);
            });
            Ok(())
        })
    }
    /// Stops the periodic wake-up
    pub fn stop_wakeup(&mut self) {
        unprotected(|| critical_section::with(|_| CR.clear(WUTE | WUTIE)));
        SCR.write(1 << WAKEUP);
        EVENTS.fetch_and(!(1 << WAKEUP), Ordering::Relaxed);
    }
    /// Waits until the next wake-up
    pub async fn wait_for_wakeup(&mut self) {
        Self::event(WAKEUP).await
    }
    async fn event(event: usize) {
        poll_fn(|cx| {
            WAKERS[event].register(cx.waker());
            match EVENTS.fetch_and(!(1 << event), Ordering::Acquire) & 1 << event {
                0 => Poll::Pending,
                _ => Poll::Ready(()),
            }
        })
        .await
    }

    /// Makes it faster (positive) or slower, in parts per million: -487 to 488, in steps of 0.95
    pub fn calibrate(&mut self, ppm: f32) -> Result<(), Error> {
        let pulses = ppm * 1.048_576;
        if !(-511.0..=512.0).contains(&pulses) {
            return Err(Error::InvalidPeriod);
        }
        let rounded = if pulses < 0.0 { pulses - 0.5 } else { pulses + 0.5 } as i32;
        // 512 pulses more, and the rest masked
        let value = if rounded > 0 {
            1 << 15 | (512 - rounded.min(512)) as u32
        } else {
            rounded.unsigned_abs().min(511)
        };
        wait(100, || !ICSR.any(RECALPF))?;
        unprotected(|| CALR.write(value));
        Ok(())
    }

    /// A backup register, 0 to 31: they outlive the resets as the date does
    pub fn read_backup_register(&self, register: usize) -> Option<u32> {
        (register < 32).then(|| Reg(map::TAMP + 0x100 + 4 * register as u32).read())
    }
    /// Writes a backup register: whether it did. Not the 20 to 24, where this HAL records the last fault. The
    /// boot ROM and ST's firmware also give a meaning to some of them: see the reference manual
    pub fn write_backup_register(&mut self, register: usize, value: u32) -> bool {
        let free = register < 32 && !(20..25).contains(&register);
        if free {
            Reg(map::TAMP + 0x100 + 4 * register as u32).write(value);
        }
        free
    }
}
/// The calendar goes on. The alarms and the wake-up stop
impl Drop for Rtc<'_> {
    fn drop(&mut self) {
        typelevel::RTC_WKUP_ALARM::disable();
        self.cancel_alarm(Alarm::A);
        self.cancel_alarm(Alarm::B);
        self.stop_wakeup();
    }
}
