//! Checks the low power modes on the ODYSSEY-STM32MP135D, with nothing connected: `ok` or `FAIL` in each line. It
//! drives PA3, and changes the supplies of the low power modes. The first time it ends in the Standby mode, which
//! restarts the board: run again, it checks how it woke
#![no_std]
#![no_main]

#[path = "../bench.rs"]
#[macro_use]
mod bench;
#[path = "../usb_log.rs"]
mod usb_log;

use bench::first_poll;
use embassy_executor::Spawner;
use embassy_stm32mp13::exti::{self, ExtiInput};
use embassy_stm32mp13::gpio::{Level, Output, OutputType, Pull, Speed};
use embassy_stm32mp13::interrupt::typelevel;
use embassy_stm32mp13::low_power::{self, StopMode, WakeupEdge, WakeupPin};
use embassy_stm32mp13::lptim::pwm::Pwm;
use embassy_stm32mp13::pmic::{LowPowerSupplies, Pmic};
use embassy_stm32mp13::rcc::{self, Lse, LseDrive, mux};
use embassy_stm32mp13::rtc::{self, DateTime, Rtc};
use embassy_stm32mp13::time::hz;
use embassy_stm32mp13::wdg::IndependentWatchdog;
use embassy_stm32mp13::{bind_interrupts, peripherals};
use embassy_time::{Duration, Instant, Timer};
use log::info;

bind_interrupts!(struct Irqs {
    RTC_WKUP_ALARM => rtc::InterruptHandler;
    EXTI3 => exti::InterruptHandler<typelevel::EXTI3>;
});

/// 4 MB of the DDR, far from the program
const PATTERN: *mut u32 = 0xD000_0000 as *mut u32;
const WORDS: usize = 1 << 20;
/// In a backup register: the board went to Standby
const ASLEEP: u32 = 0x57A4_DB1E;

fn fill(seed: u32) {
    for i in 0..WORDS {
        // SAFETY: DDR that nothing else uses
        unsafe {
            PATTERN
                .add(i)
                .write_volatile((i as u32).wrapping_mul(0x9E37_79B1) ^ seed)
        }
    }
}
fn errors(seed: u32) -> usize {
    (0..WORDS)
        // SAFETY: as in `fill`
        .filter(|&i| unsafe { PATTERN.add(i).read_volatile() } != (i as u32).wrapping_mul(0x9E37_79B1) ^ seed)
        .count()
}

/// Stops, once nothing is pending. How long it was, and by the clock of the program
async fn stop(rtc: &mut Rtc<'_>, mode: StopMode) -> (Result<Duration, low_power::Error>, Duration) {
    let start = Instant::now();
    for _ in 0..1000 {
        match low_power::stop(rtc, mode) {
            Err(low_power::Error::InterruptPending) => Timer::after_micros(50).await,
            result => return (result, start.elapsed()),
        }
    }
    (Err(low_power::Error::InterruptPending), start.elapsed())
}

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let flags = rcc::reset_flags();
    rcc::clear_reset_flags();
    let mut config = embassy_stm32mp13::Config::default();
    config.rcc.lse = Some(Lse::Oscillator(LseDrive::MediumLow));
    config.rcc.mux.lptim45 = mux::Lptim45sel::Lse;
    let p = embassy_stm32mp13::init(config);
    // Whatever hangs, the board comes back
    let mut watchdog = IndependentWatchdog::new(p.IWDG1, 20_000_000);
    watchdog.unleash();
    usb_log::init(spawner, p.USB_OTG_HS);
    Timer::after_secs(2).await;
    let mut rtc = match Rtc::new(p.RTC, Irqs, rtc::Config::default()) {
        Ok(rtc) => rtc,
        Err(error) => return info!("FAIL RTC: {error}"),
    };
    info!("     last reset: {flags:?}, date {:?}", rtc.now());

    if rtc.read_backup_register(10) == Some(ASLEEP) {
        rtc.write_backup_register(10, 0);
        rtc.stop_wakeup();
        check!(
            flags.standby(),
            "it woke from Standby, with its backup registers: {flags:?}"
        );
        check!(
            rtc.now().is_ok_and(|now| now.year() == 2026),
            "the date went on: {:?}",
            rtc.now()
        );
        info!("[end] The watchdog restarts the board in 20 s");
        watchdog.pet();
        return;
    }

    let mut pmic = match Pmic::new(p.I2C4, p.PE15, p.PB7) {
        Ok(pmic) => pmic,
        Err(error) => return info!("FAIL PMIC: {error}"),
    };
    let clocks = rcc::clocks();
    info!("> Stop: the USB goes away with each one. What comes out is told at the end");
    Timer::after_millis(200).await;

    // The mode, how long, whether the supplies go down, and what came out
    let mut runs = [
        (StopMode::Stop, 100, false),
        (StopMode::Stop, 2000, false),
        (StopMode::LpStop, 500, false),
        (StopMode::LplvStop, 500, false),
        (StopMode::LplvStop, 500, true),
        (StopMode::LplvStop, 2000, true),
    ]
    .map(|run| (run, None));
    for (n, ((mode, ms, lowered), result)) in runs.iter_mut().enumerate() {
        watchdog.pet();
        let supplies = if *lowered {
            LowPowerSupplies::Lowered
        } else {
            LowPowerSupplies::Unchanged
        };
        if let Err(error) = pmic.set_low_power_supplies(supplies) {
            return info!("FAIL supplies: {error}");
        }
        fill(n as u32);
        if let Err(error) = rtc.start_wakeup(Duration::from_millis(*ms)) {
            return info!("FAIL wake-up: {error}");
        }
        let (slept, elapsed) = stop(&mut rtc, *mode).await;
        rtc.wait_for_wakeup().await;
        rtc.stop_wakeup();
        *result = Some((slept, elapsed, errors(n as u32), rcc::clocks() == clocks));
    }

    // Many short ones, with the supplies lowered
    watchdog.pet();
    fill(77);
    let mut short = 0;
    let _ = rtc.start_wakeup(Duration::from_millis(20));
    let start = Instant::now();
    for _ in 0..200 {
        short += stop(&mut rtc, StopMode::LplvStop).await.0.is_ok() as u32;
        rtc.wait_for_wakeup().await;
    }
    let short_time = start.elapsed();
    rtc.stop_wakeup();
    let short_errors = errors(77);

    // A pin, moved by a timer that goes on with the crystal of 32 kHz
    watchdog.pet();
    // SAFETY: the same pin, as the output of the timer: the input only watches it
    let (out, wakeup) = unsafe { (peripherals::PA3::steal(), peripherals::PA3::steal()) };
    let mut input = ExtiInput::new(p.PA3, p.EXTI3, Irqs, Pull::None);
    let mut by_pin = None;
    if let Ok(mut pwm) = Pwm::new(p.LPTIM5, out, OutputType::PushPull, hz(4)) {
        pwm.set_duty(pwm.max_duty() / 2);
        pwm.enable();
        input.wait_for_rising_edge().await;
        let mut edge = core::pin::pin!(input.wait_for_rising_edge());
        let early = first_poll(edge.as_mut()).await.is_ready();
        let slept = stop(&mut rtc, StopMode::Stop).await;
        edge.await;
        by_pin = Some((early, slept));
    }

    // And the flag of a pin of the Standby mode, which the program drives
    // SAFETY: as before, the wake-up only watches it
    let mut output = Output::new(unsafe { peripherals::PA3::steal() }, Level::Low, Speed::Low);
    let pin = WakeupPin::new(wakeup, WakeupEdge::Rising, Pull::None);
    let before = pin.is_triggered();
    output.set_high();
    Timer::after_millis(1).await;
    let after = pin.is_triggered();
    drop(pin);

    // The host sees the board again
    watchdog.pet();
    Timer::after_millis(4500).await;
    info!("> What came out. The start of this line may be lost: the host opens the port again");
    Timer::after_millis(300).await;
    for ((mode, ms, lowered), result) in runs {
        let Some((slept, elapsed, errors, same_clocks)) = result else {
            continue;
        };
        check!(
            slept.is_ok_and(|slept| slept.as_millis().abs_diff(ms) < 12) && errors == 0 && same_clocks,
            "{mode:?}, {ms} ms, supplies lowered {lowered}: {slept:?}, {} us by the clock of the program, {errors} \
             errors in 4 MB of the DDR, the same clocks {same_clocks}",
            elapsed.as_micros()
        );
    }
    check!(
        short > 190 && short_errors == 0 && short_time.as_millis().abs_diff(4000) < 100,
        "{short} of 200 stops of 20 ms, in {} ms, {short_errors} errors in the DDR",
        short_time.as_millis()
    );
    check!(
        by_pin.is_some_and(|(early, (slept, _))| !early && slept.is_ok_and(|s| s.as_millis().abs_diff(250) < 12)),
        "woken by an edge of PA3, every 250 ms: {by_pin:?}"
    );
    check!(!before && after, "WKUP6 sees the edge of PA3: {before}, then {after}");

    info!("> Standby for 3 s: run it again to see how it woke");
    Timer::after_millis(300).await;
    let ready = DateTime::from(2026, 12, 29, 12, 0, 0, 0)
        .and_then(|date| rtc.set_datetime(date))
        .and_then(|()| rtc.start_wakeup(Duration::from_secs(3)));
    let supplies = pmic.set_low_power_supplies(LowPowerSupplies::Off);
    check!(
        ready.is_ok() && supplies.is_ok(),
        "ready for it: {ready:?} {supplies:?}"
    );
    Timer::after_millis(300).await;
    rtc.write_backup_register(10, ASLEEP);
    watchdog.pet();
    for _ in 0..1000 {
        let _ = low_power::standby();
        Timer::after_micros(50).await;
    }
    rtc.write_backup_register(10, 0);
    check!(false, "it does not go to Standby");
}
