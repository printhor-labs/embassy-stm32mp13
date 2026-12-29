//! Checks the clocks and the blocks without pins on the ODYSSEY-STM32MP135D, with nothing connected: `ok` or
//! `FAIL` in each line. It sets the date of the RTC if it has none, drives PA3 and PA13, and ends in a reset by
//! the IWDG2
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::crc::{self, Crc, InputReverseConfig, PolySize};
use embassy_stm32mp13::dts::{self, Dts};
use embassy_stm32mp13::gpio::OutputType;
use embassy_stm32mp13::lptim::{pwm::Pwm, timer};
use embassy_stm32mp13::rcc::{self, Lse, LseDrive, Mco, McoPrescaler, Pll, PllSource, mux};
use embassy_stm32mp13::rng::{self, Rng};
use embassy_stm32mp13::rtc::{self, Alarm, AlarmMatch, DateTime, DayOfWeek, Rtc};
use embassy_stm32mp13::time::{hz, mhz};
use embassy_stm32mp13::wdg::{self, IndependentWatchdog};
use embassy_stm32mp13::{bind_interrupts, peripherals};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use log::info;

bind_interrupts!(struct Irqs {
    RNG1 => rng::InterruptHandler<peripherals::RNG1>;
    DTS => dts::InterruptHandler;
    RTC_WKUP_ALARM => rtc::InterruptHandler;
    LPTIM1 => timer::InterruptHandler<peripherals::LPTIM1>;
    LPTIM2 => timer::InterruptHandler<peripherals::LPTIM2>;
    IWDG2 => wdg::InterruptHandler<peripherals::IWDG2>;
});

macro_rules! check {
    ($ok:expr, $($arg:tt)*) => {
        info!("{} {}", if $ok { "ok  " } else { "FAIL" }, format_args!($($arg)*))
    };
}

/// The rising edges of a pin of the port A in 100 ms, and the part of the time it is high, per mille
fn observe(pin: u32) -> (u32, u32) {
    let (start, mut last, mut edges, mut high, mut samples) = (Instant::now(), 1, 0, 0u32, 0u32);
    while start.elapsed() < Duration::from_millis(100) {
        // SAFETY: the input register of the port, clocked
        let level = unsafe { core::ptr::read_volatile(0x5000_2010 as *const u32) } >> pin & 1;
        edges += (level > last) as u32;
        high += level;
        samples += 1;
        last = level;
    }
    (edges, (high as u64 * 1000 / samples as u64) as u32)
}
fn near(value: u32, expected: u32, per_mille: u32) -> bool {
    value.abs_diff(expected) as u64 * 1000 <= expected as u64 * per_mille as u64
}
/// How long a fixed work of the CPU takes. A single copy: its alignment changes the cycles it takes
#[inline(never)]
fn work() -> u32 {
    let start = Instant::now();
    for i in 0..2_000_000u32 {
        core::hint::black_box(i);
    }
    start.elapsed().as_micros() as u32
}

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let mut config = embassy_stm32mp13::Config::default();
    config.rcc.lse = Some(Lse::Oscillator(LseDrive::MediumLow));
    config.rcc.lsi = true;
    config.rcc.csi = true;
    config.rcc.pll4 = Some(Pll {
        source: PllSource::Hse,
        m: 2,
        n: 48,
        frac: 0,
        p: Some(12),
        q: Some(18),
        r: Some(6),
    });
    config.rcc.mux.lptim1 = mux::Lptim1sel::Lse;
    let p = embassy_stm32mp13::init(config);
    usb_log::init(spawner, p.USB_OTG_HS);
    // Whatever hangs, the board comes back
    let mut watchdog = IndependentWatchdog::new(p.IWDG1, 30_000_000);
    watchdog.unleash();
    // The log needs its port to tell where it hangs
    Timer::after_secs(2).await;

    let flags = rcc::reset_flags();
    info!(
        "reset: {:#x}, iwdg1 {}, iwdg2 {}",
        flags.bits(),
        flags.iwdg1(),
        flags.iwdg2()
    );
    rcc::clear_reset_flags();
    let clocks = rcc::clocks();
    info!("{clocks:?}");
    check!(
        clocks.pll4_p == 48_000_000 && clocks.pll4_q == 32_000_000 && clocks.pll4_r == 96_000_000,
        "PLL4: {:?} {:?} {:?}",
        clocks.pll4_p,
        clocks.pll4_q,
        clocks.pll4_r
    );

    info!("> CPU at 400 MHz");
    Timer::after_millis(100).await;
    let fast = work();
    let changed = rcc::set_cpu_frequency(mhz(400));
    let slow = work();
    let back = rcc::set_cpu_frequency(mhz(1000));
    let again = work();
    check!(
        changed.is_ok() && back.is_ok() && near(slow * 2, fast * 5, 50) && near(again, fast, 50),
        "CPU: {fast} us at 1 GHz, {slow} at 400 MHz, {again} back; {changed:?} {back:?}"
    );

    info!("> MCO1");
    Timer::after_millis(100).await;
    if let Some(prescaler) = McoPrescaler::new(1) {
        let mco = Mco::new_mco1(p.MCO1, p.PA13, rcc::Mco1Source::Lse, prescaler);
        let (edges, high) = observe(13);
        check!(
            near(edges, 3277, 5),
            "LSE on PA13: {edges} edges in 100 ms, high {high} per mille"
        );
        drop(mco);
    }

    info!("> CRC");
    Timer::after_millis(100).await;
    let mut crc1 = p.CRC1;
    let text = b"123456789";
    let mut config = crc::Config::default();
    let mut crc = |config, expected: u32, xor: u32, name| match Crc::new(crc1.reborrow(), config) {
        Ok(mut crc) => {
            let result = crc.feed_bytes(text) ^ xor;
            check!(result == expected, "{name}: {result:#x}");
        }
        Err(error) => check!(false, "{name}: {error}"),
    };
    crc(config, 0x0376_E6E7, 0, "CRC-32/MPEG-2");
    config.reverse_in = InputReverseConfig::Byte;
    config.reverse_out = true;
    crc(config, 0xCBF4_3926, 0xFFFF_FFFF, "CRC-32");
    let mut config = crc::Config::default();
    (config.poly_size, config.poly, config.init) = (PolySize::Width16, 0x1021, 0xFFFF);
    crc(config, 0x29B1, 0, "CRC-16/CCITT-FALSE");
    (config.poly_size, config.poly, config.init) = (PolySize::Width8, 0x07, 0);
    crc(config, 0xF4, 0, "CRC-8");
    (config.poly_size, config.poly) = (PolySize::Width7, 0x09);
    crc(config, 0x75, 0, "CRC-7 of the SD cards");

    info!("> RNG");
    Timer::after_millis(100).await;
    match Rng::new(p.RNG1, Irqs) {
        Ok(mut rng) => {
            let mut data = [0u8; 4096];
            let start = Instant::now();
            let result = with_timeout(Duration::from_secs(2), rng.async_fill_bytes(&mut data)).await;
            let us = start.elapsed().as_micros();
            let ones: u32 = data.iter().map(|byte| byte.count_ones()).sum();
            let mut seen = [false; 256];
            data.iter().for_each(|byte| seen[*byte as usize] = true);
            let values = seen.iter().filter(|seen| **seen).count();
            check!(
                matches!(result, Ok(Ok(()))) && ones.abs_diff(16384) < 500 && values == 256,
                "RNG: {ones} ones of 32768, {values} values, 4096 bytes in {us} us, {result:?}"
            );
            let blocking = rng.blocking_fill_bytes(&mut data[..7]);
            check!(blocking.is_ok(), "RNG, blocking: {:02x?}", &data[..7]);
        }
        Err(error) => check!(false, "RNG: {error}"),
    }

    info!("> DTS");
    Timer::after_millis(100).await;
    let mut sensor = p.DTS;
    for reference in [dts::Reference::Pclk, dts::Reference::Lse] {
        let mut config = dts::Config::default();
        config.reference = reference;
        match Dts::new(sensor.reborrow(), Irqs, config) {
            Ok(mut dts) => {
                let read = with_timeout(Duration::from_secs(1), dts.read()).await;
                let ok = matches!(read, Ok(Ok(t)) if (15.0..100.0).contains(&t));
                check!(
                    ok,
                    "die, with {reference:?}: {read:?} C, blocking {:?}",
                    dts.blocking_read()
                );
            }
            Err(error) => check!(false, "DTS with {reference:?}: {error}"),
        }
    }

    info!("> LPTIM");
    Timer::after_millis(100).await;
    match timer::Timer::new(p.LPTIM1, Irqs, hz(64)) {
        Ok(mut timer) => {
            timer.wait().await;
            let start = Instant::now();
            for _ in 0..32 {
                timer.wait().await;
            }
            let us = start.elapsed().as_micros() as u32;
            check!(
                near(us, 500_000, 2),
                "LPTIM1 on the LSE: 32 periods of 64 Hz in {us} us"
            );
        }
        Err(error) => check!(false, "LPTIM1: {error}"),
    }
    match timer::Timer::new(p.LPTIM2, Irqs, hz(1000)) {
        Ok(mut timer) => {
            timer.wait().await;
            let start = Instant::now();
            for _ in 0..100 {
                timer.wait().await;
            }
            let us = start.elapsed().as_micros() as u32;
            check!(
                near(us, 100_000, 2),
                "LPTIM2 on the HSE: 100 periods of 1 kHz in {us} us"
            );
        }
        Err(error) => check!(false, "LPTIM2: {error}"),
    }
    match Pwm::new(p.LPTIM5, p.PA3, OutputType::PushPull, hz(10_000)) {
        Ok(mut pwm) => {
            pwm.enable();
            for per_cent in [0, 25, 75, 100] {
                pwm.set_duty(pwm.max_duty() * per_cent / 100);
                Timer::after_millis(2).await;
                let (edges, high) = observe(3);
                let edges_ok = if per_cent % 100 == 0 {
                    edges <= 1
                } else {
                    near(edges, 1000, 5)
                };
                check!(
                    edges_ok && high.abs_diff(per_cent * 10) < 15,
                    "LPTIM5 on PA3 at {per_cent}%: {edges} edges in 100 ms, high {high} per mille"
                );
            }
        }
        Err(error) => check!(false, "LPTIM5: {error}"),
    }

    info!("> RTC");
    Timer::after_millis(100).await;
    match Rtc::new(p.RTC, Irqs, rtc::Config::default()) {
        Ok(mut rtc) => {
            info!(
                "RTC: set {}, now {:?}, register 10 {:?}",
                rtc.is_set(),
                rtc.now(),
                rtc.read_backup_register(10)
            );
            let eve = DateTime::from(2026, 12, 31, 23, 59, 58, 0);
            let set = eve.and_then(|eve| rtc.set_datetime(eve));
            let midnight = AlarmMatch {
                second: Some(0),
                ..Default::default()
            };
            let armed = rtc.set_alarm(Alarm::A, midnight);
            let start = Instant::now();
            let rang = with_timeout(Duration::from_secs(4), rtc.wait_for_alarm(Alarm::A)).await;
            let ms = start.elapsed().as_millis();
            let now = rtc.now();
            let new_year = matches!(now, Ok(now) if (now.year(), now.month(), now.day(), now.hour()) == (2027, 1, 1, 0)
                && now.day_of_week() == DayOfWeek::Friday);
            check!(
                set.is_ok() && armed.is_ok() && rang.is_ok() && new_year && (1900..=2010).contains(&ms),
                "alarm after {ms} ms: {now:?}"
            );
            rtc.cancel_alarm(Alarm::A);
            let started = rtc.start_wakeup(Duration::from_millis(125));
            rtc.wait_for_wakeup().await;
            let start = Instant::now();
            for _ in 0..8 {
                let _ = with_timeout(Duration::from_secs(1), rtc.wait_for_wakeup()).await;
            }
            let us = start.elapsed().as_micros() as u32;
            check!(
                started.is_ok() && near(us, 1_000_000, 2),
                "8 wake-ups of 125 ms in {us} us"
            );
            rtc.stop_wakeup();
            let (a, start) = (rtc.now(), Instant::now());
            Timer::after_millis(300).await;
            let (b, ms) = (rtc.now(), start.elapsed().as_millis());
            info!("{ms} ms from {a:?} to {b:?}");
            check!(
                rtc.write_backup_register(10, 0x1234_5678),
                "register 10 written: for the next run"
            );
        }
        Err(error) => check!(false, "RTC: {error}"),
    }

    info!("> IWDG2: 3 s, its early interrupt 1 s before");
    Timer::after_millis(200).await;
    let mut second = IndependentWatchdog::new(p.IWDG2, 3_000_000);
    second.unleash();
    let start = Instant::now();
    second.wait_early_wakeup(Irqs, 1_000_000).await;
    let ms = start.elapsed().as_millis();
    check!(
        (1700..=2300).contains(&ms),
        "early interrupt after {ms} ms: a reset by the IWDG2 in 1 s"
    );
    // Only seen if it does not reset
    Timer::after_millis(1500).await;
    check!(false, "no reset by the IWDG2");
    loop {
        Timer::after_secs(1).await;
    }
}
