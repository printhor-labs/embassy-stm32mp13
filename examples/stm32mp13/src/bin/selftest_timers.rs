//! Checks the timers on the ODYSSEY-STM32MP135D, with nothing connected: `ok` or `FAIL` in each line. The timers
//! capture each other inside of the MCU, and the pull resistors make the edges of the inputs. It drives the pins
//! PA3, PA5, PA7, PB10, PD13, PE4, PE10, PF9 and PH11 of the header, and uses PA0 and PA6 as inputs
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use core::sync::atomic::{AtomicU32, Ordering};

use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_stm32mp13::gpio::{OutputType, Pull};
use embassy_stm32mp13::interrupt::Priority;
use embassy_stm32mp13::rcc::{self, Lse, LseDrive, Mco, McoPrescaler};
use embassy_stm32mp13::time::{khz, mhz};
use embassy_stm32mp13::timer::complementary_pwm::{
    BreakInputPolarity, ComplementaryPwm, ComplementaryPwmPin, IdlePolarity,
};
use embassy_stm32mp13::timer::input_capture::{CapturePin, InputCapture, Tim15Input1, Tim16Input, Tim17Input};
use embassy_stm32mp13::timer::one_pulse::{ExternalTriggerPolarity, OnePulse, TriggerPin};
use embassy_stm32mp13::timer::pwm_input::PwmInput;
use embassy_stm32mp13::timer::qei::{self, Direction, Qei};
use embassy_stm32mp13::timer::simple_pwm::{CountingMode, PwmPin, SimplePwm};
use embassy_stm32mp13::timer::tick::TickTimer;
use embassy_stm32mp13::timer::{
    CaptureCompareInterruptHandler, Ch1, Ch2, Ch3, Channel, FilterValue, InputCaptureMode, InputTISelection,
    MasterMode, OutputPolarity, TriggerSource,
};
use embassy_stm32mp13::wdg::IndependentWatchdog;
use embassy_stm32mp13::{bind_interrupts, dma, dma_buffer, peripherals};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use log::info;

bind_interrupts!(struct Irqs {
    TIM2 => CaptureCompareInterruptHandler<peripherals::TIM2>;
    TIM3 => CaptureCompareInterruptHandler<peripherals::TIM3>;
    TIM5 => CaptureCompareInterruptHandler<peripherals::TIM5>;
    TIM15 => CaptureCompareInterruptHandler<peripherals::TIM15>;
    TIM16 => CaptureCompareInterruptHandler<peripherals::TIM16>;
    TIM17 => CaptureCompareInterruptHandler<peripherals::TIM17>;
    DMA1_STREAM0 => dma::InterruptHandler<peripherals::DMA1_CH0>;
});

static TICKS: AtomicU32 = AtomicU32::new(0);
macro_rules! ticks {
    ($($timer:ident $interrupt:ident),*) => {$(
        #[unsafe(no_mangle)]
        extern "C" fn $interrupt() {
            // SAFETY: the interrupt is only enabled by the timer, once it exists
            unsafe { TickTimer::<peripherals::$timer>::steal() }.clear();
            TICKS.fetch_add(1, Ordering::Relaxed);
        }
    )*};
}
ticks!(TIM1 TIM1_UP, TIM8 TIM8_UP, TIM4 TIM4, TIM6 TIM6, TIM7 TIM7, TIM12 TIM12, TIM13 TIM13, TIM14 TIM14);

macro_rules! check {
    ($ok:expr, $($arg:tt)*) => {
        info!("{} {}", if $ok { "ok  " } else { "FAIL" }, format_args!($($arg)*))
    };
}

const A: u32 = 0;
const B: u32 = 1;
const D: u32 = 3;
const E: u32 = 4;
const F: u32 = 5;
const H: u32 = 7;
/// The level of a pin, whatever drives it
fn level(port: u32, pin: u32) -> u32 {
    // SAFETY: the input register of a clocked port
    unsafe { core::ptr::read_volatile((0x5000_2010 + 0x1000 * port) as *const u32) >> pin & 1 }
}
/// Moves an input by its pull resistor
fn pull(port: u32, pin: u32, high: bool) {
    let register = (0x5000_200C + 0x1000 * port) as *mut u32;
    critical_section::with(|_| {
        // SAFETY: the register of the pull resistors of a clocked port, with no other access meanwhile
        unsafe {
            let value = register.read_volatile() & !(0b11 << (2 * pin));
            register.write_volatile(value | if high { 0b01 } else { 0b10 } << (2 * pin));
        }
    })
}
/// The rising edges of a pin in 20 ms, and the part of the time it is high, per mille
fn observe(port: u32, pin: u32) -> (u32, u32) {
    let (start, mut last, mut edges, mut high, mut samples) = (Instant::now(), 1, 0, 0u32, 0u32);
    while start.elapsed() < Duration::from_millis(20) {
        let level = level(port, pin);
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
/// When a pin rises and falls, in us from now
fn pulse(port: u32, pin: u32) -> Option<(u32, u32)> {
    let start = Instant::now();
    let wait = |wanted| {
        while level(port, pin) != wanted {
            if start.elapsed() > Duration::from_millis(5) {
                return None;
            }
        }
        Some(start.elapsed().as_micros() as u32)
    };
    Some((wait(1)?, wait(0)?))
}

macro_rules! tick {
    ($p:ident, $($timer:ident),*) => {$(
        // SAFETY: nothing uses it now
        let timer = TickTimer::new(unsafe { peripherals::$timer::steal() }, 1, Priority::P2);
        timer.set_period(timer.clock().0 / 10_000);
        TICKS.store(0, Ordering::Relaxed);
        timer.resume();
        Timer::after_millis(20).await;
        timer.pause();
        let ticks = TICKS.load(Ordering::Relaxed);
        check!((199..=202).contains(&ticks), "{}: {ticks} ticks of 10 kHz in 20 ms", stringify!($timer));
    )*};
}
macro_rules! pwm {
    ($($timer:ident $port:ident $number:literal $pin:ident $channel:ident ($($ch:tt)*);)*) => {$({
        // SAFETY: nothing uses them now
        let (timer, pin) = unsafe { (peripherals::$timer::steal(), peripherals::$pin::steal()) };
        let pin = Some(PwmPin::<_, $channel>::new(pin, OutputType::PushPull));
        let mut pwm = pwm!(@new timer, pin, $($ch)*);
        pwm.set_duty(Channel::$channel, pwm.max_duty() / 4);
        pwm.enable(Channel::$channel);
        Timer::after_millis(1).await;
        let (edges, high) = observe($port, $number);
        pwm.set_polarity(Channel::$channel, OutputPolarity::ActiveLow);
        let (_, inverted) = observe($port, $number);
        check!(
            near(edges, 200, 10) && high.abs_diff(250) < 15 && inverted.abs_diff(750) < 15,
            "PWM {} on {}: {edges} edges in 20 ms, high {high} per mille, inverted {inverted}",
            stringify!($timer), stringify!($pin)
        );
    })*};
    (@new $timer:ident, $pin:ident, 1) => { SimplePwm::new($timer, $pin, None, None, None, khz(10), CountingMode::EdgeAlignedUp) };
    (@new $timer:ident, $pin:ident, 2) => { SimplePwm::new($timer, None, $pin, None, None, khz(10), CountingMode::EdgeAlignedUp) };
    (@new $timer:ident, $pin:ident, 3) => { SimplePwm::new($timer, None, None, $pin, None, khz(10), CountingMode::EdgeAlignedUp) };
}

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let mut config = embassy_stm32mp13::Config::default();
    config.rcc.lse = Some(Lse::Oscillator(LseDrive::MediumLow));
    let mut p = embassy_stm32mp13::init(config);
    usb_log::init(spawner, p.USB_OTG_HS);
    // Whatever hangs, the board comes back
    let mut watchdog = IndependentWatchdog::new(p.IWDG1, 30_000_000);
    watchdog.unleash();
    Timer::after_secs(2).await;
    let clocks = rcc::clocks();
    info!("timers: {:?} {:?} {:?}", clocks.timg1, clocks.timg2, clocks.timg3);

    info!("> periodic interrupts");
    Timer::after_millis(50).await;
    tick!(p, TIM1, TIM4, TIM6, TIM7, TIM8, TIM12, TIM13, TIM14);

    info!("> PWM");
    Timer::after_millis(50).await;
    pwm! {
        TIM1 E 10 PE10 Ch2 (2);
        TIM2 B 10 PB10 Ch3 (3);
        TIM3 A 7 PA7 Ch2 (2);
        TIM4 D 13 PD13 Ch2 (2);
        TIM5 H 11 PH11 Ch2 (2);
        TIM8 A 5 PA5 Ch1 (1);
        TIM13 A 6 PA6 Ch1 (1);
        TIM14 A 7 PA7 Ch1 (1);
        TIM15 A 3 PA3 Ch2 (2);
        TIM17 F 9 PF9 Ch1 (1);
    }

    info!("> complementary PWM, TIM1: PF9 and PA7");
    Timer::after_millis(50).await;
    {
        let ch1 = PwmPin::new(p.PF9.reborrow(), OutputType::PushPull);
        let ch1n = ComplementaryPwmPin::new(p.PA7.reborrow(), OutputType::PushPull);
        let mut pwm = ComplementaryPwm::new(
            p.TIM1.reborrow(),
            Some(ch1),
            Some(ch1n),
            None,
            None,
            None,
            None,
            None,
            None,
            khz(10),
            CountingMode::EdgeAlignedUp,
        );
        // 10 us of the 100
        let dead = clocks.timg2 / 100_000;
        pwm.set_dead_time(dead as u16);
        pwm.set_duty(Channel::Ch1, pwm.max_duty() / 2);
        pwm.enable(Channel::Ch1);
        Timer::after_millis(1).await;
        let (start, mut both, mut none, mut samples) = (Instant::now(), 0u32, 0u32, 0u32);
        while start.elapsed() < Duration::from_millis(20) {
            let (main, other) = (level(F, 9), level(A, 7));
            both += main & other;
            none += (main | other) ^ 1;
            samples += 1;
        }
        let none = none * 1000 / samples;
        let ((edges, high), (_, high_n)) = (observe(F, 9), observe(A, 7));
        check!(
            both == 0 && none.abs_diff(200) < 15 && high.abs_diff(400) < 15 && high_n.abs_diff(400) < 15,
            "dead time {} of {dead} cycles: {edges} edges, high {high} and {high_n} per mille, none {none}, both {both}",
            pwm.dead_time()
        );
        pwm.set_output_idle_state(&[Channel::Ch1], IdlePolarity::OisnActive);
        pwm.trigger_software_break(0);
        Timer::after_millis(1).await;
        let (off, off_n) = (observe(F, 9), observe(A, 7));
        let broken = pwm.break_occurred() && !pwm.master_output_enable();
        pwm.clear_break();
        pwm.set_master_output_enable(true);
        Timer::after_millis(1).await;
        let (_, again) = observe(F, 9);
        check!(
            broken && off == (0, 0) && off_n == (0, 1000) && again.abs_diff(400) < 15,
            "software break: {off:?} and {off_n:?}, idle level of the second one high; {again} per mille again"
        );
    }

    info!("> break input, TIM15: PA0, PA3");
    Timer::after_millis(50).await;
    {
        let ch2 = PwmPin::new(p.PA3.reborrow(), OutputType::PushPull);
        let mut pwm = ComplementaryPwm::new(
            p.TIM15.reborrow(),
            None,
            None,
            Some(ch2),
            None,
            None,
            None,
            None,
            None,
            khz(10),
            CountingMode::EdgeAlignedUp,
        );
        let polarity = BreakInputPolarity::ActiveHigh;
        pwm.set_break_input(p.PA0.reborrow(), Pull::Down, polarity, FilterValue::FCK_INT_N8);
        pwm.set_duty(Channel::Ch2, pwm.max_duty() / 2);
        pwm.enable(Channel::Ch2);
        Timer::after_millis(1).await;
        let (before, early) = (observe(A, 3), pwm.break_occurred());
        pull(A, 0, true);
        Timer::after_millis(1).await;
        let (during, broken) = (observe(A, 3), pwm.break_occurred());
        pull(A, 0, false);
        Timer::after_millis(1).await;
        let after = observe(A, 3);
        pwm.clear_break();
        pwm.set_automatic_output_enable(true);
        Timer::after_millis(1).await;
        let automatic = observe(A, 3);
        check!(
            near(before.0, 200, 10) && !early && broken && during.0 == 0 && after.0 == 0 && near(automatic.0, 200, 10),
            "edges in 20 ms: {} before, {} during, {} after, {} with the automatic output",
            before.0,
            during.0,
            after.0,
            automatic.0
        );
    }

    info!("> capture, TIM15 of the TIM3 and of PA5 (TIM2)");
    Timer::after_millis(50).await;
    {
        let limit = Duration::from_millis(100);
        let mut capture = InputCapture::new(
            p.TIM15.reborrow(),
            None,
            None,
            None,
            None,
            Irqs,
            mhz(1),
            CountingMode::EdgeAlignedUp,
        );
        let tick = capture.frequency().0;
        {
            let mut master = SimplePwm::new(
                p.TIM3.reborrow(),
                None,
                None,
                None,
                None,
                khz(1),
                CountingMode::EdgeAlignedUp,
            );
            master.set_master_mode(MasterMode::Update);
            capture.set_trigger_source(TriggerSource::ITR1);
            capture.set_input_capture_mode(Channel::Ch1, InputTISelection::TRC, InputCaptureMode::Rising);
            capture.try_capture(Channel::Ch1);
            let mut counts = [0; 3];
            for count in &mut counts {
                let start = Instant::now();
                while start.elapsed() < limit {
                    if let Some(value) = capture.try_capture(Channel::Ch1) {
                        *count = value;
                        break;
                    }
                }
            }
            let period = counts[2].wrapping_sub(counts[1]) & 0xFFFF;
            check!(
                near(period, tick / 1000, 2),
                "TRGO of the TIM3: {period} counts of {tick} Hz in 1 ms"
            );
        }
        let ch1 = PwmPin::<_, Ch1>::new(p.PA5.reborrow(), OutputType::PushPull);
        let mut pwm = SimplePwm::new(
            p.TIM2.reborrow(),
            Some(ch1),
            None,
            None,
            None,
            khz(1),
            CountingMode::EdgeAlignedUp,
        );
        pwm.set_duty(Channel::Ch1, pwm.max_duty() * 3 / 10);
        pwm.enable(Channel::Ch1);
        capture.set_input1(Tim15Input1::Tim2Ch1);
        let edges = async {
            let rise = capture.wait_for_rising_edge(Channel::Ch1).await;
            let fall = capture.wait_for_falling_edge(Channel::Ch1).await;
            let next = capture.wait_for_rising_edge(Channel::Ch1).await;
            (fall.wrapping_sub(rise) & 0xFFFF, next.wrapping_sub(rise) & 0xFFFF)
        };
        let result = with_timeout(limit, edges).await;
        check!(
            matches!(result, Ok((width, period)) if near(width, tick * 3 / 10_000, 5) && near(period, tick / 1000, 2)),
            "PWM of 1 kHz, 30%: width and period {result:?}"
        );
        // 5 us between edges: no program could follow it one by one with this counter
        pwm.set_frequency(khz(100));
        pwm.set_duty(Channel::Ch1, pwm.max_duty() / 2);
        let buffer = dma_buffer!(u16, 64);
        let received = with_timeout(
            limit,
            capture.receive_waveform::<Ch1, _, _>(p.DMA1_CH0.reborrow(), Irqs, buffer),
        )
        .await;
        let total = buffer[63].wrapping_sub(buffer[0]);
        let even = buffer.windows(2).all(|w| (4..=6).contains(&w[1].wrapping_sub(w[0])));
        check!(
            matches!(received, Ok(Ok(()))) && even && near(total as u32, 315, 5),
            "64 edges of 100 kHz by DMA: {received:?}, {total} us between the first and the last"
        );
    }
    {
        let mut capture = InputCapture::new(
            p.TIM16.reborrow(),
            None,
            None,
            None,
            None,
            Irqs,
            mhz(100),
            CountingMode::EdgeAlignedUp,
        );
        capture.set_input1(Tim16Input::Lse);
        capture.set_input_capture_prescaler(Channel::Ch1, 3);
        let tick = capture.frequency().0;
        let edges = async {
            let first = capture.wait_for_rising_edge(Channel::Ch1).await;
            capture.wait_for_rising_edge(Channel::Ch1).await.wrapping_sub(first) & 0xFFFF
        };
        let period = with_timeout(Duration::from_millis(100), edges).await;
        let expected = (tick as u64 * 8 / 32_768) as u32;
        check!(
            matches!(period, Ok(period) if near(period, expected, 2)),
            "TIM16, 8 periods of the LSE: {period:?} counts of {tick} Hz, {expected} expected"
        );
    }
    if let Some(prescaler) = McoPrescaler::new(1) {
        let mco = Mco::new_mco1(p.MCO1, p.PA13, rcc::Mco1Source::Lse, prescaler);
        let mut capture = InputCapture::new(
            p.TIM17.reborrow(),
            None,
            None,
            None,
            None,
            Irqs,
            mhz(100),
            CountingMode::EdgeAlignedUp,
        );
        capture.set_input1(Tim17Input::Mco1);
        let tick = capture.frequency().0;
        let edges = async {
            let rise = capture.wait_for_rising_edge(Channel::Ch1).await;
            let fall = capture.wait_for_falling_edge(Channel::Ch1).await;
            let next = capture.wait_for_rising_edge(Channel::Ch1).await;
            (fall.wrapping_sub(rise) & 0xFFFF, next.wrapping_sub(rise) & 0xFFFF)
        };
        let result = with_timeout(Duration::from_millis(100), edges).await;
        let expected = tick / 32_768;
        // The LSE is not high half of its period
        check!(
            matches!(result, Ok((high, period)) if high < period && near(period, expected, 5)),
            "TIM17, the LSE by the MCO1: high and period {result:?} counts, a period of {expected} expected"
        );
        drop(mco);
    }

    info!("> capture and PWM input, on pins moved by their pull resistors");
    Timer::after_millis(50).await;
    {
        let pin = CapturePin::<_, Ch2>::new(p.PH11.reborrow(), Pull::Down);
        let mut capture = InputCapture::new(
            p.TIM5.reborrow(),
            None,
            Some(pin),
            None,
            None,
            Irqs,
            mhz(1),
            CountingMode::EdgeAlignedUp,
        );
        let (result, ()) = join(
            with_timeout(Duration::from_millis(100), async {
                let rise = capture.wait_for_any_edge(Channel::Ch2).await;
                capture.wait_for_any_edge(Channel::Ch2).await.wrapping_sub(rise)
            }),
            async {
                Timer::after_millis(1).await;
                pull(H, 11, true);
                Timer::after_millis(2).await;
                pull(H, 11, false);
            },
        )
        .await;
        check!(
            matches!(result, Ok(us) if near(us, 2000, 20)),
            "TIM5, PH11: {result:?} us between both edges, 2000 expected"
        );
    }
    macro_rules! pwm_input {
        ($input:expr, $port:ident, $number:literal, $name:literal) => {{
            let mut input = $input;
            input.enable();
            for _ in 0..4 {
                pull($port, $number, true);
                Timer::after_millis(1).await;
                pull($port, $number, false);
                Timer::after_millis(3).await;
            }
            let (period, width, duty) = (input.period_ticks(), input.width_ticks(), input.duty_cycle());
            check!(
                near(period, 4000, 20) && near(width, 1000, 40),
                "PWM input, {}: period {period} us, width {width} us, {duty}%",
                $name
            );
        }};
    }
    pwm_input!(
        PwmInput::new_ch2(p.TIM5.reborrow(), p.PH11.reborrow(), Irqs, Pull::Down, mhz(1)),
        H,
        11,
        "TIM5, PH11"
    );
    pwm_input!(
        PwmInput::new_ch1(p.TIM3.reborrow(), p.PA6.reborrow(), Irqs, Pull::Down, mhz(1)),
        A,
        6,
        "TIM3, PA6"
    );

    info!("> encoder, TIM3: PA6 and PA7");
    Timer::after_millis(50).await;
    {
        let mut config = qei::Config::default();
        (config.ch1_pull, config.ch2_pull) = (Pull::Down, Pull::Down);
        config.filter = FilterValue::FCK_INT_N8;
        let mut qei = Qei::new(p.TIM3.reborrow(), p.PA6.reborrow(), p.PA7.reborrow(), config);
        qei.set_count(100);
        let steps = [(6, true), (7, true), (6, false), (7, false)];
        for _ in 0..10 {
            for (pin, high) in steps {
                pull(A, pin, high);
                Timer::after_micros(50).await;
            }
        }
        let (up, direction_up) = (qei.count(), qei.read_direction());
        for _ in 0..15 {
            for (pin, high) in [(7, true), (6, true), (7, false), (6, false)] {
                pull(A, pin, high);
                Timer::after_micros(50).await;
            }
        }
        let (down, direction_down) = (qei.count(), qei.read_direction());
        check!(
            (up, down) == (140, 80)
                && direction_up == Direction::Upcounting
                && direction_down == Direction::Downcounting,
            "from 100, 10 periods: {up} {direction_up:?}; 15 back: {down} {direction_down:?}"
        );
    }

    info!("> one pulse");
    Timer::after_millis(50).await;
    macro_rules! one_pulse {
        ($pulse:expr, $channel:ident, $port:ident, $number:tt, $trigger:expr, $name:literal) => {{
            let mut pulse = $pulse;
            let output = PwmPin::<_, $channel>::new(one_pulse!(@pin $port $number), OutputType::PushPull);
            pulse.set_output(output, 100);
            Timer::after_millis(1).await;
            let idle = (level($port, $number), pulse.is_busy());
            let trigger: fn(&mut _) = $trigger;
            trigger(&mut pulse);
            let first = self::pulse($port, $number);
            let after = observe($port, $number);
            check!(
                idle == (0, false)
                    && after == (0, 0)
                    && matches!(first, Some((rise, fall)) if rise.abs_diff(100) < 5 && (fall - rise).abs_diff(200) < 3),
                "{}: high from {first:?} us, 100 to 300 expected; then {after:?}",
                $name
            );
        }};
        (@pin A 3) => { p.PA3.reborrow() };
        (@pin A 7) => { p.PA7.reborrow() };
        (@pin B 10) => { p.PB10.reborrow() };
    }
    one_pulse!(
        OnePulse::new(p.TIM15.reborrow(), Irqs, mhz(1), 300),
        Ch2,
        A,
        3,
        |pulse| OnePulse::trigger(pulse),
        "TIM15, by the program"
    );
    one_pulse!(
        OnePulse::new_ch1(
            p.TIM3.reborrow(),
            TriggerPin::new(p.PA6.reborrow(), Pull::Down),
            Irqs,
            mhz(1),
            300,
            InputCaptureMode::Rising
        ),
        Ch2,
        A,
        7,
        |_| pull(A, 6, true),
        "TIM3, by PA6"
    );
    one_pulse!(
        OnePulse::new_ext(
            p.TIM2.reborrow(),
            TriggerPin::new_external(p.PA5.reborrow(), Pull::Down),
            Irqs,
            mhz(1),
            300,
            ExternalTriggerPolarity::Rising
        ),
        Ch3,
        B,
        10,
        |_| pull(A, 5, true),
        "TIM2, by its external trigger, PA5"
    );
    info!("[end]");
    loop {
        watchdog.pet();
        Timer::after_secs(1).await;
    }
}
