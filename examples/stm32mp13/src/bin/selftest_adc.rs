//! Checks both ADC on the ODYSSEY-STM32MP135D, with nothing connected: `ok` or `FAIL` in each line. It measures the
//! internal reference, the supplies of the MCU and the pins PA3, PA6 and PA7 of the header, which it charges by
//! their pull resistors
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::adc::{
    self, Adc, AnyAdcChannel, Averaging, ConversionMode, Exten, InjectedTrigger, RegularTrigger, Resolution,
    SampleTime, WatchdogChannels,
};
use embassy_stm32mp13::interrupt::Priority;
use embassy_stm32mp13::timer::MasterMode;
use embassy_stm32mp13::timer::tick::TickTimer;
use embassy_stm32mp13::wdg::IndependentWatchdog;
use embassy_stm32mp13::{bind_interrupts, cpu, dma, dma_buffer, peripherals};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use log::info;

bind_interrupts!(struct Irqs {
    ADC1 => adc::InterruptHandler<peripherals::ADC1>;
    ADC2 => adc::InterruptHandler<peripherals::ADC2>;
    DMA1_STREAM0 => dma::InterruptHandler<peripherals::DMA1_CH0>;
});

#[unsafe(no_mangle)]
extern "C" fn TIM6() {
    // SAFETY: the interrupt is only enabled by the timer, once it exists
    unsafe { TickTimer::<peripherals::TIM6>::steal() }.clear();
}

macro_rules! check {
    ($ok:expr, $($arg:tt)*) => {
        info!("{} {}", if $ok { "ok  " } else { "FAIL" }, format_args!($($arg)*))
    };
}
fn near(value: u32, expected: u32, per_mille: u32) -> bool {
    value.abs_diff(expected) as u64 * 1000 <= expected as u64 * per_mille as u64
}
/// Charges the pins PA3, PA6 and PA7 by their pull-ups for some turns of a loop, from 0 V: only those of the mask. It
/// leaves those as analog inputs in the air, and the others held at 0 V by their pull-downs
fn charge(pins: u32, turns: u32) {
    /// Each pin has two bits in the registers
    const fn both(pins: u32, value: u32) -> u32 {
        ((pins >> 3 & 1) * value) << 6 | ((pins >> 6 & 1) * value) << 12 | ((pins >> 7 & 1) * value) << 14
    }
    const ALL: u32 = PA3 | PA6 | PA7;
    let set = |register: u32, value: u32| {
        let register = (0x5000_2000 + register) as *mut u32;
        // SAFETY: a register of a clocked port, with no other access meanwhile
        unsafe {
            register.write_volatile(register.read_volatile() & !both(ALL, 0b11) | value);
            register.read_volatile();
        }
    };
    const MODER: u32 = 0x00;
    const PUPDR: u32 = 0x0C;
    critical_section::with(|_| {
        set(MODER, 0);
        set(PUPDR, both(ALL, 0b10));
        cpu::delay_us(100);
        set(PUPDR, both(ALL & !pins, 0b10) | both(pins, 0b01));
        for i in 0..turns {
            core::hint::black_box(i);
        }
        set(PUPDR, both(ALL & !pins, 0b10));
        set(MODER, both(ALL, 0b11));
    })
}
const PA3: u32 = 1 << 3;
const PA6: u32 = 1 << 6;
const PA7: u32 = 1 << 7;

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let mut p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);
    // Whatever hangs, the board comes back
    let mut watchdog = IndependentWatchdog::new(p.IWDG1, 30_000_000);
    watchdog.unleash();
    Timer::after_secs(2).await;
    let limit = Duration::from_millis(200);
    let calibration = Adc::vrefint_calibration() as u32;

    info!("> resolutions");
    Timer::after_millis(50).await;
    let mut vdda = 0;
    for (resolution, averaging, extra_bits) in [
        (Resolution::BITS12, Averaging::Samples16, 0),
        (Resolution::BITS12, Averaging::Disabled, 0),
        (Resolution::BITS12, Averaging::Samples256, 4),
        (Resolution::BITS10, Averaging::Samples4, 0),
        (Resolution::BITS8, Averaging::Disabled, 0),
        (Resolution::BITS6, Averaging::Samples2, 1),
    ] {
        let mut config = adc::Config::default();
        (config.resolution, config.averaging, config.extra_bits) = (resolution, averaging, extra_bits);
        match Adc::new_with_config(p.ADC1.reborrow(), Irqs, config) {
            Ok(mut adc) => {
                let mut vrefint = adc.enable_vrefint();
                Timer::after_millis(1).await;
                let value = with_timeout(limit, adc.read(&mut vrefint)).await.ok();
                let full = (resolution.max_count() as u32 + 1) << extra_bits;
                let expected = calibration * adc::VREF_CALIB_MV / 4096;
                if vdda == 0 {
                    vdda = expected * 4096 / value.unwrap_or(1).max(1) as u32;
                }
                let count = value.unwrap_or(0) as u32;
                let ideal = expected * full / vdda;
                check!(
                    count.abs_diff(ideal) <= ideal / 100 + 2,
                    "{resolution:?} {averaging:?} +{extra_bits}: {value:?}, {ideal} expected"
                );
            }
            Err(error) => check!(false, "{resolution:?}: {error}"),
        }
    }
    check!((1700..=1900).contains(&vdda), "reference: {vdda} mV");
    let mut config = adc::Config::default();
    (config.averaging, config.extra_bits) = (Averaging::Samples2, 2);
    let refused = Adc::new_with_config(p.ADC1.reborrow(), Irqs, config).err();
    check!(refused.is_some(), "2 extra bits of 2 samples: {refused:?}");

    info!("> pins PA3, and PA7 against PA6");
    Timer::after_millis(50).await;
    {
        let mut config = adc::Config::default();
        (config.averaging, config.sample_time) = (Averaging::Disabled, SampleTime::CYCLES47_5);
        if let Ok(mut adc) = Adc::new_with_config(p.ADC1.reborrow(), Irqs, config) {
            // The first readings share the charge of what the ADC sampled before
            let mut read = |channel: &mut AnyAdcChannel<'_, _>, pins, turns| {
                let mut value = 0;
                for _ in 0..8 {
                    charge(pins, turns);
                    value = adc.blocking_read(channel);
                }
                value
            };
            let low = read(&mut AnyAdcChannel::new(p.PA3.reborrow()), 0, 0);
            check!(low < 40, "PA3 at 0 V: {low}");
            let mut turns = 0;
            let mut level = 0;
            while turns < 10_000 && level < 1200 {
                turns += 2;
                level = read(&mut AnyAdcChannel::new(p.PA7.reborrow()), PA7, turns);
            }
            check!((1200..3500).contains(&level), "PA7 charged {turns} turns: {level}");
            let mut pair = AnyAdcChannel::new_differential(p.PA7.reborrow(), p.PA6.reborrow());
            let zero = read(&mut pair, 0, 0);
            check!(
                zero.abs_diff(2048) < 30,
                "PA7 - PA6, both at 0 V: {zero}, 2048 expected"
            );
            // A pin in the air loses charge at each reading: only which way it goes
            let (above, below) = (read(&mut pair, PA7, turns), read(&mut pair, PA6, turns));
            check!(
                above > zero + 500 && below < zero - 500,
                "PA7 - PA6: {above} with PA7 charged, {below} with PA6"
            );
        }
    }

    info!("> ADC2: supplies and temperature");
    Timer::after_millis(50).await;
    {
        let mut adc = Adc::new(p.ADC2.reborrow(), Irqs);
        let mut vrefint = adc.enable_vrefint();
        let mut channels = [
            ("VDDCORE", adc.enable_vddcore(), 1, 1150..=1350),
            ("VDDCPU", adc.enable_vddcpu(), 1, 1150..=1450),
            ("VDDQ_DDR", adc.enable_vddq_ddr(), 1, 1280..=1430),
            ("VBAT", adc.enable_vbat(), 4, 2900..=3500),
        ];
        let mut temperature = adc.enable_temperature();
        Timer::after_millis(1).await;
        let reference = adc.read(&mut vrefint).await as u32;
        let vref = adc::VREF_CALIB_MV * calibration / reference.max(1);
        check!(near(vref, vdda, 10), "reference by the ADC2: {vref} mV");
        for (name, channel, factor, expected) in &mut channels {
            let millivolts = adc.read(channel).await as u32 * vref / 4095 * *factor;
            check!(expected.contains(&millivolts), "{name}: {millivolts} mV");
        }
        let sample = adc.read(&mut temperature).await;
        let degrees = Adc::to_degrees_centigrade(sample, vref);
        check!((20.0..80.0).contains(&degrees), "die: {degrees} C ({sample})");
        adc.disable_vbat();

        let [(_, core, ..), (_, cpu, ..), ..] = &mut channels;
        let time = SampleTime::CYCLES247_5;
        let readings = dma_buffer!(u16, 12);
        let sequence = [(&mut vrefint, time), (core, time), (cpu, time)];
        let result = with_timeout(
            limit,
            adc.read_sequence(p.DMA1_CH0.reborrow(), Irqs, sequence.into_iter(), readings),
        )
        .await;
        let first = [readings[0], readings[1], readings[2]];
        let same = readings
            .iter()
            .enumerate()
            .all(|(i, v)| near(*v as u32, first[i % 3] as u32, 15));
        check!(
            matches!(result, Ok(Ok(()))) && same && near(first[0] as u32, reference, 10),
            "sequence of 3, 4 times by DMA: {result:?} {readings:?}"
        );
        let wrong = adc
            .read_sequence(
                p.DMA1_CH0.reborrow(),
                Irqs,
                [(&mut vrefint, time)].into_iter(),
                &mut readings[..0],
            )
            .await;
        check!(wrong == Err(adc::Error::Buffer), "an empty buffer: {wrong:?}");

        let window = WatchdogChannels::from_channel(&vrefint);
        let (low, high) = (reference as u16 - 100, reference as u16 + 100);
        let quiet = with_timeout(Duration::from_millis(50), adc.monitor_watchdog(window, low, high)).await;
        let fired = with_timeout(limit, adc.monitor_watchdog(window, 0, low)).await;
        let after = adc.read(&mut vrefint).await as u32;
        check!(
            quiet.is_err() && matches!(fired, Ok(Ok(v)) if v > low) && near(after, reference, 10),
            "watchdog: inside {quiet:?}, above {fired:?}, a reading after {after}"
        );
    }

    info!("> circular buffer, by the TIM6 at 2 kHz, and injected conversions");
    Timer::after_millis(50).await;
    let timer = TickTimer::new(p.TIM6, 1, Priority::P2);
    timer.set_period(timer.clock().0 / 2000);
    timer.set_master_mode(MasterMode::Update);
    let time = SampleTime::CYCLES47_5;
    macro_rules! ring {
        ($mode:expr, $trigger:expr, $len:literal, $ring:ident, $injected:ident, $body:block) => {{
            let mut config = adc::Config::default();
            config.averaging = Averaging::Disabled;
            match Adc::new_with_config(p.ADC2.reborrow(), Irqs, config) {
                Ok(mut adc) => {
                    let sequence = [
                        (adc.enable_vrefint(), SampleTime::CYCLES247_5),
                        (adc.enable_vddcore(), time),
                        (adc.enable_vbat(), SampleTime::CYCLES640_5),
                    ];
                    let extra = [
                        (adc.enable_vddq_ddr(), time),
                        (adc.enable_vrefint(), SampleTime::CYCLES247_5),
                    ];
                    Timer::after_millis(1).await;
                    let buffer = dma_buffer!(u16, $len);
                    let dma = p.DMA1_CH0.reborrow();
                    let both = adc.into_ring_buffered_and_injected(
                        dma,
                        Irqs,
                        buffer,
                        sequence.into_iter(),
                        $mode,
                        extra,
                        $trigger,
                    );
                    match both {
                        Ok((mut $ring, mut $injected)) => $body,
                        Err(error) => check!(false, "circular buffer: {error}"),
                    }
                }
                Err(error) => check!(false, "ADC2: {error}"),
            }
        }};
    }
    // Each channel in its place
    fn aligned(frames: &[u16], first: &[u16; 3]) -> bool {
        frames
            .chunks(3)
            .all(|frame| frame.iter().zip(first).all(|(v, f)| near(*v as u32, *f as u32, 25)))
    }
    let mut first = [0u16; 3];
    ring!(
        ConversionMode::Triggered(RegularTrigger::Tim6Trgo, Exten::RISING),
        None,
        60,
        ring,
        injected,
        {
            timer.resume();
            let mut frames = [0u16; 30];
            let mut result = with_timeout(limit, ring.read(&mut frames)).await;
            first = [frames[0], frames[1], frames[2]];
            let (start, mut good) = (Instant::now(), aligned(&frames, &first));
            let mut other = [0; 2];
            for _ in 0..10 {
                result = with_timeout(limit, ring.read(&mut frames)).await;
                good &= matches!(result, Ok(Ok(()))) && aligned(&frames, &first);
                other = injected.read().await;
            }
            let us = start.elapsed().as_micros() as u32;
            check!(
                good && near(us, 50_000, 20),
                "100 sequences of 2 kHz in {us} us: {result:?} {first:?}"
            );
            check!(
                near(other[1] as u32, first[0] as u32, 20),
                "injected by the program meanwhile: {other:?}"
            );
            // 20 sequences fit, and 60 come
            Timer::after_millis(30).await;
            let late = with_timeout(limit, ring.read(&mut frames)).await;
            let then = with_timeout(limit, ring.read(&mut frames)).await;
            check!(
                late == Ok(Err(adc::Error::Overrun)) && then == Ok(Ok(())) && aligned(&frames, &first),
                "a late program: {late:?}, then {then:?} {:?}",
                &frames[..3]
            );
            timer.pause();
        }
    );
    ring!(
        ConversionMode::Continuous,
        Some((InjectedTrigger::Tim6Trgo, Exten::RISING)),
        1200,
        ring,
        injected,
        {
            timer.resume();
            let mut frames = [0u16; 600];
            let (start, mut good) = (Instant::now(), true);
            for _ in 0..50 {
                let result = with_timeout(limit, ring.read(&mut frames)).await;
                good &= result == Ok(Ok(())) && aligned(&frames, &first);
            }
            let us = start.elapsed().as_micros();
            check!(good, "continuous: 10000 sequences in {us} us, {:?}", &frames[..3]);
            injected.read().await;
            let start = Instant::now();
            for _ in 0..20 {
                injected.read().await;
            }
            let us = start.elapsed().as_micros() as u32;
            check!(near(us, 10_000, 20), "20 injected conversions of 2 kHz in {us} us");
            ring.stop();
            Timer::after_millis(1).await;
            let again = with_timeout(limit, ring.read(&mut frames)).await;
            check!(
                again == Ok(Ok(())) && aligned(&frames, &first),
                "stopped and started: {again:?} {:?}",
                &frames[..3]
            );
            timer.pause();
        }
    );
    {
        let mut adc = Adc::new(p.ADC1.reborrow(), Irqs);
        let mut vrefint = adc.enable_vrefint();
        Timer::after_millis(1).await;
        let channel = adc.enable_vrefint();
        let mut injected = adc.injected([(channel, SampleTime::CYCLES247_5)], None);
        let [value] = injected.blocking_read();
        drop(injected);
        let regular = adc.read(&mut vrefint).await;
        check!(
            near(value as u32, regular as u32, 10),
            "ADC1, injected {value}, regular {regular}"
        );
    }
    info!("[end]");
    loop {
        watchdog.pet();
        Timer::after_secs(1).await;
    }
}
