//! Checks the FDCAN on the ODYSSEY-STM32MP135D, with nothing connected, nor a transceiver: `ok` or `FAIL` in each line.
//! It receives what it sends, and then the program plays another node of the bus: it reads the TX pin, and moves the RX
//! one with its pull resistors
#![no_std]
#![no_main]

#[path = "../bench.rs"]
mod bench;
#[path = "../usb_log.rs"]
mod usb_log;

use bench::{Pad, delay_us, pattern};
use embassy_executor::Spawner;
use embassy_stm32mp13::can::filter::{Action, ExtendedFilter, FilterType, StandardFilter};
use embassy_stm32mp13::can::{self, *};
use embassy_stm32mp13::wdg::IndependentWatchdog;
use embassy_stm32mp13::{bind_interrupts, peripherals};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use log::info;

bind_interrupts!(struct Irqs {
    FDCAN1_IT0 => can::IT0InterruptHandler<peripherals::FDCAN1>;
    FDCAN2_IT0 => can::IT0InterruptHandler<peripherals::FDCAN2>;
});

const TX: Pad = Pad(4, 10);
const RX: Pad = Pad(3, 0);
/// Of a bit in the pins, in us
const BIT: u64 = 40;
const LIMIT: Duration = Duration::from_millis(20);

/// The bits of a standard frame with data, up to its CRC, without those of stuff: how many
fn frame_bits(id: u16, data: &[u8], bits: &mut [bool; 128]) -> usize {
    let mut n = 0;
    let mut push = |value: u32, len: u32| {
        for i in (0..len).rev() {
            bits[n] = value >> i & 1 != 0;
            n += 1;
        }
    };
    // Start, identifier, RTR, IDE, reserved, length
    push((id as u32) << 7 | data.len() as u32, 19);
    data.iter().for_each(|byte| push(*byte as u32, 8));
    let crc = bits[..n].iter().fold(0u32, |crc, bit| {
        let next = *bit != (crc >> 14 & 1 != 0);
        (crc << 1 ^ if next { 0x4599 } else { 0 }) & 0x7FFF
    });
    for i in (0..15).rev() {
        bits[n] = crc >> i & 1 != 0;
        n += 1;
    }
    n
}
/// Attends a frame of the peripheral, and acknowledges it or not: whether its bits were those
fn attend(expected: &[bool], acknowledge: bool) -> bool {
    critical_section::with(|_| {
        if !(0..50).any(|_| TX.wait(false)) {
            return false;
        }
        let start = Instant::now();
        let (mut same, mut last, mut run, mut n, mut slot) = (true, true, 0, 0, 0u64);
        // Those of the frame, the delimiter, the slot of the acknowledgment and its delimiter
        while n < expected.len() + 3 {
            let end = start + Duration::from_micros(BIT * (slot + 1));
            let answer = acknowledge && n == expected.len() + 1;
            while Instant::now() < end - Duration::from_micros(BIT / 2) {
                RX.pull(TX.level() && !answer);
            }
            let bit = TX.level();
            slot += 1;
            if n <= expected.len() && run == 5 {
                same &= bit != last;
                run = 0;
            } else {
                same &= n >= expected.len() || bit == expected[n];
                n += 1;
            }
            run = if bit == last { run + 1 } else { 1 };
            last = bit;
            while Instant::now() < end {
                RX.pull(TX.level() && !answer);
            }
        }
        RX.pull(true);
        same
    })
}
/// Sends a frame: whether the peripheral acknowledged it
fn send(bits: &[bool]) -> bool {
    critical_section::with(|_| {
        let start = Instant::now();
        let mut slot = 0;
        let mut put = |level: bool| {
            slot += 1;
            let mut seen = true;
            // The bus is low if any of them is
            while Instant::now() < start + Duration::from_micros(BIT * slot) {
                let other = TX.level();
                RX.pull(level && other);
                if Instant::now() < start + Duration::from_micros(BIT * slot - BIT / 4) {
                    seen = other;
                }
            }
            seen
        };
        let (mut last, mut run) = (true, 0);
        for bit in bits {
            put(*bit);
            run = if *bit == last { run + 1 } else { 1 };
            last = *bit;
            if run == 5 {
                put(!last);
                last = !last;
                run = 1;
            }
        }
        put(true);
        let acknowledged = !put(true);
        // Its delimiter, the end of the frame and the space
        (0..11).for_each(|_| {
            put(true);
        });
        acknowledged
    })
}
fn standard(id: u16) -> StandardId {
    StandardId::new(id).unwrap()
}
fn extended(id: u32) -> ExtendedId {
    ExtendedId::new(id).unwrap()
}

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let mut p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);
    // Whatever hangs, the board comes back
    let mut watchdog = IndependentWatchdog::new(p.IWDG1, 30_000_000);
    watchdog.unleash();
    Timer::after_secs(2).await;

    info!("> looped back inside");
    Timer::after_millis(50).await;
    macro_rules! instance {
        ($($can:ident $tx:ident $rx:ident;)*) => {$({
            let mut config = Config::default();
            config.bitrate = 1_000_000;
            config.data_bitrate = Some(4_000_000);
            let mut can = CanConfigurator::new(p.$can.reborrow(), p.$tx.reborrow(), p.$rx.reborrow(), Irqs, config)
                .unwrap()
                .into_internal_loopback_mode();
            let data: [u8; 64] = core::array::from_fn(|i| pattern(i) as u8);
            let mut classic = 0;
            let frames = [
                Frame::new_data(standard(0x123), &data[..8]).unwrap(),
                Frame::new_data(extended(0x1234_5678), &data[..3]).unwrap(),
                Frame::new_remote(standard(0x7FF), 4).unwrap(),
                Frame::new_data(standard(0), &[]).unwrap(),
            ];
            for frame in &frames {
                can.write(frame).await;
                match with_timeout(LIMIT, can.read()).await {
                    Ok(Ok(envelope)) if envelope.frame == *frame => classic += 1,
                    other => info!("     {frame:?}: {other:?}"),
                }
            }
            let (mut fd, mut slow) = (0, 0);
            for len in [0, 8, 12, 16, 20, 24, 32, 48, 64] {
                for brs in [true, false] {
                    let frame = FdFrame::new(extended(0x1ABC_DEF0), &data[..len], brs).unwrap();
                    let start = Instant::now();
                    let result = can.write_fd(&frame).await;
                    match with_timeout(LIMIT, can.read_fd()).await {
                        Ok(Ok(envelope)) if envelope.frame == frame && result.is_ok() => fd += 1,
                        other => info!("     {len} {brs}: {result:?} {other:?}"),
                    }
                    if len == 64 {
                        slow = start.elapsed().as_micros() - core::mem::replace(&mut slow, start.elapsed().as_micros());
                    }
                }
            }
            check!(
                classic == 4 && fd == 18 && slow > 300,
                "{}: {classic} of 4 classic frames, {fd} of 18 of FD; the rate of the data saves {slow} us in 64 bytes",
                stringify!($can)
            );
        })*};
    }
    instance! {
        FDCAN1 PE10 PD0;
        FDCAN2 PG0 PE0;
    }

    info!("> filters and FIFOs");
    Timer::after_millis(50).await;
    {
        let mut config = Config::default();
        config.non_matching_standard = NonMatchingFilter::Reject;
        config.non_matching_extended = NonMatchingFilter::Reject;
        let configurator =
            CanConfigurator::new(p.FDCAN1.reborrow(), p.PE10.reborrow(), p.PD0.reborrow(), Irqs, config).unwrap();
        let filters = [
            FilterType::Range {
                from: standard(0x100),
                to: standard(0x10F),
            },
            FilterType::BitMask {
                filter: 0x200,
                mask: 0x7F0,
            },
            FilterType::DedicatedDual(standard(0x300), standard(0x302)),
        ];
        for (i, filter) in filters.into_iter().enumerate() {
            let action = if i == 1 {
                Action::StoreInFifo1
            } else {
                Action::StoreInFifo0
            };
            configurator
                .properties()
                .set_standard_filter(i, StandardFilter { filter, action })
                .unwrap();
        }
        configurator
            .properties()
            .set_extended_filter(
                31,
                ExtendedFilter {
                    filter: FilterType::DedicatedSingle(extended(0x1234_5678)),
                    action: Action::StoreInFifo0,
                },
            )
            .unwrap();
        let mut can = configurator.into_internal_loopback_mode();
        let ids = [0x0FF, 0x100, 0x10F, 0x110, 0x1F5, 0x205, 0x210, 0x300, 0x301, 0x302];
        let mut passed = 0u32;
        for (i, id) in ids.into_iter().enumerate() {
            can.write(&Frame::new_data(standard(id), &[1]).unwrap()).await;
            can.flush().await;
            Timer::after_micros(50).await;
            passed |= (matches!(can.try_read(), Ok(Some(_))) as u32) << i;
        }
        let mut long = [false; 2];
        for (i, id) in [0x1234_5678, 0x1234_5679].into_iter().enumerate() {
            can.write(&Frame::new_data(extended(id), &[1]).unwrap()).await;
            can.flush().await;
            Timer::after_micros(50).await;
            long[i] = matches!(can.try_read(), Ok(Some(_)));
        }
        check!(
            passed == 0b10_1010_0110 && long == [true, false],
            "range, mask, two identifiers and an extended one: {passed:#b} {long:?}"
        );
        // Nobody reads
        let mut sent = 0;
        for i in 0..100 {
            can.write(&Frame::new_data(standard(0x100), &[i]).unwrap()).await;
            can.flush().await;
            sent += 1;
        }
        let (mut read, mut lost, mut order) = (0, false, true);
        for _ in 0..101 {
            match can.try_read() {
                Ok(Some(envelope)) => {
                    order &= envelope.frame.data() == [read];
                    read += 1;
                }
                Ok(None) => break,
                Err(BusError::Overrun) => lost = true,
                Err(error) => info!("     {error:?}"),
            }
        }
        check!(
            lost && order && read == 24,
            "{sent} frames and nobody reads: {read} kept, in order {order}, told {lost}"
        );
    }

    info!("> in a bus: PE10 TX, PD0 RX");
    Timer::after_millis(50).await;
    let mut config = Config::default();
    config.bitrate = 1_000_000 / BIT as u32;
    let mut bits = [false; 128];
    {
        let mut can = CanConfigurator::new(p.FDCAN1.reborrow(), p.PE10.reborrow(), p.PD0.reborrow(), Irqs, config)
            .unwrap()
            .into_normal_mode();
        RX.pull(true);
        // It joins after 11 recessive bits
        Timer::after_millis(2).await;
        let mut right = 0;
        for (i, id) in [0x123, 0x7F0, 0x000, 0x555].into_iter().enumerate() {
            let data: [u8; 8] = core::array::from_fn(|j| if i == 2 { 0 } else { pattern(8 * i + j) as u8 });
            let data = &data[..[8, 1, 8, 0][i]];
            let n = frame_bits(id, data, &mut bits);
            let written = can.try_write(&Frame::new_data(standard(id), data).unwrap());
            let same = attend(&bits[..n], true);
            let flushed = with_timeout(LIMIT, can.flush()).await.is_ok();
            right += (written && same && flushed) as u32;
            if !(written && same && flushed) {
                info!("     {id:x}: written {written}, bits {same}, ended {flushed}");
            }
        }
        let errors = can.properties().tx_error_count();
        check!(right == 4 && errors == 0, "{right} of 4 frames sent, {errors} errors");

        let mut right = 0;
        for (i, id) in [0x123, 0x7F0, 0x000, 0x555].into_iter().enumerate() {
            let data: [u8; 8] = core::array::from_fn(|j| if i == 2 { 0 } else { pattern(8 * i + j) as u8 });
            let data = &data[..[8, 1, 8, 0][i]];
            let n = frame_bits(id, data, &mut bits);
            // The space between frames
            Timer::after_millis(1).await;
            let acknowledged = send(&bits[..n]);
            let result = with_timeout(LIMIT, can.read()).await;
            let same =
                matches!(&result, Ok(Ok(envelope)) if envelope.frame == Frame::new_data(standard(id), data).unwrap());
            right += (acknowledged && same) as u32;
            if !(acknowledged && same) {
                info!("     {id:x}: acknowledged {acknowledged}, {result:?}");
            }
        }
        check!(right == 4, "{right} of 4 frames received");
        // A wrong bit in the checksum
        let n = frame_bits(0x123, &[0x55; 4], &mut bits);
        bits[n - 1] = !bits[n - 1];
        Timer::after_millis(1).await;
        let acknowledged = send(&bits[..n]);
        let error = with_timeout(LIMIT, can.read()).await;
        check!(
            !acknowledged && matches!(error, Ok(Err(BusError::Crc | BusError::Stuff | BusError::Form))),
            "a wrong checksum: acknowledged {acknowledged}, {error:?}, {} errors",
            can.properties().rx_error_count()
        );
        // Nobody acknowledges
        let n = frame_bits(0x123, &[1, 2, 3], &mut bits);
        can.try_write(&Frame::new_data(standard(0x123), &[1, 2, 3]).unwrap());
        let same = attend(&bits[..n], false);
        let error = with_timeout(LIMIT, can.read()).await;
        can.cancel();
        check!(
            same && matches!(error, Ok(Err(BusError::Acknowledge))),
            "nobody acknowledges: {error:?}, {} errors",
            can.properties().tx_error_count()
        );
    }

    info!("> bus off");
    Timer::after_millis(50).await;
    for automatic in [true, false] {
        config.bitrate = 500_000;
        config.automatic_bus_off_recovery = automatic;
        let mut can = CanConfigurator::new(p.FDCAN1.reborrow(), p.PE10.reborrow(), p.PD0.reborrow(), Irqs, config)
            .unwrap()
            .into_normal_mode();
        RX.pull(true);
        Timer::after_millis(1).await;
        // It never sees what it sends
        can.try_write(&Frame::new_data(standard(0x123), &[1]).unwrap());
        let start = Instant::now();
        let mut errors = [None; 3];
        let mut off = false;
        while start.elapsed() < LIMIT && !off {
            if let Ok(Err(error)) = with_timeout(LIMIT, can.read()).await {
                errors[0].get_or_insert(error);
                off = error == BusError::BusOff;
            }
        }
        can.cancel();
        let mode = can.properties().bus_error_mode();
        Timer::after_millis(10).await;
        let later = can.properties().bus_error_mode();
        if !automatic {
            can.properties().recover();
            // 128 times 11 bits
            delay_us(4_000);
        }
        let last = can.properties().bus_error_mode();
        check!(
            off && errors[0] == Some(BusError::BitDominant)
                && (automatic || (mode == BusErrorMode::BusOff && later == BusErrorMode::BusOff))
                && last == BusErrorMode::ErrorActive,
            "automatic recovery {automatic}: first {:?}, off {off}, {mode:?}, {later:?} later, {last:?} at the end",
            errors[0]
        );
    }
    info!("[end]");
    loop {
        watchdog.pet();
        Timer::after_secs(1).await;
    }
}
