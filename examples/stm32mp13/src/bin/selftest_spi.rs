//! Checks the SPI and the I2S on the ODYSSEY-STM32MP135D, with nothing connected: `ok` or `FAIL` in each line. The
//! program plays the other side: it reads the pins that the peripheral drives, and moves the others with their pull
//! resistors
#![no_std]
#![no_main]

#[path = "../bench.rs"]
mod bench;
#[path = "../usb_log.rs"]
mod usb_log;

use bench::{Pad, delay_us, first_poll, pattern};
use core::pin::pin;
use core::task::Poll;
use embassy_executor::Spawner;
use embassy_stm32mp13::i2s::{self, I2S};
use embassy_stm32mp13::spi::word::{U4, U9, U12, U24, U31};
use embassy_stm32mp13::spi::{self, BitOrder, Config, MODE_0, MODE_1, MODE_2, MODE_3, SlaveSelectPolarity, Spi};
use embassy_stm32mp13::time::khz;
use embassy_stm32mp13::wdg::IndependentWatchdog;
use embassy_stm32mp13::{bind_interrupts, dma, dma_buffer, peripherals};
use embassy_time::{Duration, Instant, TimeoutError, Timer, with_timeout};
use log::info;

bind_interrupts!(struct Irqs {
    DMA2_STREAM0 => dma::InterruptHandler<peripherals::DMA2_CH0>;
    DMA2_STREAM1 => dma::InterruptHandler<peripherals::DMA2_CH1>;
});

const SCK: Pad = Pad(0, 7);
const MOSI: Pad = Pad(0, 3);
const MISO: Pad = Pad(0, 6);
const NSS: Pad = Pad(0, 5);

/// Attends a controller: reads what it sends and answers `miso`, the highest of the `bits` first
fn attend(mode: spi::Mode, lsb: bool, bits: u32, words: usize, answer: &[u32], heard: &mut [u32]) -> bool {
    attend_at((SCK, MOSI, MISO), mode, lsb, bits, words, answer, heard)
}
fn attend_at(
    (sck, mosi, miso): (Pad, Pad, Pad),
    mode: spi::Mode,
    lsb: bool,
    bits: u32,
    words: usize,
    answer: &[u32],
    heard: &mut [u32],
) -> bool {
    let idle = mode.polarity == spi::Polarity::IdleHigh;
    let late = mode.phase == spi::Phase::CaptureOnSecondTransition;
    critical_section::with(|_| {
        for word in 0..words {
            let mut value = 0;
            for i in 0..bits {
                let place = if lsb { i } else { bits - 1 - i };
                let bit = answer[word] >> place & 1 != 0;
                if !late {
                    miso.pull(bit);
                }
                if !sck.wait(!idle) {
                    return false;
                }
                if late {
                    miso.pull(bit);
                    if !sck.wait(idle) {
                        return false;
                    }
                }
                value |= (mosi.level() as u32) << place;
                if !late && !sck.wait(idle) {
                    return false;
                }
            }
            heard[word] = value;
        }
        true
    })
}
/// Plays the controller: sends `mosi`, and reads what the peripheral answers
fn drive(mode: spi::Mode, bits: u32, words: &[u32], heard: &mut [u32], active: bool) {
    let idle = mode.polarity == spi::Polarity::IdleHigh;
    let late = mode.phase == spi::Phase::CaptureOnSecondTransition;
    NSS.pull(active);
    delay_us(20);
    for (word, heard) in words.iter().zip(heard) {
        *heard = 0;
        for i in (0..bits).rev() {
            if late {
                SCK.pull(!idle);
            }
            MOSI.pull(word >> i & 1 != 0);
            delay_us(5);
            *heard |= (MISO.level() as u32) << i;
            SCK.pull(if late { idle } else { !idle });
            delay_us(5);
            if !late {
                SCK.pull(idle);
            }
        }
        delay_us(5);
    }
    delay_us(5);
    NSS.pull(!active);
    delay_us(10);
}
fn mask(bits: u32) -> u32 {
    u32::MAX >> (32 - bits)
}

/// The end of a transfer polled once
async fn ended<F: Future<Output = Result<(), spi::Error>>>(
    early: Poll<F::Output>,
    transfer: F,
) -> Result<F::Output, TimeoutError> {
    match early {
        Poll::Ready(result) => Ok(result),
        Poll::Pending => with_timeout(Duration::from_millis(5), transfer).await,
    }
}

macro_rules! buffers {
    () => {
        (dma_buffer!(u8, 256), dma_buffer!(u8, 256))
    };
}
macro_rules! words {
    ($spi:ident $($word:ty, $bits:literal $new:expr, $value:expr;)*) => {$({
        for (name, mode, lsb) in [("0", MODE_0, false), ("1", MODE_1, true), ("2", MODE_2, false), ("3", MODE_3, false)] {
            let mut config = slow();
            config.mode = mode;
            config.bit_order = if lsb { BitOrder::LsbFirst } else { BitOrder::MsbFirst };
            $spi.set_config(&config).unwrap();
            let words: [u32; 3] = core::array::from_fn(|i| pattern(i) & mask($bits));
            let answer: [u32; 3] = core::array::from_fn(|i| pattern(i + 50) & mask($bits));
            let data: [$word; 3] = words.map($new);
            // What blocks the executor also stops the log
            Timer::after_millis(5).await;
            let (mut read, mut heard) = ([data[0]; 3], [0; 3]);
            let (seen, result) = {
                let mut transfer = pin!($spi.transfer(&mut read, &data));
                let early = first_poll(transfer.as_mut()).await;
                let seen = attend(mode, lsb, $bits, 3, &answer, &mut heard);
                (seen, ended(early, transfer).await)
            };
            let read: [u32; 3] = read.map($value);
            let ok = seen && matches!(result, Ok(Ok(()))) && heard == words && read == answer;
            check!(ok, "words of {} bits, mode {name}, lsb first {lsb}: {result:?}", $bits);
            if !ok {
                info!("     seen {seen}, sent {heard:x?} of {words:x?}, received {read:x?} of {answer:x?}");
            }
        }
    })*};
}
fn slow() -> Config {
    let mut config = Config::default();
    config.frequency = khz(200);
    config
}

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let mut p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);
    // Whatever hangs, the board comes back
    let mut watchdog = IndependentWatchdog::new(p.IWDG1, 30_000_000);
    watchdog.unleash();
    Timer::after_secs(2).await;
    let (tx_buffer, rx_buffer) = buffers!();

    info!("> controller, SPI1 by DMA: PA7 SCK, PA3 MOSI, PA6 MISO");
    Timer::after_millis(50).await;
    {
        let mut spi = Spi::new(
            p.SPI1.reborrow(),
            p.PA7.reborrow(),
            p.PA3.reborrow(),
            p.PA6.reborrow(),
            p.DMA2_CH0.reborrow(),
            p.DMA2_CH1.reborrow(),
            Irqs,
            &mut tx_buffer[..],
            &mut rx_buffer[..],
            slow(),
        )
        .unwrap();
        info!("     {:?}", spi.frequency());
        Timer::after_millis(20).await;
        words! { spi
            u8, 8 |w| w as u8, |w| w as u32;
            u16, 16 |w| w as u16, |w| w as u32;
            u32, 32 |w| w, |w| w;
            U4, 4 |w| U4(w as _), |w| w.0 as u32;
            U9, 9 |w| U9(w as _), |w| w.0 as u32;
            U12, 12 |w| U12(w as _), |w| w.0 as u32;
            U24, 24 |w| U24(w as _), |w| w.0;
            U31, 31 |w| U31(w as _), |w| w.0;
        }
        // In a row, at the slowest clock and at a fast one
        for frequency in [khz(200), khz(25_000)] {
            let mut config = Config::default();
            config.frequency = frequency;
            spi.set_config(&config).unwrap();
            MISO.pull(true);
            let mut right = 0;
            for _ in 0..50 {
                let mut data = [0u8; 5];
                let result = with_timeout(Duration::from_millis(5), spi.transfer_in_place(&mut data)).await;
                right += (matches!(result, Ok(Ok(()))) && data == [0xFF; 5]) as u32;
            }
            let mut blocking = 0;
            for _ in 0..50 {
                let mut data = [0u16; 5];
                blocking += (spi.blocking_read(&mut data).is_ok() && data == [0xFFFF; 5]) as u32;
            }
            check!(
                right == 50 && blocking == 50,
                "transfers in a row at {frequency:?}: {right} of 50 by DMA, {blocking} of 50 by polling"
            );
        }
    }

    info!("> the other instances");
    Timer::after_millis(50).await;
    macro_rules! others {
        ($($spi:ident $sck:ident $sck_pad:expr, $mosi:ident $mosi_pad:expr, $miso:ident $miso_pad:expr;)*) => {$({
            let mut config = slow();
            // The slowest one of the HSI
            config.frequency = khz(250);
            let mut spi = Spi::new(
                p.$spi.reborrow(), p.$sck.reborrow(), p.$mosi.reborrow(), p.$miso.reborrow(),
                p.DMA2_CH0.reborrow(), p.DMA2_CH1.reborrow(), Irqs, &mut tx_buffer[..], &mut rx_buffer[..], config,
            ).unwrap();
            let data: [u16; 4] = core::array::from_fn(|i| pattern(i) as u16);
            let answer = core::array::from_fn(|i| pattern(i + 60) & 0xFFFF);
            let (mut read, mut heard) = ([0u16; 4], [0; 4]);
            let wires = ($sck_pad, $mosi_pad, $miso_pad);
            let (seen, result) = {
                let mut transfer = pin!(spi.transfer(&mut read, &data));
                let early = first_poll(transfer.as_mut()).await;
                let seen = attend_at(wires, MODE_0, false, 16, 4, &answer, &mut heard);
                (seen, ended(early, transfer).await)
            };
            check!(
                seen && matches!(result, Ok(Ok(()))) && heard == data.map(u32::from) && read.map(u32::from) == answer,
                "{} at {:?}: {result:?}, sent {heard:x?} of {data:x?}, received {read:x?} of {answer:x?}",
                stringify!($spi), spi.frequency()
            );
        })*};
    }
    others! {
        SPI3 PH13 Pad(7, 13), PF1 Pad(5, 1), PD4 Pad(3, 4);
        SPI4 PE12 Pad(4, 12), PE11 Pad(4, 11), PE13 Pad(4, 13);
        SPI5 PG10 Pad(6, 10), PH12 Pad(7, 12), PE4 Pad(4, 4);
    }

    info!("> one direction");
    Timer::after_millis(50).await;
    {
        let mut spi = Spi::new_txonly(
            p.SPI1.reborrow(),
            p.PA7.reborrow(),
            p.PA3.reborrow(),
            p.DMA2_CH0.reborrow(),
            Irqs,
            &mut tx_buffer[..],
            slow(),
        )
        .unwrap();
        let data = [0x5Au8, 0xC3, 0x0F];
        let mut heard = [0; 3];
        let (seen, result) = {
            let mut transfer = pin!(spi.write(&data));
            let early = first_poll(transfer.as_mut()).await;
            let seen = attend(MODE_0, false, 8, 3, &[0; 3], &mut heard);
            (seen, ended(early, transfer).await)
        };
        let error = spi.blocking_read(&mut [0u8; 2]);
        check!(
            seen && matches!(result, Ok(Ok(())))
                && heard == data.map(u32::from)
                && error == Err(spi::Error::Unsupported),
            "only out: {heard:x?} {result:?}, and to read {error:?}"
        );
    }
    {
        let mut spi = Spi::new_rxonly(
            p.SPI1.reborrow(),
            p.PA7.reborrow(),
            p.PA6.reborrow(),
            p.DMA2_CH1.reborrow(),
            Irqs,
            &mut rx_buffer[..],
            slow(),
        )
        .unwrap();
        let answer = [0x5A, 0xC3, 0x0F];
        let (mut data, mut heard) = ([0u8; 3], [0; 3]);
        let (seen, result) = {
            let mut transfer = pin!(spi.read(&mut data));
            let early = first_poll(transfer.as_mut()).await;
            let seen = attend(MODE_0, false, 8, 3, &answer, &mut heard);
            (seen, ended(early, transfer).await)
        };
        MISO.pull(true);
        let mut long = [0u8; 100];
        let blocking = spi.blocking_read(&mut long);
        check!(
            seen && matches!(result, Ok(Ok(())))
                && data.map(u32::from) == answer
                && blocking.is_ok()
                && long == [0xFF; 100],
            "only in: {data:x?} {result:?}, and 100 bytes by polling {blocking:?}"
        );
    }
    {
        let mut spi = Spi::new_bidi(
            p.SPI1.reborrow(),
            p.PA7.reborrow(),
            p.PA3.reborrow(),
            p.DMA2_CH0.reborrow(),
            p.DMA2_CH1.reborrow(),
            Irqs,
            &mut tx_buffer[..],
            &mut rx_buffer[..],
            slow(),
        )
        .unwrap();
        let data = [0x5Au8, 0xC3, 0x0F];
        let (mut heard, mut read) = ([0; 3], [0u8; 3]);
        let (seen, sent) = {
            let mut transfer = pin!(spi.write(&data));
            let early = first_poll(transfer.as_mut()).await;
            let seen = attend(MODE_0, false, 8, 3, &[0; 3], &mut heard);
            (seen, ended(early, transfer).await)
        };
        MOSI.pull(true);
        let received = with_timeout(Duration::from_millis(5), spi.read(&mut read)).await;
        MOSI.pull(false);
        let mut low = [0xAAu8; 3];
        let blocking = spi.blocking_read(&mut low);
        check!(
            seen && matches!(sent, Ok(Ok(())))
                && heard == data.map(u32::from)
                && matches!(received, Ok(Ok(())))
                && read == [0xFF; 3]
                && blocking.is_ok()
                && low == [0; 3],
            "one data wire: sent {heard:x?} {sent:?}; read {read:x?} {received:?} and {low:x?} {blocking:?}"
        );
    }

    info!("> peripheral of another controller");
    Timer::after_millis(50).await;
    for (name, mode, nss) in [
        ("0", MODE_0, SlaveSelectPolarity::ActiveLow),
        ("1", MODE_1, SlaveSelectPolarity::ActiveLow),
        ("2", MODE_2, SlaveSelectPolarity::ActiveHigh),
        ("3", MODE_3, SlaveSelectPolarity::ActiveLow),
    ] {
        let mut config = slow();
        (config.mode, config.nss_polarity) = (mode, nss);
        let active = nss == SlaveSelectPolarity::ActiveHigh;
        let mut spi = Spi::new_slave(
            p.SPI1.reborrow(),
            p.PA7.reborrow(),
            p.PA3.reborrow(),
            p.PA6.reborrow(),
            p.PA5.reborrow(),
            p.DMA2_CH0.reborrow(),
            p.DMA2_CH1.reborrow(),
            Irqs,
            &mut tx_buffer[..],
            &mut rx_buffer[..],
            config,
        )
        .unwrap();
        NSS.pull(!active);
        SCK.pull(mode.polarity == spi::Polarity::IdleHigh);
        delay_us(50);
        // Nobody selects it: it lets MISO go
        let free = [true, false].iter().all(|level| {
            MISO.pull(*level);
            delay_us(10);
            MISO.level() == *level
        });
        let mut right = 0;
        for round in 0..3 {
            let words: [u32; 4] = core::array::from_fn(|i| pattern(i + 9 * round) & 0xFFFF);
            let answer: [u16; 4] = core::array::from_fn(|i| pattern(i + 80 + round) as u16);
            let (mut read, mut heard) = ([0u16; 4], [0; 4]);
            let result = {
                let mut transfer = pin!(spi.transfer(&mut read, &answer));
                let early = first_poll(transfer.as_mut()).await;
                drive(mode, 16, &words, &mut heard, active);
                ended(early, transfer).await
            };
            let ok = matches!(result, Ok(Ok(()))) && heard == answer.map(u32::from) && read.map(u32::from) == words;
            right += ok as u32;
            if !ok {
                info!("     {result:?}: answered {heard:x?} of {answer:x?}, received {read:x?} of {words:x?}");
            }
        }
        check!(
            right == 3 && free,
            "mode {name}, selected {}: {right} of 3 transfers, MISO free when it is not {free}",
            if active { "high" } else { "low" }
        );
    }

    info!("> I2S1, controller: PA7 CK, PA5 WS, PA3 SDO, PA6 SDI");
    Timer::after_millis(50).await;
    let (tx_samples, rx_samples) = (dma_buffer!(u16, 64), dma_buffer!(u16, 64));
    for (name, standard) in [
        ("Philips", i2s::Standard::Philips),
        ("MSB", i2s::Standard::MsbFirst),
        ("LSB", i2s::Standard::LsbFirst),
    ] {
        let mut config = i2s::Config::default();
        config.frequency = khz(8);
        config.standard = standard;
        let mut i2s = I2S::<u16>::new_full_duplex_nomck(
            p.SPI1.reborrow(),
            p.PA3.reborrow(),
            p.PA6.reborrow(),
            p.PA5.reborrow(),
            p.PA7.reborrow(),
            p.DMA2_CH0.reborrow(),
            &mut tx_samples[..],
            p.DMA2_CH1.reborrow(),
            &mut rx_samples[..],
            Irqs,
            config,
        )
        .unwrap();
        let samples: [u16; 64] = core::array::from_fn(|i| pattern(i % 8) as u16);
        // As much as it takes without running
        let _ = first_poll(pin!(i2s.write(&samples))).await;
        i2s.start();
        let philips = standard == i2s::Standard::Philips;
        const LEFT: u32 = 0x8421;
        const RIGHT: u32 = 0x37FE;
        let (heard, rate) = critical_section::with(|_| {
            // The start of a left sample
            let left = !philips;
            NSS.wait(!left);
            NSS.wait(left);
            if philips {
                // The first bit is one clock later
                SCK.wait(true);
                SCK.wait(false);
            }
            let start = Instant::now();
            let mut heard = [0u16; 16];
            for (i, sample) in heard.iter_mut().enumerate() {
                let answer = if i & 1 == 0 { LEFT } else { RIGHT };
                for bit in (0..16).rev() {
                    MISO.pull(answer >> bit & 1 != 0);
                    SCK.wait(true);
                    *sample |= (MOSI.level() as u16) << bit;
                    SCK.wait(false);
                }
            }
            (heard, 8 * 1_000_000 / start.elapsed().as_micros().max(1))
        });
        let place = (0..8)
            .step_by(2)
            .find(|place| (0..16).all(|i| heard[i] == samples[i + place]));
        let mut data = [0u16; 32];
        let mut found = 0;
        for _ in 0..3 {
            if matches!(
                with_timeout(Duration::from_millis(10), i2s.read(&mut data)).await,
                Ok(Ok(()))
            ) {
                found += data
                    .chunks(2)
                    .filter(|pair| *pair == [LEFT as u16, RIGHT as u16])
                    .count();
            }
        }
        check!(
            place.is_some() && found >= 7 && rate.abs_diff(i2s.sample_rate().0 as u64) < 200,
            "{name}: sent right {}, {found} frames received, {rate} Hz of {:?}",
            place.is_some(),
            i2s.sample_rate()
        );
        if place.is_none() || found < 7 {
            info!("     sent {heard:x?} of {:x?}; received {data:x?}", &samples[..8]);
        }
        with_timeout(Duration::from_millis(20), i2s.stop()).await.ok();
    }
    info!("> I2S1, target of another controller");
    Timer::after_millis(50).await;
    {
        let mut config = i2s::Config::default();
        config.frequency = khz(8);
        config.mode = i2s::Mode::Slave;
        for way in ["both", "out", "in"] {
            let (sends, receives) = (way != "in", way != "out");
            let mut i2s = match way {
                "both" => I2S::<u16>::new_full_duplex_nomck(
                    p.SPI1.reborrow(),
                    p.PA3.reborrow(),
                    p.PA6.reborrow(),
                    p.PA5.reborrow(),
                    p.PA7.reborrow(),
                    p.DMA2_CH0.reborrow(),
                    &mut tx_samples[..],
                    p.DMA2_CH1.reborrow(),
                    &mut rx_samples[..],
                    Irqs,
                    config,
                ),
                "out" => I2S::<u16>::new_txonly_nomck(
                    p.SPI1.reborrow(),
                    p.PA3.reborrow(),
                    p.PA5.reborrow(),
                    p.PA7.reborrow(),
                    p.DMA2_CH0.reborrow(),
                    &mut tx_samples[..],
                    Irqs,
                    config,
                ),
                _ => I2S::<u16>::new_rxonly_nomck(
                    p.SPI1.reborrow(),
                    p.PA6.reborrow(),
                    p.PA5.reborrow(),
                    p.PA7.reborrow(),
                    p.DMA2_CH1.reborrow(),
                    &mut rx_samples[..],
                    Irqs,
                    config,
                ),
            }
            .unwrap();
            let (input, output) = (MISO, MOSI);
            NSS.pull(true);
            SCK.pull(false);
            delay_us(20);
            let samples: [u16; 64] = core::array::from_fn(|i| pattern(i) as u16);
            if sends {
                let _ = first_poll(pin!(i2s.write(&samples))).await;
            }
            i2s.start();
            let mut heard = [0u16; 32];
            let mut shift = 0u32;
            // As the controllers do: some cycles before WS changes for the first time
            for _ in 0..4 {
                delay_us(3);
                SCK.pull(true);
                delay_us(3);
                SCK.pull(false);
            }
            // A bit before the first sample, and all of them one clock after the edge of WS
            for clock in 0..32 * 16 + 1 {
                NSS.pull(clock / 16 % 2 != 0);
                if clock > 0 {
                    let (sample, bit) = ((clock - 1) / 16, 15 - (clock - 1) % 16);
                    input.pull(pattern(sample + 100) as u16 >> bit & 1 != 0);
                }
                delay_us(3);
                shift = shift << 1 | output.level() as u32;
                if clock > 0 && clock % 16 == 0 {
                    heard[clock / 16 - 1] = shift as u16;
                }
                SCK.pull(true);
                delay_us(3);
                SCK.pull(false);
            }
            let mut data = [0u16; 28];
            let result = if receives {
                with_timeout(Duration::from_millis(10), i2s.read(&mut data)).await
            } else {
                Ok(Ok(()))
            };
            let sent = !sends || heard == samples[..32];
            let received = !receives || (0..28).all(|i| data[i] == pattern(i + 100) as u16);
            check!(
                sent && received,
                "Philips, {way}: sent right {sent}, received right {received}, {result:?}"
            );
            if !(sent && received) {
                info!("     sent {:x?} of {:x?}", &heard[..8], &samples[..8]);
                info!(
                    "     received {:x?} of {:x?}",
                    &data[..8],
                    [100, 101, 102].map(|i| pattern(i) as u16)
                );
            }
        }
    }
    info!("[end]");
    loop {
        watchdog.pet();
        Timer::after_secs(1).await;
    }
}
