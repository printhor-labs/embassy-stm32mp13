//! Checks the USART and the UART on the ODYSSEY-STM32MP135D, with nothing connected: `ok` or `FAIL` in each line. The
//! program reads what they send in their TX pins, and moves the RX pins with their pull resistors
#![no_std]
#![no_main]

#[path = "../bench.rs"]
mod bench;
#[path = "../usb_log.rs"]
mod usb_log;

use bench::{Pad, delay_us, pattern, until};
use embassy_executor::Spawner;
use embassy_stm32mp13::usart::{self, Config, ConfigError, DataBits, Error, Parity, StopBits, Uart};
use embassy_stm32mp13::wdg::IndependentWatchdog;
use embassy_stm32mp13::{bind_interrupts, dma, dma_buffer, peripherals};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use log::info;

bind_interrupts!(struct Irqs {
    USART1 => usart::InterruptHandler<peripherals::USART1>;
    USART2 => usart::InterruptHandler<peripherals::USART2>;
    USART3 => usart::InterruptHandler<peripherals::USART3>;
    UART4 => usart::InterruptHandler<peripherals::UART4>;
    UART5 => usart::InterruptHandler<peripherals::UART5>;
    USART6 => usart::InterruptHandler<peripherals::USART6>;
    UART7 => usart::InterruptHandler<peripherals::UART7>;
    UART8 => usart::InterruptHandler<peripherals::UART8>;
    DMA2_STREAM0 => dma::InterruptHandler<peripherals::DMA2_CH0>;
    DMA2_STREAM1 => dma::InterruptHandler<peripherals::DMA2_CH1>;
});
const UART8_BASE: u32 = 0x4001_9000;
const A: u32 = 0;
const B: u32 = 1;
const C: u32 = 2;
const D: u32 = 3;
const E: u32 = 4;
const F: u32 = 5;
const G: u32 = 6;
const H: u32 = 7;
/// Of a bit, at 10 kbaud
const BIT: u64 = 100;

/// The levels of the line, a bit each, since the start bit: the first one in the bit 0
fn sample(tx: Pad, idle: bool, bits: u32) -> Option<u32> {
    let limit = Instant::now() + Duration::from_millis(3);
    while tx.level() == idle {
        if Instant::now() > limit {
            return None;
        }
    }
    let start = Instant::now();
    Some((0..bits).fold(0, |levels, i| {
        until(start + Duration::from_micros(BIT * i as u64 + BIT / 2));
        levels | (tx.level() as u32) << i
    }))
}
/// Sends the levels of a line, the bit 0 first
fn play(rx: Pad, levels: u32, bits: u32) {
    let start = Instant::now();
    for i in 0..bits {
        rx.pull(levels >> i & 1 != 0);
        until(start + Duration::from_micros(BIT * (i as u64 + 1)));
    }
}
/// The levels of a character: the start, the data, the parity and the stops
fn character(data: u32, config: &Config) -> (u32, u32) {
    let n = match config.data_bits {
        DataBits::DataBits7 => 7,
        DataBits::DataBits8 => 8,
        DataBits::DataBits9 => 9,
    };
    let data = data & ((1 << n) - 1);
    let (parity, n) = match config.parity {
        Parity::ParityNone => (0, n),
        Parity::ParityEven => ((data.count_ones() & 1) << n, n + 1),
        Parity::ParityOdd => (((data.count_ones() + 1) & 1) << n, n + 1),
    };
    let stops = if config.stop_bits == StopBits::STOP2 { 2 } else { 1 };
    ((data | parity) << 1 | (((1 << stops) - 1) << (n + 1)), n + 1 + stops)
}
fn formats() -> [Config; 6] {
    let mut formats = [Config::default(); 6];
    for config in &mut formats {
        config.baudrate = 10_000;
    }
    formats[1].data_bits = DataBits::DataBits7;
    formats[1].parity = Parity::ParityEven;
    formats[2].parity = Parity::ParityOdd;
    formats[2].stop_bits = StopBits::STOP2;
    formats[3].data_bits = DataBits::DataBits9;
    formats[4].invert_tx = true;
    formats[4].invert_rx = true;
    formats[4].parity = Parity::ParityEven;
    formats[5].data_bits = DataBits::DataBits7;
    formats[5].stop_bits = StopBits::STOP2;
    formats
}

macro_rules! instance {
    ($($uart:ident tx $tx:ident $tx_pad:expr, rx $rx:ident $rx_pad:expr;)*) => {$({
        // SAFETY: nothing uses them now
        let (uart, tx, rx) = unsafe {
            (peripherals::$uart::steal(), peripherals::$tx::steal(), peripherals::$rx::steal())
        };
        let mut uart = Uart::new_blocking(uart, tx, rx, formats()[0]).unwrap();
        let (mut sent, mut received) = (0, 0);
        for (i, config) in formats().iter().enumerate() {
            uart.set_config(config).unwrap();
            let idle = !config.invert_tx;
            $rx_pad.pull(idle);
            Timer::after_millis(3).await;
            let mut old = [0];
            while uart.read_ready().is_ok_and(|ready| ready) {
                let _ = uart.blocking_read(&mut old);
            }
            let invert = |levels: u32, bits: u32| if idle { levels } else { !levels & ((1 << bits) - 1) };
            // Two in a row: the length of the first one is also right
            let data = [pattern(i), pattern(i + 7)];
            let ((first, n), (second, _)) = (character(data[0], config), character(data[1], config));
            let expected = invert(first | second << n, 2 * n);
            let words = data.map(|word| word as u16 & 0x1FF);
            uart.blocking_write_words(&words).unwrap();
            let levels = sample($tx_pad, idle, 2 * n);
            sent += (levels == Some(expected)) as u32;
            if levels != Some(expected) {
                info!("     format {i}: sent {levels:x?}, expected {expected:x}");
            }
            // And the other way
            play($rx_pad, invert(first, n), n);
            play($rx_pad, invert(second, n), n);
            $rx_pad.pull(idle);
            delay_us(2 * BIT);
            let mut both = [0; 2];
            let result = uart.blocking_read_words(&mut both);
            // The data without its parity
            let bits = n - 2 - (config.stop_bits == StopBits::STOP2) as u32
                - (config.parity != Parity::ParityNone) as u32;
            let mask = (1 << bits) - 1;
            let ok = result.is_ok() && (0..2).all(|i| both[i] as u32 & mask == data[i] & mask);
            received += ok as u32;
            if !ok {
                info!("     format {i}: received {result:?} {both:x?}, expected {data:x?}");
            }
        }
        // The parity of the second format, wrong
        let config = formats()[1];
        uart.set_config(&config).unwrap();
        $rx_pad.pull(true);
        delay_us(300);
        let (levels, n) = character(0x55, &config);
        play($rx_pad, levels ^ 1 << 8, n);
        $rx_pad.pull(true);
        delay_us(200);
        let parity = uart.blocking_read(&mut [0]);
        check!(
            sent == 6 && received == 6 && parity == Err(Error::Parity),
            "{}: {sent} of 6 formats sent, {received} received, a wrong parity {parity:?}", stringify!($uart)
        );
    })*};
}
macro_rules! by_dma {
    ($($uart:ident $tx:ident $rx:ident;)*) => {$({
        // SAFETY: nothing uses them now
        let (uart, tx, rx, tx_dma, rx_dma) = unsafe {
            (
                peripherals::$uart::steal(), peripherals::$tx::steal(), peripherals::$rx::steal(),
                peripherals::DMA2_CH0::steal(), peripherals::DMA2_CH1::steal(),
            )
        };
        let mut config = Config::default();
        config.baudrate = 4_000_000;
        config.data_bits = DataBits::DataBits7;
        config.parity = Parity::ParityOdd;
        let buffers = (dma_buffer!(u8, 128), dma_buffer!(u8, 512));
        let mut uart = Uart::new(uart, tx, rx, tx_dma, rx_dma, Irqs, buffers.0, buffers.1, config).unwrap();
        uart.loop_back();
        let data: [u8; 400] = core::array::from_fn(|i| pattern(i) as u8 & 0x7F);
        let mut back = [0; 400];
        let start = Instant::now();
        let result = with_timeout(Duration::from_millis(100), async {
            uart.write(&data).await?;
            uart.read(&mut back).await
        }).await;
        let time = start.elapsed().as_micros();
        check!(
            matches!(result, Ok(Ok(()))) && back == data && time < 2_000,
            "{}: 400 characters by DMA at 4 Mbaud: {result:?} in {time} us", stringify!($uart)
        );
    })*};
}

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let mut p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);
    // Whatever hangs, the board comes back
    let mut watchdog = IndependentWatchdog::new(p.IWDG1, 30_000_000);
    watchdog.unleash();
    Timer::after_secs(2).await;

    info!("> formats, on the pins");
    Timer::after_millis(50).await;
    instance! {
        USART1 tx PC0 Pad(C, 0), rx PD13 Pad(D, 13);
        USART2 tx PF13 Pad(F, 13), rx PD15 Pad(D, 15);
        USART3 tx PB10 Pad(B, 10), rx PB12 Pad(B, 12);
        UART4 tx PD6 Pad(D, 6), rx PB1 Pad(B, 1);
        UART5 tx PA0 Pad(A, 0), rx PF13 Pad(F, 13);
        USART6 tx PG14 Pad(G, 14), rx PH11 Pad(H, 11);
        UART7 tx PH2 Pad(H, 2), rx PE10 Pad(E, 10);
        UART8 tx PE4 Pad(E, 4), rx PF9 Pad(F, 9);
    }
    {
        let mut config = Config::default();
        config.data_bits = DataBits::DataBits9;
        config.parity = Parity::ParityEven;
        let error = Uart::new_blocking(p.USART1.reborrow(), p.PC0.reborrow(), p.PD13.reborrow(), config).err();
        check!(
            error == Some(ConfigError::DataParityNotSupported),
            "9 bits and a parity: {error:?}"
        );
    }

    info!("> DMA, looped back inside");
    Timer::after_millis(50).await;
    by_dma! {
        USART1 PC0 PD13;
        USART2 PF13 PD15;
        USART3 PB10 PB12;
        UART4 PD6 PB1;
        UART5 PA0 PF13;
        USART6 PG14 PH11;
        UART7 PH2 PE10;
        UART8 PE4 PF9;
    }

    info!("> flow control: USART2, UART7 and UART8");
    Timer::after_millis(50).await;
    macro_rules! flow {
        ($($uart:ident tx $tx:ident $tx_pad:expr, rx $rx:ident $rx_pad:expr, rts $rts:ident $rts_pad:expr, cts $cts:ident $cts_pad:expr;)*) => {$({
            let config = formats()[0];
            let mut uart = Uart::new_blocking_with_rtscts(
                p.$uart.reborrow(), p.$tx.reborrow(), p.$rx.reborrow(), p.$rts.reborrow(), p.$cts.reborrow(), config,
            ).unwrap();
            let (levels, n) = character(0xA5, &config);
            $rx_pad.pull(true);
            $cts_pad.pull(true);
            delay_us(300);
            uart.blocking_write(&[0xA5]).unwrap();
            let held = sample($tx_pad, true, n);
            $cts_pad.pull(false);
            let sent = sample($tx_pad, true, n);
            let ready = !$rts_pad.level();
            for i in 0..17 {
                let (levels, n) = character(pattern(i), &config);
                play($rx_pad, levels, n);
            }
            delay_us(200);
            let full = $rts_pad.level();
            let mut data = [0; 17];
            let result = uart.blocking_read(&mut data);
            let again = !$rts_pad.level();
            let right = (0..17).all(|i| data[i] == pattern(i) as u8);
            check!(
                held.is_none() && sent == Some(levels) && ready && full && again && result.is_ok() && right,
                "{}: CTS holds {} and lets {}; RTS ready {ready}, full {full}, ready again {again}; read {result:?}",
                stringify!($uart), held.is_none(), sent == Some(levels)
            );
        })*};
    }
    flow! {
        USART2 tx PF13 Pad(F, 13), rx PD15 Pad(D, 15), rts PD4 Pad(D, 4), cts PD3 Pad(D, 3);
        UART7 tx PH2 Pad(H, 2), rx PE10 Pad(E, 10), rts PE4 Pad(E, 4), cts PF9 Pad(F, 9);
        UART8 tx PE4 Pad(E, 4), rx PF9 Pad(F, 9), rts PE14 Pad(E, 14), cts PG10 Pad(G, 10);
    }

    info!("> driver enable: USART6 and UART4");
    Timer::after_millis(50).await;
    macro_rules! driver {
        ($($uart:ident tx $tx:ident $tx_pad:expr, rx $rx:ident, de $de:ident $de_pad:expr;)*) => {$({
            let mut config = formats()[0];
            config.de_assertion_time = 24;
            config.de_deassertion_time = 8;
            let mut uart = Uart::new_blocking_with_de(
                p.$uart.reborrow(), p.$tx.reborrow(), p.$rx.reborrow(), p.$de.reborrow(), config,
            ).unwrap();
            // A transmitter starts with an idle character
            delay_us(3_000);
            let before = $de_pad.level();
            // The program is alone: the edges are 50 us apart
            let (rise, start, fall) = critical_section::with(|_| {
                uart.blocking_write(&[0x55]).unwrap();
                $de_pad.wait(true);
                let rise = Instant::now();
                $tx_pad.wait(false);
                let start = rise.elapsed().as_micros();
                // Up to its last edge, the one of the stop bit
                until(rise + Duration::from_micros(start + 950));
                while $de_pad.level() && rise.elapsed() < Duration::from_millis(3) {}
                (true, start, rise.elapsed().as_micros() - start)
            });
            // 24 and 8 sixteenths of a bit
            check!(
                !before && rise && start.abs_diff(150) < 12 && fall.abs_diff(1_050) < 15,
                "{}: the driver starts {start} us before the character, and ends {fall} us after its start",
                stringify!($uart)
            );
        })*};
    }
    driver! {
        USART6 tx PG14 Pad(G, 14), rx PH11, de PF10 Pad(F, 10);
        UART4 tx PD6 Pad(D, 6), rx PB1, de PA6 Pad(A, 6);
    }

    info!("> swapped pins, and one wire: UART8");
    Timer::after_millis(50).await;
    {
        let mut config = formats()[0];
        config.swap_rx_tx = true;
        let mut uart = Uart::new_blocking(p.UART8.reborrow(), p.PE4.reborrow(), p.PF9.reborrow(), config).unwrap();
        let (levels, n) = character(0x5A, &config);
        delay_us(300);
        uart.blocking_write(&[0x5A]).unwrap();
        let sent = sample(Pad(F, 9), true, n);
        check!(
            sent == Some(levels),
            "sent by the RX pin: {sent:x?}, {levels:x} expected"
        );
    }
    {
        let config = formats()[0];
        let mut uart = Uart::new_blocking_half_duplex(p.UART8.reborrow(), p.PE4.reborrow(), config).unwrap();
        let (levels, n) = character(0x5A, &config);
        delay_us(3_000);
        // As `blocking_write`, which on a single wire waits for the end
        // SAFETY: its TDR
        unsafe { ((UART8_BASE + 0x28) as *mut u32).write_volatile(0x5A) };
        let sent = sample(Pad(E, 4), true, n);
        delay_us(300);
        let mut data = [0];
        let _ = uart.read_ready();
        while uart.read_ready() == Ok(true) {
            let _ = uart.blocking_read(&mut data);
        }
        play(Pad(E, 4), character(0xC3, &config).0, n);
        delay_us(200);
        let ready = uart.read_ready();
        if ready == Ok(true) {
            let _ = uart.blocking_read(&mut data);
        }
        check!(
            sent == Some(levels) && data == [0xC3],
            "one wire: sent {sent:x?}, {levels:x} expected; received {ready:?} {data:x?}"
        );
    }

    info!("[end]");
    loop {
        watchdog.pet();
        Timer::after_secs(1).await;
    }
}
