//! Checks the drivers on the ODYSSEY-STM32MP135D with nothing connected, and prints the results on
//! its USB port: every step before it runs, so that the last line tells where it hangs. It writes
//! neither the EEPROM nor the SD card. The watchdog runs from the start and is not fed after the end:
//! the board always goes back to its boot ROM.
#![no_std]
#![no_main]

use core::fmt::Write as _;
use core::sync::atomic::{AtomicU32, Ordering};

use embassy_stm32mp13::exti::{self, ExtiInput};
use embassy_stm32mp13::gpio::{Input, Level, Output, OutputType, Pull, Speed};
use embassy_stm32mp13::time::{hz, khz, mhz};
use embassy_stm32mp13::timer::simple_pwm::{CountingMode, PwmPin, SimplePwm};
use embassy_stm32mp13::timer::tick::TickTimer;
use embassy_stm32mp13::timer::{Ch2, Ch3, Channel};
use embassy_stm32mp13::{
    adc, bind_interrupts, cpu, dma, dma_buffer, i2c, interrupt, peripherals, rcc, sdmmc, spi, usart, usb, wdg,
};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use static_cell::StaticCell;

bind_interrupts!(struct Irqs {
    OTG => usb::InterruptHandler<peripherals::USB_OTG_HS>;
    USART2 => usart::BufferedInterruptHandler<peripherals::USART2>;
    UART4 => usart::InterruptHandler<peripherals::UART4>;
    USART1 => usart::InterruptHandler<peripherals::USART1>;
    I2C1_EV => i2c::EventInterruptHandler<peripherals::I2C1>;
    I2C1_ER => i2c::ErrorInterruptHandler<peripherals::I2C1>;
    EXTI1 => exti::InterruptHandler<interrupt::typelevel::EXTI1>;
    ADC1 => adc::InterruptHandler<peripherals::ADC1>;
    DMA1_STREAM0 => dma::InterruptHandler<peripherals::DMA1_CH0>;
    DMA1_STREAM1 => dma::InterruptHandler<peripherals::DMA1_CH1>;
    DMA1_STREAM2 => dma::InterruptHandler<peripherals::DMA1_CH2>;
    DMA1_STREAM3 => dma::InterruptHandler<peripherals::DMA1_CH3>;
    DMA2_STREAM5 => dma::InterruptHandler<peripherals::DMA2_CH5>;
    DMA2_STREAM6 => dma::InterruptHandler<peripherals::DMA2_CH6>;
});

static TICKS: AtomicU32 = AtomicU32::new(0);

#[unsafe(no_mangle)]
extern "C" fn TIM5() {
    // SAFETY: the interrupt is only enabled by the timer, once it exists
    unsafe { TickTimer::<peripherals::TIM5>::steal() }.clear();
    TICKS.fetch_add(1, Ordering::Relaxed);
}

/// The mode of a pin: 3, analog, is disconnected
fn mode(port: u32, pin: u32) -> u32 {
    // SAFETY: the mode register of the port, clocked
    unsafe { core::ptr::read_volatile((0x5000_2000 + 0x1000 * port) as *const u32) >> (2 * pin) & 0b11 }
}

/// Connects the receiver of the UART4 to its transmitter, inside of it
fn uart_loop_back() {
    // SAFETY: the registers of the UART4, idle
    unsafe {
        let (cr1, cr3) = (0x4001_0000 as *mut u32, 0x4001_0008 as *mut u32);
        let enabled = cr1.read_volatile();
        cr1.write_volatile(enabled & !1);
        cr3.write_volatile(cr3.read_volatile() | 1 << 3);
        cr1.write_volatile(enabled);
    }
}

/// The part of the time a pin is high, per mille
fn high_per_mille(port: u32, pin: u32) -> u32 {
    let mut high = 0;
    for _ in 0..20_000 {
        // SAFETY: the input register of the port, clocked
        let idr = unsafe { core::ptr::read_volatile((0x5000_2010 + 0x1000 * port) as *const u32) };
        high += idr >> pin & 1;
    }
    high / 20
}

type UsbDriver = usb::Driver<'static, peripherals::USB_OTG_HS>;

#[embassy_executor::task]
async fn usb_task(mut device: embassy_usb::UsbDevice<'static, UsbDriver>) {
    device.run().await
}

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: embassy_executor::Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    static REPORT: StaticCell<Report> = StaticCell::new();
    let out = REPORT.init(Report {
        text: [0; 1024],
        len: 0,
    });

    static OUT_BUFFER: StaticCell<[u8; 1536]> = StaticCell::new();
    static CONFIG: StaticCell<[u8; 128]> = StaticCell::new();
    static BOS: StaticCell<[u8; 32]> = StaticCell::new();
    static CONTROL: StaticCell<[u8; 64]> = StaticCell::new();
    static STATE: StaticCell<State> = StaticCell::new();
    let driver = usb::Driver::new(p.USB_OTG_HS, Irqs, OUT_BUFFER.init([0; 1536]), usb::Config::default());
    let mut config = embassy_usb::Config::new(0x1209, 0x0001);
    config.product = Some("stm32mp13 selftest");
    config.serial_number = Some("selftest");
    let mut builder = embassy_usb::Builder::new(
        driver,
        config,
        CONFIG.init([0; 128]),
        BOS.init([0; 32]),
        &mut [],
        CONTROL.init([0; 64]),
    );
    let mut port = CdcAcmClass::new(&mut builder, STATE.init(State::new()), 512);
    if let Ok(task) = usb_task(builder.build()) {
        spawner.spawn(task);
    }

    // The longest step, the SD card without an answer, takes less
    let mut watchdog = wdg::IndependentWatchdog::new(p.IWDG1, 12_000_000);
    watchdog.unleash();
    while !port.dtr() {
        Timer::after_millis(20).await;
    }
    macro_rules! step {
        ($name:literal) => {
            let _ = write!(out, "[{}] ", $name);
            for chunk in out.text[..out.len].chunks(511) {
                let _ = with_timeout(Duration::from_millis(500), port.write_packet(chunk)).await;
            }
            out.len = 0;
            Timer::after_millis(20).await;
            watchdog.pet();
        };
    }

    step!("clocks");
    let _ = writeln!(out, "clocks: {:?}", rcc::clocks());

    step!("ticker");
    let ticker = TickTimer::new(p.TIM5, rcc::clocks().timg1 / 100_000, interrupt::Priority::P2);
    ticker.resume();
    let (t, n) = (Instant::now(), TICKS.load(Ordering::Relaxed));
    Timer::after_millis(100).await;
    let (us, n) = (t.elapsed().as_micros() as u32, TICKS.load(Ordering::Relaxed) - n);
    ticker.pause();
    let _ = writeln!(out, "ticker: {n} ticks in {us} us (expected {})", us / 10);

    let start = Instant::now();
    let mut worst = 0;
    for _ in 0..200 {
        let t = Instant::now();
        Timer::after_micros(50).await;
        worst = worst.max(t.elapsed().as_micros());
    }
    let _ = writeln!(
        out,
        "timers: 200 x 50 us in {} us, the longest {worst} us",
        start.elapsed().as_micros()
    );

    step!("pwm");
    let mut pwm = SimplePwm::new(
        p.TIM3,
        None,
        Some(PwmPin::<_, Ch2>::new(p.PA7, OutputType::PushPull)),
        None,
        None,
        hz(1000),
        CountingMode::EdgeAlignedUp,
    );
    let max = pwm.max_duty();
    for percent in [0, 25, 100] {
        pwm.set_duty(Channel::Ch2, max * percent / 100);
        pwm.enable(Channel::Ch2);
        Timer::after_millis(3).await;
        let _ = writeln!(
            out,
            "pwm TIM3 PA7 {} Hz {percent}%: high {} per mille",
            pwm.frequency().0,
            high_per_mille(0, 7)
        );
    }
    pwm.disable(Channel::Ch2);
    let mut pwm = SimplePwm::new(
        p.TIM2,
        None,
        None,
        Some(PwmPin::<_, Ch3>::new(p.PB10, OutputType::PushPull)),
        None,
        khz(20),
        CountingMode::CenterAlignedBothInterrupts,
    );
    let max = pwm.max_duty();
    pwm.set_duty(Channel::Ch3, max / 2);
    pwm.enable(Channel::Ch3);
    Timer::after_millis(1).await;
    let _ = writeln!(
        out,
        "pwm TIM2 PB10 {} Hz 50%: high {} per mille",
        pwm.frequency().0,
        high_per_mille(1, 10)
    );
    pwm.disable(Channel::Ch3);

    step!("exti");
    // The pull resistors make the edges: the pin is on the header, with nothing connected
    let mut pin = ExtiInput::new(p.PB1, p.EXTI1, Irqs, Pull::Down);
    let pull = |up: bool| {
        // SAFETY: the pull of the PB1, that of this example
        unsafe {
            let pupdr = 0x5000_300C as *mut u32;
            pupdr.write_volatile(pupdr.read_volatile() & !(0b11 << 2) | if up { 0b01 } else { 0b10 } << 2);
        }
    };
    let early = with_timeout(Duration::from_millis(10), pin.wait_for_any_edge())
        .await
        .is_ok();
    let mut edges = [None; 2];
    for (up, edge) in [true, false].into_iter().zip(&mut edges) {
        let change = async {
            Timer::after_millis(1).await;
            pull(up);
            Instant::now()
        };
        let wait = async {
            if up {
                pin.wait_for_rising_edge().await
            } else {
                pin.wait_for_falling_edge().await
            }
            Instant::now()
        };
        let both = embassy_futures::join::join(wait, change);
        *edge = with_timeout(Duration::from_millis(50), both)
            .await
            .ok()
            .map(|(seen, made)| seen.checked_duration_since(made).map(|d| d.as_micros()));
    }
    let _ = writeln!(
        out,
        "exti PB1: early {early} (false), the edges seen after (us) {edges:?}"
    );

    step!("adc start");
    let mut adc = adc::Adc::new(p.ADC1, Irqs);
    step!("adc vrefint");
    let mut vrefint = adc.enable_vrefint();
    Timer::after_millis(1).await;
    match with_timeout(Duration::from_millis(100), adc.read(&mut vrefint)).await {
        Ok(raw) => {
            let calibration = adc::Adc::vrefint_calibration();
            let vdda = adc::VREF_CALIB_MV * calibration as u32 / (raw as u32).max(1);
            let _ = writeln!(out, "adc VREFINT: {raw}, calibration {calibration}: VDDA {vdda} mV");
        }
        Err(_) => {
            let _ = writeln!(out, "adc VREFINT: TIMEOUT");
        }
    }
    step!("adc pin");
    let mut pin = adc::AnyAdcChannel::new(p.PA3);
    let _ = writeln!(
        out,
        "adc PA3 (floating): {:?}",
        with_timeout(Duration::from_millis(100), adc.read(&mut pin)).await.ok()
    );

    let _ = writeln!(out, "adc VREFINT, blocking: {}", adc.blocking_read(&mut vrefint));

    step!("usart");
    static TX: StaticCell<[u8; 64]> = StaticCell::new();
    static RX: StaticCell<[u8; 512]> = StaticCell::new();
    let mut config = usart::Config::default();
    config.baudrate = 1_000_000;
    match usart::BufferedUart::new(
        p.USART2,
        p.PF13,
        p.PD15,
        Irqs,
        TX.init([0; 64]),
        RX.init([0; 512]),
        config,
    ) {
        Ok(uart) => {
            // The single wire mode connects the receiver to the transmitter inside the USART
            // SAFETY: the registers of the USART2, idle
            unsafe {
                let (cr1, cr3) = (0x4C00_1000 as *mut u32, 0x4C00_1008 as *mut u32);
                let enabled = cr1.read_volatile();
                cr1.write_volatile(enabled & !1);
                cr3.write_volatile(1 << 3);
                cr1.write_volatile(enabled);
            }
            let (mut tx, mut rx) = uart.split();
            let sent: [u8; 300] = core::array::from_fn(|i| (i * 7) as u8);
            let mut received = [0; 300];
            let result = with_timeout(Duration::from_millis(200), async {
                let mut n = 0;
                while n < sent.len() {
                    n += tx.write(&sent[n..]).await?;
                }
                tx.flush().await?;
                n = 0;
                while n < received.len() {
                    n += rx.read(&mut received[n..]).await?;
                }
                Ok::<_, usart::Error>(())
            })
            .await;
            let _ = writeln!(
                out,
                "usart2 loopback, 300 bytes at 1 Mbaud: {result:?}, equal: {}",
                sent == received
            );
        }
        Err(e) => {
            let _ = writeln!(out, "usart2: {e:?}");
        }
    }

    step!("security");
    // SAFETY: the registers of the ETZPC, clocked here, and of the core
    unsafe {
        let set = 0x5000_0740 as *mut u32;
        set.write_volatile(1 << 13);
        set.read_volatile();
        let decprot: [u32; 5] = core::array::from_fn(|i| (0x5C00_7010 as *const u32).add(i).read_volatile());
        let (mut mpidr, mut l2ctlr): (u32, u32);
        core::arch::asm!("mrc p15, 0, {}, c0, c0, 5", out(reg) mpidr);
        core::arch::asm!("mrc p15, 1, {}, c9, c0, 2", out(reg) l2ctlr);
        let _ = writeln!(
            out,
            "decprot {decprot:08x?}, mpidr {mpidr:08x}, cores {}",
            (l2ctlr >> 24 & 0b11) + 1
        );
    }

    step!("sram");
    let words = dma_buffer!(u32, 64);
    for (i, word) in words.iter_mut().enumerate() {
        *word = i as u32 * 0x0101_0101;
    }
    let good = words
        .iter()
        .enumerate()
        .all(|(i, word)| *word == i as u32 * 0x0101_0101);
    let _ = writeln!(out, "sram: {good}");

    step!("dma to a port");
    // TIM6 paces the writes of a pattern to the BSRR of PD4: 100 kHz, a request per update
    let _pin = Output::new(p.PD4, Level::Low, Speed::Medium);
    for (i, word) in words.iter_mut().enumerate() {
        *word = if i % 4 == 0 { 1 << 4 } else { 1 << 20 };
    }
    // SAFETY: TIM6 is not used; the buffer is static; the BSRR of the port D
    unsafe {
        let enable = 0x5000_0700 as *mut u32;
        enable.write_volatile(1 << 4);
        enable.read_volatile();
        let tim6 = 0x4000_4000 as *mut u32;
        tim6.add(0x2C / 4).write_volatile(rcc::clocks().timg1 / 100_000 - 1);
        tim6.add(0x0C / 4).write_volatile(1 << 8);
        for open in [false, true] {
            if open {
                dma::open_pins(3, 1 << 4);
            }
            let player =
                dma::RingPlayer::<u32>::new(p.DMA2_CH0.clone_unchecked(), 69, 0x5000_5018, dma::Priority::VeryHigh);
            player.start(words.as_ptr(), 64);
            tim6.write_volatile(1);
            Timer::after_millis(1).await;
            let high = high_per_mille(3, 4);
            let _ = writeln!(
                out,
                "pins open {open}: PD4 high {high} per mille (250), left {}, failed {}",
                player.remaining(),
                player.failed()
            );
            tim6.write_volatile(0);
            player.stop();
        }
    }

    step!("uart dma");
    let mut config = usart::Config::default();
    config.baudrate = 1_000_000;
    let uart = usart::Uart::new(
        p.UART4,
        p.PA13,
        p.PE5,
        p.DMA1_CH1,
        p.DMA1_CH0,
        Irqs,
        dma_buffer!(u8, 128),
        dma_buffer!(u8, 512),
        config,
    );
    match uart {
        Ok(mut uart) => {
            uart.loop_back();
            let (mut tx, mut rx) = uart.split();
            let sent: [u8; 1000] = core::array::from_fn(|i| (i * 7 + i / 256) as u8);
            let mut received = [0; 1000];
            let t = Instant::now();
            let result = with_timeout(Duration::from_millis(200), async {
                let write = async {
                    tx.write(&sent).await?;
                    tx.flush().await
                };
                embassy_futures::join::join(write, rx.read(&mut received)).await
            })
            .await;
            let _ = writeln!(
                out,
                "uart4 dma, 1000 bytes at 1 Mbaud: {result:?} in {} us, equal: {}",
                t.elapsed().as_micros(),
                sent == received
            );
            let mut message = [0; 64];
            let result = with_timeout(
                Duration::from_millis(50),
                embassy_futures::join::join(tx.write(&sent[..20]), rx.read_until_idle(&mut message)),
            )
            .await;
            let _ = writeln!(out, "message of 20: {result:?}, equal: {}", message[..20] == sent[..20]);
        }
        Err(e) => {
            let _ = writeln!(out, "uart4: {e:?}");
        }
    }

    step!("uart again");
    // Dropped, and built again: single directions, the halves borrowed, the ring, and by polling
    {
        // SAFETY: the driver before was dropped
        let p = unsafe { embassy_stm32mp13::Peripherals::steal() };
        let sent: [u8; 200] = core::array::from_fn(|i| (i * 11) as u8);
        let mut received = [0; 200];
        match usart::Uart::new(
            p.UART4,
            p.PA13,
            p.PE5,
            p.DMA1_CH1,
            p.DMA1_CH0,
            Irqs,
            dma_buffer!(u8, 64),
            dma_buffer!(u8, 256),
            config,
        ) {
            Ok(mut uart) => {
                uart.loop_back();
                let result = {
                    let (mut tx, mut rx) = uart.split_ref();
                    let both = embassy_futures::join::join(tx.write(&sent), rx.read(&mut received));
                    with_timeout(Duration::from_millis(50), both).await
                };
                let _ = writeln!(out, "uart4 split_ref: {result:?}, equal: {}", sent == received);
                received.fill(0);
                let result = uart.set_baudrate(500_000);
                let written = uart.blocking_write(&sent);
                let read = uart.blocking_read(&mut received);
                let _ = writeln!(
                    out,
                    "uart4 at 500k, blocking: {result:?} {written:?} {read:?}, equal: {}",
                    sent == received
                );
                let (mut tx, rx) = uart.split();
                let mut rx = rx.into_ring_buffered();
                received.fill(0);
                let _ = tx.write(&sent[..50]).await;
                let mut n = 0;
                while let Ok(Ok(more)) = with_timeout(Duration::from_millis(5), rx.read(&mut received[n..])).await {
                    n += more;
                }
                let _ = writeln!(out, "uart4 ring: {n} of 50, equal: {}", sent[..50] == received[..50]);
                tx.send_break();
                let _ = writeln!(
                    out,
                    "uart4 break: {:?}",
                    with_timeout(Duration::from_millis(5), rx.read(&mut received)).await
                );
            }
            Err(e) => {
                let _ = writeln!(out, "uart4: {e:?}");
            }
        }
        // SAFETY: as above
        let p = unsafe { embassy_stm32mp13::Peripherals::steal() };
        if let Ok(mut uart) = usart::Uart::new_blocking(p.UART4, p.PA13, p.PE5, config) {
            uart_loop_back();
            let mut received = [0; 12];
            let written = uart.blocking_write(&sent[..12]);
            let _ = uart.blocking_flush();
            let read = uart.blocking_read(&mut received);
            let _ = writeln!(
                out,
                "uart4 blocking: {written:?} {read:?}, equal: {}",
                sent[..12] == received
            );
        }
        // Without its clock its registers read as zero, or as they were
        let _ = writeln!(out, "uart4 dropped: PA13 disconnected: {}", mode(0, 13) == 0b11);
    }

    step!("spi dma");
    for (mode, pull) in [(spi::MODE_0, Pull::Up), (spi::MODE_3, Pull::Down)] {
        // SAFETY: one after the other
        let p = unsafe { embassy_stm32mp13::Peripherals::steal() };
        let mut config = spi::Config::default();
        (config.mode, config.frequency, config.miso_pull) = (mode, mhz(8), pull);
        // SAFETY: as above, the previous one is not used any more
        let (rx, tx) = unsafe {
            static mut TAKEN: Option<(*mut [u8; 256], *mut [u8; 256])> = None;
            #[allow(static_mut_refs)]
            let (rx, tx) =
                *TAKEN.get_or_insert_with(|| (dma_buffer!(u8, 256) as *mut _, dma_buffer!(u8, 256) as *mut _));
            (&mut *rx, &mut *tx)
        };
        match spi::Spi::new(
            p.SPI5, p.PG10, p.PH12, p.PE4, p.DMA2_CH6, p.DMA2_CH5, Irqs, tx, rx, config,
        ) {
            Ok(mut bus) => {
                let mut data = [0x55u8; 600];
                let t = Instant::now();
                let result = with_timeout(Duration::from_millis(100), bus.transfer_in_place(&mut data)).await;
                let expected = if pull == Pull::Up { 0xFF } else { 0 };
                let _ = writeln!(
                    out,
                    "spi5 {pull:?}, 600 bytes at 8 MHz: {result:?} in {} us, all {expected:02x}: {}",
                    t.elapsed().as_micros(),
                    data.iter().all(|b| *b == expected),
                );
            }
            Err(e) => {
                let _ = writeln!(out, "spi5: {e:?}");
            }
        }
    }

    step!("spi blocking");
    for (mode, pull) in [(spi::MODE_0, Pull::Up), (spi::MODE_3, Pull::Down)] {
        // SAFETY: one after the other
        let p = unsafe { embassy_stm32mp13::Peripherals::steal() };
        let mut config = spi::Config::default();
        (config.mode, config.frequency, config.miso_pull) = (mode, mhz(8), pull);
        match spi::Spi::new_blocking(p.SPI5, p.PG10, p.PH12, p.PE4, config) {
            Ok(mut bus) => {
                let mut data = [0x55u8; 600];
                let t = Instant::now();
                let result = bus.blocking_transfer_in_place(&mut data);
                let expected = if pull == Pull::Up { 0xFF } else { 0 };
                let _ = writeln!(
                    out,
                    "spi5 {pull:?}, 600 bytes at {:?}: {result:?} in {} us, all {expected:02x}: {}",
                    bus.frequency(),
                    t.elapsed().as_micros(),
                    data.iter().all(|b| *b == expected),
                );
            }
            Err(e) => {
                let _ = writeln!(out, "spi5: {e:?}");
            }
        }
    }
    let mut config = spi::Config::default();
    config.frequency = khz(100);
    // SAFETY: as above
    let q = unsafe { embassy_stm32mp13::Peripherals::steal() };
    let _ = writeln!(
        out,
        "spi5 at 100 kHz: {:?}",
        spi::Spi::new_blocking(q.SPI5, q.PG10, q.PH12, q.PE4, config).err()
    );

    step!("i2c");
    let mut config = i2c::Config::default();
    config.frequency = khz(400);
    // SAFETY: a driver after another, each one dropped before the next
    let pins = || unsafe { embassy_stm32mp13::Peripherals::steal() };
    let q = pins();
    let mut i2c = i2c::I2c::new_without_dma(q.I2C1, q.PB8, q.PE8, Irqs, config).unwrap();
    let _wp = Output::new(p.PF12, Level::High, Speed::Low); // the EEPROM, write protected
    let mut data = [0; 300];
    let t = Instant::now();
    let result = i2c.write_read(0x50, &[0, 0], &mut data).await;
    let _ = writeln!(
        out,
        "eeprom, 300 bytes: {result:?} in {} us, the first {:02x?}",
        t.elapsed().as_micros(),
        &data[..8]
    );
    let _ = writeln!(out, "i2c, nobody at 0x2a: {:?}", i2c.write(0x2A, &[0]).await);
    let _ = writeln!(
        out,
        "eeprom again: {:?}",
        i2c.write_read(0x50, &[0, 0], &mut data[..4]).await
    );
    step!("i2c dma");
    drop(i2c);
    let q = pins();
    let mut i2c = i2c::I2c::new(
        q.I2C1,
        q.PB8,
        q.PE8,
        q.DMA1_CH3,
        q.DMA1_CH2,
        Irqs,
        dma_buffer!(u8, i2c::DMA_LEN),
        config,
    )
    .unwrap();
    let mut by_dma = [0; 300];
    let result = i2c.write_read(0x50, &[0, 0], &mut by_dma).await;
    let _ = writeln!(out, "eeprom by dma: {result:?}, equal: {}", by_dma[4..] == data[4..]);
    let _ = writeln!(out, "i2c dma, nobody at 0x2a: {:?}", i2c.write(0x2A, &[0; 8]).await);
    let result = i2c.write_read(0x50, &[0, 0], &mut by_dma).await;
    let _ = writeln!(
        out,
        "eeprom by dma again: {result:?}, equal: {}",
        by_dma[4..] == data[4..]
    );

    // A transaction dropped halfway leaves the bus free
    let dropped = with_timeout(Duration::from_micros(300), i2c.write_read(0x50, &[0, 0], &mut by_dma)).await;
    let result = i2c.write_read(0x50, &[0, 0], &mut by_dma).await;
    let _ = writeln!(
        out,
        "eeprom, one dropped ({}): {result:?}, equal: {}",
        dropped.is_err(),
        by_dma[4..] == data[4..]
    );
    drop(i2c);
    step!("i2c blocking");
    let q = pins();
    let mut i2c = i2c::I2c::new_blocking(q.I2C1, q.PB8, q.PE8, config).unwrap();
    by_dma.fill(0);
    let result = i2c.blocking_write_read(0x50, &[0, 0], &mut by_dma);
    let _ = writeln!(
        out,
        "eeprom by polling: {result:?}, equal: {}",
        by_dma[4..] == data[4..]
    );
    let _ = writeln!(
        out,
        "i2c by polling, nobody at 0x2a: {:?}",
        i2c.blocking_write(0x2A, &[0])
    );
    let result = i2c.blocking_write_read(0x50, &[0, 0], &mut by_dma);
    let _ = writeln!(
        out,
        "eeprom by polling again: {result:?}, equal: {}",
        by_dma[4..] == data[4..]
    );

    step!("sd detect");
    let detect = Input::new(p.PH10, Pull::Up);
    Timer::after_millis(1).await;
    let _ = writeln!(out, "sd: card in the slot: {}", detect.is_low());
    step!("sd init");
    let mut sd = sdmmc::Sdmmc::new(p.SDMMC1, p.PC12, p.PD2, p.PC8, p.PC9, p.PC10, p.PC11);
    match sd.blocking_init_card(mhz(25)) {
        Ok(card) => {
            static BUFFER: StaticCell<[u8; 65536]> = StaticCell::new();
            let buffer = BUFFER.init([0; 65536]);
            let result = sd.blocking_read_blocks(0, &mut buffer[..512]);
            let _ = writeln!(
                out,
                "sd: {} MB, block 0 {result:?}, signature {:02x?}",
                card.blocks / 2048,
                &buffer[510..512]
            );
            step!("sd read");
            let t = Instant::now();
            let mut result = Ok(());
            for i in 0..16 {
                result = result.and(sd.blocking_read_blocks(i * 128, buffer));
            }
            let _ = writeln!(out, "sd: 1 MB {result:?} in {} us", t.elapsed().as_micros());
            let _ = sd.blocking_read_blocks(2048, buffer);
            step!("sd dma");
            static CHECK: StaticCell<[u8; 65536]> = StaticCell::new();
            let check = CHECK.init([0; 65536]);
            let mut sd = sd.with_dma(dma_buffer!(u8, 8192));
            check.fill(0x5A);
            let result = sd.blocking_read_blocks(2048, check);
            let _ = writeln!(
                out,
                "sd by dma: {result:?}, equal: {}, not zero: {}",
                check == buffer,
                check.iter().any(|b| *b != 0)
            );
            let different = || (0..65536).filter(|i| check[*i] != buffer[*i]);
            let _ = writeln!(
                out,
                "different: {}, first {:?}, last {:?}",
                different().count(),
                different().next(),
                different().next_back()
            );
            if let Some(i) = different().next() {
                let i = i & !31;
                let _ = writeln!(out, "{:02x?}\n{:02x?}", &buffer[i..i + 32], &check[i..i + 32]);
            }
            let t = Instant::now();
            let mut result = Ok(());
            for i in 0..16 {
                result = result.and(sd.blocking_read_blocks(i * 128, check));
            }
            let _ = writeln!(out, "sd by dma: 1 MB {result:?} in {} us", t.elapsed().as_micros());
        }
        Err(e) => {
            let _ = writeln!(out, "sd: {e:?}");
        }
    }

    step!("fpu");
    // Floating point and the caches, a rough figure of the speed
    cpu::enable_cycle_counter();
    let t = Instant::now();
    let mut x = 1.0f32;
    for i in 0..1_000_000 {
        x = core::hint::black_box(x * 1.000_001 + i as f32 * 1e-9);
    }
    let _ = writeln!(out, "fpu: 1M iterations in {} us ({x})", t.elapsed().as_micros());

    let mut leds = [
        Output::new(p.PH2, Level::Low, Speed::Low),
        Output::new(p.PC3, Level::Low, Speed::Low),
        Output::new(p.PH5, Level::Low, Speed::Low),
    ];
    step!("end");
    // Not fed any more
    loop {
        for led in &mut leds {
            led.toggle();
            Timer::after_millis(200).await;
        }
    }
}

struct Report {
    text: [u8; 1024],
    len: usize,
}
impl core::fmt::Write for Report {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        for b in s.bytes() {
            if self.len < self.text.len() {
                self.text[self.len] = b;
                self.len += 1;
            }
        }
        Ok(())
    }
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    embassy_stm32mp13::rt::panic_reset(info)
}
