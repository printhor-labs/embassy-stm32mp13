//! Checks the I2C on the ODYSSEY-STM32MP135D, with nothing connected: `ok` or `FAIL` in each line. The program plays the
//! other side of the bus: it reads its lines, and moves them with their pull resistors. It writes nothing in the EEPROM
//! nor in the PMIC
#![no_std]
#![no_main]

#[path = "../bench.rs"]
mod bench;
#[path = "../usb_log.rs"]
mod usb_log;

use bench::{Pad, pattern};
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_futures::select::{Either, select};
use embassy_futures::yield_now;
use embassy_stm32mp13::i2c::{
    self, AddrMask, Address, Config, Error, I2c, OA2, OwnAddresses, SendStatus, SlaveAddrConfig, SlaveCommand,
    SlaveCommandKind, pec,
};
use embassy_stm32mp13::time::khz;
use embassy_stm32mp13::wdg::IndependentWatchdog;
use embassy_stm32mp13::{bind_interrupts, dma, dma_buffer, peripherals};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use log::info;

bind_interrupts!(struct Irqs {
    I2C1_EV => i2c::EventInterruptHandler<peripherals::I2C1>;
    I2C1_ER => i2c::ErrorInterruptHandler<peripherals::I2C1>;
    I2C2_EV => i2c::EventInterruptHandler<peripherals::I2C2>;
    I2C2_ER => i2c::ErrorInterruptHandler<peripherals::I2C2>;
    I2C3_EV => i2c::EventInterruptHandler<peripherals::I2C3>;
    I2C3_ER => i2c::ErrorInterruptHandler<peripherals::I2C3>;
    I2C4_EV => i2c::EventInterruptHandler<peripherals::I2C4>;
    I2C4_ER => i2c::ErrorInterruptHandler<peripherals::I2C4>;
    I2C5_EV => i2c::EventInterruptHandler<peripherals::I2C5>;
    I2C5_ER => i2c::ErrorInterruptHandler<peripherals::I2C5>;
    DMA2_STREAM0 => dma::InterruptHandler<peripherals::DMA2_CH0>;
    DMA2_STREAM1 => dma::InterruptHandler<peripherals::DMA2_CH1>;
});

/// Of the I2C5. PD7, of the I2C3, has a resistor in the board that wins
const SCL: Pad = Pad(7, 13);
const SDA: Pad = Pad(5, 3);

async fn level(pad: Pad, high: bool) {
    while pad.level() != high {
        yield_now().await;
    }
}
async fn half() {
    Timer::after_micros(10).await;
}

//#region "The program is the controller"

async fn start() {
    SDA.pull(true);
    half().await;
    SCL.pull(true);
    level(SCL, true).await;
    half().await;
    SDA.pull(false);
    half().await;
    SCL.pull(false);
    half().await;
}
async fn stop() {
    SDA.pull(false);
    half().await;
    SCL.pull(true);
    level(SCL, true).await;
    half().await;
    SDA.pull(true);
    half().await;
}
async fn bit(out: bool) -> bool {
    SDA.pull(out);
    half().await;
    SCL.pull(true);
    level(SCL, true).await;
    half().await;
    let bit = SDA.level();
    SCL.pull(false);
    half().await;
    bit
}
/// Whether it was acknowledged
async fn put(byte: u8) -> bool {
    for i in (0..8).rev() {
        bit(byte >> i & 1 != 0).await;
    }
    !bit(true).await
}
async fn take(acknowledge: bool) -> u8 {
    let mut byte = 0;
    for _ in 0..8 {
        byte = byte << 1 | bit(true).await as u8;
    }
    bit(!acknowledge).await;
    byte
}
/// Writes, and then reads if there is something to read: how many bytes were acknowledged, with those of the address
async fn controller(address: &[u8], write: &[u8], read: &mut [u8]) -> usize {
    let mut acknowledged = 0;
    if !write.is_empty() {
        start().await;
        for byte in address.iter().chain(write) {
            if !put(*byte).await {
                stop().await;
                return acknowledged;
            }
            acknowledged += 1;
        }
    }
    if !read.is_empty() {
        start().await;
        if !put(address[0] | 1).await {
            stop().await;
            return acknowledged;
        }
        acknowledged += 1;
        let last = read.len() - 1;
        for (i, byte) in read.iter_mut().enumerate() {
            *byte = take(i < last).await;
        }
    }
    stop().await;
    acknowledged
}

//#endregion

//#region "The program is the target"

/// What it saw in the bus
struct Seen {
    bytes: [u8; 40],
    len: usize,
    starts: u32,
    stopped: bool,
}
impl Seen {
    fn new() -> Self {
        Self {
            bytes: [0; 40],
            len: 0,
            starts: 0,
            stopped: false,
        }
    }
}
enum Next {
    Bit(bool),
    Start,
    Stop,
}
/// What comes in the next pulse of the clock
async fn next() -> Next {
    level(SCL, true).await;
    let data = SDA.level();
    while SCL.level() {
        if SDA.level() != data {
            return if data { Next::Start } else { Next::Stop };
        }
        yield_now().await;
    }
    Next::Bit(data)
}
/// Attends a whole transaction: acknowledges everything, and gives `answer` to the reads
async fn target(answer: &[u8], seen: &mut Seen) {
    level(SDA, false).await;
    seen.starts = 1;
    level(SCL, false).await;
    let mut answer = answer.iter();
    'message: loop {
        let mut reading = false;
        let mut first = true;
        loop {
            if reading && !first {
                let byte = answer.next().copied().unwrap_or(0xFF);
                for i in (0..8).rev() {
                    SDA.pull(byte >> i & 1 != 0);
                    level(SCL, true).await;
                    level(SCL, false).await;
                }
                SDA.pull(true);
                if matches!(next().await, Next::Bit(true)) {
                    // Enough
                    reading = false;
                }
                continue;
            }
            let mut byte = 0;
            for _ in 0..8 {
                match next().await {
                    Next::Bit(bit) => byte = byte << 1 | bit as u8,
                    Next::Start => {
                        seen.starts += 1;
                        level(SCL, false).await;
                        continue 'message;
                    }
                    Next::Stop => {
                        seen.stopped = true;
                        return;
                    }
                }
            }
            if let Some(place) = seen.bytes.get_mut(seen.len) {
                *place = byte;
                seen.len += 1;
            }
            if first {
                reading = byte & 1 != 0;
            }
            first = false;
            SDA.pull(false);
            level(SCL, true).await;
            level(SCL, false).await;
            SDA.pull(true);
        }
    }
}

//#endregion

fn slow() -> Config {
    let mut config = Config::default();
    config.frequency = khz(20);
    config.scl_pullup = true;
    config.sda_pullup = true;
    config.timeout = Duration::from_millis(100);
    config
}
const LIMIT: Duration = Duration::from_millis(200);

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let mut p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);
    // Whatever hangs, the board comes back
    let mut watchdog = IndependentWatchdog::new(p.IWDG1, 30_000_000);
    watchdog.unleash();
    Timer::after_secs(2).await;
    let buffer = dma_buffer!(u8, i2c::DMA_LEN);

    info!("> nobody answers, in each instance");
    Timer::after_millis(50).await;
    macro_rules! instance {
        ($($i2c:ident $scl:ident $sda:ident;)*) => {$({
            let mut config = Config::default();
            (config.scl_pullup, config.sda_pullup) = (true, true);
            let mut i2c = I2c::new(
                p.$i2c.reborrow(), p.$scl.reborrow(), p.$sda.reborrow(), p.DMA2_CH0.reborrow(), p.DMA2_CH1.reborrow(),
                Irqs, &mut *buffer, config,
            ).unwrap();
            let start = Instant::now();
            let result = with_timeout(LIMIT, i2c.write(0x2A, &[0; 3])).await;
            let time = start.elapsed().as_micros();
            let blocking = i2c.blocking_read(0x2A, &mut [0; 3]);
            let ten = with_timeout(LIMIT, i2c.transaction_to(Address::TenBit(0x2A5), &mut [i2c::Operation::Write(&[0])])).await;
            check!(
                result == Ok(Err(Error::Nack)) && blocking == Err(Error::Nack) && ten == Ok(Err(Error::Nack))
                    && time < 1_000,
                "{}: {result:?} in {time} us, {blocking:?} by polling, {ten:?} of 10 bits", stringify!($i2c)
            );
        })*};
    }
    instance! {
        I2C1 PB8 PE8;
        I2C2 PF2 PF1;
        I2C3 PH12 PD7;
        I2C5 PH13 PF3;
    }
    {
        // The bus of the PMIC: only reads its version
        let mut i2c = I2c::new(
            p.I2C4.reborrow(),
            p.PE15.reborrow(),
            p.PB7.reborrow(),
            p.DMA2_CH0.reborrow(),
            p.DMA2_CH1.reborrow(),
            Irqs,
            &mut *buffer,
            Config::default(),
        )
        .unwrap();
        let mut version = [0];
        let result = with_timeout(LIMIT, i2c.write_read(0x33, &[0x06], &mut version)).await;
        check!(
            result == Ok(Ok(())) && version[0] != 0 && version[0] != 0xFF,
            "I2C4: version of the PMIC {version:x?}, {result:?}"
        );
    }

    info!("> controller, I2C5: PH13 SCL, PF3 SDA");
    Timer::after_millis(50).await;
    {
        let mut i2c = I2c::new(
            p.I2C5.reborrow(),
            p.PH13.reborrow(),
            p.PF3.reborrow(),
            p.DMA2_CH0.reborrow(),
            p.DMA2_CH1.reborrow(),
            Irqs,
            &mut *buffer,
            slow(),
        )
        .unwrap();
        let data: [u8; 20] = core::array::from_fn(|i| pattern(i) as u8);
        let answer: [u8; 20] = core::array::from_fn(|i| pattern(i + 40) as u8);
        {
            let (mut seen, mut read) = (Seen::new(), [0; 20]);
            let (_, result) = join(
                with_timeout(LIMIT, target(&answer, &mut seen)),
                i2c.write_read(0x2A, &data, &mut read),
            )
            .await;
            let sent = seen.bytes[0] == 0x54 && seen.bytes[1..21] == data && seen.bytes[21] == 0x55 && seen.len == 22;
            check!(
                result.is_ok() && sent && read == answer && seen.starts == 2 && seen.stopped,
                "7 bits, writes 20 and reads 20: {result:?}, sent right {sent}, read right {}, {} starts, stop {}",
                read == answer,
                seen.starts,
                seen.stopped
            );
        }
        {
            let (mut seen, mut read) = (Seen::new(), [0; 5]);
            let mut operations = [i2c::Operation::Write(&data[..3]), i2c::Operation::Read(&mut read)];
            let (_, result) = join(
                with_timeout(LIMIT, target(&answer, &mut seen)),
                i2c.transaction_to(Address::TenBit(0x2A5), &mut operations),
            )
            .await;
            // The two highest bits go in the first byte
            let sent =
                seen.bytes[..2] == [0xF4, 0xA5] && seen.bytes[2..5] == data[..3] && seen.bytes[seen.len - 1] == 0xF5;
            check!(
                result.is_ok() && sent && read == answer[..5] && seen.stopped,
                "10 bits, writes 3 and reads 5: {result:?}, on the bus {:x?}, read {read:x?} of {:x?}",
                &seen.bytes[..seen.len],
                &answer[..5]
            );
        }
        {
            let mut seen = Seen::new();
            let (_, result) = join(
                with_timeout(LIMIT, target(&[], &mut seen)),
                i2c.write_with_pec(0x2A, &data[..3]),
            )
            .await;
            let expected = pec([0x54, data[0], data[1], data[2]]);
            check!(
                result.is_ok() && seen.len == 5 && seen.bytes[4] == expected && pec(*b"123456789") == 0xF4,
                "writes with its code: {result:?}, {:x?}, code {expected:x}",
                &seen.bytes[..seen.len]
            );
            let good = pec([0x54, 0x07, 0x55, answer[0], answer[1]]);
            let mut results = [Ok(()); 2];
            for (i, result) in results.iter_mut().enumerate() {
                let (mut seen, mut read) = (Seen::new(), [0; 2]);
                let answer = [answer[0], answer[1], good ^ i as u8];
                (_, *result) = join(
                    with_timeout(LIMIT, target(&answer, &mut seen)),
                    i2c.write_read_with_pec(0x2A, &[0x07], &mut read),
                )
                .await;
            }
            check!(
                results == [Ok(()), Err(Error::Pec)],
                "reads with a right code and with a wrong one: {results:?}"
            );
        }
        // The other side holds the clock for ever: the limits of the SMBus
        let mut config = slow();
        config.smbus_timeouts = true;
        i2c.set_config(&config).unwrap();
        let start = Instant::now();
        let hold = async {
            level(SDA, false).await;
            level(SCL, false).await;
            SCL.pull(false);
        };
        let (_, result) = join(with_timeout(LIMIT, hold), i2c.write(0x2A, &[0])).await;
        let time = start.elapsed().as_millis();
        SCL.pull(true);
        check!(
            result == Err(Error::Timeout) && (8..35).contains(&time),
            "a clock held low: {result:?} in {time} ms"
        );
    }

    info!("> target of another controller, I2C5");
    Timer::after_millis(50).await;
    {
        let i2c = I2c::new(
            p.I2C5.reborrow(),
            p.PH13.reborrow(),
            p.PF3.reborrow(),
            p.DMA2_CH0.reborrow(),
            p.DMA2_CH1.reborrow(),
            Irqs,
            &mut *buffer,
            slow(),
        )
        .unwrap();
        let mut i2c = i2c.into_slave_multimaster(SlaveAddrConfig {
            addr: OwnAddresses::Both {
                oa1: Address::SevenBit(0x2A),
                oa2: OA2 {
                    addr: 0x30,
                    mask: AddrMask::MASK1,
                },
            },
            general_call: true,
        });
        let data: [u8; 6] = core::array::from_fn(|i| pattern(i + 7) as u8);
        let answer: [u8; 4] = core::array::from_fn(|i| pattern(i + 90) as u8);
        let call = |kind, address| Ok(SlaveCommand { kind, address });
        use SlaveCommandKind::{Read, Write};
        {
            // A write, and a read after a start again
            let (mut received, mut read) = ([0; 10], [0; 4]);
            let side = async {
                let first = i2c.listen().await;
                let n = i2c.respond_to_write(&mut received).await;
                let second = i2c.listen().await;
                (first, n, second, i2c.respond_to_read(&answer).await)
            };
            let result = with_timeout(LIMIT, join(side, controller(&[0x54], &data, &mut read))).await;
            let Ok(((first, n, second, status), acknowledged)) = result else {
                info!("FAIL a target: {result:?}");
                return;
            };
            let address = Address::SevenBit(0x2A);
            check!(
                first == call(Write, address) && n == Ok(6) && received[..6] == data && acknowledged == 8,
                "written: {first:?}, {n:?} bytes, {acknowledged} acknowledged"
            );
            check!(
                second == call(Read, address) && status == Ok(SendStatus::Done) && read == answer,
                "read: {second:?}, {status:?}, {read:x?} of {answer:x?}"
            );
        }
        {
            // More than there is room for, less than there is to read, and more than there is to read
            let mut received = [0; 4];
            let side = async {
                let _ = i2c.listen().await;
                i2c.respond_to_write(&mut received).await
            };
            let (n, acknowledged) = join(with_timeout(LIMIT, side), controller(&[0x54], &data, &mut [])).await;
            check!(
                n == Ok(Ok(4)) && received == data[..4] && acknowledged == 5,
                "6 bytes for a buffer of 4: {n:?}, {acknowledged} acknowledged with the address"
            );
            let mut results = [const { Ok(Ok(SendStatus::Done)) }; 2];
            let mut read = [[0; 6]; 2];
            for (i, len) in [2, 6].into_iter().enumerate() {
                let side = async {
                    let _ = i2c.listen().await;
                    i2c.respond_to_read(&answer).await
                };
                (results[i], _) = join(with_timeout(LIMIT, side), controller(&[0x54], &[], &mut read[i][..len])).await;
            }
            check!(
                results == [Ok(Ok(SendStatus::LeftoverBytes(2))), Ok(Ok(SendStatus::Done))]
                    && read[0][..2] == answer[..2]
                    && read[1][..4] == answer
                    && read[1][4..] == [0xFF; 2],
                "2 and 6 read of 4: {results:?} {read:x?}"
            );
        }
        {
            let mut calls = [None; 4];
            let mut acknowledged = [0; 4];
            for (i, address) in [0x31, 0x32, 0, 0x2B].into_iter().enumerate() {
                let mut received = [0; 4];
                let side = async {
                    let command = i2c.listen().await;
                    let _ = i2c.respond_to_write(&mut received).await;
                    command
                };
                let bus = async {
                    let n = controller(&[address << 1], &[1], &mut []).await;
                    Timer::after_millis(1).await;
                    n
                };
                let result = with_timeout(LIMIT, select(join(side, bus), Timer::after_millis(20))).await;
                if let Ok(Either::First((Ok(command), n))) = result {
                    (calls[i], acknowledged[i]) = (Some(command.address), n);
                }
            }
            let seven = |address| Some(Address::SevenBit(address));
            check!(
                calls == [seven(0x31), None, seven(0), None] && acknowledged[0] == 2,
                "second address with a mask, another, general call, another: {calls:?}"
            );
        }
        {
            i2c.reconfigure_addresses(OwnAddresses::OA1(Address::TenBit(0x2A5)));
            let mut received = [0; 4];
            let mut read = [0; 2];
            let side = async {
                let first = i2c.listen().await;
                let n = i2c.respond_to_write(&mut received).await;
                let second = i2c.listen().await;
                (first, n, second, i2c.respond_to_read(&answer).await)
            };
            let result = with_timeout(LIMIT, join(side, controller(&[0xF4, 0xA5], &data[..3], &mut read))).await;
            let address = Address::TenBit(0x2A5);
            check!(
                matches!(result, Ok(((first, Ok(3), second, Ok(SendStatus::LeftoverBytes(2))), 6))
                    if first == call(Write, address) && second == call(Read, address))
                    && received[..3] == data[..3]
                    && read == answer[..2],
                "10 bits: {result:?}, received {received:x?}, read {read:x?}"
            );
        }
        {
            // It is also a controller
            let mut seen = Seen::new();
            let (_, result) = join(with_timeout(LIMIT, target(&[], &mut seen)), i2c.write(0x44, &data[..2])).await;
            check!(
                result.is_ok() && seen.bytes[..seen.len] == [0x88, data[0], data[1]],
                "a controller meanwhile: {result:?} {:x?}",
                &seen.bytes[..seen.len]
            );
            // The controller goes away in the middle
            let side = async {
                let _ = i2c.listen().await;
                i2c.respond_to_write(&mut [0; 4]).await
            };
            let bus = async {
                start().await;
                put(0xF4).await;
                put(0xA5).await;
                put(1).await;
            };
            let (result, ()) = join(with_timeout(LIMIT, side), bus).await;
            SCL.pull(true);
            SDA.pull(true);
            check!(
                result == Ok(Err(Error::Timeout)),
                "a controller that goes away: {result:?}"
            );
            let mut received = [0; 4];
            let side = async {
                let _ = i2c.listen().await;
                i2c.respond_to_write(&mut received).await
            };
            Timer::after_millis(1).await;
            let result = with_timeout(LIMIT, join(side, controller(&[0xF4, 0xA5], &data[..3], &mut []))).await;
            check!(
                matches!(result, Ok((Ok(3), 5))) && received[..3] == data[..3],
                "and it attends the next one: {result:?}"
            );
        }
    }
    info!("[end]");
    loop {
        watchdog.pet();
        Timer::after_secs(1).await;
    }
}
