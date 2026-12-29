//! The CRC-32 of a text
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::crc::{Config, Crc, InputReverseConfig};
use embassy_time::Timer;
use log::info;

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);
    info!("Hello World!");

    let mut config = Config::default();
    config.reverse_in = InputReverseConfig::Byte;
    config.reverse_out = true;
    let mut crc = Crc::new(p.CRC1, config).unwrap();

    loop {
        crc.reset();
        let sum = crc.feed_bytes(b"123456789") ^ 0xFFFF_FFFF;
        info!("CRC-32: {sum:#010x} (cbf43926)");
        Timer::after_secs(1).await;
    }
}
