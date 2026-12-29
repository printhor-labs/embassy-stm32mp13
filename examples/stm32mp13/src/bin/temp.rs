//! The temperature of the die
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::bind_interrupts;
use embassy_stm32mp13::dts::{self, Dts};
use embassy_time::Timer;
use log::info;

bind_interrupts!(struct Irqs {
    DTS => dts::InterruptHandler;
});

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);
    info!("Hello World!");

    let mut dts = Dts::new(p.DTS, Irqs, dts::Config::default()).unwrap();

    loop {
        info!("{:.1} C", dts.read().await.unwrap());
        Timer::after_millis(500).await;
    }
}
