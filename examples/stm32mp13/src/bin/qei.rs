//! A rotary encoder on the pins 33 and 31 of the header (PA6 and PA7), and its common one to GND
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::gpio::Pull;
use embassy_stm32mp13::timer::FilterValue;
use embassy_stm32mp13::timer::qei::{Config, Qei};
use embassy_time::Timer;
use log::info;

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);
    info!("Hello World!");

    let mut config = Config::default();
    config.ch1_pull = Pull::Up;
    config.ch2_pull = Pull::Up;
    config.filter = FilterValue::FDTS_DIV32_N8;
    let encoder = Qei::new(p.TIM3, p.PA6, p.PA7, config);
    loop {
        info!("{} {:?}", encoder.count() as u16 as i16, encoder.read_direction());
        Timer::after_millis(300).await;
    }
}
