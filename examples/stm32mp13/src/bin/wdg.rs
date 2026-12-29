//! The independent watchdog restarts the board when it is not fed: here, after ten seconds
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::wdg::IndependentWatchdog;
use embassy_time::Timer;
use log::info;

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);
    info!("Hello World!");

    let mut wdg = IndependentWatchdog::new(p.IWDG1, 2_000_000);
    wdg.unleash();

    for left in (1..=10).rev() {
        info!("Watchdog fed, {left} left");
        wdg.pet();
        Timer::after_secs(1).await;
    }
    info!("Not any more: a reset in 2 s");
}
