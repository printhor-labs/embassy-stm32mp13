//! The date and the time. The RTC needs the crystal of 32.768 kHz
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::bind_interrupts;
use embassy_stm32mp13::rcc::{Lse, LseDrive};
use embassy_stm32mp13::rtc::{self, DateTime, Rtc};
use embassy_time::Duration;
use log::info;

bind_interrupts!(struct Irqs {
    RTC_WKUP_ALARM => rtc::InterruptHandler;
});

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let mut config = embassy_stm32mp13::Config::default();
    config.rcc.lse = Some(Lse::Oscillator(LseDrive::MediumLow));
    let p = embassy_stm32mp13::init(config);
    usb_log::init(spawner, p.USB_OTG_HS);
    info!("Hello World!");

    let mut rtc = Rtc::new(p.RTC, Irqs, rtc::Config::default()).unwrap();
    if !rtc.is_set() {
        let now = DateTime::from(2027, 1, 1, 12, 0, 0, 0).unwrap();
        rtc.set_datetime(now).unwrap();
    }
    rtc.start_wakeup(Duration::from_secs(1)).unwrap();

    loop {
        rtc.wait_for_wakeup().await;
        info!("{:?}", rtc.now().unwrap());
    }
}
