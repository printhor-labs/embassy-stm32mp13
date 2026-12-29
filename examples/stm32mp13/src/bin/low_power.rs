//! Stops the MCU for 5 s of every 10, with the DDR in self-refresh and the supplies of the core at 0.9 V. The RTC wakes
//! it. The USB, and the log with it, goes away meanwhile
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::bind_interrupts;
use embassy_stm32mp13::low_power::{self, Error, StopMode};
use embassy_stm32mp13::pmic::{LowPowerSupplies, Pmic};
use embassy_stm32mp13::rtc::{self, Rtc};
use embassy_time::{Duration, Timer};
use log::{info, warn};

bind_interrupts!(struct Irqs {
    RTC_WKUP_ALARM => rtc::InterruptHandler;
});

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);
    let mut rtc = match Rtc::new(p.RTC, Irqs, rtc::Config::default()) {
        Ok(rtc) => rtc,
        Err(error) => return warn!("RTC: {error}"),
    };
    let supplies =
        Pmic::new(p.I2C4, p.PE15, p.PB7).and_then(|mut p| p.set_low_power_supplies(LowPowerSupplies::Lowered));
    if let Err(error) = supplies {
        warn!("{error}: the supplies stay as they are");
    }
    loop {
        Timer::after_secs(5).await;
        if let Err(error) = rtc.start_wakeup(Duration::from_secs(5)) {
            return warn!("RTC: {error}");
        }
        let slept = loop {
            match low_power::stop(&mut rtc, StopMode::LplvStop) {
                // The interrupt is served, and then it stops
                Err(Error::InterruptPending) => Timer::after_micros(50).await,
                result => break result,
            }
        };
        rtc.stop_wakeup();
        Timer::after_secs(4).await;
        info!("it slept {slept:?}");
    }
}
