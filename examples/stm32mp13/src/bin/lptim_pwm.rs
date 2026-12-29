//! PWM of a low power timer on the pin 32 of the header (PA3)
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::gpio::OutputType;
use embassy_stm32mp13::lptim::pwm::Pwm;
use embassy_stm32mp13::time::khz;
use embassy_time::Timer;
use log::info;

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);
    info!("Hello World!");

    let mut pwm = Pwm::new(p.LPTIM5, p.PA3, OutputType::PushPull, khz(1)).unwrap();
    pwm.enable();

    loop {
        for eighths in [0, 1, 2, 4, 8] {
            pwm.set_duty(pwm.max_duty() * eighths / 8);
            info!("{} of {}", pwm.duty(), pwm.max_duty());
            Timer::after_millis(500).await;
        }
    }
}
