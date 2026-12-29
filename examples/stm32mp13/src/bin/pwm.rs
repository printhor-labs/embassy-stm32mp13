//! PWM on the pin 31 of the header (PA7), with a duty that goes up and down
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::gpio::OutputType;
use embassy_stm32mp13::time::khz;
use embassy_stm32mp13::timer::simple_pwm::{CountingMode, PwmPin, SimplePwm};
use embassy_stm32mp13::timer::{Ch2, Channel};
use embassy_time::Timer;
use log::info;

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);
    info!("Hello World!");

    let ch2 = PwmPin::<_, Ch2>::new(p.PA7, OutputType::PushPull);
    let mut pwm = SimplePwm::new(
        p.TIM3,
        None,
        Some(ch2),
        None,
        None,
        khz(10),
        CountingMode::EdgeAlignedUp,
    );
    pwm.enable(Channel::Ch2);

    info!("PWM initialized: {} Hz, max duty {}", pwm.frequency().0, pwm.max_duty());

    loop {
        for eighths in [0, 1, 4, 8, 4, 1] {
            pwm.set_duty(Channel::Ch2, pwm.max_duty() * eighths / 8);
            info!("duty {}", pwm.duty(Channel::Ch2));
            Timer::after_millis(300).await;
        }
    }
}
