//! The two outputs of a half bridge, with a dead time: the pins 22 (PF9) and 31 (PA7) of the header
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::gpio::OutputType;
use embassy_stm32mp13::time::khz;
use embassy_stm32mp13::timer::Channel;
use embassy_stm32mp13::timer::complementary_pwm::{ComplementaryPwm, ComplementaryPwmPin, CountingMode};
use embassy_stm32mp13::timer::simple_pwm::PwmPin;
use embassy_time::Timer;
use log::info;

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);
    info!("Hello World!");

    let mut pwm = ComplementaryPwm::new(
        p.TIM1,
        Some(PwmPin::new(p.PF9, OutputType::PushPull)),
        Some(ComplementaryPwmPin::new(p.PA7, OutputType::PushPull)),
        None,
        None,
        None,
        None,
        None,
        None,
        khz(20),
        CountingMode::CenterAlignedBothInterrupts,
    );
    pwm.set_dead_time(208); // 1 us, with the 208 MHz of the boot loader
    pwm.enable(Channel::Ch1);
    info!("{} Hz, dead time of {} cycles", pwm.frequency().0, pwm.dead_time());
    loop {
        for eighths in [1, 2, 4, 6, 7] {
            pwm.set_duty(Channel::Ch1, pwm.max_duty() * eighths / 8);
            info!("duty {} of {}", pwm.duty(Channel::Ch1), pwm.max_duty());
            Timer::after_secs(1).await;
        }
    }
}
