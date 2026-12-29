//! A pulse of 1 ms on the pin 31 of the header (PA7), 0.5 ms after each rising edge of the pin 33 (PA6), and one by
//! the program each second, on the pin 32 (PA3)
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::gpio::{OutputType, Pull};
use embassy_stm32mp13::time::mhz;
use embassy_stm32mp13::timer::one_pulse::{InputCaptureMode, OnePulse, TriggerPin};
use embassy_stm32mp13::timer::simple_pwm::PwmPin;
use embassy_stm32mp13::timer::{CaptureCompareInterruptHandler, Ch2};
use embassy_stm32mp13::{bind_interrupts, peripherals};
use embassy_time::Timer;
use log::info;

bind_interrupts!(struct Irqs {
    TIM3 => CaptureCompareInterruptHandler<peripherals::TIM3>;
    TIM15 => CaptureCompareInterruptHandler<peripherals::TIM15>;
});

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);
    info!("Hello World!");

    let trigger = TriggerPin::new(p.PA6, Pull::Down);
    let mut by_pin = OnePulse::new_ch1(p.TIM3, trigger, Irqs, mhz(1), 1500, InputCaptureMode::Rising);
    by_pin.set_output::<Ch2>(PwmPin::new(p.PA7, OutputType::PushPull), 500);

    let mut by_program = OnePulse::new(p.TIM15, Irqs, mhz(1), 1500);
    by_program.set_output::<Ch2>(PwmPin::new(p.PA3, OutputType::PushPull), 500);
    loop {
        by_program.trigger();
        info!(
            "a pulse of {} us",
            by_program.pulse_width(embassy_stm32mp13::timer::Channel::Ch2)
        );
        Timer::after_secs(1).await;
    }
}
