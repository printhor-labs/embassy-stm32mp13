//! Measures a PWM: of the pin 31 of the header (PA7), at the pin 32 (PA3) joined to it
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::gpio::{OutputType, Pull};
use embassy_stm32mp13::time::{khz, mhz};
use embassy_stm32mp13::timer::input_capture::{CapturePin, InputCapture};
use embassy_stm32mp13::timer::simple_pwm::{CountingMode, PwmPin, SimplePwm};
use embassy_stm32mp13::timer::{CaptureCompareInterruptHandler, Ch2, Ch4, Channel};
use embassy_stm32mp13::{bind_interrupts, peripherals};
use embassy_time::{Duration, Timer, with_timeout};
use log::info;

bind_interrupts!(struct Irqs {
    TIM5 => CaptureCompareInterruptHandler<peripherals::TIM5>;
});

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);
    info!("Hello World!");

    let mode = CountingMode::EdgeAlignedUp;
    let output = PwmPin::<_, Ch2>::new(p.PA7, OutputType::PushPull);
    let mut pwm = SimplePwm::new(p.TIM3, None, Some(output), None, None, khz(1), mode);
    pwm.set_duty(Channel::Ch2, pwm.max_duty() / 4);
    pwm.enable(Channel::Ch2);

    let input = CapturePin::<_, Ch4>::new(p.PA3, Pull::Down);
    let mut capture = InputCapture::new(p.TIM5, None, None, None, Some(input), Irqs, mhz(1), mode);
    loop {
        let measure = async {
            let rise = capture.wait_for_rising_edge(Channel::Ch4).await;
            let fall = capture.wait_for_falling_edge(Channel::Ch4).await;
            let next = capture.wait_for_rising_edge(Channel::Ch4).await;
            (fall.wrapping_sub(rise), next.wrapping_sub(rise))
        };
        match with_timeout(Duration::from_millis(100), measure).await {
            Ok((width, period)) => info!("high {width} us of {period}"),
            Err(_) => info!("no edges: join the pins 31 and 32"),
        }
        Timer::after_millis(500).await;
    }
}
