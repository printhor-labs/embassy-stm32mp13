//! Waits for the USER button of the board, without polling it
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::exti::{self, ExtiInput};
use embassy_stm32mp13::gpio::Pull;
use embassy_stm32mp13::{bind_interrupts, interrupt};
use log::info;

bind_interrupts!(struct Irqs {
    EXTI8 => exti::InterruptHandler<interrupt::typelevel::EXTI8>;
});

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);
    info!("Press the USER button...");

    let mut button = ExtiInput::new(p.PA8, p.EXTI8, Irqs, Pull::Up);

    loop {
        button.wait_for_falling_edge().await;
        info!("Pressed!");
        button.wait_for_rising_edge().await;
        info!("Released!");
    }
}
