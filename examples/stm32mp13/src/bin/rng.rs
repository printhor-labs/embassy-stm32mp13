//! Random numbers
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::rng::{self, Rng};
use embassy_stm32mp13::{bind_interrupts, peripherals};
use embassy_time::Timer;
use log::info;

bind_interrupts!(struct Irqs {
    RNG1 => rng::InterruptHandler<peripherals::RNG1>;
});

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);
    info!("Hello World!");

    let mut rng = Rng::new(p.RNG1, Irqs).unwrap();

    loop {
        let mut buf = [0u8; 16];
        rng.async_fill_bytes(&mut buf).await.unwrap();
        info!("random bytes: {buf:02x?}");
        Timer::after_secs(1).await;
    }
}
