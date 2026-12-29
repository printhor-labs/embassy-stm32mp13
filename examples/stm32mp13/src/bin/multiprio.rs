//! Two executors: the tasks of the one run by an interrupt preempt those of the main one, even while
//! they keep the CPU busy. As the example of the same name of embassy, which explains it in detail
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::cpu;
use embassy_stm32mp13::executor::InterruptExecutor;
use embassy_stm32mp13::interrupt::{Interrupt, Priority};
use embassy_time::{Instant, Timer};
use log::info;

static EXECUTOR_HIGH: InterruptExecutor = InterruptExecutor::new();

/// A software interrupt, which nothing else uses
#[unsafe(no_mangle)]
unsafe extern "C" fn SGI1() {
    unsafe { EXECUTOR_HIGH.on_interrupt() }
}

#[embassy_executor::task]
async fn run_high() {
    loop {
        let asked = Instant::now();
        Timer::after_millis(100).await;
        info!("        [high] tick, after {} us", asked.elapsed().as_micros());
    }
}

#[embassy_executor::task]
async fn run_low() {
    loop {
        info!("[low] Starting long computation");
        cpu::delay_us(500_000); // 500 ms, without an await
        info!("[low] done");
        Timer::after_millis(500).await;
    }
}

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);
    info!("Hello World!");

    // P10: less urgent than the time driver (P8), whose interrupt wakes its tasks
    EXECUTOR_HIGH.start_with(Interrupt::SGI1, Priority::P10, |high| high.spawn(run_high().unwrap()));
    spawner.spawn(run_low().unwrap());
}
