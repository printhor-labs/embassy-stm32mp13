//! Identifies the micro SD card and reads its first block. It writes nothing
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::sdmmc::Sdmmc;
use embassy_stm32mp13::time::mhz;
use log::{error, info};

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);
    info!("Hello World!");

    let mut sdmmc = Sdmmc::new(p.SDMMC1, p.PC12, p.PD2, p.PC8, p.PC9, p.PC10, p.PC11);
    match sdmmc.blocking_init_card(mhz(25)) {
        Ok(card) => info!("Card: {} MB", card.blocks / 2048),
        Err(e) => return error!("No card: {e}"),
    }

    let mut block = [0; 512];
    match sdmmc.blocking_read_blocks(0, &mut block) {
        Ok(()) => info!("Read the block 0, signature {:02x?}", &block[510..]),
        Err(e) => error!("{e}"),
    }
}
