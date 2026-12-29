//! Reads the EEPROM of the board (an AT24C256 on the I2C1). It writes nothing
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::i2c::{Config, DMA_LEN, I2c};
use embassy_stm32mp13::time::khz;
use embassy_stm32mp13::{bind_interrupts, dma, dma_buffer, i2c, peripherals};
use log::{error, info};

const ADDRESS: u8 = 0x50;

bind_interrupts!(struct Irqs {
    I2C1_EV => i2c::EventInterruptHandler<peripherals::I2C1>;
    I2C1_ER => i2c::ErrorInterruptHandler<peripherals::I2C1>;
    DMA1_STREAM2 => dma::InterruptHandler<peripherals::DMA1_CH2>;
    DMA1_STREAM3 => dma::InterruptHandler<peripherals::DMA1_CH3>;
});

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);
    info!("Hello world!");

    let mut config = Config::default();
    config.frequency = khz(400);
    let mut i2c = I2c::new(
        p.I2C1,
        p.PB8,
        p.PE8,
        p.DMA1_CH3,
        p.DMA1_CH2,
        Irqs,
        dma_buffer!(u8, DMA_LEN),
        config,
    )
    .unwrap();

    let mut data = [0; 16];
    match i2c.write_read(ADDRESS, &[0, 0], &mut data).await {
        Ok(()) => info!("The first bytes: {data:02x?}"),
        Err(e) => error!("I2C error: {e}"),
    }
}
