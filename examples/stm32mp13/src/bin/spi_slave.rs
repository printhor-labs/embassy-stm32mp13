//! The SPI1 as the peripheral of another controller, in the mode 0: it answers each message of 4 bytes with the one before.
//! Pins of the header: 31 SCK (PA7), 32 MOSI (PA3), 33 MISO (PA6), 38 NSS (PA5)
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::spi::{Config, Spi};
use embassy_stm32mp13::{bind_interrupts, dma, dma_buffer, peripherals};
use log::{info, warn};

bind_interrupts!(struct Irqs {
    DMA2_STREAM5 => dma::InterruptHandler<peripherals::DMA2_CH5>;
    DMA2_STREAM6 => dma::InterruptHandler<peripherals::DMA2_CH6>;
});

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);

    let (tx_buffer, rx_buffer) = (dma_buffer!(u8, 256), dma_buffer!(u8, 256));
    let mut spi = Spi::new_slave(
        p.SPI1,
        p.PA7,
        p.PA3,
        p.PA6,
        p.PA5,
        p.DMA2_CH6,
        p.DMA2_CH5,
        Irqs,
        tx_buffer,
        rx_buffer,
        Config::default(),
    )
    .unwrap();

    let mut message = [0u8; 4];
    loop {
        // It waits for the controller
        match spi.transfer_in_place(&mut message).await {
            Ok(()) => info!("{message:02x?}"),
            Err(e) => warn!("{e}"),
        }
    }
}
