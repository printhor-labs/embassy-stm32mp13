//! SPI5 by DMA. With the pins 19 (MOSI, PH12) and 21 (MISO, PE4) of the header joined, it reads what it
//! writes
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::spi::{Config, Spi};
use embassy_stm32mp13::time::mhz;
use embassy_stm32mp13::{bind_interrupts, dma, dma_buffer, peripherals};
use embassy_time::Timer;
use log::info;

bind_interrupts!(struct Irqs {
    DMA2_STREAM5 => dma::InterruptHandler<peripherals::DMA2_CH5>;
    DMA2_STREAM6 => dma::InterruptHandler<peripherals::DMA2_CH6>;
});

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);
    info!("Hello World!");

    let mut config = Config::default();
    config.frequency = mhz(1);
    let (tx_buffer, rx_buffer) = (dma_buffer!(u8, 256), dma_buffer!(u8, 256));
    let mut spi = Spi::new(
        p.SPI5, p.PG10, p.PH12, p.PE4, p.DMA2_CH6, p.DMA2_CH5, Irqs, tx_buffer, rx_buffer, config,
    )
    .unwrap();

    let mut n = 0u32;
    loop {
        let write = n.to_be_bytes();
        let mut read = [0; 4];
        spi.transfer(&mut read, &write).await.unwrap();
        n = n.wrapping_add(1);
        info!("wrote {write:02x?}, read {read:02x?}");
        Timer::after_millis(500).await;
    }
}
