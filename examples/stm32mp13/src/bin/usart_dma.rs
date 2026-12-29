//! Writes to the serial port of the debug header (J11: 1 RX, 2 TX, 3 GND) by DMA, and echoes each message
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::usart::{Config, Uart};
use embassy_stm32mp13::{bind_interrupts, dma, dma_buffer, peripherals, usart};
use log::{info, warn};

bind_interrupts!(struct Irqs {
    UART4 => usart::InterruptHandler<peripherals::UART4>;
    DMA1_STREAM0 => dma::InterruptHandler<peripherals::DMA1_CH0>;
    DMA1_STREAM1 => dma::InterruptHandler<peripherals::DMA1_CH1>;
});

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);

    // The DMA only reaches the SRAM, where `dma_buffer!` puts its buffers
    let (tx_buffer, rx_buffer) = (dma_buffer!(u8, 128), dma_buffer!(u8, 512));
    let mut config = Config::default();
    config.baudrate = 115_200;
    let usart = Uart::new(
        p.UART4, p.PA13, p.PE5, p.DMA1_CH1, p.DMA1_CH0, Irqs, tx_buffer, rx_buffer, config,
    )
    .unwrap();
    let (mut tx, mut rx) = usart.split();

    tx.write(b"Hello DMA World!\r\n").await.unwrap();
    info!("wrote DMA");

    let mut message = [0; 256];
    loop {
        match rx.read_until_idle(&mut message).await {
            Ok(n) => {
                info!("{n} bytes");
                tx.write(&message[..n]).await.unwrap();
            }
            Err(e) => warn!("{e}"),
        }
    }
}
