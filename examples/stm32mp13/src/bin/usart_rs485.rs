//! A USART on a RS-485 bus: it echoes each message. The transceiver goes to the pins 8 (DI, PF13), 10 (RO, PD15) and 11
//! (DE and /RE joined, PD4) of the header. The USART enables its driver only while it sends
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::usart::{Config, Parity, Uart};
use embassy_stm32mp13::{bind_interrupts, dma, dma_buffer, peripherals, usart};
use log::{info, warn};

bind_interrupts!(struct Irqs {
    USART2 => usart::InterruptHandler<peripherals::USART2>;
    DMA1_STREAM0 => dma::InterruptHandler<peripherals::DMA1_CH0>;
    DMA1_STREAM1 => dma::InterruptHandler<peripherals::DMA1_CH1>;
});

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);

    let (tx_buffer, rx_buffer) = (dma_buffer!(u8, 256), dma_buffer!(u8, 512));
    let mut config = Config::default();
    config.baudrate = 19_200;
    config.parity = Parity::ParityEven;
    // In sixteenths of a bit
    config.de_assertion_time = 16;
    config.de_deassertion_time = 16;
    let mut usart = Uart::new_with_de(
        p.USART2, p.PF13, p.PD15, p.PD4, p.DMA1_CH1, p.DMA1_CH0, Irqs, tx_buffer, rx_buffer, config,
    )
    .unwrap();

    let mut message = [0; 256];
    loop {
        match usart.read_until_idle(&mut message).await {
            Ok(n) => {
                info!("{n} bytes");
                usart.write(&message[..n]).await.unwrap();
            }
            Err(e) => warn!("{e}"),
        }
    }
}
