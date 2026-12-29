//! Echoes the serial port of the debug header (J11: 1 RX, 2 TX, 3 GND) through embedded-io-async
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::usart::{BufferedUart, Config};
use embassy_stm32mp13::{bind_interrupts, peripherals, usart};
use embedded_io_async::Write;
use log::info;
use static_cell::StaticCell;

bind_interrupts!(struct Irqs {
    UART4 => usart::BufferedInterruptHandler<peripherals::UART4>;
});

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);

    static TX_BUFFER: StaticCell<[u8; 128]> = StaticCell::new();
    static RX_BUFFER: StaticCell<[u8; 128]> = StaticCell::new();
    let mut config = Config::default();
    config.baudrate = 115_200;
    let usart = BufferedUart::new(
        p.UART4,
        p.PA13,
        p.PE5,
        Irqs,
        TX_BUFFER.init([0; 128]),
        RX_BUFFER.init([0; 128]),
        config,
    )
    .unwrap();
    let (mut tx, mut rx) = usart.split();

    tx.write_all(b"Hello Buffered World!\r\n").await.unwrap();
    info!("Echoing...");

    let mut data = [0; 64];
    loop {
        if let Ok(n) = rx.read(&mut data).await {
            tx.write_all(&data[..n]).await.unwrap();
        }
    }
}
