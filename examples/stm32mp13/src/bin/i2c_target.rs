//! The I2C1 as a target of another controller: a memory of 16 bytes in the address 0x2A. The first byte of a write is the
//! place. Pins of the header: 3 SDA (PE8), 5 SCL (PB8), with the pull-ups and the EEPROM (0x50) of the board
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::i2c::{Config, DMA_LEN, I2c, SlaveAddrConfig, SlaveCommandKind};
use embassy_stm32mp13::{bind_interrupts, dma, dma_buffer, i2c, peripherals};
use log::{info, warn};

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

    let buffer = dma_buffer!(u8, DMA_LEN);
    let mut i2c = I2c::new(
        p.I2C1,
        p.PB8,
        p.PE8,
        p.DMA1_CH3,
        p.DMA1_CH2,
        Irqs,
        buffer,
        Config::default(),
    )
    .unwrap()
    .into_slave_multimaster(SlaveAddrConfig::basic(0x2A));

    let (mut memory, mut place) = ([0u8; 16], 0);
    loop {
        // The bus waits from here to the answer
        let command = match i2c.listen().await {
            Ok(command) => command,
            Err(e) => {
                warn!("{e}");
                continue;
            }
        };
        match command.kind {
            SlaveCommandKind::Write => {
                let mut message = [0; 17];
                match i2c.respond_to_write(&mut message).await {
                    Ok(n @ 1..) => {
                        place = message[0] as usize % memory.len();
                        let end = (place + n - 1).min(memory.len());
                        memory[place..end].copy_from_slice(&message[1..1 + end - place]);
                        info!("{place}: {:02x?}", &memory[place..end]);
                    }
                    Ok(0) => {}
                    Err(e) => warn!("{e}"),
                }
            }
            SlaveCommandKind::Read => match i2c.respond_to_read(&memory[place..]).await {
                Ok(status) => info!("read since {place}: {status:?}"),
                Err(e) => warn!("{e}"),
            },
        }
    }
}
