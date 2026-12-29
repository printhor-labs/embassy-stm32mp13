//! A tone of 440 Hz by the I2S1, for a DAC of audio. Pins of the header: 31 the bit clock (PA7), 38 the word select (PA5), 32
//! the data (PA3)
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::i2s::{Config, I2S};
use embassy_stm32mp13::{bind_interrupts, dma, dma_buffer, peripherals};
use log::info;

bind_interrupts!(struct Irqs {
    DMA2_STREAM5 => dma::InterruptHandler<peripherals::DMA2_CH5>;
});

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);

    let buffer = dma_buffer!(u16, 1024);
    // 48 kHz, 16 bits, two channels
    let mut i2s =
        I2S::<u16>::new_txonly_nomck(p.SPI1, p.PA3, p.PA5, p.PA7, p.DMA2_CH5, buffer, Irqs, Config::default()).unwrap();
    info!("{:?}", i2s.sample_rate());
    let step = (440u64 << 32) / i2s.sample_rate().0 as u64;
    let mut phase = 0u32;
    // The start of the USB, which holds the other tasks for 20 ms
    embassy_time::Timer::after_millis(100).await;
    // What it sends first waits in the buffer
    i2s.write(&[0; 512]).await.unwrap();
    i2s.start();
    loop {
        let mut samples = [0; 256];
        for pair in samples.chunks_mut(2) {
            phase = phase.wrapping_add(step as u32);
            // Half a sine, by a parabola
            let x = (phase as i32 >> 16) as i64;
            let sample = x * (0x8000 - x.abs()) / 0x8000;
            pair.fill(sample as i16 as u16);
        }
        if let Err(e) = i2s.write(&samples).await {
            log::warn!("{e}");
        }
    }
}
