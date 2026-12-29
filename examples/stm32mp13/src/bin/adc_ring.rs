//! Samples the pin 32 of the header (PA3, up to 1.8 V) and the internal reference 1000 times a second, by DMA: a timer
//! starts each pair, and the program only wakes for each 100 of them
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::adc::{self, Adc, AnyAdcChannel, ConversionMode, Exten, RegularTrigger, SampleTime};
use embassy_stm32mp13::interrupt::Priority;
use embassy_stm32mp13::timer::MasterMode;
use embassy_stm32mp13::timer::tick::TickTimer;
use embassy_stm32mp13::{bind_interrupts, dma, dma_buffer, peripherals};
use log::info;

bind_interrupts!(struct Irqs {
    ADC1 => adc::InterruptHandler<peripherals::ADC1>;
    DMA1_STREAM0 => dma::InterruptHandler<peripherals::DMA1_CH0>;
});

#[unsafe(no_mangle)]
extern "C" fn TIM6() {
    // SAFETY: the interrupt is only enabled by the timer, once it exists
    unsafe { TickTimer::<peripherals::TIM6>::steal() }.clear();
}

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);
    info!("Hello World!");

    let timer = TickTimer::new(p.TIM6, 1, Priority::P2);
    timer.set_period(timer.clock().0 / 1000);
    timer.set_master_mode(MasterMode::Update);

    let mut adc = Adc::new(p.ADC1, Irqs);
    let sequence = [
        (AnyAdcChannel::new(p.PA3), SampleTime::CYCLES247_5),
        (adc.enable_vrefint(), SampleTime::CYCLES247_5),
    ];
    let mode = ConversionMode::Triggered(RegularTrigger::Tim6Trgo, Exten::RISING);
    let buffer = dma_buffer!(u16, 400);
    let mut ring = match adc.into_ring_buffered(p.DMA1_CH0, Irqs, buffer, sequence.into_iter(), mode) {
        Ok(ring) => ring,
        Err(error) => return info!("{error}"),
    };
    timer.resume();

    let mut readings = [0u16; 200];
    loop {
        match ring.read(&mut readings).await {
            Ok(()) => {
                let mean = |channel| readings.iter().skip(channel).step_by(2).map(|v| *v as u32).sum::<u32>() / 100;
                info!("100 samples: PA3 {}, VREFINT {}", mean(0), mean(1));
            }
            Err(error) => info!("{error}"),
        }
    }
}
