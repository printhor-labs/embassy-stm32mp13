//! Measures the pin 32 of the header (PA3), of up to 1.8 V on this board
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::adc::{self, Adc, AnyAdcChannel};
use embassy_stm32mp13::{bind_interrupts, peripherals};
use embassy_time::Timer;
use log::info;

bind_interrupts!(struct Irqs {
    ADC1 => adc::InterruptHandler<peripherals::ADC1>;
});

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);
    info!("Hello World!");

    let mut adc = Adc::new(p.ADC1, Irqs);
    let mut pin = AnyAdcChannel::new(p.PA3);
    let mut vrefint = adc.enable_vrefint();
    Timer::after_millis(1).await;

    loop {
        // The internal reference, measured at the factory with a known supply, gives the present one
        let reference = adc.read(&mut vrefint).await as u32;
        let vdda = adc::VREF_CALIB_MV * Adc::vrefint_calibration() as u32 / reference.max(1);
        let measured = adc.read(&mut pin).await;
        info!("VDDA {vdda} mV, PA3 {} mV ({measured})", measured as u32 * vdda / 4095);
        Timer::after_millis(500).await;
    }
}
