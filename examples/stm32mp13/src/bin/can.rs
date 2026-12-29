//! CAN FD, looped back inside of the MCU: nothing to connect. In a bus, with a transceiver, it is `into_normal_mode`
#![no_std]
#![no_main]

#[path = "../usb_log.rs"]
mod usb_log;

use embassy_executor::Spawner;
use embassy_stm32mp13::can::filter::ExtendedFilter;
use embassy_stm32mp13::can::{self, CanConfigurator, Config, ExtendedId, FdFrame};
use embassy_stm32mp13::{bind_interrupts, peripherals};
use embassy_time::Timer;
use log::{info, warn};

bind_interrupts!(struct Irqs {
    FDCAN1_IT0 => can::IT0InterruptHandler<peripherals::FDCAN1>;
});

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    usb_log::init(spawner, p.USB_OTG_HS);

    let mut config = Config::default();
    config.bitrate = 500_000;
    config.data_bitrate = Some(2_000_000);
    let configurator = CanConfigurator::new(p.FDCAN1, p.PE10, p.PD0, Irqs, config).unwrap();
    configurator
        .properties()
        .set_extended_filter(0, ExtendedFilter::accept_all_into_fifo1())
        .unwrap();
    let mut can = configurator.into_internal_loopback_mode();

    let id = ExtendedId::new(0x123456F).unwrap();
    let mut n = 0u8;
    loop {
        let frame = FdFrame::new(id, &[n; 16], true).unwrap();
        can.write_fd(&frame).await.unwrap();
        match can.read_fd().await {
            Ok(envelope) => info!("{:?}: {:02x?}", envelope.ts, envelope.frame.data()),
            Err(e) => warn!("{e}"),
        }
        n = n.wrapping_add(1);
        Timer::after_millis(500).await;
    }
}
