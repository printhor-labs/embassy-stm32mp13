//! A serial port on the USB-C of the board that echoes what it receives. `reset` restarts the board
#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_stm32mp13::{bind_interrupts, peripherals, rcc, rt, usb};
use embassy_usb::Builder;
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embassy_usb::driver::EndpointError;

bind_interrupts!(struct Irqs {
    OTG => usb::InterruptHandler<peripherals::USB_OTG_HS>;
});

/// The bulk packets, at high speed
const PACKET: usize = 512;

type Class<'d> = CdcAcmClass<'d, usb::Driver<'d, peripherals::USB_OTG_HS>>;

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(_spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());

    // Create the driver, from the HAL.
    let mut ep_out_buffer = [0u8; 1536];
    let driver = usb::Driver::new(p.USB_OTG_HS, Irqs, &mut ep_out_buffer, usb::Config::default());

    // Create embassy-usb Config
    let mut config = embassy_usb::Config::new(0x1209, 0x0001); // pid.codes: for tests
    config.manufacturer = Some("Embassy");
    config.product = Some("USB-serial example");
    config.serial_number = Some("mp13example");

    // Create embassy-usb Builder using the driver and config.
    // It needs some buffers for building the descriptors.
    let mut config_descriptor = [0; 256];
    let mut bos_descriptor = [0; 256];
    let mut control_buf = [0; 64];
    let mut state = State::new();
    let mut builder = Builder::new(
        driver,
        config,
        &mut config_descriptor,
        &mut bos_descriptor,
        &mut [],
        &mut control_buf,
    );

    // Create classes on the builder.
    let mut class = CdcAcmClass::new(&mut builder, &mut state, PACKET as u16);

    // Build the builder.
    let mut usb = builder.build();

    // Do stuff with the class!
    let echo_fut = async {
        loop {
            class.wait_connection().await;
            let _ = echo(&mut class).await;
        }
    };

    // Run everything concurrently.
    join(usb.run(), echo_fut).await;
}

/// Until the host is gone
async fn echo(class: &mut Class<'_>) -> Result<(), EndpointError> {
    let mut buf = [0; PACKET];
    loop {
        let n = class.read_packet(&mut buf).await?;
        let data = &buf[..n];
        if data.starts_with(b"reset") {
            usb::disconnect();
            rcc::system_reset()
        }
        class.write_packet(data).await?;
        if n == PACKET {
            class.write_packet(&[]).await?;
        }
    }
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    rt::panic_reset(info)
}
