//! The log of the examples (`log::info!`) on the USB-C of the board, a serial port: what defmt-rtt and
//! panic-probe are with a debug probe
use embassy_executor::Spawner;
use embassy_stm32mp13::{Peri, bind_interrupts, peripherals, rcc, rt, usb};
use embassy_time::Timer;
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embassy_usb::{Builder, Config, UsbDevice};
use embassy_usb_logger::{ReceiverHandler, UsbLogger};
use static_cell::StaticCell;

bind_interrupts!(struct Irqs {
    OTG => usb::InterruptHandler<peripherals::USB_OTG_HS>;
});

type Logger = UsbLogger<4096, Reset>;
type Driver = usb::Driver<'static, peripherals::USB_OTG_HS>;

/// `reset` restarts the board: `odyssey.py run` sends it, to load the next example
struct Reset;
impl ReceiverHandler for Reset {
    async fn handle_data(&self, data: &[u8]) {
        if data.starts_with(b"reset") {
            usb::disconnect();
            rcc::system_reset()
        }
    }
    fn new() -> Self {
        Self
    }
}

#[embassy_executor::task]
async fn usb_task(mut device: UsbDevice<'static, Driver>) -> ! {
    device.run().await
}

#[embassy_executor::task]
async fn log_task(logger: &'static Logger, class: CdcAcmClass<'static, Driver>) -> ! {
    // What is logged before the host opens the port waits for it
    while !class.dtr() {
        Timer::after_millis(10).await;
    }
    logger.create_future_from_class(class).await
}

/// Starts the log
pub fn init(spawner: Spawner, usb: Peri<'static, peripherals::USB_OTG_HS>) {
    static OUT_BUFFER: StaticCell<[u8; 1536]> = StaticCell::new();
    static CONFIG: StaticCell<[u8; 128]> = StaticCell::new();
    static BOS: StaticCell<[u8; 32]> = StaticCell::new();
    static CONTROL: StaticCell<[u8; 64]> = StaticCell::new();
    static STATE: StaticCell<State> = StaticCell::new();

    let driver = usb::Driver::new(usb, Irqs, OUT_BUFFER.init([0; 1536]), usb::Config::default());
    let mut config = Config::new(0x1209, 0x0001); // pid.codes: for tests
    config.product = Some("STM32MP13 example");
    config.serial_number = Some("mp13example");
    let mut builder = Builder::new(
        driver,
        config,
        CONFIG.init([0; 128]),
        BOS.init([0; 32]),
        &mut [],
        CONTROL.init([0; 64]),
    );
    let class = CdcAcmClass::new(&mut builder, STATE.init(State::new()), 512);
    spawner.spawn(usb_task(builder.build()).unwrap());

    static LOGGER: StaticCell<Logger> = StaticCell::new();
    let logger = LOGGER.init(Logger::new());
    logger.with_handler(Reset);
    let logger: &'static Logger = logger;
    let _ = log::set_logger(logger).map(|()| log::set_max_level(log::LevelFilter::Info));
    spawner.spawn(log_task(logger, class).unwrap());
}

/// Restarts the board. The next boot loader reports it: `odyssey.py cmd id`, with the line as `lr`
#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    rt::panic_reset(info)
}
