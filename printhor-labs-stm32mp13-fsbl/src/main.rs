//! First stage boot loader: the image the boot ROM loads into the SYSRAM.
//!
//! Booted from the SD card, it installs the firmware package in the files of the card, if there is one
//! (see [store]), and runs the firmware installed. Booted from the USB, without a firmware or with the
//! user button (PA8) pressed, it is a USB disk to copy the firmware package to, and a console
#![no_std]
#![no_main]

mod card;
mod disk;
mod monitor;
mod package;
mod store;

use core::cell::RefCell;

use embassy_stm32mp13::{self as hal, bind_interrupts, peripherals, usb};
use hal::gpio::{Input, Pull};
use hal::sdmmc::Sdmmc;
use hal::time::mhz;
use store::Store;

/// The boot interface in the context of the ROM (TF-A's `BOOT_API_CTX_BOOT_INTERFACE_SEL_FLASH_SD`)
const BOOTED_FROM_SD: u32 = 1;

bind_interrupts!(struct Irqs {
    OTG => usb::InterruptHandler<peripherals::USB_OTG_HS>;
});

/// Runs the firmware loaded
fn run_firmware() -> ! {
    // SAFETY: an image complete is there
    unsafe { hal::cpu::jump_to_image(package::LOAD_ADDRESS) }
}

/// The firmware installed in the card, which is identified again: it may be another one
fn storage<'a>(sdmmc: &'a RefCell<Sdmmc<'static>>) -> Result<Storage<'a>, &'static str> {
    sdmmc
        .borrow_mut()
        .blocking_init_card(mhz(25))
        .map_err(|_| "SD: no card")?;
    // SAFETY: the DDR is up (whoever calls this checks it), and a store at a time
    Ok(Store {
        blocks: sdmmc,
        scratch: unsafe { package::ddr(package::SCRATCH_ADDRESS, Storage::SCRATCH) },
    })
}
type Storage<'a> = Store<'a, &'a RefCell<Sdmmc<'static>>>;

/// Installs the package in the files of the card, if there is one, and runs the firmware installed
fn from_card(sdmmc: &RefCell<Sdmmc<'static>>) -> Result<core::convert::Infallible, &'static str> {
    let mut store = storage(sdmmc)?;
    // SAFETY: the DDR is up, and nothing runs there yet
    let memory = unsafe { package::ddr(package::LOAD_ADDRESS, package::MAX_FIRMWARE) };
    if let Ok(file) = card::open(sdmmc) {
        if store.installed()?.map(|slot| slot.header) == Some(file.package.header) {
            let _ = file.set_installed();
        } else if store.check_room().is_ok() {
            store.install(&file.package)?;
            let _ = file.set_installed();
            hal::rcc::system_reset()
        } else {
            // No room to install it: from the file, every time
            memory[..file.package.firmware.len()].copy_from_slice(file.package.firmware);
            run_firmware()
        }
    }
    store.load(memory)?;
    run_firmware()
}

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(_spawner: embassy_executor::Spawner) {
    let p = hal::init(Default::default());
    let button = Input::new(p.PA8, Pull::Up);
    embassy_time::Timer::after_millis(1).await;
    let sdmmc = RefCell::new(Sdmmc::new(p.SDMMC1, p.PC12, p.PD2, p.PC8, p.PC9, p.PC10, p.PC11));
    let started = hal::boot::start();
    let status = match (started, hal::rt::boot_interface()) {
        (Err(error), _) => error,
        _ if button.is_low() => "button",
        (_, BOOTED_FROM_SD) => match from_card(&sdmmc) {
            Ok(never) => match never {},
            Err(error) => error,
        },
        _ => "usb",
    };
    monitor::run(p.USB_OTG_HS, status, started.is_ok(), sdmmc).await
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    hal::rt::panic_reset(info)
}
