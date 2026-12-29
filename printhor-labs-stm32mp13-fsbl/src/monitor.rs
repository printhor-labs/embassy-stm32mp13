//! The USB side of the boot loader: the disk to copy the firmware to ([crate::disk]), and a serial port
//! (CDC-ACM) with a command per line, to load an application from the host and to look into the
//! MCU and the card
use core::cell::{Cell, RefCell};
use core::fmt::Write;
use core::sync::atomic::{AtomicBool, Ordering};

use embassy_stm32mp13::{self as hal, Peri, cpu, peripherals, reg::Reg, sdmmc::Sdmmc, usb};
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use static_cell::StaticCell;

use crate::disk::Disk;
use crate::package::{MAX_LEN, PACKAGE_ADDRESS, Package, crc32, ddr};
use crate::{card, storage};
use printhor_labs_usb_msc::{self as usb_msc, Disk as _, MassStorage};

/// Bulk packets at high speed
const PACKET: usize = 512;

/// The text of a reply
struct Reply {
    text: [u8; 1024],
    len: usize,
}
impl Write for Reply {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let end = (self.len + s.len()).min(self.text.len());
        self.text[self.len..end].copy_from_slice(&s.as_bytes()[..end - self.len]);
        self.len = end;
        Ok(())
    }
}

type Port = CdcAcmClass<'static, usb::Driver<'static, peripherals::USB_OTG_HS>>;

async fn send(port: &mut Port, data: &[u8]) -> Result<(), ()> {
    for packet in data.chunks(PACKET) {
        port.write_packet(packet).await.map_err(|_| ())?;
    }
    if data.len().is_multiple_of(PACKET) {
        port.write_packet(&[]).await.map_err(|_| ())?;
    }
    Ok(())
}

fn number(word: Option<&str>) -> Option<u32> {
    let word = word?;
    match word.strip_prefix("0x") {
        Some(hex) => u32::from_str_radix(hex, 16).ok(),
        None => word.parse().ok(),
    }
}

/// What the commands work on
struct Context<'a> {
    /// Why there is no application running
    status: &'a Cell<&'static str>,
    sdmmc: &'a RefCell<Sdmmc<'static>>,
    disk: &'a Disk,
}

/// Leaves the USB and restarts the board
async fn restart() -> ! {
    embassy_time::Timer::after_millis(300).await;
    usb::disconnect();
    embassy_time::Timer::after_millis(50).await;
    hal::rcc::system_reset()
}

/// Whether the watchdog runs (command `wd`)
static WATCHDOG: AtomicBool = AtomicBool::new(false);

/// Replies with a value, or with an error
async fn outcome(port: &mut Port, reply: &mut Reply, result: Result<u32, &str>) -> Result<(), ()> {
    let _ = match result {
        Ok(value) => writeln!(reply, "{value:08x}\nok"),
        Err(error) => writeln!(reply, "error: {error}"),
    };
    send(port, &reply.text[..reply.len]).await
}

async fn test_ddr(port: &mut Port, megabytes: Option<u32>, reply: &mut Reply) -> Result<(), ()> {
    let start = embassy_time::Instant::now();
    let result = hal::boot::test_ddr(megabytes.unwrap_or(1), || {
        if WATCHDOG.load(Ordering::Relaxed) {
            hal::boot::watchdog(false)
        }
    });
    let _ = writeln!(reply, "{} us", start.elapsed().as_micros());
    let _ = match result {
        Ok(_) => writeln!(reply, "ok"),
        Err(address) => writeln!(reply, "error: at {address:08x}"),
    };
    send(port, &reply.text[..reply.len]).await
}

/// Runs a command. `Err`: the port is gone
async fn command(port: &mut Port, context: &Context<'_>, line: &str, reply: &mut Reply) -> Result<(), ()> {
    let mut words = line.split_ascii_whitespace();
    let name = words.next().unwrap_or("");
    let (a, b, c) = (number(words.next()), number(words.next()), number(words.next()));
    match (name, a, b, c) {
        ("", ..) => return Ok(()),
        ("id", ..) => {
            let clocks = hal::rcc::clocks();
            let _ = writeln!(reply, "printhor-fsbl {}", env!("CARGO_PKG_VERSION"));
            for (name, value) in [
                ("part", Reg(0x5C00_5204).read()),
                ("reset", Reg(0x5000_0120).read()),
                ("mpu", clocks.mpu),
                ("axi", clocks.axi),
                ("mlahb", clocks.mlahb),
                ("pclk1", clocks.pclk1),
                ("timers", clocks.timg1),
            ] {
                let _ = writeln!(reply, "{name} {value} {value:08x}");
            }
            let _ = writeln!(reply, "boot {} {}", hal::rt::boot_interface(), context.status.get());
            if let Some(fault) = hal::rt::take_fault() {
                let _ = writeln!(
                    reply,
                    "fault {} lr={:08x} status={:08x} address={:08x}",
                    fault.kind, fault.lr, fault.status, fault.address
                );
            }
        }
        // A register of the PMIC. `up`: the supplies, the clocks and the DDR
        ("pmic", register, value, _) => {
            hal::boot::pmic::init();
            let result = match (register, value) {
                (Some(register), Some(value)) => hal::boot::pmic::write(register as u8, value as u8).map(|_| 0),
                (register, _) => hal::boot::pmic::read(register.unwrap_or(6) as u8).map(u32::from),
            };
            return outcome(port, reply, result).await;
        }
        // With the DDR in use by the disk, everything is up
        ("up", ..) if context.disk.is_ready() => {}
        ("up", ..) => return outcome(port, reply, hal::boot::start().map(|_| hal::rcc::clocks().mpu)).await,
        // It writes over the disk, which comes back after it
        ("test", ..) if context.disk.is_ready() => {
            context.disk.eject();
            return test_ddr(port, a, reply).await;
        }
        ("test", ..) => return test_ddr(port, a, reply).await,
        // Starts the watchdog: before looking into what may hang the bus (a peripheral without clock)
        ("wd", ..) => {
            WATCHDOG.store(true, Ordering::Relaxed);
            hal::boot::watchdog(true);
        }
        // Reads words
        ("r", Some(address), count, _) => {
            for i in 0..count.unwrap_or(1).min(64) {
                let separator = if i % 8 == 7 { '\n' } else { ' ' };
                let _ = write!(reply, "{:08x}{}", Reg(address + 4 * i).read(), separator);
            }
        }
        // Writes a word
        ("w", Some(address), Some(value), _) => Reg(address).write(value),
        // Receives `b` bytes into `a`, and checks their CRC-32 `c`
        ("load", Some(address), Some(len), Some(crc)) => {
            send(port, b"ready\n").await?;
            // SAFETY: the host says where. Not this program's own memory
            let memory = unsafe { core::slice::from_raw_parts_mut(address as *mut u8, len as usize) };
            let (mut packet, mut received) = ([0u8; PACKET], 0);
            while received < memory.len() {
                let n = port.read_packet(&mut packet).await.map_err(|_| ())?;
                let end = (received + n).min(memory.len());
                memory[received..end].copy_from_slice(&packet[..end - received]);
                received = end;
            }
            let found = crc32(memory);
            if found != crc {
                let _ = writeln!(reply, "error: crc {found:08x}");
                return send(port, &reply.text[..reply.len]).await;
            }
        }
        // The card: what is installed in it
        ("card" | "install", ..) if !context.disk.is_ready() => return outcome(port, reply, Err("no DDR")).await,
        ("card", ..) => {
            let result = storage(context.sdmmc).and_then(|mut store| {
                let installed = store.installed()?.map(|slot| slot.header);
                for slot in store.slots()?.into_iter().flatten() {
                    let state = if installed == Some(slot.header) {
                        "installed"
                    } else {
                        "former"
                    };
                    let _ = writeln!(
                        reply,
                        "{state} {} {:08x}",
                        slot.header.firmware_len, slot.header.firmware_crc
                    );
                }
                store.check_room()
            });
            if let Err(error) = result {
                return outcome(port, reply, Err(error)).await;
            }
        }
        // Installs the package of `a` bytes loaded at the address of the packages
        ("install", Some(len), ..) if len as usize <= MAX_LEN => {
            // SAFETY: the DDR is up, and a command at a time
            let data = unsafe { ddr(PACKAGE_ADDRESS, len as usize) };
            let result = Package::parse(data).and_then(|package| storage(context.sdmmc)?.install(&package));
            return outcome(port, reply, result.map(|()| len)).await;
        }
        ("go", ..) if WATCHDOG.load(Ordering::Relaxed) => {
            let _ = writeln!(reply, "error: the watchdog runs: reset first");
            return send(port, &reply.text[..reply.len]).await;
        }
        ("go", Some(address), ..) => {
            send(port, b"ok\n").await?;
            embassy_time::Timer::after_millis(50).await;
            usb::disconnect();
            // SAFETY: the host loaded an image there
            unsafe { cpu::jump_to_image(address) }
        }
        ("reset", ..) => {
            send(port, b"ok\n").await?;
            restart().await
        }
        _ => {
            let _ = writeln!(reply, "error: unknown command");
            return send(port, &reply.text[..reply.len]).await;
        }
    }
    let _ = writeln!(reply, "ok");
    send(port, &reply.text[..reply.len]).await
}

async fn serve(port: &mut Port, context: &Context<'_>) -> Result<(), ()> {
    let mut line = [0u8; 128];
    let mut len = 0;
    let mut packet = [0u8; PACKET];
    loop {
        let n = port.read_packet(&mut packet).await.map_err(|_| ())?;
        for byte in &packet[..n] {
            match byte {
                b'\n' | b'\r' => {
                    let mut reply = Reply {
                        text: [0; 1024],
                        len: 0,
                    };
                    if let Ok(text) = core::str::from_utf8(&line[..len]) {
                        command(port, context, text, &mut reply).await?;
                    }
                    len = 0;
                }
                byte if len < line.len() => {
                    line[len] = *byte;
                    len += 1;
                }
                _ => {}
            }
        }
    }
}

/// Serves the disk and the console, until a firmware is installed. `status`: why there is no application
/// running. `ddr_up`: without the DDR there is no disk
pub async fn run(
    otg: Peri<'static, peripherals::USB_OTG_HS>,
    status: &'static str,
    ddr_up: bool,
    sdmmc: RefCell<Sdmmc<'static>>,
) -> ! {
    static OUT_BUFFER: StaticCell<[u8; 2048]> = StaticCell::new();
    static CONFIG: StaticCell<[u8; 192]> = StaticCell::new();
    static BOS: StaticCell<[u8; 32]> = StaticCell::new();
    static CONTROL: StaticCell<[u8; 64]> = StaticCell::new();
    static SECTOR: StaticCell<[u8; usb_msc::BLOCK]> = StaticCell::new();
    static STATE: StaticCell<State> = StaticCell::new();
    static STORAGE: StaticCell<usb_msc::Control> = StaticCell::new();

    let disk = Disk::default();
    if ddr_up {
        disk.format(status);
    }
    let status = Cell::new(status);
    let context = Context {
        status: &status,
        sdmmc: &sdmmc,
        disk: &disk,
    };

    let driver = usb::Driver::new(otg, crate::Irqs, OUT_BUFFER.init([0; 2048]), usb::Config::default());
    // The identifiers of pid.codes for tests: the port is found by its product name
    let mut config = embassy_usb::Config::new(0x1209, 0x0001);
    config.manufacturer = Some("printhor");
    config.product = Some("printhor-fsbl");
    config.serial_number = Some("fsbl");
    config.max_power = 500;
    let mut builder = embassy_usb::Builder::new(
        driver,
        config,
        CONFIG.init([0; 192]),
        BOS.init([0; 32]),
        &mut [],
        CONTROL.init([0; 64]),
    );
    let mut port = CdcAcmClass::new(&mut builder, STATE.init(State::new()), PACKET as u16);
    let (mut mass_storage, control) = MassStorage::<_, PACKET>::new(&mut builder, SECTOR.init([0; usb_msc::BLOCK]));
    builder.handler(STORAGE.init(control));
    let mut device = builder.build();

    let console = async {
        loop {
            port.wait_connection().await;
            let _ = serve(&mut port, &context).await;
        }
    };
    let watchdog = async {
        loop {
            embassy_time::Timer::after_secs(1).await;
            if WATCHDOG.load(Ordering::Relaxed) {
                hal::boot::watchdog(false);
            }
        }
    };
    // The firmware copied to the disk: installed, and the board restarts with it. If it cannot be, the
    // disk goes and comes back with the reason in its INFO.TXT
    let update = async {
        loop {
            embassy_time::Timer::after_millis(100).await;
            if disk.take_written()
                && let Some(package) = card::find(&disk)
            {
                let result = storage(&sdmmc).and_then(|mut store| store.install(&package));
                match result {
                    Ok(()) => restart().await,
                    Err(error) => {
                        status.set(error);
                        disk.eject();
                    }
                }
            }
            if disk.is_ejected() {
                // The hosts look for it every second or two
                embassy_time::Timer::after_secs(5).await;
                disk.insert(status.get());
            }
        }
    };
    embassy_futures::join::join5(device.run(), console, watchdog, mass_storage.run(&disk), update).await;
    unreachable!()
}
