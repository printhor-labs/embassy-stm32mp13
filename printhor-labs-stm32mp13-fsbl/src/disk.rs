//! The USB disk, named as the firmware ([NAME]): a FAT16 volume in the DDR. The host copies the firmware package there
use core::cell::Cell;
use core::fmt::Write;
use printhor_labs_usb_msc::{self as usb_msc, Fault};

use embassy_time::Instant;

use crate::package::{BLOCK, DISK_ADDRESS, NAME, ddr, padded};

pub const SECTORS: u32 = 64 << 11; // 64 MB
/// The only partition, from here to the end
const PARTITION: u32 = 2048;
const CLUSTER_SECTORS: u8 = 4;
const FAT_SECTORS: u32 = 128;
const ROOT_SECTORS: u32 = 32;
const ROOT: u32 = PARTITION + 1 + 2 * FAT_SECTORS;
const DATA: u32 = ROOT + ROOT_SECTORS;

/// The text of `INFO.TXT`, a block at most
struct Text<'a>(&'a mut [u8], usize);
impl Write for Text<'_> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let end = (self.1 + s.len()).min(self.0.len());
        self.0[self.1..end].copy_from_slice(&s.as_bytes()[..end - self.1]);
        self.1 = end;
        Ok(())
    }
}

#[derive(Default)]
pub struct Disk {
    /// Formatted: the DDR works
    ready: Cell<bool>,
    ejected: Cell<bool>,
    /// The host has not been told yet that this is another medium
    changed: Cell<bool>,
    /// The last write since the last [Self::take_written]
    written: Cell<Option<Instant>>,
}

impl Disk {
    /// Formats it. The DDR must be up
    pub fn format(&self, status: &str) {
        // SAFETY: the DDR is up, and only the disk uses that part of it
        unsafe { ddr(DISK_ADDRESS, DATA as usize * BLOCK) }.fill(0);
        let mbr = self.sector(0);
        mbr[446..462].copy_from_slice(&[0, 0xFE, 0xFF, 0xFF, 0x0E, 0xFE, 0xFF, 0xFF, 0, 0, 0, 0, 0, 0, 0, 0]);
        mbr[454..458].copy_from_slice(&PARTITION.to_le_bytes());
        mbr[458..462].copy_from_slice(&(SECTORS - PARTITION).to_le_bytes());
        mbr[510..].copy_from_slice(&[0x55, 0xAA]);

        let boot = self.sector(PARTITION);
        boot[..11].copy_from_slice(b"\xEB\x3C\x90MSDOS5.0");
        boot[11..13].copy_from_slice(&(BLOCK as u16).to_le_bytes());
        boot[13] = CLUSTER_SECTORS;
        boot[14] = 1; // reserved sectors
        boot[16] = 2; // FATs
        boot[17..19].copy_from_slice(&(ROOT_SECTORS as u16 * 16).to_le_bytes());
        boot[21] = 0xF8;
        boot[22..24].copy_from_slice(&(FAT_SECTORS as u16).to_le_bytes());
        boot[24] = 63;
        boot[26] = 255;
        boot[28..32].copy_from_slice(&PARTITION.to_le_bytes());
        boot[32..36].copy_from_slice(&(SECTORS - PARTITION).to_le_bytes());
        boot[36] = 0x80;
        boot[38] = 0x29;
        boot[39..43].copy_from_slice(&0x5052_4E54u32.to_le_bytes());
        boot[43..62].copy_from_slice(&padded::<19>(&[(NAME, 11), ("FAT16", 8)]));
        boot[510..].copy_from_slice(&[0x55, 0xAA]);
        // The cluster 2, of INFO.TXT, is the last of its chain
        for fat in [PARTITION + 1, PARTITION + 1 + FAT_SECTORS] {
            self.sector(fat)[..6].copy_from_slice(&[0xF8, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]);
        }
        let mut text = Text(self.sector(DATA), 0);
        let _ = write!(
            text,
            "STM32MP13 boot loader {}\r\n\r\nCopy the firmware ({NAME}.IMG) to this disk: it is installed in the micro \
             SD card\r\nof the board, and it restarts with it. The disk is gone then, without being ejected.\r\n\r\nHere because: \
             {status}\r\n",
            env!("CARGO_PKG_VERSION"),
        );
        let len = text.1 as u32;
        let root = self.sector(ROOT);
        root[..11].copy_from_slice(&padded::<11>(&[(NAME, 11)]));
        root[11] = 8;
        root[32..44].copy_from_slice(b"INFO    TXT\x01");
        for entry in [0, 32] {
            root[entry + 24..entry + 26].copy_from_slice(&0x5C21u16.to_le_bytes()); // 2026-01-01
        }
        root[32 + 26] = 2;
        root[32 + 28..64].copy_from_slice(&len.to_le_bytes());
        self.ready.set(true);
    }

    #[allow(clippy::mut_from_ref)]
    fn sector(&self, sector: u32) -> &mut [u8] {
        // SAFETY: only [Self::format] calls it, with the DDR up, a sector at a time
        unsafe { ddr(DISK_ADDRESS + sector * BLOCK as u32, BLOCK) }
    }

    /// The host may use the DDR of the disk no more
    pub fn is_ready(&self) -> bool {
        self.ready.get()
    }
    /// The host ejected it
    pub fn is_ejected(&self) -> bool {
        self.ejected.get()
    }
    /// Back in, formatted again: another medium for the host, which reads it anew
    pub fn insert(&self, status: &str) {
        self.format(status);
        self.written.set(None);
        self.changed.set(true);
        self.ejected.set(false);
    }

    fn range(&self, first: u32, len: usize) -> Option<u32> {
        let end = first.checked_add(len.div_ceil(BLOCK) as u32)?;
        (self.ready.get() && end <= SECTORS).then_some(DISK_ADDRESS + first * BLOCK as u32)
    }
    /// Whole sectors
    pub fn read(&self, first: u32, data: &mut [u8]) -> Option<()> {
        // SAFETY: within the disk, in the DDR that is up
        data.copy_from_slice(unsafe { ddr(self.range(first, data.len())?, data.len()) });
        Some(())
    }
    pub fn write(&self, first: u32, data: &[u8]) -> Option<()> {
        // SAFETY: as in `read`
        unsafe { ddr(self.range(first, data.len())?, data.len()) }.copy_from_slice(data);
        self.written.set(Some(Instant::now()));
        Some(())
    }

    /// Whether the host wrote to it and has left it alone since, once per time
    pub fn take_written(&self) -> bool {
        let quiet = self
            .written
            .get()
            .is_some_and(|last| self.ejected.get() || last.elapsed().as_millis() > 1000);
        if quiet {
            self.written.set(None);
        }
        quiet
    }
}

impl usb_msc::Disk for Disk {
    const NAME: &'static [u8; 24] = &padded(&[(NAME, 8), ("Boot loader", 16)]);
    async fn sectors(&self) -> Option<u32> {
        (self.ready.get() && !self.ejected.get()).then_some(SECTORS)
    }
    fn eject(&self) {
        self.ejected.set(true);
    }
    fn take_changed(&self) -> bool {
        self.changed.replace(false)
    }
    async fn read(&self, first: u32, data: &mut [u8]) -> Result<(), Fault> {
        Disk::read(self, first, data).ok_or(Fault::Medium)
    }
    async fn write(&self, first: u32, data: &[u8]) -> Result<(), Fault> {
        Disk::write(self, first, data).ok_or(Fault::Medium)
    }
}
