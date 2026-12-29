//! The firmware package in a FAT file system: the file `NAME.IMG` ([NAME]: `PRINTHOR.IMG`) of a micro SD card, or any file of
//! the USB disk (see [crate::disk])
use core::cell::RefCell;

use embassy_stm32mp13::sdmmc::{Error, Sdmmc};
use embedded_sdmmc::{
    Block, BlockCount, BlockDevice, BlockIdx, DirEntry, Mode, RawDirectory, TimeSource, Timestamp, VolumeIdx,
    VolumeManager,
};

use crate::disk::Disk;
use crate::package::{BLOCK, Header, MAX_LEN, NAME, PACKAGE_ADDRESS, Package, ddr, padded};
use crate::store::Blocks;

type Result<T = ()> = core::result::Result<T, &'static str>;

const fn text(bytes: &[u8]) -> &str {
    match core::str::from_utf8(bytes) {
        Ok(text) => text,
        Err(_) => panic!("ASCII"),
    }
}
const FILE: &str = text(&padded::<{ NAME.len() + 4 }>(&[(NAME, NAME.len()), (".IMG", 4)]));
/// The name of an installed one
const INSTALLED: &str = text(&padded::<{ NAME.len() + 4 }>(&[(NAME, NAME.len()), (".CUR", 4)]));
/// As in a directory entry
const INSTALLED_ENTRY: &[u8; 11] = &padded(&[(NAME, 8), ("CUR", 3)]);

/// Where the volume is. An enum, not a parameter: the code of the file system is there once
enum Device<'a> {
    Card(&'a RefCell<Sdmmc<'static>>),
    Disk(&'a Disk),
}

impl Blocks for &RefCell<Sdmmc<'static>> {
    fn read(&self, first: u32, data: &mut [u8]) -> Result {
        self.borrow_mut()
            .blocking_read_blocks(first, data)
            .map_err(|_| "SD: read error")
    }
    fn write(&self, first: u32, data: &[u8]) -> Result {
        self.borrow_mut()
            .blocking_write_blocks(first, data)
            .map_err(|_| "SD: write error")
    }
}

impl BlockDevice for Device<'_> {
    type Error = Error;
    fn read(&self, blocks: &mut [Block], start: BlockIdx) -> core::result::Result<(), Error> {
        for (block, i) in blocks.iter_mut().zip(start.0..) {
            match self {
                Self::Card(card) => card.borrow_mut().blocking_read_blocks(i, &mut block.contents)?,
                Self::Disk(disk) => disk.read(i, &mut block.contents).ok_or(Error::NoCard)?,
            }
        }
        Ok(())
    }
    fn write(&self, blocks: &[Block], start: BlockIdx) -> core::result::Result<(), Error> {
        for (block, i) in blocks.iter().zip(start.0..) {
            match self {
                Self::Card(card) => card.borrow_mut().blocking_write_blocks(i, &block.contents)?,
                // The host's
                Self::Disk(_) => return Err(Error::Unsupported),
            }
        }
        Ok(())
    }
    fn num_blocks(&self) -> core::result::Result<BlockCount, Error> {
        match self {
            Self::Card(card) => card
                .borrow()
                .card()
                .map(|card| BlockCount(card.blocks))
                .ok_or(Error::NoCard),
            Self::Disk(_) => Ok(BlockCount(crate::disk::SECTORS)),
        }
    }
}

struct NoClock;
impl TimeSource for NoClock {
    fn get_timestamp(&self) -> Timestamp {
        Timestamp {
            year_since_1970: 0,
            zero_indexed_month: 0,
            zero_indexed_day: 0,
            hours: 0,
            minutes: 0,
            seconds: 0,
        }
    }
}

/// The first partition of a block device
struct Volume<'a> {
    manager: VolumeManager<Device<'a>, NoClock, 1, 1, 1>,
    root: RawDirectory,
}

impl<'a> Volume<'a> {
    fn open(device: Device<'a>) -> Result<Self> {
        let manager = VolumeManager::new_with_limits(device, NoClock, 1);
        let volume = manager.open_raw_volume(VolumeIdx(0)).map_err(|_| "no FAT partition")?;
        let root = manager.open_root_dir(volume).map_err(|_| "no root directory")?;
        Ok(Self { manager, root })
    }

    /// Loads a file into the DDR, if it is a package complete
    fn load(&self, entry: &DirEntry) -> Result<Package<'static>> {
        let len = entry.size as usize;
        if !(BLOCK..=MAX_LEN).contains(&len) {
            return Err("not a firmware package");
        }
        let file = self
            .manager
            .open_file_in_dir(self.root, entry.name, Mode::ReadOnly)
            .map_err(|_| "read error")?;
        // SAFETY: the DDR is up (whoever opens a volume starts it), and a package at a time
        let memory = unsafe { ddr(PACKAGE_ADDRESS, len) };
        let mut read = |from: usize, to: usize| {
            let mut done = from;
            while done < to {
                match self.manager.read(file, &mut memory[done..to]) {
                    Ok(n) if n > 0 => done += n,
                    _ => return Err("read error"),
                }
            }
            Ok(())
        };
        // The rest, only of a package
        let result = read(0, BLOCK).and_then(|()| {
            // SAFETY: as above
            let block = unsafe { ddr(PACKAGE_ADDRESS, BLOCK) };
            Header::parse(block).ok_or("not a firmware package")?;
            read(BLOCK, len)
        });
        let _ = self.manager.close_file(file);
        result?;
        // SAFETY: as above
        Package::parse(unsafe { ddr(PACKAGE_ADDRESS, len) })
    }
}

/// The package of a card
pub struct CardPackage<'a> {
    volume: Volume<'a>,
    entry: DirEntry,
    pub package: Package<'static>,
}

/// Loads the package of the card, identified, into the DDR (see `hal::boot::start`)
pub fn open<'a>(sdmmc: &'a RefCell<Sdmmc<'static>>) -> Result<CardPackage<'a>> {
    let volume = Volume::open(Device::Card(sdmmc))?;
    let entry = volume
        .manager
        .find_directory_entry(volume.root, FILE)
        .map_err(|_| "SD: no firmware package")?;
    let package = volume.load(&entry)?;
    Ok(CardPackage { volume, entry, package })
}

impl CardPackage<'_> {
    /// Renames it to [INSTALLED], instead of the former one: installed
    pub fn set_installed(&self) -> Result {
        let _ = self.volume.manager.delete_entry_in_dir(self.volume.root, INSTALLED);
        let (block, at) = (self.entry.entry_block, self.entry.entry_offset as usize);
        self.volume.manager.device(|card| {
            let mut data = [Block::new()];
            card.read(&mut data, block).map_err(|_| "SD: read error")?;
            data[0]
                .contents
                .get_mut(at..at + 11)
                .ok_or("SD: directory")?
                .copy_from_slice(INSTALLED_ENTRY);
            card.write(&data, block).map_err(|_| "SD: write error")
        })
    }
}

/// The package copied to a disk, whatever the name of its file: `None` while there is no complete one
pub fn find(disk: &Disk) -> Option<Package<'static>> {
    let volume = Volume::open(Device::Disk(disk)).ok()?;
    let mut entries: [Option<DirEntry>; 16] = [const { None }; 16];
    let mut n = 0;
    volume
        .manager
        .iterate_dir(volume.root, |entry| {
            if !entry.attributes.is_directory()
                && !entry.attributes.is_volume()
                && entry.size as usize > BLOCK
                && let Some(slot) = entries.get_mut(n)
            {
                *slot = Some(entry.clone());
                n += 1;
            }
            core::ops::ControlFlow::Continue(())
        })
        .ok()?;
    entries.iter().flatten().find_map(|entry| volume.load(entry).ok())
}
