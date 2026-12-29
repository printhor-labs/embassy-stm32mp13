//! The firmware installed, in the micro SD card: the storage of this board, which has no flash. It is in
//! the gap before the first partition, so the files of the card are apart (sectors):
//!
//! | From | What |
//! |------|------|
//! | 128  | The boot loader, where the boot ROM looks first |
//! | 640  | Its copy, which the boot ROM takes if the first one is damaged |
//! | 1152, 4672 | Two slots with a firmware: a header, that of its package, and the firmware |
//!
//! A boot loader runs the newest firmware packaged with it. An update writes the slot not in use, its
//! header last, and then the boot loader, if it changed: the copy the boot ROM does not take goes first.
//! A power cut at any point leaves either the former pair or the new one
use crate::package::{BLOCK, Header, Package, crc32};

type Result<T = ()> = core::result::Result<T, &'static str>;

const LOADERS: [u32; 2] = [128, 640];
const SLOTS: [u32; 2] = [1152, 4672];
const SLOT_SECTORS: u32 = SLOTS[1] - SLOTS[0];
/// The first partition starts here at least (4 MB: as the cards are formatted at the factory)
const END: u32 = SLOTS[1] + SLOT_SECTORS;
/// The longest boot loader, with its header
const LOADER_SECTORS: u32 = LOADERS[1] - LOADERS[0];
/// Where the header of a slot has the number of its update: the highest one is the newest
const SEQUENCE: usize = 24;

/// A card, in sectors
pub trait Blocks {
    fn read(&self, first: u32, data: &mut [u8]) -> Result;
    fn write(&self, first: u32, data: &[u8]) -> Result;
}

pub struct Store<'a, B> {
    pub blocks: B,
    /// To read what is written: [Self::SCRATCH] bytes
    pub scratch: &'a mut [u8],
}

#[derive(Clone, Copy)]
pub struct Slot {
    index: usize,
    sequence: u32,
    pub header: Header,
}

/// The length of the image of a boot loader, by its header for the boot ROM
fn loader_len(header: &[u8]) -> Option<usize> {
    let word = |i: usize| Some(u32::from_le_bytes(header.get(i..i + 4)?.try_into().ok()?));
    let len = BLOCK + word(76)? as usize;
    (header.get(..4)? == b"STM2" && len.is_multiple_of(BLOCK) && len <= LOADER_SECTORS as usize * BLOCK).then_some(len)
}

impl<'a, B: Blocks> Store<'a, B> {
    pub const SCRATCH: usize = SLOT_SECTORS as usize * BLOCK;

    /// Whether the card has the gap: an MBR partition table and its first partition far enough
    pub fn check_room(&self) -> Result {
        let mut mbr = [0; BLOCK];
        self.blocks.read(0, &mut mbr)?;
        let start = u32::from_le_bytes([mbr[454], mbr[455], mbr[456], mbr[457]]);
        if mbr[510..] != [0x55, 0xAA] || matches!(mbr[450], 0 | 0xEE) {
            return Err("SD: no MBR partition table");
        }
        if start < END {
            return Err("SD: the first partition must start at the sector 8192 or later");
        }
        Ok(())
    }

    /// The CRC of the boot loader at a sector, if the boot ROM takes it
    fn loader_at(&mut self, at: u32) -> Result<Option<u32>> {
        let mut header = [0; BLOCK];
        self.blocks.read(at, &mut header)?;
        let Some(len) = loader_len(&header) else {
            return Ok(None);
        };
        let image = self.scratch.get_mut(..len).ok_or("no memory")?;
        self.blocks.read(at, image)?;
        let sum = image[BLOCK..]
            .iter()
            .fold(0u32, |sum, byte| sum.wrapping_add(*byte as u32));
        Ok((image[68..72] == sum.to_le_bytes()).then(|| crc32(image)))
    }
    /// The boot loader the boot ROM takes: its index and its CRC
    fn loader(&mut self) -> Result<Option<(usize, u32)>> {
        for (i, at) in LOADERS.into_iter().enumerate() {
            if let Some(crc) = self.loader_at(at)? {
                return Ok(Some((i, crc)));
            }
        }
        Ok(None)
    }

    pub fn slots(&self) -> Result<[Option<Slot>; 2]> {
        let mut slots = [None; 2];
        for (index, slot) in slots.iter_mut().enumerate() {
            let mut block = [0; BLOCK];
            self.blocks.read(SLOTS[index], &mut block)?;
            let mut sequence = [0; 4];
            sequence.copy_from_slice(&block[SEQUENCE..SEQUENCE + 4]);
            *slot = Header::parse(&block).map(|header| Slot {
                index,
                sequence: u32::from_le_bytes(sequence),
                header,
            });
        }
        Ok(slots)
    }
    /// The firmwares of the boot loader installed, the newest first
    fn candidates(&mut self) -> Result<[Option<Slot>; 2]> {
        let loader = self.loader()?.map(|(_, crc)| crc);
        let [a, b] = self
            .slots()?
            .map(|slot| slot.filter(|slot| Some(slot.header.loader_crc) == loader));
        let sequence = |slot: &Option<Slot>| slot.map(|slot| slot.sequence);
        Ok(if sequence(&b) > sequence(&a) { [b, a] } else { [a, b] })
    }
    /// The firmware that runs
    pub fn installed(&mut self) -> Result<Option<Slot>> {
        Ok(self.candidates()?[0])
    }

    /// Loads into `memory` the firmware installed, or the former one if it is damaged: its length
    pub fn load(&mut self, memory: &mut [u8]) -> Result<usize> {
        let mut error = "SD: no firmware installed";
        for slot in self.candidates()?.into_iter().flatten() {
            let Some(firmware) = memory.get_mut(..slot.header.firmware_len) else {
                continue;
            };
            error = match self.blocks.read(SLOTS[slot.index] + 1, firmware) {
                Ok(()) if crc32(firmware) == slot.header.firmware_crc => return Ok(slot.header.firmware_len),
                Ok(()) => "SD: the firmware is damaged",
                Err(error) => error,
            };
        }
        Err(error)
    }

    /// Writes and reads back
    fn put(&mut self, first: u32, data: &[u8]) -> Result {
        self.blocks.write(first, data)?;
        let copy = self.scratch.get_mut(..data.len()).ok_or("no memory")?;
        self.blocks.read(first, copy)?;
        if copy == data {
            Ok(())
        } else {
            Err("SD: what was written reads back different")
        }
    }

    /// Installs a package (see the module)
    pub fn install(&mut self, package: &Package) -> Result {
        self.check_room()?;
        if loader_len(package.loader) != Some(package.loader.len()) {
            return Err("the boot loader of the package is not one");
        }
        if BLOCK + package.firmware.len() > SLOT_SECTORS as usize * BLOCK {
            return Err("SD: the firmware does not fit");
        }
        let target = self.installed()?.map_or(0, |slot| 1 - slot.index);
        let newest = self.slots()?.into_iter().flatten().map(|slot| slot.sequence).max();
        let mut header = [0; BLOCK];
        header.copy_from_slice(package.block);
        header[SEQUENCE..SEQUENCE + 4].copy_from_slice(&newest.unwrap_or(0).saturating_add(1).to_le_bytes());

        let at = SLOTS[target];
        self.put(at, &[0; BLOCK])?;
        self.put(at + 1, package.firmware)?;
        self.put(at, &header)?;

        // The one the boot ROM takes, last
        let order = if matches!(self.loader()?, Some((0, _))) {
            [1, 0]
        } else {
            [0, 1]
        };
        for i in order {
            if self.loader_at(LOADERS[i])? != Some(package.header.loader_crc) {
                self.put(LOADERS[i], package.loader)?;
            }
        }
        Ok(())
    }
}
