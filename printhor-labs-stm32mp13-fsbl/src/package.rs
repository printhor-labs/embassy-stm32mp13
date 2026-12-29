//! The firmware package, `PRINTHOR.IMG` (see [NAME]): the boot loader and the firmware built for it, in one file, as
//! `odyssey.py firmware` writes it. A header of a block, the image of the boot loader for the boot ROM
//! and the firmware, both of whole blocks. The CRCs tell an incomplete copy
pub const BLOCK: usize = 512;

/// The name of the firmware: that of the USB disk, and of the package in the card (`NAME.IMG`, and `NAME.CUR`
/// once installed). `FSBL_FIRMWARE_NAME` at the build: up to 8 capital letters, digits or `_`
pub const NAME: &str = match option_env!("FSBL_FIRMWARE_NAME") {
    Some(name) => name,
    None => "PRINTHOR",
};
const _: () = {
    let name = NAME.as_bytes();
    assert!(
        !name.is_empty() && name.len() <= 8,
        "FSBL_FIRMWARE_NAME: 1 to 8 characters"
    );
    let mut i = 0;
    while i < name.len() {
        assert!(
            matches!(name[i], b'A'..=b'Z' | b'0'..=b'9' | b'_'),
            "FSBL_FIRMWARE_NAME: capital letters, digits or _"
        );
        i += 1;
    }
};
/// The texts one after the other, up to `N` bytes: the rest, spaces
pub const fn padded<const N: usize>(texts: &[(&str, usize)]) -> [u8; N] {
    let (mut out, mut start, mut t) = ([b' '; N], 0, 0);
    while t < texts.len() {
        let (text, width) = (texts[t].0.as_bytes(), texts[t].1);
        let mut i = 0;
        while i < text.len() && i < width {
            out[start + i] = text[i];
            i += 1;
        }
        start += width;
        t += 1;
    }
    out
}
const MAGIC: &[u8; 8] = b"PRNTHOR2";
/// What the boot ROM takes: the SYSRAM and the header
const MAX_LOADER: usize = 128 << 10;
pub const MAX_FIRMWARE: usize = 64 << 20;
/// The longest package
pub const MAX_LEN: usize = BLOCK + MAX_LOADER + MAX_FIRMWARE;

/// Where the applications are linked: the start of the DDR
pub const LOAD_ADDRESS: u32 = 0xC000_0000;
/// The DDR past an application: a package, what is read to verify, and the USB disk
pub const PACKAGE_ADDRESS: u32 = 0xC800_0000;
pub const SCRATCH_ADDRESS: u32 = 0xD000_0000;
pub const DISK_ADDRESS: u32 = 0xD800_0000;

/// The DDR at one of the addresses above
///
/// # Safety
/// The DDR is up, and nothing else uses these bytes meanwhile
pub unsafe fn ddr(address: u32, len: usize) -> &'static mut [u8] {
    unsafe { core::slice::from_raw_parts_mut(address as *mut u8, len) }
}

/// The CRC-32 of zlib
pub fn crc32(data: &[u8]) -> u32 {
    let mut crc = !0u32;
    for byte in data {
        crc ^= *byte as u32;
        for _ in 0..8 {
            crc = (crc >> 1) ^ (0xEDB8_8320 & (crc & 1).wrapping_neg());
        }
    }
    !crc
}

/// The header: magic, the lengths of the boot loader and of the firmware, and their CRC-32
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Header {
    pub loader_len: usize,
    pub firmware_len: usize,
    pub loader_crc: u32,
    pub firmware_crc: u32,
}

impl Header {
    pub fn parse(block: &[u8]) -> Option<Self> {
        let word = |i: usize| Some(u32::from_le_bytes(block.get(i..i + 4)?.try_into().ok()?));
        let header = Self {
            loader_len: word(8)? as usize,
            firmware_len: word(12)? as usize,
            loader_crc: word(16)?,
            firmware_crc: word(20)?,
        };
        let sound = |len: usize, max: usize| len != 0 && len <= max && len.is_multiple_of(BLOCK);
        (block.get(..8)? == MAGIC && sound(header.loader_len, MAX_LOADER) && sound(header.firmware_len, MAX_FIRMWARE))
            .then_some(header)
    }
    /// The whole package
    pub fn len(&self) -> usize {
        BLOCK + self.loader_len + self.firmware_len
    }
}

/// A package complete
pub struct Package<'a> {
    pub header: Header,
    /// The header, as it is in the file
    pub block: &'a [u8],
    pub loader: &'a [u8],
    pub firmware: &'a [u8],
}

impl<'a> Package<'a> {
    pub fn parse(data: &'a [u8]) -> Result<Self, &'static str> {
        let header = Header::parse(data).ok_or("not a firmware package")?;
        let data = data.get(..header.len()).ok_or("incomplete package")?;
        let (block, rest) = data.split_at(BLOCK);
        let (loader, firmware) = rest.split_at(header.loader_len);
        if crc32(loader) != header.loader_crc || crc32(firmware) != header.firmware_crc {
            return Err("damaged package");
        }
        Ok(Self {
            header,
            block,
            loader,
            firmware,
        })
    }
}
