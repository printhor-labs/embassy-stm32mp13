//! The frames of the CAN
use embassy_time::Instant;
pub use embedded_can::{ExtendedId, Id, StandardId};

/// Why a frame cannot be
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum FrameCreateError {
    /// More data than a frame carries (8 bytes, 64 the FD ones), or a length that the FD frames do not have
    InvalidDataLength,
    /// An identifier of more than 11 bits, or than 29 the extended one
    InvalidCanId,
    /// A FD frame, without [Config::data_bitrate](super::Config::data_bitrate)
    FdDisabled,
}
impl core::fmt::Display for FrameCreateError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::InvalidDataLength => "invalid data length",
            Self::InvalidCanId => "invalid identifier",
            Self::FdDisabled => "not configured for the FD frames",
        })
    }
}
impl core::error::Error for FrameCreateError {}

/// What goes before the data
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    id: Id,
    len: u8,
    rtr: bool,
    fdcan: bool,
    brs: bool,
}
impl Header {
    /// Of a classic frame. `rtr`: a remote one, which asks for data and has none
    pub fn new(id: Id, len: u8, rtr: bool) -> Self {
        Self {
            id,
            len,
            rtr,
            fdcan: false,
            brs: false,
        }
    }
    /// Of a FD frame. `brs`: its data goes at [Config::data_bitrate](super::Config::data_bitrate)
    pub fn new_fd(id: Id, len: u8, brs: bool) -> Self {
        Self {
            id,
            len,
            rtr: false,
            fdcan: true,
            brs,
        }
    }
    /// The identifier
    pub fn id(&self) -> &Id {
        &self.id
    }
    /// The bytes of data, or those that a remote frame asks for
    #[allow(clippy::len_without_is_empty)]
    pub fn len(&self) -> u8 {
        self.len
    }
    /// Whether it is a remote frame
    pub fn rtr(&self) -> bool {
        self.rtr
    }
    /// Whether it is a FD frame
    pub fn fdcan(&self) -> bool {
        self.fdcan
    }
    /// Whether its data has its own bit rate
    pub fn bit_rate_switching(&self) -> bool {
        self.brs
    }

    /// The first two words in the message RAM
    pub(super) fn words(&self) -> [u32; 2] {
        let id = match self.id {
            Id::Standard(id) => (id.as_raw() as u32) << 18,
            Id::Extended(id) => id.as_raw() | 1 << 30,
        };
        let code = LENGTHS.iter().position(|len| *len >= self.len).unwrap_or(15) as u32;
        [
            id | (self.rtr as u32) << 29,
            code << 16 | (self.brs as u32) << 20 | (self.fdcan as u32) << 21,
        ]
    }
    pub(super) fn from_words([first, second]: [u32; 2]) -> Self {
        // The masks leave what an identifier can be: the zero is never used
        let id = if first & 1 << 30 != 0 {
            Id::Extended(ExtendedId::new(first & 0x1FFF_FFFF).unwrap_or(ExtendedId::ZERO))
        } else {
            Id::Standard(StandardId::new((first >> 18 & 0x7FF) as u16).unwrap_or(StandardId::ZERO))
        };
        let fdcan = second & 1 << 21 != 0;
        let len = LENGTHS[(second >> 16 & 0xF) as usize];
        Self {
            id,
            len: if fdcan { len } else { len.min(8) },
            rtr: first & 1 << 29 != 0,
            fdcan,
            brs: second & 1 << 20 != 0,
        }
    }
}
#[cfg(feature = "defmt")]
impl defmt::Format for Header {
    fn format(&self, f: defmt::Formatter<'_>) {
        match self.id {
            Id::Standard(id) => defmt::write!(f, "standard {:x}, {} bytes", id.as_raw(), self.len),
            Id::Extended(id) => defmt::write!(f, "extended {:x}, {} bytes", id.as_raw(), self.len),
        }
    }
}
/// The bytes of each length code
const LENGTHS: [u8; 16] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64];

macro_rules! frames {
    ($($(#[$doc:meta])* $name:ident $len:literal, $envelope:ident;)*) => {$(
        $(#[$doc])*
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        #[cfg_attr(feature = "defmt", derive(defmt::Format))]
        pub struct $name {
            pub(super) header: Header,
            pub(super) data: [u8; $len],
        }
        impl $name {
            /// With a standard identifier, of 11 bits
            pub fn new_standard(raw_id: u16, data: &[u8]) -> Result<Self, FrameCreateError> {
                Self::new_data(StandardId::new(raw_id).ok_or(FrameCreateError::InvalidCanId)?, data)
            }
            /// With an extended identifier, of 29 bits
            pub fn new_extended(raw_id: u32, data: &[u8]) -> Result<Self, FrameCreateError> {
                Self::new_data(ExtendedId::new(raw_id).ok_or(FrameCreateError::InvalidCanId)?, data)
            }
            /// What goes before the data
            pub fn header(&self) -> &Header {
                &self.header
            }
            /// The identifier
            pub fn id(&self) -> &Id {
                &self.header.id
            }
            /// The data. A remote frame has none
            pub fn data(&self) -> &[u8] {
                let len = if self.header.rtr { 0 } else { self.header.len as usize };
                &self.data[..len.min($len)]
            }
            /// The data
            pub fn data_mut(&mut self) -> &mut [u8] {
                let len = if self.header.rtr { 0 } else { self.header.len as usize };
                &mut self.data[..len.min($len)]
            }
            fn with(header: Header, data: &[u8]) -> Self {
                let mut bytes = [0; $len];
                bytes[..data.len()].copy_from_slice(data);
                Self { header, data: bytes }
            }
        }
        #[doc = concat!("A received [", stringify!($name), "], and when")]
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        #[cfg_attr(feature = "defmt", derive(defmt::Format))]
        pub struct $envelope {
            /// When it started, to 16 bits of the bus. If it waited to be read less than a million bits
            pub ts: Instant,
            /// The frame
            pub frame: $name,
        }
        impl $envelope {
            /// Both
            pub fn parts(self) -> ($name, Instant) {
                (self.frame, self.ts)
            }
        }
    )*};
}
frames! {
    /// A classic frame: up to 8 bytes
    Frame 8, Envelope;
    /// A FD frame: up to 64 bytes. Received, it can also be a classic one ([Header::fdcan])
    FdFrame 64, FdEnvelope;
}
impl Frame {
    /// With this identifier
    pub fn new_data(id: impl Into<Id>, data: &[u8]) -> Result<Self, FrameCreateError> {
        if data.len() > 8 {
            return Err(FrameCreateError::InvalidDataLength);
        }
        Ok(Self::with(Header::new(id.into(), data.len() as u8, false), data))
    }
    /// A remote frame, which asks for `len` bytes
    pub fn new_remote(id: impl Into<Id>, len: usize) -> Result<Self, FrameCreateError> {
        if len > 8 {
            return Err(FrameCreateError::InvalidDataLength);
        }
        Ok(Self::with(Header::new(id.into(), len as u8, true), &[]))
    }
}
impl FdFrame {
    /// With this identifier, and the data at its own bit rate. The lengths: 0 to 8, 12, 16, 20, 24, 32, 48 and 64
    pub fn new_data(id: impl Into<Id>, data: &[u8]) -> Result<Self, FrameCreateError> {
        Self::new(id, data, true)
    }
    /// As [Self::new_data]. `brs`: the data at its own bit rate
    pub fn new(id: impl Into<Id>, data: &[u8], brs: bool) -> Result<Self, FrameCreateError> {
        if data.len() > 64 || !LENGTHS.contains(&(data.len() as u8)) {
            return Err(FrameCreateError::InvalidDataLength);
        }
        Ok(Self::with(Header::new_fd(id.into(), data.len() as u8, brs), data))
    }
}
impl embedded_can::Frame for Frame {
    fn new(id: impl Into<Id>, data: &[u8]) -> Option<Self> {
        Self::new_data(id, data).ok()
    }
    fn new_remote(id: impl Into<Id>, dlc: usize) -> Option<Self> {
        Self::new_remote(id, dlc).ok()
    }
    fn is_extended(&self) -> bool {
        matches!(self.header.id, Id::Extended(_))
    }
    fn is_remote_frame(&self) -> bool {
        self.header.rtr
    }
    fn id(&self) -> Id {
        self.header.id
    }
    fn dlc(&self) -> usize {
        self.header.len as usize
    }
    fn data(&self) -> &[u8] {
        self.data()
    }
}
