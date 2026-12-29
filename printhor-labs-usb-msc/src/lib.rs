#![doc = include_str!("../README.md")]
#![no_std]
use embassy_usb::control::{InResponse, OutResponse, Recipient, Request, RequestType};
use embassy_usb::driver::{Driver, Endpoint, EndpointError, EndpointIn, EndpointOut};
use embassy_usb::types::InterfaceNumber;
use embassy_usb::{Builder, Handler};

pub const BLOCK: usize = 512;

/// The disk behind the class, in sectors of [BLOCK] bytes
pub trait Disk {
    /// The name the host sees: 8 characters of vendor and 16 of product
    const NAME: &'static [u8; 24];
    /// The sectors of the medium, if there is one for the host
    fn sectors(&self) -> impl Future<Output = Option<u32>>;
    /// The host ejects it
    fn eject(&self);
    /// Whether the medium is another one since the last call
    fn take_changed(&self) -> bool;
    /// The host has just set up the USB
    fn connected(&self) {}
    /// Whole sectors, within the disk
    fn read(&self, first: u32, data: &mut [u8]) -> impl Future<Output = Result<(), Fault>>;
    fn write(&self, first: u32, data: &[u8]) -> impl Future<Output = Result<(), Fault>>;
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    Medium,
    WriteProtected,
}

/// Why a command failed: sense key and additional code
#[derive(Clone, Copy)]
struct Sense(u8, u8);
const NO_SENSE: Sense = Sense(0, 0);
const NOT_READY: Sense = Sense(2, 0x3A); // no medium
const CHANGED: Sense = Sense(6, 0x28); // another medium
const READ_ERROR: Sense = Sense(3, 0x11);
const WRITE_ERROR: Sense = Sense(3, 0x0C);
const PROTECTED: Sense = Sense(7, 0x27);
const BAD_COMMAND: Sense = Sense(5, 0x20);
const OUT_OF_RANGE: Sense = Sense(5, 0x21);

/// The requests of the class
pub struct Control(InterfaceNumber);
impl Handler for Control {
    fn control_in<'a>(&'a mut self, request: Request, data: &'a mut [u8]) -> Option<InResponse<'a>> {
        self.is_mine(&request)
            .then(|| match (request.request, data.first_mut()) {
                // GET_MAX_LUN: a single one
                (0xFE, Some(lun)) => {
                    *lun = 0;
                    InResponse::Accepted(&data[..1])
                }
                _ => InResponse::Rejected,
            })
    }
    fn control_out(&mut self, request: Request, _: &[u8]) -> Option<OutResponse> {
        // The reset of the transport: each command is read from its start anyway
        self.is_mine(&request).then_some(if request.request == 0xFF {
            OutResponse::Accepted
        } else {
            OutResponse::Rejected
        })
    }
}
impl Control {
    fn is_mine(&self, request: &Request) -> bool {
        request.request_type == RequestType::Class
            && request.recipient == Recipient::Interface
            && request.index == self.0.0 as u16
    }
}

/// `PACKET`: the size of the bulk packets, 64 bytes at full speed and 512 at high speed
pub struct MassStorage<'d, D: Driver<'d>, const PACKET: usize> {
    out: D::EndpointOut,
    into: D::EndpointIn,
    sense: Sense,
    /// The sectors on their way
    buffer: &'d mut [u8],
}

impl<'d, D: Driver<'d>, const PACKET: usize> MassStorage<'d, D, PACKET> {
    /// The class, and the handler of its requests: for [Builder::handler]. `buffer`: whole sectors, which
    /// go at once to the disk
    pub fn new(builder: &mut Builder<'d, D>, buffer: &'d mut [u8]) -> (Self, Control) {
        // SCSI, bulk-only
        let mut function = builder.function(0x08, 0x06, 0x50);
        let mut interface = function.interface();
        let number = interface.interface_number();
        let mut setting = interface.alt_setting(0x08, 0x06, 0x50, None);
        let out = setting.endpoint_bulk_out(None, PACKET as u16);
        let into = setting.endpoint_bulk_in(None, PACKET as u16);
        (
            Self {
                out,
                into,
                sense: NO_SENSE,
                buffer,
            },
            Control(number),
        )
    }

    pub async fn run(&mut self, disk: &impl Disk) -> ! {
        loop {
            self.out.wait_enabled().await;
            disk.connected();
            while self.command(disk).await.is_ok() {}
        }
    }

    /// Sends a reply, `expected` bytes at most: how many
    async fn reply(&mut self, data: &[u8], expected: usize) -> Result<usize, EndpointError> {
        let data = &data[..data.len().min(expected)];
        if !data.is_empty() {
            self.into.write(data).await?;
        }
        Ok(data.len())
    }

    /// A command: its block, its data and its status
    async fn command<P: Disk>(&mut self, disk: &P) -> Result<(), EndpointError> {
        let mut packet = [0u8; PACKET];
        let n = self.out.read(&mut packet).await?;
        if n != 31 || packet[..4] != *b"USBC" {
            return Ok(());
        }
        let mut status = [0u8; 13];
        status[..4].copy_from_slice(b"USBS");
        status[4..8].copy_from_slice(&packet[4..8]);
        let expected = u32::from_le_bytes([packet[8], packet[9], packet[10], packet[11]]) as usize;
        let to_host = packet[12] & 0x80 != 0;
        let mut scsi = [0u8; 16];
        scsi.copy_from_slice(&packet[15..31]);
        let first = u32::from_be_bytes([scsi[2], scsi[3], scsi[4], scsi[5]]);
        let sectors = u16::from_be_bytes([scsi[7], scsi[8]]) as u32;
        // The commands that need the medium, before all: TEST UNIT READY, READ FORMAT CAPACITIES, READ
        // CAPACITY, READ and WRITE
        let needs_medium = matches!(scsi[0], 0x00 | 0x23 | 0x25 | 0x28 | 0x2A);
        let medium = if needs_medium { disk.sectors().await } else { None };
        let size = medium.unwrap_or(0);
        let in_range = first.checked_add(sectors).is_some_and(|end| end <= size);

        let mut done = 0;
        // What the host sees again after an error: only until it asks
        let sense = core::mem::replace(&mut self.sense, NO_SENSE);
        let failure = match scsi[0] {
            // REQUEST SENSE
            0x03 => {
                let mut reply = [0u8; 18];
                (reply[0], reply[2], reply[7], reply[12]) = (0x70, sense.0, 10, sense.1);
                done = self.reply(&reply, expected).await?;
                None
            }
            // INQUIRY: a removable disk. No vital product data
            0x12 if scsi[1] & 1 == 0 => {
                let mut reply = *b"\x00\x80\x04\x02\x1F\x00\x00\x00                        1.0 ";
                reply[8..32].copy_from_slice(P::NAME);
                done = self.reply(&reply, expected).await?;
                None
            }
            // PREVENT REMOVAL, START STOP UNIT (the host ejects it), SYNCHRONIZE CACHE, VERIFY
            0x1B => {
                if scsi[4] & 0b11 == 0b10 {
                    disk.eject();
                }
                None
            }
            0x1E | 0x35 | 0x2F => None,
            // MODE SENSE (6, 10): nothing special, writable
            0x1A => {
                done = self.reply(&[3, 0, 0, 0], expected).await?;
                None
            }
            0x5A => {
                done = self.reply(&[0, 6, 0, 0, 0, 0, 0, 0], expected).await?;
                None
            }
            _ if needs_medium && medium.is_none() => Some(NOT_READY),
            // The first command after the medium changed fails, so that the host reads it anew
            _ if needs_medium && disk.take_changed() => Some(CHANGED),
            0x00 => None,
            // READ FORMAT CAPACITIES, READ CAPACITY
            0x23 => {
                let mut reply = [0u8; 12];
                reply[3] = 8;
                reply[4..8].copy_from_slice(&size.to_be_bytes());
                reply[8..].copy_from_slice(&(2 << 24 | BLOCK as u32).to_be_bytes());
                done = self.reply(&reply, expected).await?;
                None
            }
            0x25 => {
                let mut reply = [0u8; 8];
                reply[..4].copy_from_slice(&size.saturating_sub(1).to_be_bytes());
                reply[4..].copy_from_slice(&(BLOCK as u32).to_be_bytes());
                done = self.reply(&reply, expected).await?;
                None
            }
            0x28 | 0x2A if !in_range => Some(OUT_OF_RANGE),
            // READ, WRITE (10)
            0x28 if to_host => {
                let sectors = sectors.min((expected / BLOCK) as u32);
                let mut failure = None;
                let mut at = 0;
                while at < sectors {
                    let n = (sectors - at).min((self.buffer.len() / BLOCK) as u32);
                    let data = &mut self.buffer[..n as usize * BLOCK];
                    if disk.read(first + at, data).await.is_err() {
                        failure = Some(READ_ERROR);
                        break;
                    }
                    for packet in data.chunks(PACKET) {
                        self.into.write(packet).await?;
                    }
                    at += n;
                    done += data.len();
                }
                failure
            }
            0x2A if !to_host => {
                let sectors = sectors.min((expected / BLOCK) as u32);
                let mut failure = None;
                let mut at = 0;
                while at < sectors && failure.is_none() {
                    let n = (sectors - at).min((self.buffer.len() / BLOCK) as u32);
                    let data = &mut self.buffer[..n as usize * BLOCK];
                    let mut whole = true;
                    for packet in data.chunks_mut(PACKET) {
                        let received = self.out.read(packet).await?;
                        done += received;
                        whole = received == PACKET;
                        if !whole {
                            break;
                        }
                    }
                    failure = match whole {
                        false => Some(WRITE_ERROR),
                        true => disk.write(first + at, data).await.err().map(|fault| match fault {
                            Fault::WriteProtected => PROTECTED,
                            Fault::Medium => WRITE_ERROR,
                        }),
                    };
                    at += n;
                }
                failure
            }
            _ => Some(BAD_COMMAND),
        };
        // The data phase the host waits for, to its end
        if to_host && done < expected && done.is_multiple_of(PACKET) {
            self.into.write(&[]).await?;
        }
        let mut received = done;
        while !to_host && received < expected {
            let n = self.out.read(&mut packet).await?;
            received += n;
            if n < PACKET {
                break;
            }
        }
        if let Some(failure) = failure {
            self.sense = failure;
            status[12] = 1;
        }
        status[8..12].copy_from_slice(&((expected - done.min(expected)) as u32).to_le_bytes());
        self.into.write(&status).await
    }
}
