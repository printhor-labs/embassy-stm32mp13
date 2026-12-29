USB mass storage for [embassy-usb](https://docs.rs/embassy-usb): the application is a removable disk of the computer. The
bulk-only transport and the SCSI commands that macOS, Linux and Windows send to such a disk; async, `no_std`, with no
allocator and a single buffer of a sector.

It does not depend on any MCU: it runs on any driver of embassy-usb. Implement `Disk` for what is behind (a card, a
memory, a FAT made up on the fly), add the class to the device and run it:

```rust,ignore
use printhor_labs_usb_msc::{BLOCK, Control, Disk, Fault, MassStorage};

struct RamDisk(RefCell<[u8; 64 * BLOCK]>);

impl Disk for RamDisk {
    const NAME: &'static [u8; 24] = b"VENDOR  RAM DISK        ";
    async fn sectors(&self) -> Option<u32> {
        Some(64)
    }
    fn eject(&self) {}
    fn take_changed(&self) -> bool {
        false
    }
    async fn read(&self, first: u32, data: &mut [u8]) -> Result<(), Fault> {
        let at = first as usize * BLOCK;
        data.copy_from_slice(&self.0.borrow()[at..at + data.len()]);
        Ok(())
    }
    async fn write(&self, first: u32, data: &[u8]) -> Result<(), Fault> {
        let at = first as usize * BLOCK;
        self.0.borrow_mut()[at..at + data.len()].copy_from_slice(data);
        Ok(())
    }
}

// 64 bytes per packet at full speed, 512 at high speed
let (mut storage, control) = MassStorage::<_, 64>::new(&mut builder, SECTOR.init([0; BLOCK]));
builder.handler(CONTROL.init(control));
let mut device = builder.build();
join(device.run(), storage.run(&disk)).await;
```

`sectors` is `None` while there is nothing for the computer, as a reader without a card. The computer keeps what it reads
in its cache: after a change of the application in the disk, `take_changed` makes it read again.

MIT license.
