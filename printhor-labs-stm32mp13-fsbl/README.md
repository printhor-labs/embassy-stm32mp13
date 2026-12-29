# First stage boot loader for the STM32MP13

It boots bare-metal applications on the Seeed ODYSSEY-STM32MP135D, in place of TF-A and U-Boot. The boot ROM loads it into
the SYSRAM; it sets up the supplies (STPMIC1D), the clocks (1 GHz) and the DDR, and runs the application at
`0xC0000000`.

The [guide](https://github.com/printhor-labs/embassy-stm32mp13) has the steps to build it, load it and install an
application, with its host tool `odyssey.py`. Built from a checkout of that repository:

```shell
cargo build --release
```

## At the start

1. With the **USER** button pressed, or started from the USB, it stays: a USB disk to copy a firmware package to, and a
   console on a serial port.
2. Else, a new package in the files of the card is installed, and the board restarts.
3. The application installed runs. Without one that works, it stays, as in 1. The `INFO.TXT` of the disk says why.

## In the card

| Sectors | In the gap before the first partition |
|---------|------------|
| 128, 640 | The boot loader and its copy: the boot ROM takes the first one that is sound |
| 1152, 4672 | Two slots, with an application each, of up to 1.7 MB |

An update writes the slot not in use, reads it back and only then uses it: a power cut leaves the former application
or the new one. The CRC of an incomplete copy fails, and it is not installed. The layout and the
order of the writes are in `src/store.rs`; the format of the package, in `src/package.rs`. Nothing is signed: whoever has the
board can install anything.

## The name of the firmware

The disk is `PRINTHOR`, and the package in the card `PRINTHOR.IMG`, which is `PRINTHOR.CUR` once installed. For yours, up to
8 capital letters, digits or `_`:

```shell
FSBL_FIRMWARE_NAME=MYAPP cargo build --release
```

Then the package is `MYAPP.IMG`. The boot loader is part of each package, so it changes with the next update.

## The console

`odyssey.py cmd "COMMAND"`:

| Command | |
|---------|-|
| `id` | Version, clocks, why it stays, and the fault that ended the last application |
| `card` | What is installed in the card |
| `up`, `test MB` | Sets up the DDR, and tests it |
| `load ADDRESS LENGTH CRC`, `go ADDRESS` | Receives a program, and runs it |
| `install LENGTH` | Installs the package loaded at `0xC8000000` |
| `r ADDRESS [WORDS]`, `w ADDRESS VALUE`, `pmic [REGISTER [VALUE]]` | Registers of the MCU and of the PMIC. **A wrong voltage can damage the board** |
| `wd`, `reset` | Starts the watchdog, and restarts |
