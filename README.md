# Bare-metal Embassy on the STM32MP13

What it takes to run [Embassy](https://embassy.dev) applications on an STM32MP135 (Cortex-A7 at up to 1 GHz) with
no operating system: no Linux, TF-A, OP-TEE nor U-Boot. It comes from [Printhor](https://github.com/printhor-labs/printhor),
and does not depend on it.

| Directory | What it is |
|-----------|------------|
| [`printhor-labs-embassy-stm32mp13`](printhor-labs-embassy-stm32mp13/README.md) | The Embassy HAL: start-up, MMU, interrupts, time driver, executors and peripherals |
| [`printhor-labs-stm32mp13-fsbl`](printhor-labs-stm32mp13-fsbl/README.md) | The first stage boot loader: sets up the supplies, the clocks and the DDR, and runs the application from the micro SD card or the USB |
| [`printhor-labs-usb-msc`](printhor-labs-usb-msc/README.md) | USB mass storage for embassy-usb, on any MCU: the disk of the boot loader |
| [`examples/stm32mp13`](examples/stm32mp13) | An example per peripheral |
| `odyssey.py` | The host tool: loads and installs the applications through the USB |
| `tools/run_examples.py` | Runs examples one after the other on the board, and prints what each logs |
| [`smt32mp135_roadmap.md`](smt32mp135_roadmap.md) | The plan of the peripherals, and what has been checked on the board |

embassy-stm32 covers the Cortex-M families of ST, and does not include this Cortex-A one yet. This HAL follows its
abstractions and names, so that the code looks the same and could move to it if support arrives some day.

**Why a boot loader**: the boot ROM only loads 128 KB, into the internal SRAM (SYSRAM). The applications run from the
DDR, which does not work until the boot loader sets it up.

**What is supported**: see the [peripherals](printhor-labs-embassy-stm32mp13/README.md#peripherals) of the HAL.

**The board**: everything is tested on the [Seeed ODYSSEY-STM32MP135D](https://wiki.seeedstudio.com/ODYSSEY-STM32MP135D/),
the model without eMMC. For another one, see [Other boards](#other-boards).

## 1. Requirements

- Rust 1.99 or later, from [rustup](https://rustup.rs). `rust-toolchain.toml` has the targets and the LLVM tools: rustup
  installs them at the first build.
- Python 3.10 or later (only its standard library), on macOS or Linux.
- [dfu-util](https://dfu-util.sourceforge.net): `brew install dfu-util`, or `sudo apt install dfu-util`.
- A USB-C cable **with data lines**. No debug probe is needed.

On Linux, the USB devices need permissions. In `/etc/udev/rules.d/70-stm32mp13.rules`:

```
SUBSYSTEM=="usb", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="df11", TAG+="uaccess"
SUBSYSTEM=="tty", ATTRS{idVendor}=="1209", ATTRS{idProduct}=="0001", TAG+="uaccess"
```

and then `sudo udevadm control --reload && sudo udevadm trigger`.

## 2. Build

The boot loader, once:

```shell
git clone https://github.com/printhor-labs/embassy-stm32mp13
cd embassy-stm32mp13/printhor-labs-stm32mp13-fsbl
cargo build --release
```

The examples:

```shell
cd ../examples/stm32mp13
cargo build --release
```

## 3. Run an example from the RAM

Nothing is written to the board nor to the card.

1. Take the micro SD card out, with no jumpers on J2. Without a card to boot from, the boot ROM waits for a program
   on the USB.
2. Connect the USB-C of the board to the computer. `dfu-util -l` must list a device `0483:df11`.
3. From `examples/stm32mp13`:

   ```shell
   cargo run --release --bin blinky
   ```

It loads the boot loader, then the example, and shows its log. Ctrl-C leaves the example running. The next
`cargo run` restarts the board by itself, as long as the example that runs still attends the USB; if not, press the
reset button.

**With a card with firmware in the slot** the board boots from it. To load an example instead, connect the USB-C with
the **USER** button pressed, and release it after 3 s.

| Example | What it shows | To connect |
|---------|---------------|------------|
| `blinky` | An output: a LED of the board | |
| `button_exti` | Waiting for an edge: the USER button | |
| `adc` | The ADC, and the supply by the internal reference | Pin 32, **up to 1.8 V** |
| `adc_ring` | A sequence of the ADC by DMA, paced by a timer | As `adc` |
| `pwm` | `SimplePwm` | A LED with its resistor, or an oscilloscope, on the pin 31 |
| `complementary_pwm` | The two outputs of a half bridge, with a dead time | An oscilloscope on the pins 22 and 31 |
| `input_capture` | The width and the period of a PWM | The pins 31 and 32 joined |
| `one_pulse` | Single pulses, by a pin or by the program | An oscilloscope on the pin 32; or on the 31, with edges on the 33 |
| `qei` | A rotary encoder | Its two outputs to the pins 31 and 33, the common one to GND |
| `usart_dma`, `usart_buffered` | An asynchronous UART, by DMA and by interrupts | A 3.3 V USB-serial adapter on J11, 115200 baud |
| `usart_rs485` | A USART in a RS-485 bus | A transceiver on the pins 8, 10 and 11 |
| `spi_dma` | SPI by DMA | The pins 19 and 21 joined |
| `spi_slave` | The SPI as the peripheral of another controller | The controller on the pins 31, 32, 33 and 38 |
| `i2s` | A tone by the I2S | An audio DAC on the pins 31, 32 and 38 |
| `can` | CAN FD, looped back inside | |
| `i2c_eeprom` | I2C, reading the EEPROM of the board | |
| `i2c_target` | The I2C as the target of another controller | The controller on the pins 3 and 5 |
| `sdmmc` | The micro SD card, read only | A card in the slot before it runs: one without firmware installed, or with the USER button as above |
| `usb_serial` | A USB device of embassy-usb: it echoes what it receives | |
| `multiprio` | Two executors of different priorities | |
| `wdg` | The watchdog | |
| `low_power` | The MCU stopped 5 s of every 10, with the DDR in self-refresh | The log comes back some seconds after each stop |
| `rng`, `crc`, `temp`, `rtc` | Random numbers, a CRC-32, the temperature of the die, the date | |
| `lptim_pwm` | PWM of a low power timer | As `pwm`, on the pin 32 |
| `selftest`, and `selftest_...`: `clocks`, `timers`, `adc`, `usart`, `spi`, `i2c`, `can` | Check the drivers, with nothing connected | |

## 4. Install an application in the micro SD card

The board has no internal flash: the card takes its place. The application goes in the gap before the first
partition, up to 1.7 MB, and the files of the card stay as they are.

**Prepare the card**, once: an MBR partition table with a first FAT partition that starts at the sector 8192 (4 MB) or
later, as the SD Association's [formatter](https://www.sdcard.org/downloads/formatter/) leaves the cards of 4 to 32 GB.
Or, on macOS, where `diskN` is the card in `diskutil list external physical` (**it erases the card**):

```shell
diskutil partitionDisk /dev/diskN 2 MBR "Free Space" none 8M "MS-DOS FAT32" APP R
```

**Install**, from the root of the repository:

1. Connect the board without a card, as in the step 3, or with the USER button pressed.
2. Load the boot loader, only if the board is in its boot ROM (`dfu-util -l` lists it):

   ```shell
   ./odyssey.py boot printhor-labs-stm32mp13-fsbl/target/thumbv7a-none-eabihf/release/fsbl
   ```
3. Insert the card, and:

   ```shell
   ./odyssey.py flash examples/stm32mp13/target/armv7a-none-eabihf/release/blinky
   ```

The board restarts and runs it, now and each time it is powered. `./odyssey.py cmd id card` tells what is installed,
with the board in the boot loader.

**To give it to others**, or to update it without tools, make a package, a single file with the application and its
boot loader:

```shell
./odyssey.py firmware examples/stm32mp13/target/armv7a-none-eabihf/release/blinky PRINTHOR.IMG
```

- **By USB**: connect the board with the USER button pressed. A disk appears: copy the package to it.
- **By the card**: copy the package to the card, with that name. It is installed at the next start.

The name can be yours: see the [boot loader](printhor-labs-stm32mp13-fsbl/README.md#the-name-of-the-firmware).

## 5. Your own application

See the [HAL](printhor-labs-embassy-stm32mp13/README.md#a-project-of-your-own). `odyssey.py run APP.elf`, `flash` and
`firmware` take any of its applications.

## When something fails

| What happens | What to do |
|--------------|------------|
| `dfu-util -l` lists nothing | Another cable (many only charge). The card out and no jumpers on J2, then the reset button |
| `the board does not wait for an application` | The same, or connect it with the USER button pressed |
| `build the boot loader first` | The step 2 |
| The application restarts, or dies | Enter the boot loader and `./odyssey.py cmd id`: its `fault` line has the reason (0 undefined instruction, 2 prefetch abort, 3 data abort, 5 panic, whose line number is `lr` in hexadecimal). **Not on the ODYSSEY-STM32MP135D yet**: its resets cut the supplies, and the record is lost |
| The card is refused | `./odyssey.py cmd card` says why: usually the first partition starts too soon |

## Other boards

The HAL drives the MCU, and only its feature `boot` knows the board. With other parts, what changes is there:

- `printhor-labs-embassy-stm32mp13/src/boot.rs`: the PMIC (STPMIC1D on the I2C4) and its voltages, and the DDR (DDR3L of
  4 Gbit, x16, at 533 MHz);
- `printhor-labs-stm32mp13-fsbl/src/main.rs`: the button and the pins of the card;
- the `memory.x` of the applications: the size of the DDR.

## Documentation of the hardware

| Document | What for |
|----------|----------|
| [RM0475](https://www.st.com/resource/en/reference_manual/dm00670465.pdf), the reference manual of the STM32MP13 (PDF, 78 MB) | The registers of the peripherals |
| [DS13874](https://www.st.com/resource/en/datasheet/stm32mp135d.pdf), the datasheet of the STM32MP135D (PDF) | The pins, their alternate functions and the electrical limits |
| [Schematic](https://files.seeedstudio.com/wiki/Odyssey-STM32MP135D/ODYSSEY_STM32MP135D_SCH.pdf) of the ODYSSEY-STM32MP135D (PDF) | What the board wires to each pin |
| [Wiki](https://wiki.seeedstudio.com/ODYSSEY-STM32MP135D/) of the ODYSSEY-STM32MP135D | The board, its connectors and its header |

They belong to STMicroelectronics and to Seeed Studio: this repository links them, and does not include them.

## License

[MIT](LICENSE). The DDR settings in `boot.rs` are STMicroelectronics', under the BSD-3-Clause
([text](printhor-labs-embassy-stm32mp13/LICENSE-BSD-3-Clause)).
