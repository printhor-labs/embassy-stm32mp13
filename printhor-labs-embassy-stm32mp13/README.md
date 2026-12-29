# Embassy HAL for the STM32MP13

Bare-metal [Embassy](https://embassy.dev) HAL for the STM32MP13 (one Cortex-A7 at up to 1 GHz): no operating system
below. embassy-stm32 does not include this family yet; this HAL complements it meanwhile. Its API follows
[embassy's guidelines for HALs](https://github.com/embassy-rs/embassy/blob/main/API-GUIDELINES.md), so that a program
moves between both with few changes.

Status: incubation, tested on the Seeed ODYSSEY-STM32MP135D. The API may change.

```rust,ignore
let p = embassy_stm32mp13::init(Default::default());
let mut button = ExtiInput::new(p.PA8, p.EXTI8, Irqs, Pull::Up);
button.wait_for_falling_edge().await;
```

## Peripherals

What the STM32MP135D has (its [datasheet](https://www.st.com/resource/en/datasheet/stm32mp135d.pdf), DS13874), what of it
the ODYSSEY-STM32MP135D wires, and what this HAL supports:

- **Yes**: there is a driver, and it works on the board.
- **Partly**: only what is said.
- **No**: there is no driver yet. Contributions are welcome.

The self-tests of the serial buses play the other side by software, at low speeds. What has only run so, without a real
device: the CAN in a bus, the I2S, the SPI and the I2C as peripherals of another controller. Written and not run yet: the
SPI2, the I2S of the SPI2 to SPI4, and the PCM formats of the I2S.

### Core and system

| Peripheral | In the MCU | Support | Notes |
|---|---|---|---|
| Cortex-A7 | 1 core, 1 GHz, FPU, NEON | **Yes** | `rt`, `mmu`, `cpu`: start-up, caches, memory map and faults, in the secure world. The boot loader sets 1 GHz |
| Interrupts (GIC) | GIC-400 | **Yes** | `interrupt`: `bind_interrupts!`, nested by priority |
| Executors | | **Yes** | `executor`: `Executor`, and `InterruptExecutor` for the tasks of a higher priority |
| Generic timer | 64 bits | **Yes** | The time driver of embassy-time |
| DDR | DDR3/DDR3L/LPDDR2/LPDDR3, 16 bits, up to 1 GB | **Partly** | `boot`: the 512 MB of DDR3L of the board |
| SYSRAM, SRAM1-3 | 128 KB, 32 KB | **Yes** | SRAM1-3 hold the DMA buffers (`dma_buffer!`) |
| Backup SRAM, backup registers | 8 KB, 32 words | **No** | The HAL keeps the last fault in 5 of the registers |
| Clocks (RCC) | 4 PLLs, HSE, HSI, CSI, LSE, LSI | **Yes** | `rcc`: LSE, LSI, CSI, PLL3 Q and R, PLL4, CPU, MCO1 and 2, and the kernel clock of each peripheral. The boot loader sets the PLL2 and the buses |
| Supplies | PMIC STPMIC1D on the board | **Partly** | `pmic`: what the regulators do in the low power modes. `boot::pmic`: registers, and the voltages of the start-up |
| DMA1, DMA2 | 8 streams each | **Yes** | `dma`: `Transfer`, ring buffers |
| DMA3 | 8 streams, secure | **No** | |
| MDMA | 32 channels | **No** | |
| GPIO | 135 pins | **Yes** | `gpio`: `Input`, `Output`, `OutputOpenDrain`, `Flex` |
| EXTI | 16 lines of the pins | **Yes** | `exti`: `ExtiInput`. Not the wake-up lines of the peripherals |
| Watchdogs | IWDG1, IWDG2 | **Yes** | `wdg`: `IndependentWatchdog`, with window and early interrupt |
| Low power modes | Sleep, Stop, LPLV-Stop, LPLV-Stop2, Standby | **Partly** | The core sleeps while no task runs (WFE). `low_power`: `stop`, with the DDR in self-refresh, VDDCORE and VDDCPU at 0.9 V if asked, and the time of embassy put right; `standby`, woken by the RTC or a `WakeupPin`. The program asks for them: the executor does not. Not LPLV-Stop2 |
| TrustZone (ETZPC, TZC) | | **No** | The application runs in the secure world, with access to everything |

### Communications

| Peripheral | In the MCU | Support | Notes |
|---|---|---|---|
| USART, UART | 4 + 4 | **Yes** | `usart`: by DMA (`Uart`, `RingBufferedUartRx`), interrupts (`BufferedUart`) or polling. 7 to 9 bits, parity, stop bits, RTS and CTS, enable of a RS-485 driver, half duplex, inverted or swapped pins. The UART4 is the debug port J11. Not the synchronous mode, LIN, IrDA nor smartcards |
| I2C | 5 | **Yes** | `i2c`: controller, by DMA, interrupts or polling, and target (`into_slave_multimaster`), with addresses of 7 and 10 bits. Packet error code and timeouts of the SMBus. Up to 1 MHz. The I2C4 is that of the PMIC (`boot`) |
| SPI | 5 | **Yes** | `spi`: controller, or peripheral of another one (`new_slave`), by DMA or polling, with words of 4 to 32 bits (the SPI5, to 16), in both directions, one, or both on a wire. Not the CRC |
| I2S | 4 of the SPI | **Yes** | `i2s`: master or slave, to send, receive or both, by DMA: 16 to 32 bits, Philips, justified and PCM |
| SDMMC | 2: SD, SDIO, eMMC | **Partly** | `sdmmc`: SD cards of 4 bits on the SDMMC1. Its calls block. Not SDIO, eMMC (the board has its place, empty) |
| USB OTG | 1, high speed | **Partly** | `usb`: device, for embassy-usb (feature `usb-otg`). The USB-C of the board. Not host |
| USB host | 1, EHCI/OHCI | **No** | The USB-A of the board |
| Ethernet | 2, up to 1 Gbit/s | **No** | Two ports of 100 Mbit/s in the board (LAN8742A PHY, RMII) |
| FDCAN | 2 | **Yes** | `can`: classic and FD, filters, bus off. 24 MHz of the HSE: up to 1 Mbit/s, and 4 Mbit/s the data. The board has no transceiver |
| QUADSPI | 1, dual | **No** | |
| FMC | Parallel bus and NAND | **No** | |

### Timers and analog

| Peripheral | In the MCU | Support | Notes |
|---|---|---|---|
| TIM1, TIM8 | 2 advanced, 16 bits | **Yes** | `timer`: PWM (`SimplePwm`), with complementary outputs, dead time and two breaks (`ComplementaryPwm`), and all of the TIM2 to TIM5. TIM8: also bursts by DMA (`burst`) |
| TIM2 to TIM5 | 2 of 32 bits, 2 of 16 bits | **Yes** | `timer`: PWM, input capture, also by DMA (`InputCapture`), measure of a PWM (`PwmInput`), encoders (`Qei`), single pulses (`OnePulse`), periodic interrupts (`tick`) |
| TIM6, TIM7 | 2 basic | **Yes** | `timer`: periodic interrupts (`tick`), and the trigger of the ADC |
| TIM12 to TIM17 | 6, 16 bits | **Yes** | `timer`: PWM, input capture, single pulses, periodic interrupts. TIM15 to TIM17: also `ComplementaryPwm`, and the capture of signals of the inside, as the LSE. TIM12, TIM15: `PwmInput` |
| LPTIM | 5 | **Partly** | `lptim`: PWM, periodic interrupts, counter and encoder. LPTIM1, 2 and 5 tested; counter and encoder: not tested yet |
| RTC, tamper | 1 | **Partly** | `rtc`: date, alarms, wake-up, backup registers; no tamper. The board has the crystal of 32 kHz, and keeps the date through the resets with this boot loader, not without its supply |
| ADC | 2, 12 bits, 5 MS/s | **Yes** | `adc`: single conversions, sequences by DMA, once or for ever (`RingBufferedAdc`), injected (`InjectedAdc`), started by timers, differential channels, averages of up to 256, a watchdog, the internal reference, the supplies and the temperature of the die. **1.8 V at most** in the board. Not both ADC at once (dual mode) |
| Temperature sensor (DTS) | 1 | **Partly** | `dts`: the temperature, without thresholds |
| DFSDM | 4 channels, 2 filters | **No** | |

### Multimedia and security

| Peripheral | In the MCU | Support | Notes |
|---|---|---|---|
| Display (LTDC) | RGB, up to 1920x1080 at 30 fps | **No** | The board has a connector for an RGB panel |
| Camera (DCMIPP) | 8 to 16 bits | **No** | The board has a connector for a camera |
| Audio (SAI, SPDIFRX) | 2 + 1 | **No** | |
| Random numbers (RNG) | 1 | **Yes** | `rng`, with `rand_core` |
| HASH, public keys (PKA) | 1 + 1 | **No** | |
| CRC | 1 | **Yes** | `crc` |
| Fuses (BSEC) | 3072 bits | **Partly** | Only read by the HAL, for the calibration of the internal reference |

**A peripheral with more pins or instances than those listed** often needs only a line: each module has a table with
the instances, pins and DMA requests, as in `src/usart.rs`.

## A project of your own

The applications run from the DDR, set up by the boot loader `printhor-labs-stm32mp13-fsbl`. The
[guide](https://github.com/printhor-labs/embassy-stm32mp13) tells how to load and install them, and has the
examples.

`Cargo.toml`:

```toml
[dependencies]
printhor-labs-embassy-stm32mp13 = { version = "0.0.1", features = ["executor"] }
embassy-executor = { version = "0.10", default-features = false }
embassy-time = { version = "0.5", features = ["tick-hz-1_000_000"] }

[profile.release]
panic = "abort"
```

`.cargo/config.toml`:

```toml
[build]
target = "armv7a-none-eabihf"

[target.armv7a-none-eabihf]
rustflags = ["-C", "target-cpu=cortex-a7"]
```

`memory.x`, where the application is loaded:

```text
MEMORY { RAM : ORIGIN = 0xC0000000, LENGTH = 512M }
_stack_size = 256K;
```

`build.rs`, which passes it to the linker with the script of the HAL:

```rust,ignore
fn main() {
    println!("cargo::rustc-link-search={}", std::env::var("CARGO_MANIFEST_DIR").unwrap());
    println!("cargo::rustc-link-arg-bins=-T{}", std::env::var("DEP_EMBASSY_STM32MP13_LINK_X").unwrap());
    println!("cargo::rustc-link-arg-bins=--nmagic");
}
```

`src/main.rs`:

```rust,ignore
#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_stm32mp13::gpio::{Level, Output, Speed};
use embassy_time::Timer;

#[embassy_executor::main(entry = "unsafe(no_mangle)", executor = "embassy_stm32mp13::executor::Executor")]
async fn main(_spawner: Spawner) {
    let p = embassy_stm32mp13::init(Default::default());
    let mut led = Output::new(p.PH2, Level::High, Speed::Low);
    loop {
        led.toggle();
        Timer::after_millis(300).await;
    }
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    embassy_stm32mp13::rt::panic_reset(info)
}
```

## What differs from embassy-stm32

- **The main function** names its entry and its executor, as above: the Cortex-A platform of embassy-executor has no
  interrupt executor.
- **DMA buffers** are given to the drivers, and come from `dma_buffer!`: the DMA only reaches the SRAM1-3 (32 KB).
- **The clocks**: `Config::rcc` changes those an application can. The boot loader sets the PLL2, which feeds the DDR where
  the application runs, and the buses.
- **The reception of `Uart`** never stops: it goes to a circular buffer, and nothing is lost between two reads.
  `UartRx::into_ring_buffered` uses that same buffer, so it takes none.
- **`I2c::new_without_dma`** is asynchronous with an interrupt per byte, for when there are no DMA streams left.
- **`ExtiInput::new`** takes the pull resistor last, after the interrupts, as the guidelines order.
- **Edges and levels** of a pin are waited for with `ExtiInput`, as in embassy-stm32: `Input` has no `wait_for_*`,
  since the pins of the same number share an interrupt line.
- **`Adc`, `SimplePwm`, `IndependentWatchdog` and the USB `Driver`** keep their peripheral as a type parameter, as in
  embassy-stm32. The other drivers erase it.
- **`CanConfigurator`** takes TX before RX and a `Config`, and only the line 0 of the interrupts.
- **`Uart` by polling** loses the character with a wrong parity or stop bit, and tells its error instead.
- **`Sdmmc`** only has blocking methods for now (`blocking_read_blocks`...).
- **There is no PAC**: the drivers access the registers by their address.
- **The log**: without a debug probe there is no defmt-rtt. The examples log on the USB with embassy-usb-logger.

## License

MIT. The DDR settings in `src/boot.rs` are STMicroelectronics', under the BSD-3-Clause (`LICENSE-BSD-3-Clause`).
