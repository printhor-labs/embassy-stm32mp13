//! The kernel clocks of the peripherals: [ClockMux] tells where each comes from. A driver selects its
//! own when it starts
use core::cell::Cell;

use critical_section::Mutex;

use super::{Source, reg};

macro_rules! muxes {
    ($($(#[$doc:meta])* $field:ident: $name:ident ($offset:literal, $shift:literal, $mask:literal) = $default:ident {
        $($(#[$source_doc:meta])* $source:ident = $value:literal),* $(,)?
    })*) => {
        $(
            $(#[$doc])*
            #[derive(Clone, Copy, Debug, PartialEq, Eq)]
            #[cfg_attr(feature = "defmt", derive(defmt::Format))]
            #[repr(u8)]
            #[allow(missing_docs)]
            pub enum $name {
                $($(#[$source_doc])* $source = $value),*
            }
        )*
        /// The kernel clock of each peripheral. The sources have to run: see [Config](super::Config)
        #[non_exhaustive]
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        #[cfg_attr(feature = "defmt", derive(defmt::Format))]
        pub struct ClockMux {
            $($(#[$doc])* pub $field: $name,)*
        }
        impl ClockMux {
            const DEFAULT: Self = Self { $($field: $name::$default),* };
        }
        $(
            /// Selects the configured source: its frequency, 0 if it does not run
            #[allow(dead_code)]
            pub(crate) fn $field() -> u32 {
                let choice = critical_section::with(|cs| {
                    let choice = CONFIGURED.borrow(cs).get().$field;
                    let (register, wanted) = (reg($offset), (choice as u32) << $shift);
                    if register.read() & $mask << $shift != wanted {
                        register.modify($mask << $shift, wanted);
                        register.read();
                    }
                    choice
                });
                match choice {
                    $($name::$source => Source::$source.frequency()),*
                }
            }
        )*
    };
}

muxes! {
    /// The common clock of the peripherals (`per_ck`), a source of others
    per: Persel (0x54C, 0, 0b11) = Hse { Hsi = 0, Csi = 1, Hse = 2 }
    /// The I2C1 and the I2C2
    i2c12: I2c12sel (0x600, 0, 0b111) = Hsi { Pclk1 = 0, Pll4R = 1, Hsi = 2, Csi = 3 }
    /// The I2C3
    i2c3: I2c3sel (0x604, 0, 0b111) = Hsi { Pclk6 = 0, Pll4R = 1, Hsi = 2, Csi = 3 }
    /// The I2C4
    i2c4: I2c4sel (0x604, 3, 0b111) = Hsi { Pclk6 = 0, Pll4R = 1, Hsi = 2, Csi = 3 }
    /// The I2C5
    i2c5: I2c5sel (0x604, 6, 0b111) = Hsi { Pclk6 = 0, Pll4R = 1, Hsi = 2, Csi = 3 }
    /// The SPI1
    spi1: Spi1sel (0x608, 0, 0b111) = Pll4P { Pll4P = 0, Pll3Q = 1, Per = 3, Pll3R = 4 }
    /// The SPI2 and the SPI3
    spi23: Spi23sel (0x60C, 0, 0b111) = Pll4P { Pll4P = 0, Pll3Q = 1, Per = 3, Pll3R = 4 }
    /// The SPI4
    spi4: Spi4sel (0x610, 0, 0b111) = Hsi { Pclk6 = 0, Pll4Q = 1, Hsi = 2, Csi = 3, Hse = 4 }
    /// The SPI5
    spi5: Spi5sel (0x610, 3, 0b111) = Hsi { Pclk6 = 0, Pll4Q = 1, Hsi = 2, Csi = 3, Hse = 4 }
    /// The USART1
    usart1: Usart1sel (0x614, 0, 0b111) = Hsi { Pclk6 = 0, Pll3Q = 1, Hsi = 2, Csi = 3, Pll4Q = 4, Hse = 5 }
    /// The USART2
    usart2: Usart2sel (0x614, 3, 0b111) = Hsi { Pclk6 = 0, Pll3Q = 1, Hsi = 2, Csi = 3, Pll4Q = 4, Hse = 5 }
    /// The USART3 and the UART5
    usart35: Usart35sel (0x618, 0, 0b111) = Hsi { Pclk1 = 0, Pll4Q = 1, Hsi = 2, Csi = 3, Hse = 4 }
    /// The UART4
    uart4: Uart4sel (0x61C, 0, 0b111) = Hsi { Pclk1 = 0, Pll4Q = 1, Hsi = 2, Csi = 3, Hse = 4 }
    /// The USART6
    usart6: Usart6sel (0x620, 0, 0b111) = Hsi { Pclk2 = 0, Pll4Q = 1, Hsi = 2, Csi = 3, Hse = 4 }
    /// The UART7 and the UART8
    uart78: Uart78sel (0x624, 0, 0b111) = Hsi { Pclk1 = 0, Pll4Q = 1, Hsi = 2, Csi = 3, Hse = 4 }
    /// The LPTIM1
    lptim1: Lptim1sel (0x628, 0, 0b111) = Per { Pclk1 = 0, Pll4P = 1, Pll3Q = 2, Lse = 3, Lsi = 4, Per = 5 }
    /// The LPTIM2
    lptim2: Lptim2sel (0x62C, 0, 0b111) = Per { Pclk3 = 0, Pll4Q = 1, Per = 2, Lse = 3, Lsi = 4 }
    /// The LPTIM3
    lptim3: Lptim3sel (0x62C, 3, 0b111) = Per { Pclk3 = 0, Pll4Q = 1, Per = 2, Lse = 3, Lsi = 4 }
    /// The LPTIM4 and the LPTIM5
    lptim45: Lptim45sel (0x630, 0, 0b111) = Per { Pclk3 = 0, Pll4P = 1, Pll3Q = 2, Lse = 3, Lsi = 4, Per = 5 }
    /// Both FDCAN
    fdcan: Fdcansel (0x63C, 0, 0b11) = Hse { Hse = 0, Pll3Q = 1, Pll4Q = 2, Pll4R = 3 }
    /// The ADC1
    adc1: Adc1sel (0x644, 0, 0b11) = Per { Pll4R = 0, Per = 1, Pll3Q = 2 }
    /// The ADC2
    adc2: Adc2sel (0x644, 2, 0b11) = Per { Pll4R = 0, Per = 1, Pll3Q = 2 }
    /// The SDMMC1
    sdmmc1: Sdmmc1sel (0x648, 0, 0b111) = Hsi { Axi = 0, Pll3R = 1, Pll4P = 2, Hsi = 3 }
    /// The SDMMC2
    sdmmc2: Sdmmc2sel (0x648, 3, 0b111) = Hsi { Axi = 0, Pll3R = 1, Pll4P = 2, Hsi = 3 }
    /// The Ethernet 1
    eth1: Eth1sel (0x64C, 0, 0b11) = Pll4P { Pll4P = 0, Pll3Q = 1 }
    /// The Ethernet 2
    eth2: Eth2sel (0x64C, 8, 0b11) = Pll4P { Pll4P = 0, Pll3Q = 1 }
    /// The QUADSPI
    quadspi: Quadspisel (0x654, 0, 0b11) = Axi { Axi = 0, Pll3R = 1, Pll4P = 2, Per = 3 }
    /// The FMC
    fmc: Fmcsel (0x658, 0, 0b11) = Axi { Axi = 0, Pll3R = 1, Pll4P = 2, Per = 3 }
    /// The random number generator. The CSI is too slow for it unless the AXI bus is below 128 MHz
    rng: Rngsel (0x65C, 0, 0b11) = Pll4R { Csi = 0, Pll4R = 1, Lsi = 3 }
    /// The camera interface
    dcmipp: Dcmippsel (0x664, 0, 0b11) = Axi { Axi = 0, Pll2Q = 1, Pll4P = 2, Per = 3 }
}

static CONFIGURED: Mutex<Cell<ClockMux>> = Mutex::new(Cell::new(ClockMux::DEFAULT));

impl Default for ClockMux {
    fn default() -> Self {
        Self::DEFAULT
    }
}

pub(super) fn configure(mux: ClockMux) {
    critical_section::with(|cs| CONFIGURED.borrow(cs).set(mux));
    per();
}
