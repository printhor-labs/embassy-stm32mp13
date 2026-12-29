//! The memory map (RM0475)
#![allow(dead_code)]

pub const APB1: u32 = 0x4000_0000;
pub const APB2: u32 = 0x4400_0000;
pub const AHB2: u32 = 0x4800_0000;
pub const LPTIM1: u32 = 0x4000_9000;
pub const APB6: u32 = 0x4C00_0000;
pub const RCC: u32 = 0x5000_0000;
pub const PWR: u32 = 0x5000_1000;
pub const GPIO: u32 = 0x5000_2000;
pub const EXTI: u32 = 0x5000_D000;
pub const SYSCFG: u32 = 0x5002_0000;
pub const LPTIM2: u32 = 0x5002_1000;
pub const DTS: u32 = 0x5002_8000;
pub const DBGMCU: u32 = 0x5008_1000;
pub const USBOTG: u32 = 0x4900_0000;
pub const RNG1: u32 = 0x5400_4000;
pub const SDMMC1: u32 = 0x5800_5000;
pub const CRC1: u32 = 0x5800_9000;
pub const IWDG2: u32 = 0x5A00_2000;
pub const DDRCTRL: u32 = 0x5A00_3000;
pub const DDRPHYC: u32 = 0x5A00_4000;
pub const USBPHYC: u32 = 0x5A00_6000;
pub const IWDG1: u32 = 0x5C00_3000;
pub const RTC: u32 = 0x5C00_4000;
pub const BSEC: u32 = 0x5C00_5000;
pub const ETZPC: u32 = 0x5C00_7000;
pub const TZC: u32 = 0x5C00_6000;
pub const STGENC: u32 = 0x5C00_8000;
pub const TAMP: u32 = 0x5C00_A000;
pub const GICD: u32 = 0xA002_1000;
pub const GICC: u32 = 0xA002_2000;
