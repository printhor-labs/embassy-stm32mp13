//! Units of frequency

/// Hertz
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Hertz(pub u32);

/// Hertz, as [struct@Hertz]
pub const fn hz(hertz: u32) -> Hertz {
    Hertz(hertz)
}
/// Kilohertz, as [struct@Hertz]
pub const fn khz(kilohertz: u32) -> Hertz {
    Hertz(kilohertz * 1_000)
}
/// Megahertz, as [struct@Hertz]
pub const fn mhz(megahertz: u32) -> Hertz {
    Hertz(megahertz * 1_000_000)
}
