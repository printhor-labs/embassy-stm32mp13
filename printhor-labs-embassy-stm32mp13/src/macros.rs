//! The pin traits of the drivers: a public one per signal, sealed by a private one with the alternate
//! function of the pin

/// Defines them
macro_rules! pin_traits {
    ($($(#[$doc:meta])* $name:ident: $sealed:ident),* $(,)?) => {$(
        pub(crate) trait $sealed<T> {
            /// The alternate function
            fn af(&self) -> u8;
        }
        $(#[$doc])*
        #[allow(private_bounds)]
        pub trait $name<T: Instance>: crate::gpio::Pin + $sealed<T> {}
    )*};
}

/// The pins of a signal of a peripheral, each with its alternate function
macro_rules! impl_pins {
    ($name:ident: $sealed:ident, $peri:ident, [$($pin:ident $af:literal),*]) => {$(
        impl $sealed<crate::peripherals::$peri> for crate::peripherals::$pin {
            fn af(&self) -> u8 {
                $af
            }
        }
        impl $name<crate::peripherals::$peri> for crate::peripherals::$pin {}
    )*};
}
