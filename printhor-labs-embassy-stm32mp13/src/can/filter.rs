//! The filters of the CAN: which frames are received, and in which FIFO. The first that matches decides
use super::frame::{ExtendedId, StandardId};

/// What a filter matches
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FilterType<ID, UNIT> {
    /// The identifiers of a range, both ends included
    Range {
        /// The first
        from: ID,
        /// The last
        to: ID,
    },
    /// The identifiers with the bits of `filter` where `mask` has ones
    BitMask {
        /// The bits
        filter: UNIT,
        /// Those that count
        mask: UNIT,
    },
    /// An identifier
    DedicatedSingle(ID),
    /// Two identifiers
    DedicatedDual(ID, ID),
    /// None
    Disabled,
}
/// What to do with a frame that matches
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Action {
    /// As if the filter was not there
    Disable = 0b000,
    /// To the FIFO 0, which is read first
    StoreInFifo0 = 0b001,
    /// To the FIFO 1
    StoreInFifo1 = 0b010,
    /// Not received
    Reject = 0b011,
}
/// A filter
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Filter<ID, UNIT> {
    /// What it matches
    pub filter: FilterType<ID, UNIT>,
    /// What to do with it
    pub action: Action,
}
/// A filter of standard identifiers
pub type StandardFilter = Filter<StandardId, u16>;
/// A filter of extended identifiers
pub type ExtendedFilter = Filter<ExtendedId, u32>;

macro_rules! filters {
    ($($name:ident $id:ty, $unit:ty;)*) => {$(
        impl $name {
            /// All the frames to the FIFO 0
            pub const fn accept_all_into_fifo0() -> Self {
                Self::all(Action::StoreInFifo0)
            }
            /// All the frames to the FIFO 1
            pub const fn accept_all_into_fifo1() -> Self {
                Self::all(Action::StoreInFifo1)
            }
            /// No frame
            pub const fn reject_all() -> Self {
                Self::all(Action::Reject)
            }
            /// Nothing: as if it was not there
            pub const fn disable() -> Self {
                Self {
                    filter: FilterType::Disabled,
                    action: Action::Disable,
                }
            }
            const fn all(action: Action) -> Self {
                Self {
                    filter: FilterType::BitMask { filter: 0, mask: 0 },
                    action,
                }
            }
            /// The type, the action and both identifiers, as the peripheral wants them
            pub(super) fn parts(&self) -> (u32, u32, u32, u32) {
                let raw = |id: $id| id.as_raw() as u32;
                let (kind, first, second) = match self.filter {
                    FilterType::Range { from, to } => (0b00, raw(from), raw(to)),
                    FilterType::DedicatedSingle(id) => (0b01, raw(id), raw(id)),
                    FilterType::DedicatedDual(first, second) => (0b01, raw(first), raw(second)),
                    FilterType::BitMask { filter, mask } => (0b10, filter as u32, mask as u32),
                    FilterType::Disabled => return (0b00, Action::Disable as u32, 0, 0),
                };
                (kind, self.action as u32, first, second)
            }
        }
        impl Default for $name {
            fn default() -> Self {
                Self::disable()
            }
        }
    )*};
}
filters! {
    StandardFilter StandardId, u16;
    ExtendedFilter ExtendedId, u32;
}
