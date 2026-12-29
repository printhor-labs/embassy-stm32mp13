//! Memory mapped registers: the address and the volatile accesses, nothing else. The bit positions
//! are those of ST's device header (`stm32mp135dxx_ca7.h`)

/// A 32-bit register
#[derive(Clone, Copy)]
pub struct Reg(pub u32);

impl Reg {
    #[inline(always)]
    pub fn read(self) -> u32 {
        // SAFETY: the address is a register of the MCU (only this crate builds them)
        unsafe { core::ptr::read_volatile(self.0 as *const u32) }
    }
    #[inline(always)]
    pub fn write(self, value: u32) {
        // SAFETY: as in `read`
        unsafe { core::ptr::write_volatile(self.0 as *mut u32, value) }
    }
    /// Read, clear the bits of `clear`, set those of `set`, write
    #[inline(always)]
    pub fn modify(self, clear: u32, set: u32) {
        self.write((self.read() & !clear) | set)
    }
    #[inline(always)]
    pub fn set(self, bits: u32) {
        self.modify(0, bits)
    }
    #[inline(always)]
    pub fn clear(self, bits: u32) {
        self.modify(bits, 0)
    }
    /// Whether every bit of `bits` is set
    #[inline(always)]
    pub fn all(self, bits: u32) -> bool {
        self.read() & bits == bits
    }
    /// Whether some bit of `bits` is set
    #[inline(always)]
    pub fn any(self, bits: u32) -> bool {
        self.read() & bits != 0
    }
}
