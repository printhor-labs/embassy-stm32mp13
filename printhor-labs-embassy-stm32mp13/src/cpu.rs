//! The Cortex-A7 core: its barriers, its interrupt mask, its caches and its generic timer
use core::arch::asm;

macro_rules! cp15 {
    ($(#[$doc:meta])* read $name:ident, $op1:literal, $crn:literal, $crm:literal, $op2:literal) => {
        $(#[$doc])*
        #[inline(always)]
        pub fn $name() -> u32 {
            let value: u32;
            // SAFETY: a read of a system register, without side effects
            unsafe {
                asm!(concat!("mrc p15, ", $op1, ", {}, ", $crn, ", ", $crm, ", ", $op2), out(reg) value,
                    options(nomem, nostack, preserves_flags))
            };
            value
        }
    };
    ($(#[$doc:meta])* write $name:ident, $op1:literal, $crn:literal, $crm:literal, $op2:literal) => {
        $(#[$doc])*
        ///
        /// # Safety
        /// It changes how the core runs (memory map, caches, exceptions)
        #[inline(always)]
        pub unsafe fn $name(value: u32) {
            // SAFETY: as documented
            unsafe {
                asm!(concat!("mcr p15, ", $op1, ", {}, ", $crn, ", ", $crm, ", ", $op2), in(reg) value,
                    options(nostack, preserves_flags))
            }
        }
    };
}

cp15!(
    /// The control register
    read sctlr, "0", "c1", "c0", "0");
cp15!(
    /// Sets the control register
    write set_sctlr, "0", "c1", "c0", "0");
cp15!(
    /// The auxiliary control register
    read actlr, "0", "c1", "c0", "1");
cp15!(
    /// Sets the auxiliary control register
    write set_actlr, "0", "c1", "c0", "1");
cp15!(
    /// Sets the translation table
    write set_ttbr0, "0", "c2", "c0", "0");
cp15!(
    /// Sets how the translation table is used
    write set_ttbcr, "0", "c2", "c0", "2");
cp15!(
    /// Sets the access to the domains
    write set_dacr, "0", "c3", "c0", "0");
cp15!(
    /// Invalidates the TLB
    write tlbiall, "0", "c8", "c7", "0");
cp15!(
    /// Invalidates the instruction cache
    write iciallu, "0", "c7", "c5", "0");
cp15!(
    /// Invalidates the branch predictor
    write bpiall, "0", "c7", "c5", "6");
cp15!(
    /// The address that caused the last data abort
    read dfar, "0", "c6", "c0", "0");
cp15!(
    /// The cause of the last data abort
    read dfsr, "0", "c5", "c0", "0");
cp15!(
    /// The address that caused the last prefetch abort
    read ifar, "0", "c6", "c0", "2");
cp15!(
    /// The cause of the last prefetch abort
    read ifsr, "0", "c5", "c0", "1");
cp15!(
    /// The cycle counter of the PMU, at the core clock (see [enable_cycle_counter])
    read cycle_count, "0", "c9", "c13", "0");
cp15!(
    /// Records the frequency of the generic timer
    write set_cntfrq, "0", "c14", "c0", "0");
cp15!(
    /// The frequency of the generic timer, as the start-up recorded it
    read cntfrq, "0", "c14", "c0", "0");
cp15!(
    /// Sets the control of the physical timer
    write set_cntp_ctl, "0", "c14", "c2", "1");
cp15!(
    /// The control of the physical timer
    read cntp_ctl, "0", "c14", "c2", "1");
cp15!(
    /// Sets the control of the PMU
    write set_pmcr, "0", "c9", "c12", "0");
cp15!(
    /// Enables counters of the PMU
    write set_pmcntenset, "0", "c9", "c12", "1");

/// Waits for every access to memory to end
#[inline(always)]
pub fn dsb() {
    // SAFETY: barriers have no effect on the program state
    unsafe { asm!("dsb sy", options(nostack, preserves_flags)) }
}
/// Orders the accesses to memory
#[inline(always)]
pub fn dmb() {
    // SAFETY: as in `dsb`
    unsafe { asm!("dmb sy", options(nostack, preserves_flags)) }
}
/// What follows is fetched again
#[inline(always)]
pub fn isb() {
    // SAFETY: as in `dsb`
    unsafe { asm!("isb sy", options(nostack, preserves_flags)) }
}
/// Sleeps until an event
#[inline(always)]
pub fn wfe() {
    // SAFETY: a hint
    unsafe { asm!("wfe", options(nomem, nostack, preserves_flags)) }
}
/// Sleeps until an interrupt
#[inline(always)]
pub fn wfi() {
    // SAFETY: a hint
    unsafe { asm!("wfi", options(nomem, nostack, preserves_flags)) }
}

/// Whether the interrupts (IRQ) are unmasked
#[inline(always)]
pub fn interrupts_enabled() -> bool {
    let cpsr: u32;
    // SAFETY: a read of the status register
    unsafe { asm!("mrs {}, cpsr", out(reg) cpsr, options(nomem, nostack, preserves_flags)) };
    cpsr & (1 << 7) == 0
}
/// Masks the interrupts
#[inline(always)]
pub fn disable_interrupts() {
    // SAFETY: masking interrupts breaks no invariant. No `nomem`: a compiler barrier
    unsafe { asm!("cpsid i", options(nostack, preserves_flags)) }
}
/// # Safety
/// Not within a critical section
#[inline(always)]
pub unsafe fn enable_interrupts() {
    unsafe { asm!("cpsie i", options(nostack, preserves_flags)) }
}

/// The count of the generic timer (the system counter STGEN)
#[inline(always)]
pub fn counter() -> u64 {
    let (lo, hi): (u32, u32);
    // SAFETY: a read of the counter. The ISB keeps it from being read ahead of time
    unsafe { asm!("isb", "mrrc p15, 0, {}, {}, c14", out(reg) lo, out(reg) hi, options(nostack, preserves_flags)) };
    ((hi as u64) << 32) | lo as u64
}

/// Sets the compare value of the physical timer
#[inline(always)]
pub fn set_cntp_cval(value: u64) {
    // SAFETY: only the time driver uses this timer
    unsafe {
        asm!("mcrr p15, 2, {}, {}, c14", in(reg) value as u32, in(reg) (value >> 32) as u32,
            options(nostack, preserves_flags))
    }
}

/// Starts the cycle counter of the PMU ([cycle_count])
pub fn enable_cycle_counter() {
    // SAFETY: the PMU only counts
    unsafe {
        set_pmcr(0b101); // enable, reset the cycle counter
        set_pmcntenset(1 << 31);
    }
}

/// Busy waits, for the start-up: before the executor runs
pub fn delay_us(us: u32) {
    let ticks = (cntfrq() as u64 * us as u64).div_ceil(1_000_000);
    let start = counter();
    while counter().wrapping_sub(start) < ticks {}
}

const CACHE_LINE: usize = 64;

/// Cleans (writes back) the data cache lines of a range: before a DMA reads it, or before running
/// code just written there
pub fn clean_dcache(address: usize, len: usize) {
    for line in (address & !(CACHE_LINE - 1)..address + len).step_by(CACHE_LINE) {
        // SAFETY: DCCMVAC: writes the line back, the memory seen by the program does not change
        unsafe { asm!("mcr p15, 0, {}, c7, c10, 1", in(reg) line, options(nostack, preserves_flags)) }
    }
    dsb();
}

/// Cleans and invalidates the data cache lines of a range: the next read comes from the memory
pub fn clean_invalidate_dcache(address: usize, len: usize) {
    for line in (address & !(CACHE_LINE - 1)..address + len).step_by(CACHE_LINE) {
        // SAFETY: DCCIMVAC: as in `clean_dcache`
        unsafe { asm!("mcr p15, 0, {}, c7, c14, 1", in(reg) line, options(nostack, preserves_flags)) }
    }
    dsb();
}

core::arch::global_asm!(
    r#"
    .section .text._dcache_clean_invalidate_all, "ax"
    .arm
    .global _dcache_clean_invalidate_all
    .type _dcache_clean_invalidate_all, %function
    @ Cleans and invalidates every data cache level up to the point of coherency, by set and way
    @ (ARM ARM B2.2.6). Uses no stack: r0-r11
_dcache_clean_invalidate_all:
    dmb
    mrc     p15, 1, r0, c0, c0, 1       @ CLIDR
    ands    r3, r0, #0x7000000
    mov     r3, r3, lsr #23             @ twice the level of coherency
    beq     5f
    mov     r10, #0
1:  add     r2, r10, r10, lsr #1        @ three times the level
    mov     r1, r0, lsr r2
    and     r1, r1, #7                  @ cache type of this level
    cmp     r1, #2
    blt     4f                          @ no data cache here
    mcr     p15, 2, r10, c0, c0, 0      @ CSSELR
    isb
    mrc     p15, 1, r1, c0, c0, 0       @ CCSIDR
    and     r2, r1, #7
    add     r2, r2, #4                  @ log2 of the line size
    movw    r4, #0x3ff
    ands    r4, r4, r1, lsr #3          @ ways - 1
    clz     r5, r4                      @ position of the way
    movw    r7, #0x7fff
    ands    r7, r7, r1, lsr #13         @ sets - 1
2:  mov     r9, r4
3:  orr     r11, r10, r9, lsl r5
    orr     r11, r11, r7, lsl r2
    mcr     p15, 0, r11, c7, c14, 2     @ DCCISW
    subs    r9, r9, #1
    bge     3b
    subs    r7, r7, #1
    bge     2b
4:  add     r10, r10, #2
    cmp     r3, r10
    bgt     1b
5:  mov     r10, #0
    mcr     p15, 2, r10, c0, c0, 0
    dsb
    isb
    bx      lr
    .size _dcache_clean_invalidate_all, . - _dcache_clean_invalidate_all

    .section .text._leave_to, "ax"
    .global _leave_to
    .type _leave_to, %function
    @ _leave_to(entry): hands the core over to another image, as the boot ROM does: interrupts
    @ masked, caches written back and off, MMU off
_leave_to:
    cpsid   aif
    mov     r12, r0
    mrc     p15, 0, r0, c1, c0, 0
    bic     r0, r0, #(1 << 2)           @ data cache off first: nothing gets dirty from here
    mcr     p15, 0, r0, c1, c0, 0
    isb
    bl      _dcache_clean_invalidate_all
    mrc     p15, 0, r0, c1, c0, 0
    bic     r0, r0, #(1 << 0)           @ MMU
    bic     r0, r0, #(1 << 12)          @ instruction cache
    bic     r0, r0, #(1 << 11)          @ branch prediction
    mcr     p15, 0, r0, c1, c0, 0
    isb
    mov     r0, #0
    mcr     p15, 0, r0, c8, c7, 0       @ TLBIALL
    mcr     p15, 0, r0, c7, c5, 0       @ ICIALLU
    mcr     p15, 0, r0, c7, c5, 6       @ BPIALL
    dsb
    isb
    bx      r12
    .size _leave_to, . - _leave_to
"#
);

unsafe extern "C" {
    fn _leave_to(entry: u32) -> !;
}

/// Runs the image loaded at `entry` (its first byte, ARM code), as the boot ROM would
///
/// # Safety
/// There must be an image there, and nothing of this one can be needed any more (DMA stopped)
pub unsafe fn jump_to_image(entry: u32) -> ! {
    unsafe { _leave_to(entry) }
}

struct SingleCoreCriticalSection;
critical_section::set_impl!(SingleCoreCriticalSection);

// SAFETY: a single core: without interrupts nothing else runs
unsafe impl critical_section::Impl for SingleCoreCriticalSection {
    unsafe fn acquire() -> critical_section::RawRestoreState {
        let enabled = interrupts_enabled();
        disable_interrupts();
        enabled
    }
    unsafe fn release(enabled: critical_section::RawRestoreState) {
        if enabled {
            unsafe { enable_interrupts() }
        }
    }
}
