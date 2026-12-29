//! The memory map of the MMU: 1 MB sections, virtual = physical. What is not listed is not mapped,
//! so that a null or wild pointer is a data abort

use crate::cpu;

#[repr(C, align(16384))]
struct Table([u32; 4096]);

#[unsafe(link_section = ".mmu_table")]
static mut TABLE: Table = Table([0; 4096]);

const SECTION: u32 = 0b10;
/// Full access (AP = 11)
const RW: u32 = 0b11 << 10;
/// Normal memory, write-back and write-allocate
const NORMAL: u32 = SECTION | RW | (1 << 12) | (1 << 3) | (1 << 2);
/// Normal memory without cache: the buffers of the DMA
const UNCACHED: u32 = SECTION | RW | (1 << 12) | (1 << 4);
/// Device memory, never executed
const DEVICE: u32 = SECTION | RW | (1 << 2) | (1 << 4);

/// The DDR of the board: 4 Gbit
pub const DDR_BASE: u32 = 0xC000_0000;
/// Its size
pub const DDR_SIZE: u32 = 0x2000_0000;

/// # Safety
/// The table is written: not while another walk of it can be running
unsafe fn map(start: u32, end: u32, attributes: u32) {
    for section in (start >> 20)..=((end - 1) >> 20) {
        unsafe { (&raw mut TABLE.0[section as usize]).write_volatile((section << 20) | attributes) }
    }
}

/// # Safety
/// At the start-up, with the MMU and the caches off
pub(crate) unsafe fn enable() {
    unsafe {
        map(0x2FF0_0000, 0x3000_0000, NORMAL); // SYSRAM
        map(0x3000_0000, 0x3010_0000, UNCACHED); // SRAM1-3 (see `dma`)
        map(0x4000_0000, 0x6000_0000, DEVICE); // peripherals
        map(0xA000_0000, 0xA010_0000, DEVICE); // GIC
        // The first stage boot loader runs before the DDR does: mapped then, a speculative read of it
        // would hang the bus (see `map_ddr`)
        if enable as *const () as u32 >= DDR_BASE {
            map(DDR_BASE, DDR_BASE + DDR_SIZE, NORMAL);
        }
        cpu::dsb();
        // The Cortex-A7 needs the SMP bit for its caches to work, even alone
        cpu::set_actlr(cpu::actlr() | (1 << 6));
        cpu::set_ttbcr(0);
        // The walks are cacheable, as the table is
        cpu::set_ttbr0(&raw const TABLE as u32 | 0x48);
        cpu::set_dacr(0b01);
        cpu::tlbiall(0);
        cpu::iciallu(0);
        cpu::bpiall(0);
        cpu::dsb();
        cpu::isb();
        // MMU, data cache, branch prediction, instruction cache. No alignment check
        cpu::set_sctlr((cpu::sctlr() & !(1 << 1)) | 1 | (1 << 2) | (1 << 11) | (1 << 12));
        cpu::isb();
    }
}

/// Maps the DDR, once it works
///
/// # Safety
/// The DDR controller must be up
#[cfg(feature = "boot")]
pub unsafe fn map_ddr() {
    unsafe {
        map(DDR_BASE, DDR_BASE + DDR_SIZE, NORMAL);
        cpu::dsb();
        cpu::tlbiall(0);
        cpu::dsb();
        cpu::isb();
    }
}
