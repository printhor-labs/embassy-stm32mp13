//! Start-up: from the state the boot ROM (or the first stage boot loader) leaves the core in, to
//! `main`, with the MMU, the caches, the FPU and the interrupt controller ready

core::arch::global_asm!(
    r#"
    .section .text._start, "ax"
    .arm
    .fpu neon-vfpv4
    .global _start
    .type _start, %function
_start:
    cpsid   aif
    @ The boot context of the ROM (r0; 0: none, an application). Its first half word, the interface it
    @ booted from, is read now: the memory it is in is not reserved
    movs    r8, r0
    ldrhne  r8, [r8]
    @ MMU, caches, branch prediction and high vectors off, whatever ran before
    mrc     p15, 0, r0, c1, c0, 0
    bic     r0, r0, #(1 << 0)
    bic     r0, r0, #(1 << 2)
    bic     r0, r0, #(1 << 11)
    bic     r0, r0, #(1 << 12)
    bic     r0, r0, #(1 << 13)
    mcr     p15, 0, r0, c1, c0, 0
    isb
    mov     r0, #0
    mcr     p15, 0, r0, c8, c7, 0       @ TLBIALL
    mcr     p15, 0, r0, c7, c5, 0       @ ICIALLU
    mcr     p15, 0, r0, c7, c5, 6       @ BPIALL
    dsb
    isb
    @ Stale lines of whatever ran before must not cover what is written with the cache off
    mov     r12, r8
    bl      _dcache_clean_invalidate_all
    mov     r8, r12

    ldr     r0, =_vectors
    mcr     p15, 0, r0, c12, c0, 0      @ VBAR

    @ A stack for the exceptions that never return, and the one of the program (SYS mode)
    ldr     r0, =_exception_stack_start
    cps     #0x17                       @ abort
    mov     sp, r0
    cps     #0x1b                       @ undefined
    mov     sp, r0
    cps     #0x11                       @ FIQ
    mov     sp, r0
    cps     #0x12                       @ IRQ
    mov     sp, r0
    cps     #0x13                       @ supervisor
    mov     sp, r0
    cps     #0x1f
    ldr     sp, =_stack_start

    @ FPU and NEON
    mrc     p15, 0, r0, c1, c0, 2
    orr     r0, r0, #(0xf << 20)
    mcr     p15, 0, r0, c1, c0, 2
    isb
    mov     r0, #(1 << 30)
    vmsr    fpexc, r0

    ldr     r0, =__sbss
    ldr     r1, =__ebss
    mov     r2, #0
1:  cmp     r0, r1
    strlo   r2, [r0], #4
    blo     1b

    mov     r0, r8
    bl      _mp13_start
    b       main
    .ltorg
    .size _start, . - _start

    .section .text._vectors, "ax"
    .align 5
    .global _vectors
_vectors:
    b       _start
    b       _undefined_entry
    b       _svc_entry
    b       _prefetch_entry
    b       _data_entry
    nop
    b       _irq_entry
    b       _fiq_entry

_undefined_entry:
    mov     r0, #0
    b       2f
_svc_entry:
    mov     r0, #1
    b       2f
_prefetch_entry:
    mov     r0, #2
    b       2f
_data_entry:
    mov     r0, #3
    b       2f
_fiq_entry:
    mov     r0, #4
2:  mov     r1, lr
    bl      _mp13_fault
    b       .

    @ The interrupts run on the stack of the program, in SYS mode, so that they nest: the context
    @ (with the FPU, whose registers the handlers may use) is there before they are unmasked
_irq_entry:
    sub     lr, lr, #4
    srsdb   sp!, #0x1f
    cps     #0x1f
    push    {{r0-r3, r12, lr}}
    and     r1, sp, #4                  @ 8-byte alignment of the stack
    sub     sp, sp, r1
    vmrs    r0, fpscr
    push    {{r0, r1}}
    vpush   {{d0-d7}}
    vpush   {{d16-d31}}
    bl      _mp13_irq
    vpop    {{d16-d31}}
    vpop    {{d0-d7}}
    pop     {{r0, r1}}
    vmsr    fpscr, r0
    add     sp, sp, r1
    pop     {{r0-r3, r12, lr}}
    clrex
    rfeia   sp!
"#
);

static BOOT_INTERFACE: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// The interface the boot ROM booted from, as in its boot context (1: SD, 2: eMMC, 5: UART, 6: USB).
/// Only for the image the ROM loads, the first stage boot loader: 0 in the applications
pub fn boot_interface() -> u32 {
    BOOT_INTERFACE.load(core::sync::atomic::Ordering::Relaxed)
}

unsafe extern "C" {
    static mut __ssram: u32;
    static mut __esram: u32;
}

#[unsafe(no_mangle)]
extern "C" fn _mp13_start(boot_interface: u32) {
    // SAFETY: once, at the start-up, with the interrupts masked
    unsafe {
        crate::mmu::enable();
        // The buffers of the DMA, zeroed as the .bss
        let (start, end) = (&raw mut __ssram, &raw mut __esram);
        for i in 0..(end as usize - start as usize) / 4 {
            start.add(i).write_volatile(0);
        }
        BOOT_INTERFACE.store(boot_interface, core::sync::atomic::Ordering::Relaxed);
        crate::gic::init();
        crate::cpu::enable_cycle_counter();
        crate::cpu::enable_interrupts();
    }
}

/// An exception the program cannot go on from
#[derive(Clone, Copy, Debug)]
#[repr(C)]
pub struct Fault {
    /// [FAULT_MAGIC] when there is one
    pub magic: u32,
    /// 0 undefined instruction, 1 supervisor call, 2 prefetch abort, 3 data abort, 4 FIQ, 5 panic
    pub kind: u32,
    /// The link register of the exception (near the instruction)
    pub lr: u32,
    /// The status of the fault
    pub status: u32,
    /// Its address
    pub address: u32,
}

/// Marks a recorded [Fault]
pub const FAULT_MAGIC: u32 = 0xFA17_0135;

/// Where the faults are recorded: backup registers of the TAMP, which outlive the system reset, unless
/// the board cuts VDD with it: the boot loader tells the PMIC of the ODYSSEY-STM32MP135D not to. The
/// next boot reports them ([take_fault]). 20 to 24: secure, not used by the boot ROM (it takes from
/// 48 on for its boot counters, and 1 to 4 the wake-up branch of ST's boot loaders)
const FAULT_REGS: u32 = crate::map::TAMP + 0x100 + 20 * 4;

pub(crate) fn record_fault(fault: Fault) {
    crate::rcc::enable_backup_domain();
    for (i, word) in [fault.magic, fault.kind, fault.lr, fault.status, fault.address]
        .into_iter()
        .enumerate()
    {
        crate::reg::Reg(FAULT_REGS + 4 * i as u32).write(word);
    }
    crate::cpu::dsb();
}

/// The fault that ended the previous run, if any (reported once)
pub fn take_fault() -> Option<Fault> {
    crate::rcc::enable_backup_domain();
    let word = |i: u32| crate::reg::Reg(FAULT_REGS + 4 * i).read();
    let fault = Fault {
        magic: word(0),
        kind: word(1),
        lr: word(2),
        status: word(3),
        address: word(4),
    };
    if fault.magic == FAULT_MAGIC {
        crate::reg::Reg(FAULT_REGS).write(0);
        Some(fault)
    } else {
        None
    }
}

unsafe extern "Rust" {
    /// Called on a [Fault], before the reset: a board turns its outputs off here (heaters, motors).
    /// Nothing by default (link.x)
    safe fn _mp13_on_fault();
}

#[unsafe(no_mangle)]
extern "Rust" fn _mp13_default_on_fault() {}

#[unsafe(no_mangle)]
extern "C" fn _mp13_fault(kind: u32, lr: u32) -> ! {
    use crate::cpu;
    let (status, address) = match kind {
        2 => (cpu::ifsr(), cpu::ifar()),
        3 => (cpu::dfsr(), cpu::dfar()),
        _ => (0, 0),
    };
    _mp13_on_fault();
    record_fault(Fault {
        magic: FAULT_MAGIC,
        kind,
        lr,
        status,
        address,
    });
    crate::rcc::system_reset()
}

/// For the panic handler of a program: records it (its line is in `lr`, the start of its file name, reversed...
/// `status`) and resets
pub fn panic_reset(info: &core::panic::PanicInfo) -> ! {
    crate::cpu::disable_interrupts();
    _mp13_on_fault();
    let (line, file) = info.location().map_or((0, 0), |l| {
        (
            l.line(),
            l.file()
                .bytes()
                .rev()
                .take(4)
                .fold(0, |hash, byte| hash << 8 | byte as u32),
        )
    });
    record_fault(Fault {
        magic: FAULT_MAGIC,
        kind: 5,
        lr: line,
        status: file,
        address: 0,
    });
    crate::rcc::system_reset()
}
