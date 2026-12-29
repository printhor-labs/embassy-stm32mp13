//! DMA1 and DMA2: 16 streams, each with any request of the DMAMUX1.
//!
//! Two things are peculiar to this MCU:
//! - **The caches are not coherent with the DMA.** Its buffers are in the SRAM1-3 (32 KB, next to
//!   the DMA), which the MMU maps without cache: [dma_buffer!](crate::dma_buffer) gives them. Nothing
//!   to clean or to invalidate, and no other variable shares a line with a buffer. That memory takes
//!   no atomics (the exclusive accesses need the cache).
//! - **TrustZone.** The core runs in the secure world and these DMAs are not in it: what they touch is
//!   opened to the other world first (by the drivers, and [open_pins]). The DDR is not: only the SRAM.
use core::future::Future;
use core::marker::PhantomData;
use core::pin::Pin;
use core::sync::atomic::{AtomicU32, AtomicU64, Ordering, compiler_fence};
use core::task::{Context, Poll};

use embassy_hal_internal::{Peri, PeripheralType, impl_peripheral};
use embassy_sync::waitqueue::AtomicWaker;

use crate::interrupt::typelevel;
use crate::map::{AHB2, ETZPC, GPIO};
use crate::reg::Reg;
use crate::{cpu, peripherals, rcc};

const CR: u32 = 0x00;
const NDTR: u32 = 0x04;
const PAR: u32 = 0x08;
const M0AR: u32 = 0x0C;
const FCR: u32 = 0x14;

const EN: u32 = 1 << 0;
/// Transfer error, half transfer and transfer complete interrupts
const TEIE: u32 = 1 << 2;
const HTIE: u32 = 1 << 3;
const TCIE: u32 = 1 << 4;
const CIRC: u32 = 1 << 8;

/// The flags of a stream, once shifted (bit 4: the half of the transfer)
const TEIF: u32 = 1 << 3;
const TCIF: u32 = 1 << 5;
const FLAGS: u32 = 0b11_1101;

const STREAMS: usize = 16;

struct ChannelState {
    waker: AtomicWaker,
    /// The times a circular transfer has wrapped
    laps: AtomicU32,
    /// Transfer errors since the start of the transfer
    errors: AtomicU32,
    /// The words read of a circular reception since its start
    read: AtomicU64,
}
static STATES: [ChannelState; STREAMS] = [const {
    ChannelState {
        waker: AtomicWaker::new(),
        laps: AtomicU32::new(0),
        errors: AtomicU32::new(0),
        read: AtomicU64::new(0),
    }
}; STREAMS];

//#region "Channels"

pub(crate) trait SealedChannel {
    /// 0 to 7: DMA1, 8 to 15: DMA2. Also its channel of the DMAMUX1
    fn id(&self) -> u8;
}
/// A stream of a DMA
#[allow(private_bounds)]
pub trait Channel: SealedChannel + PeripheralType + Into<AnyChannel> + 'static {}

/// A stream with its interrupt
pub trait ChannelInstance: Channel {
    /// Its interrupt
    type Interrupt: typelevel::Interrupt;
    #[doc(hidden)]
    const ID: u8;
}

/// Any stream
pub struct AnyChannel {
    id: u8,
}
impl_peripheral!(AnyChannel);
impl SealedChannel for AnyChannel {
    #[inline(always)]
    fn id(&self) -> u8 {
        self.id
    }
}
impl Channel for AnyChannel {}

macro_rules! channels {
    ($($name:ident $irq:ident $id:literal;)*) => {$(
        impl SealedChannel for peripherals::$name {
            fn id(&self) -> u8 {
                $id
            }
        }
        impl Channel for peripherals::$name {}
        impl ChannelInstance for peripherals::$name {
            type Interrupt = typelevel::$irq;
            const ID: u8 = $id;
        }
        impl From<peripherals::$name> for AnyChannel {
            fn from(_: peripherals::$name) -> Self {
                Self { id: $id }
            }
        }
    )*};
}
channels! {
    DMA1_CH0 DMA1_STREAM0 0;
    DMA1_CH1 DMA1_STREAM1 1;
    DMA1_CH2 DMA1_STREAM2 2;
    DMA1_CH3 DMA1_STREAM3 3;
    DMA1_CH4 DMA1_STREAM4 4;
    DMA1_CH5 DMA1_STREAM5 5;
    DMA1_CH6 DMA1_STREAM6 6;
    DMA1_CH7 DMA1_STREAM7 7;
    DMA2_CH0 DMA2_STREAM0 8;
    DMA2_CH1 DMA2_STREAM1 9;
    DMA2_CH2 DMA2_STREAM2 10;
    DMA2_CH3 DMA2_STREAM3 11;
    DMA2_CH4 DMA2_STREAM4 12;
    DMA2_CH5 DMA2_STREAM5 13;
    DMA2_CH6 DMA2_STREAM6 14;
    DMA2_CH7 DMA2_STREAM7 15;
}

#[inline(always)]
fn controller(id: u8) -> u32 {
    AHB2 + 0x1000 * (id / 8) as u32
}
#[inline(always)]
fn stream(id: u8, offset: u32) -> Reg {
    Reg(controller(id) + 0x10 + 0x18 * (id % 8) as u32 + offset)
}
/// The offset (0 low, 4 high) and the shift of the flags of a stream
#[inline(always)]
fn flags_at(id: u8) -> (u32, u32) {
    let n = (id % 8) as u32;
    (4 * (n / 4), [0, 6, 16, 22][(n % 4) as usize])
}
#[inline(always)]
fn flags(id: u8) -> u32 {
    let (offset, shift) = flags_at(id);
    Reg(controller(id) + offset).read() >> shift & FLAGS
}
#[inline(always)]
fn clear_flags(id: u8, flags: u32) {
    let (offset, shift) = flags_at(id);
    Reg(controller(id) + 0x08 + offset).write(flags << shift);
}

/// The handler of the interrupt of a stream
pub struct InterruptHandler<T: ChannelInstance>(PhantomData<T>);
impl<T: ChannelInstance> typelevel::Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        let state = &STATES[T::ID as usize];
        let found = flags(T::ID);
        clear_flags(T::ID, found);
        if found & TEIF != 0 {
            state.errors.fetch_add(1, Ordering::Relaxed);
        }
        if found & TCIF != 0 {
            state.laps.fetch_add(1, Ordering::Release);
        }
        state.waker.wake();
    }
}

//#endregion

//#region "Memory"

/// The uncached memory of the DMA (link.x: `.sram`)
const SRAM: core::ops::Range<usize> = 0x3000_0000..0x3000_8000;

/// A buffer the DMA reaches: `N` words, zero at the start, aligned to 8 bytes
/// (the DMA of the SDMMC drops the low bits of the address). From [dma_buffer!](crate::dma_buffer)
#[repr(C, align(8))]
pub struct Buffer<W: Word, const N: usize>(core::cell::UnsafeCell<[W; N]>);
// SAFETY: only `take` gives access to it, once
unsafe impl<W: Word, const N: usize> Sync for Buffer<W, N> {}
impl<W: Word, const N: usize> Buffer<W, N> {
    #[doc(hidden)]
    #[allow(clippy::new_without_default)]
    pub const fn new() -> Self {
        // SAFETY: a word is an integer
        Self(core::cell::UnsafeCell::new(unsafe { core::mem::zeroed() }))
    }
    #[doc(hidden)]
    #[allow(clippy::mut_from_ref)]
    pub fn take(&'static self, taken: &core::sync::atomic::AtomicBool) -> &'static mut [W; N] {
        if taken.swap(true, Ordering::AcqRel) {
            // UNAVOIDABLE-PANIC: a static buffer given twice (its `dma_buffer!` run again): a mistake of
            // the program, as embassy's `StaticCell`
            panic!("DMA buffer taken twice");
        }
        // SAFETY: once
        unsafe { &mut *self.0.get() }
    }
}

/// A static buffer for the DMA, in its uncached memory: `dma_buffer!(u8, 512)` is a
/// `&'static mut [u8; 512]` of zeros. Each occurrence can run once
#[macro_export]
macro_rules! dma_buffer {
    ($word:ty, $len:expr) => {{
        #[unsafe(link_section = ".sram")]
        static BUFFER: $crate::dma::Buffer<$word, { $len }> = $crate::dma::Buffer::new();
        static TAKEN: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
        BUFFER.take(&TAKEN)
    }};
}

/// Whether the DMA reaches a buffer
pub fn is_reachable<W>(buffer: &[W]) -> bool {
    let range = buffer.as_ptr_range();
    range.start as usize >= SRAM.start && range.end as usize <= SRAM.end
}

//#endregion

//#region "TrustZone"

/// Opens a peripheral to the DMA, by its number in the ETZPC
pub(crate) fn open_peripheral(number: u32) {
    rcc::enable(rcc::APB5, 1 << 13); // TZPC
    critical_section::with(|_| Reg(ETZPC + 0x10 + 4 * (number / 16)).set(0b11 << (2 * (number % 16))));
}

/// Opens the SRAM1-3 to the masters out of the secure world
pub(crate) fn open_memory() {
    (60..=62).for_each(open_peripheral);
}

/// Opens pins to the DMA (`port`: 0 is A): it writes their `BSRR`. They still work as before
pub fn open_pins(port: u8, pins: u16) {
    critical_section::with(|_| {
        rcc::enable(rcc::S_AHB4, 1 << port);
        rcc::enable(rcc::NS_AHB4, 1 << port);
        Reg(GPIO + 0x1000 * port as u32 + 0x30).clear(pins as u32);
    });
}

//#endregion

//#region "Transfers"

/// A request of the DMAMUX1 (RM0475, `DMA_REQUEST_...` of ST's HAL)
pub type Request = u8;

trait SealedWord {
    /// Of `PSIZE` and `MSIZE`
    const SIZE: u32;
}
/// What a stream moves at a time
#[allow(private_bounds)]
pub trait Word: SealedWord + Copy + 'static {}
macro_rules! words {
    ($($word:ty: $size:literal),*) => {$(
        impl SealedWord for $word {
            const SIZE: u32 = $size;
        }
        impl Word for $word {}
    )*};
}
words!(u8: 0, u16: 1, u32: 2);

/// Which stream of a DMA goes first
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Priority {
    /// The last
    Low = 0,
    /// Medium
    Medium = 1,
    /// High
    High = 2,
    /// The first
    VeryHigh = 3,
}

/// Why a transfer failed
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error {
    /// The buffer is not in the memory of the DMA, or has no words, or more than 65535
    Buffer,
    /// The bus refused an access
    Bus,
}
impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Buffer => "not a buffer of the DMA",
            Self::Bus => "bus error of the DMA",
        })
    }
}
impl core::error::Error for Error {}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Direction {
    PeripheralToMemory = 0,
    MemoryToPeripheral = 1,
}

/// Stops a stream: the word in flight ends first
fn stop(id: u8) {
    let cr = stream(id, CR);
    cr.clear(EN);
    let start = cpu::counter();
    while cr.any(EN) && cpu::counter() - start < (rcc::HSE_HZ / 1000) as u64 {}
}

/// Sets a stream up, stopped
fn configure<W: Word>(
    id: u8,
    request: Request,
    direction: Direction,
    peripheral: u32,
    options: u32,
    priority: Priority,
) {
    critical_section::with(|_| rcc::enable(rcc::AHB2, 1 << 0 | 1 << 1 | 1 << 2)); // DMA1, DMA2, DMAMUX1
    open_memory();
    stop(id);
    clear_flags(id, FLAGS);
    Reg(AHB2 + 0x2000 + 4 * id as u32).write(request as u32);
    stream(id, PAR).write(peripheral);
    stream(id, FCR).write(0); // direct: a word per request
    let state = &STATES[id as usize];
    state.laps.store(0, Ordering::Relaxed);
    state.errors.store(0, Ordering::Relaxed);
    state.read.store(0, Ordering::Relaxed);
    stream(id, CR).write(
        TEIE | (direction as u32) << 6 | 1 << 10 | W::SIZE << 11 | W::SIZE << 13 | (priority as u32) << 16 | options,
    );
}

/// Starts a stream already set up. What the program wrote to the buffer is there first
#[inline(always)]
fn go(id: u8, memory: u32, words: u16) {
    stream(id, M0AR).write(memory);
    stream(id, NDTR).write(words as u32);
    compiler_fence(Ordering::SeqCst);
    cpu::dsb();
    stream(id, CR).set(EN);
}

/// A transfer between a peripheral and a buffer: a future, ready when it ends. Dropped, it stops
#[must_use = "a transfer stops when it is dropped"]
pub struct Transfer<'a> {
    channel: Peri<'a, AnyChannel>,
}
impl<'a> Transfer<'a> {
    /// From the register at `peripheral` to `buffer`
    ///
    /// # Safety
    /// The interrupt of the channel is bound to its [InterruptHandler] and enabled, and `peripheral` is
    /// a register of the peripheral of `request`, open to the DMA
    pub unsafe fn new_read<W: Word>(
        channel: Peri<'a, impl Channel>,
        request: Request,
        peripheral: u32,
        buffer: &'a mut [W],
    ) -> Result<Self, Error> {
        Self::start(
            channel.into(),
            request,
            Direction::PeripheralToMemory,
            peripheral,
            buffer,
        )
    }
    /// From `buffer` to the register at `peripheral`
    ///
    /// # Safety
    /// As [Self::new_read]
    pub unsafe fn new_write<W: Word>(
        channel: Peri<'a, impl Channel>,
        request: Request,
        buffer: &'a [W],
        peripheral: u32,
    ) -> Result<Self, Error> {
        Self::start(
            channel.into(),
            request,
            Direction::MemoryToPeripheral,
            peripheral,
            buffer,
        )
    }

    fn start<W: Word>(
        channel: Peri<'a, AnyChannel>,
        request: Request,
        direction: Direction,
        peripheral: u32,
        buffer: &[W],
    ) -> Result<Self, Error> {
        let Ok(words @ 1..) = u16::try_from(buffer.len()) else {
            return Err(Error::Buffer);
        };
        if !is_reachable(buffer) {
            return Err(Error::Buffer);
        }
        configure::<W>(channel.id, request, direction, peripheral, TCIE, Priority::Medium);
        go(channel.id, buffer.as_ptr() as u32, words);
        Ok(Self { channel })
    }

    /// The words still to move
    pub fn remaining(&self) -> u16 {
        stream(self.channel.id, NDTR).read() as u16
    }
    fn result(&self) -> Option<Result<(), Error>> {
        let id = self.channel.id;
        if STATES[id as usize].errors.load(Ordering::Relaxed) != 0 || flags(id) & TEIF != 0 {
            return Some(Err(Error::Bus));
        }
        (!stream(id, CR).any(EN)).then_some(Ok(()))
    }
    /// Waits for its end without the executor
    pub fn blocking_wait(self) -> Result<(), Error> {
        loop {
            if let Some(result) = self.result() {
                return result;
            }
        }
    }
}
impl Unpin for Transfer<'_> {}
impl Future for Transfer<'_> {
    type Output = Result<(), Error>;
    fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Self::Output> {
        STATES[self.channel.id as usize].waker.register(cx.waker());
        self.result().map_or(Poll::Pending, Poll::Ready)
    }
}
impl Drop for Transfer<'_> {
    fn drop(&mut self) {
        stop(self.channel.id);
        cpu::dsb();
    }
}

/// The words that a circular stream has moved since its start, with a buffer of `len`
fn moved(id: u8, len: u32) -> u64 {
    critical_section::with(|_| {
        let laps = STATES[id as usize].laps.load(Ordering::Acquire);
        let position = || match len.saturating_sub(stream(id, NDTR).read()) {
            position if position == len => 0,
            position => position,
        };
        let before = position();
        // A lap whose interrupt has not run yet
        let pending = flags(id) & TCIF != 0;
        let after = position();
        // The buffer wrapped between both readings, or before the first one
        let laps = laps as u64 + (after < before || pending) as u64;
        laps * len as u64 + after as u64
    })
}
/// Starts a circular stream again, from the first word of its buffer
fn restart<W: Word>(id: u8, buffer: &[W]) {
    critical_section::with(|_| {
        stop(id);
        clear_flags(id, FLAGS);
        STATES[id as usize].laps.store(0, Ordering::Relaxed);
        STATES[id as usize].read.store(0, Ordering::Relaxed);
        go(id, buffer.as_ptr() as u32, buffer.len() as u16);
    })
}

/// What a peripheral receives, for ever, in a circular buffer
pub struct RingReceiver<'d, W: Word = u8> {
    channel: Peri<'d, AnyChannel>,
    buffer: &'d mut [W],
    /// Not [borrowed](Self::reborrow): it stops when it is dropped
    owned: bool,
}
/// More was received than the buffer holds
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Overrun;

impl<'d, W: Word> RingReceiver<'d, W> {
    /// Starts. The length of the buffer: up to 65535 words
    ///
    /// # Safety
    /// As [Transfer::new_read]
    pub unsafe fn new(
        channel: Peri<'d, impl Channel>,
        request: Request,
        peripheral: u32,
        buffer: &'d mut [W],
    ) -> Result<Self, Error> {
        let channel: Peri<'d, AnyChannel> = channel.into();
        let Ok(words @ 1..) = u16::try_from(buffer.len()) else {
            return Err(Error::Buffer);
        };
        if !is_reachable(buffer) {
            return Err(Error::Buffer);
        }
        configure::<W>(
            channel.id,
            request,
            Direction::PeripheralToMemory,
            peripheral,
            CIRC | TCIE | HTIE,
            Priority::High,
        );
        go(channel.id, buffer.as_ptr() as u32, words);
        Ok(Self {
            channel,
            buffer,
            owned: true,
        })
    }

    /// The same reception, for a while
    pub fn reborrow(&mut self) -> RingReceiver<'_, W> {
        RingReceiver {
            channel: self.channel.reborrow(),
            buffer: self.buffer,
            owned: false,
        }
    }

    fn position(&self) -> &'static AtomicU64 {
        &STATES[self.channel.id as usize].read
    }

    /// The words written since the start
    fn written(&self) -> u64 {
        moved(self.channel.id, self.buffer.len() as u32)
    }

    /// Copies what has been received and not read yet, up to the room in `data`
    pub fn read(&mut self, data: &mut [W]) -> Result<usize, Overrun> {
        let len = self.buffer.len();
        let written = self.written();
        let position = self.position().load(Ordering::Relaxed);
        // Nothing for an instant, when the count has wrapped and its flag is not up yet
        let available = written.saturating_sub(position);
        if available > len as u64 {
            self.position().store(written, Ordering::Relaxed);
            return Err(Overrun);
        }
        let n = (available as usize).min(data.len());
        let first = (position % len as u64) as usize;
        for (i, word) in data[..n].iter_mut().enumerate() {
            let at = if first + i < len { first + i } else { first + i - len };
            // SAFETY: inside of the buffer, which the DMA writes
            *word = unsafe { self.buffer.as_ptr().add(at).read_volatile() };
        }
        // Overwritten while it was copied
        if self.written().saturating_sub(position) > len as u64 {
            self.clear();
            return Err(Overrun);
        }
        self.position().store(position + n as u64, Ordering::Relaxed);
        Ok(n)
    }
    /// The words received and not read yet. More than the buffer holds: some are lost
    pub fn available(&self) -> usize {
        self.written().saturating_sub(self.position().load(Ordering::Relaxed)) as usize
    }
    /// Whether there is something to read
    pub fn is_ready(&self) -> bool {
        self.available() > 0
    }
    /// Forgets what has been received
    pub fn clear(&mut self) {
        self.position().store(self.written(), Ordering::Relaxed);
    }
    /// Forgets what has been received, up to the start of the next group of `words` since the start
    pub(crate) fn clear_to_group(&mut self, words: usize) {
        let next = self.written().next_multiple_of(words.max(1) as u64);
        self.position().store(next, Ordering::Relaxed);
    }
    /// Starts again, from the first word of the buffer
    pub(crate) fn restart(&mut self) {
        restart(self.channel.id, self.buffer)
    }
    /// Woken at each half of the buffer. The end of a message is for the peripheral to tell
    pub fn register(&self, waker: &core::task::Waker) {
        STATES[self.channel.id as usize].waker.register(waker);
    }
    pub(crate) fn id(&self) -> u8 {
        self.channel.id
    }
}
/// Wakes who waits for a stream
pub(crate) fn wake(id: u8) {
    STATES[id as usize].waker.wake();
}
impl<W: Word> Drop for RingReceiver<'_, W> {
    fn drop(&mut self) {
        if self.owned {
            stop(self.channel.id);
            cpu::dsb();
        }
    }
}

/// What a peripheral sends, for ever, from a circular buffer that the program fills in time
pub(crate) struct RingSender<'d, W: Word> {
    channel: Peri<'d, AnyChannel>,
    buffer: &'d mut [W],
    /// The words written by the program since the start
    written: u64,
}
impl<'d, W: Word + Default> RingSender<'d, W> {
    /// Stopped, until [Self::start]. An even length, up to 65534 words
    ///
    /// # Safety
    /// As [Transfer::new_read]
    pub unsafe fn new(
        channel: Peri<'d, impl Channel>,
        request: Request,
        peripheral: u32,
        buffer: &'d mut [W],
    ) -> Result<Self, Error> {
        let channel: Peri<'d, AnyChannel> = channel.into();
        if !matches!(u16::try_from(buffer.len()), Ok(4..)) || !buffer.len().is_multiple_of(2) || !is_reachable(buffer) {
            return Err(Error::Buffer);
        }
        configure::<W>(
            channel.id,
            request,
            Direction::MemoryToPeripheral,
            peripheral,
            CIRC | TCIE | HTIE,
            Priority::High,
        );
        Ok(Self {
            channel,
            buffer,
            written: 0,
        })
    }
    /// Plays what was written since the last [Self::stop], and then zeros: there is time to write more
    pub fn start(&mut self) {
        let first = (self.written as usize).min(self.buffer.len());
        self.buffer[first..].fill(W::default());
        self.written = self.buffer.len() as u64;
        restart(self.channel.id, self.buffer);
    }
    /// Stops, and forgets what was written
    pub fn stop(&mut self) {
        stop(self.channel.id);
        self.written = 0;
    }
    /// Copies the words that fit now. `running`: since [Self::start]
    pub fn write(&mut self, data: &[W], running: bool) -> Result<usize, Overrun> {
        let len = self.buffer.len();
        let sent = if running { moved(self.channel.id, len as u32) } else { 0 };
        if sent > self.written {
            // Late: what it repeated is gone. Half a buffer of zeros, from an even word: a pair is two channels
            self.buffer.fill(W::default());
            self.written = moved(self.channel.id, len as u32).next_multiple_of(2) + (len / 4 * 2) as u64;
            return Err(Overrun);
        }
        let n = (len - (self.written - sent) as usize).min(data.len());
        for word in &data[..n] {
            let at = (self.written % len as u64) as usize;
            // SAFETY: inside of the buffer, which the DMA reads
            unsafe { self.buffer.as_mut_ptr().add(at).write_volatile(*word) };
            self.written += 1;
        }
        cpu::dsb();
        Ok(n)
    }
    /// Woken at each half of the buffer
    pub fn register(&self, waker: &core::task::Waker) {
        STATES[self.channel.id as usize].waker.register(waker);
    }
}
impl<W: Word> Drop for RingSender<'_, W> {
    fn drop(&mut self) {
        stop(self.channel.id);
        cpu::dsb();
    }
}

/// Plays a buffer for ever to a register, a word per request: what a timer needs to write its own
/// registers or a port. No interrupt. A handle without state, started and stopped from an interrupt
pub struct RingPlayer<W: Word> {
    id: u8,
    _word: PhantomData<W>,
}
impl<W: Word> RingPlayer<W> {
    /// Stopped
    ///
    /// # Safety
    /// `peripheral` is a register open to the DMA
    pub unsafe fn new(
        channel: Peri<'static, impl Channel>,
        request: Request,
        peripheral: u32,
        priority: Priority,
    ) -> Self {
        let id = channel.id();
        configure::<W>(id, request, Direction::MemoryToPeripheral, peripheral, CIRC, priority);
        Self { id, _word: PhantomData }
    }
    /// # Safety
    /// [Self::new] was called with the stream `id` (0 to 7: DMA1, 8 to 15: DMA2) and this word
    pub const unsafe fn steal(id: u8) -> Self {
        Self { id, _word: PhantomData }
    }
    /// From the first of the `words` at `memory`
    ///
    /// # Safety
    /// They are in the memory of the DMA for as long as it plays
    #[inline(always)]
    pub unsafe fn start(&self, memory: *const W, words: u16) {
        self.stop();
        clear_flags(self.id, FLAGS);
        go(self.id, memory as u32, words);
    }
    /// Stops: the word in flight ends first
    #[inline(always)]
    pub fn stop(&self) {
        let cr = stream(self.id, CR);
        cr.clear(EN);
        let mut spins = 64;
        while spins > 0 && cr.any(EN) {
            spins -= 1;
        }
    }
    /// The words left to the end of the buffer
    #[inline(always)]
    pub fn remaining(&self) -> u32 {
        stream(self.id, NDTR).read()
    }
    /// Whether the bus refused an access since the start
    pub fn failed(&self) -> bool {
        flags(self.id) & TEIF != 0
    }
}

//#endregion

/// Enables the interrupt of a channel
///
/// # Safety
/// Its [InterruptHandler] is bound
pub(crate) unsafe fn enable_interrupt<T: ChannelInstance>() {
    use typelevel::Interrupt as _;
    T::Interrupt::unpend();
    // SAFETY: as documented
    unsafe { T::Interrupt::enable() };
}
