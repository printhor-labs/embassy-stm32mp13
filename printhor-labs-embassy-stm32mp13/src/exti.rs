//! External interrupts of the pins (EXTI), as in embassy-stm32: an [Input] that waits for its edges and
//! levels
use core::convert::Infallible;
use core::future::poll_fn;
use core::marker::PhantomData;
use core::task::Poll;

use embassy_hal_internal::PeripheralType;
use embassy_sync::waitqueue::AtomicWaker;

use crate::Peri;
use crate::gpio::{Input, Level, Pin, Pull};
use crate::interrupt::typelevel::{self, Binding, Handler, Interrupt as _};
use crate::map::EXTI;
use crate::peripherals;
use crate::reg::Reg;

const RTSR1: Reg = Reg(EXTI);
const FTSR1: Reg = Reg(EXTI + 0x04);
const RPR1: Reg = Reg(EXTI + 0x0C);
const FPR1: Reg = Reg(EXTI + 0x10);
const EXTICR: u32 = EXTI + 0x60;
const IMR1: Reg = Reg(EXTI + 0x80);

static WAKERS: [AtomicWaker; 16] = [const { AtomicWaker::new() }; 16];

/// A line of the EXTI: the pins of the same number of every port share it
#[allow(private_bounds)]
pub trait Channel: SealedChannel + PeripheralType + 'static {
    /// Its interrupt
    type Interrupt: Line;
}
trait SealedChannel {}
/// The interrupt of a line
#[allow(private_bounds)]
pub trait Line: typelevel::Interrupt + SealedLine {}
trait SealedLine {
    const LINE: u8;
}
/// A pin, with its line
pub trait ExtiPin: Pin {
    /// The line of its number
    type ExtiChannel: Channel;
}

macro_rules! channels {
    ($($line:literal $exti:ident: $($pin:ident),*;)*) => {$(
        impl SealedChannel for peripherals::$exti {}
        impl Channel for peripherals::$exti {
            type Interrupt = typelevel::$exti;
        }
        impl SealedLine for typelevel::$exti {
            const LINE: u8 = $line;
        }
        impl Line for typelevel::$exti {}
        $(impl ExtiPin for peripherals::$pin {
            type ExtiChannel = peripherals::$exti;
        })*
    )*};
}
channels! {
    0 EXTI0: PA0, PB0, PC0, PD0, PE0, PF0, PG0, PH0, PI0;
    1 EXTI1: PA1, PB1, PC1, PD1, PE1, PF1, PG1, PH1, PI1;
    2 EXTI2: PA2, PB2, PC2, PD2, PE2, PF2, PG2, PH2, PI2;
    3 EXTI3: PA3, PB3, PC3, PD3, PE3, PF3, PG3, PH3, PI3;
    4 EXTI4: PA4, PB4, PC4, PD4, PE4, PF4, PG4, PH4, PI4;
    5 EXTI5: PA5, PB5, PC5, PD5, PE5, PF5, PG5, PH5, PI5;
    6 EXTI6: PA6, PB6, PC6, PD6, PE6, PF6, PG6, PH6, PI6;
    7 EXTI7: PA7, PB7, PC7, PD7, PE7, PF7, PG7, PH7, PI7;
    8 EXTI8: PA8, PB8, PC8, PD8, PE8, PF8, PG8, PH8;
    9 EXTI9: PA9, PB9, PC9, PD9, PE9, PF9, PG9, PH9;
    10 EXTI10: PA10, PB10, PC10, PD10, PE10, PF10, PG10, PH10;
    11 EXTI11: PA11, PB11, PC11, PD11, PE11, PF11, PG11, PH11;
    12 EXTI12: PA12, PB12, PC12, PD12, PE12, PF12, PG12, PH12;
    13 EXTI13: PA13, PB13, PC13, PD13, PE13, PF13, PG13, PH13;
    14 EXTI14: PA14, PB14, PC14, PD14, PE14, PF14, PG14, PH14;
    15 EXTI15: PA15, PB15, PC15, PD15, PE15, PF15, PG15, PH15;
}

/// The handler of a line, for [bind_interrupts](crate::bind_interrupts)
pub struct InterruptHandler<I: Line>(PhantomData<I>);
impl<I: Line> Handler<I> for InterruptHandler<I> {
    unsafe fn on_interrupt() {
        let bit = 1 << I::LINE;
        // Masked: what the future looks at. An interrupt of another line may be in between
        critical_section::with(|_| IMR1.clear(bit));
        RPR1.write(bit);
        FPR1.write(bit);
        WAKERS[I::LINE as usize].wake();
    }
}

/// An [Input] that waits for its edges and levels. It takes the line of the pin: of PA5, PB5, PC5...
/// only one at a time
pub struct ExtiInput<'d> {
    pin: Input<'d>,
    line: u8,
}

impl<'d> ExtiInput<'d> {
    /// An input with this pull resistor, on the line of its number
    pub fn new<P: ExtiPin>(
        pin: Peri<'d, P>,
        _channel: Peri<'d, P::ExtiChannel>,
        _irq: impl Binding<<P::ExtiChannel as Channel>::Interrupt, InterruptHandler<<P::ExtiChannel as Channel>::Interrupt>>
        + 'd,
        pull: Pull,
    ) -> Self {
        let line = <P::ExtiChannel as Channel>::Interrupt::LINE;
        let port = pin.pin_port() / 16;
        let shift = 8 * (line as u32 % 4);
        critical_section::with(|_| {
            IMR1.clear(1 << line);
            Reg(EXTICR + 4 * (line as u32 / 4)).modify(0xFF << shift, (port as u32) << shift);
        });
        // SAFETY: bound to its handler, and masked in the EXTI until something waits
        unsafe { <P::ExtiChannel as Channel>::Interrupt::enable() };
        Self {
            pin: Input::new(pin, pull),
            line,
        }
    }
    /// Whether the pin is high
    pub fn is_high(&self) -> bool {
        self.pin.is_high()
    }
    /// Whether the pin is low
    pub fn is_low(&self) -> bool {
        self.pin.is_low()
    }
    /// The level of the pin
    pub fn level(&self) -> Level {
        self.pin.level()
    }

    /// Waits for a high level: not at all if it is there
    pub async fn wait_for_high(&mut self) {
        let edge = Edge::new(self.line, true, false);
        if self.is_low() {
            edge.wait().await
        }
    }
    /// Waits for a low level: not at all if it is there
    pub async fn wait_for_low(&mut self) {
        let edge = Edge::new(self.line, false, true);
        if self.is_high() {
            edge.wait().await
        }
    }
    /// Waits for the pin to go from low to high
    pub async fn wait_for_rising_edge(&mut self) {
        Edge::new(self.line, true, false).wait().await
    }
    /// Waits for the pin to go from high to low
    pub async fn wait_for_falling_edge(&mut self) {
        Edge::new(self.line, false, true).wait().await
    }
    /// Waits for the pin to change
    pub async fn wait_for_any_edge(&mut self) {
        Edge::new(self.line, true, true).wait().await
    }
}

impl Drop for ExtiInput<'_> {
    fn drop(&mut self) {
        critical_section::with(|_| IMR1.clear(1 << self.line));
    }
}

/// An edge waited for, from its creation
struct Edge(u8);
impl Edge {
    fn new(line: u8, rising: bool, falling: bool) -> Self {
        let bit = 1 << line;
        critical_section::with(|_| {
            IMR1.clear(bit);
            RTSR1.modify(bit, if rising { bit } else { 0 });
            FTSR1.modify(bit, if falling { bit } else { 0 });
            RPR1.write(bit);
            FPR1.write(bit);
            IMR1.set(bit);
        });
        Self(line)
    }
    /// Async, so that it owns the edge to the end: a closure would take only the number, and drop the rest
    async fn wait(self) {
        poll_fn(|cx| {
            WAKERS[self.0 as usize].register(cx.waker());
            // The handler masks the line
            if IMR1.any(1 << self.0) {
                Poll::Pending
            } else {
                Poll::Ready(())
            }
        })
        .await
    }
}
impl Drop for Edge {
    fn drop(&mut self) {
        critical_section::with(|_| IMR1.clear(1 << self.0));
    }
}

impl embedded_hal::digital::ErrorType for ExtiInput<'_> {
    type Error = Infallible;
}
impl embedded_hal::digital::InputPin for ExtiInput<'_> {
    fn is_high(&mut self) -> Result<bool, Infallible> {
        Ok(self.pin.is_high())
    }
    fn is_low(&mut self) -> Result<bool, Infallible> {
        Ok(self.pin.is_low())
    }
}
impl embedded_hal_02::digital::v2::InputPin for ExtiInput<'_> {
    type Error = Infallible;
    fn is_high(&self) -> Result<bool, Infallible> {
        Ok(self.is_high())
    }
    fn is_low(&self) -> Result<bool, Infallible> {
        Ok(self.is_low())
    }
}
impl embedded_hal_async::digital::Wait for ExtiInput<'_> {
    async fn wait_for_high(&mut self) -> Result<(), Infallible> {
        self.wait_for_high().await;
        Ok(())
    }
    async fn wait_for_low(&mut self) -> Result<(), Infallible> {
        self.wait_for_low().await;
        Ok(())
    }
    async fn wait_for_rising_edge(&mut self) -> Result<(), Infallible> {
        self.wait_for_rising_edge().await;
        Ok(())
    }
    async fn wait_for_falling_edge(&mut self) -> Result<(), Infallible> {
        self.wait_for_falling_edge().await;
        Ok(())
    }
    async fn wait_for_any_edge(&mut self) -> Result<(), Infallible> {
        self.wait_for_any_edge().await;
        Ok(())
    }
}
