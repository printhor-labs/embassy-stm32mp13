//! Operating modes of the drivers
use core::future::Future;
use core::pin::pin;
use core::task::{Context, Poll, Waker};

trait SealedMode {}

/// Operating mode of a driver
#[allow(private_bounds)]
pub trait Mode: SealedMode {}

/// Blocking mode: no interrupt is bound, and the methods wait for the hardware
pub struct Blocking;
/// Async mode: the work ends in an interrupt, or by the DMA
pub struct Async;

impl SealedMode for Blocking {}
impl Mode for Blocking {}
impl SealedMode for Async {}
impl Mode for Async {}

/// Runs a future that looks at the hardware each time it is polled, and wakes nobody
pub(crate) fn block_on<F: Future>(future: F) -> F::Output {
    let mut future = pin!(future);
    let mut context = Context::from_waker(Waker::noop());
    loop {
        if let Poll::Ready(output) = future.as_mut().poll(&mut context) {
            return output;
        }
    }
}
