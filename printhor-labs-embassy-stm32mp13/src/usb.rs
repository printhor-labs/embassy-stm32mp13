//! The USB OTG HS device, on its high speed PHY (port 2 of the USBPHYC: the USB-C connector of the
//! Odyssey): embassy's driver for the Synopsys core, as embassy-stm32
use core::future::poll_fn;
use core::marker::PhantomData;
use core::pin::pin;
use core::sync::atomic::{AtomicBool, Ordering};
use core::task::Poll;

use embassy_hal_internal::{Peri, PeripheralType};
use embassy_usb_driver::{EndpointAddress, EndpointAllocError, EndpointError, EndpointType, Event, Unsupported};
use embassy_usb_synopsys_otg::otg_v1::{Otg, vals::Dspd};
use embassy_usb_synopsys_otg::{
    Bus as OtgBus, ControlPipe as OtgControlPipe, Driver as OtgDriver, OtgInstance, PhyType, StateStorage, on_interrupt,
};
pub use embassy_usb_synopsys_otg::{Config, Endpoint, In, Out};

use crate::interrupt::typelevel::{self, Binding, Handler, Interrupt as _};
use crate::map::{PWR, USBOTG, USBPHYC};
use crate::reg::Reg;
use crate::{cpu, rcc};

const ENDPOINTS: usize = 9;
/// Words of the RX FIFO on top of the endpoints' (the figure of embassy-stm32, from synopsys-usb-otg)
const RX_FIFO_EXTRA_WORDS: u16 = 30;

static STATE: StateStorage<ENDPOINTS> = StateStorage::new();

/// A SETUP packet came that [ControlPipe::setup] has not given yet
static SETUP: AtomicBool = AtomicBool::new(false);

fn regs() -> Otg {
    // SAFETY: the OTG core of the MCU
    unsafe { Otg::from_ptr(USBOTG as *mut ()) }
}

trait SealedInstance {}
/// A USB device controller
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static {}
impl SealedInstance for crate::peripherals::USB_OTG_HS {}
impl Instance for crate::peripherals::USB_OTG_HS {}

/// The handler of the USB
pub struct InterruptHandler<T: Instance>(PhantomData<T>);
impl<T: Instance> Handler<typelevel::OTG> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        if regs().doepint(0).read().stup() {
            SETUP.store(true, Ordering::Release);
        }
        unsafe { on_interrupt(regs(), &STATE.as_state()) }
    }
}

/// Turnaround time of the USB core: 9 at high speed (its UTMI clock: 60 MHz on 8 bits), and at full
/// speed what the AHB needs at 100 MHz and up
fn turnaround(speed: Dspd) -> u8 {
    match speed {
        Dspd::HIGH_SPEED => 9,
        _ => 6,
    }
}

/// The PHY of both ports: its PLL (480 MHz from the crystal), unless the boot ROM left it running
fn init_phy() {
    // The 3.3 V of the USB, detected (the supply: LDO4 of the PMIC, on by default)
    let cr3 = Reg(PWR + 0xC);
    cr3.set(1 << 24); // USB33DEN
    while !cr3.any(1 << 26) {}
    // The internal 1.8 V and 1.1 V regulators of the PHY
    cr3.set((1 << 28) | (1 << 30));
    while !cr3.all((1 << 29) | (1 << 31)) {}

    rcc::enable(rcc::APB4, 1 << 16); // USBPHYC
    let pll = Reg(USBPHYC);
    if !pll.any(1 << 26) {
        rcc::reg(0x650).write(0); // the PHY on the crystal, the OTG on the PHY
        rcc::reset(rcc::APB4_RST, 1 << 16);
        // The VCO at 2880 MHz: the crystal times 2 · NDIV, an integer (no fraction), with dithering
        let ndiv = 1440 / (rcc::HSE_HZ / 1_000_000);
        pll.write(ndiv | (0b11 << 30));
        pll.set(1 << 26);
        cpu::delay_us(100); // t_LOCK
    }
}

/// USB driver
pub struct Driver<'d, T: Instance> {
    inner: OtgDriver<'d>,
    _peri: Peri<'d, T>,
}

impl<'d, T: Instance> Driver<'d, T> {
    /// `ep_out_buffer`: for the OUT packets of every endpoint
    pub fn new(
        peri: Peri<'d, T>,
        _irq: impl Binding<typelevel::OTG, InterruptHandler<T>> + 'd,
        ep_out_buffer: &'d mut [u8],
        mut config: Config,
    ) -> Self {
        // The connector has no VBUS sense: the board is powered from it
        config.vbus_detection = false;
        let instance_config = OtgInstance {
            regs: regs(),
            state: STATE.as_state(),
            fifo_depth_words: 1024,
            extra_rx_fifo_words: RX_FIFO_EXTRA_WORDS,
            phy_type: PhyType::InternalHighSpeed,
            calculate_trdt_fn: turnaround,
        };
        Self {
            inner: OtgDriver::new(ep_out_buffer, instance_config, config),
            _peri: peri,
        }
    }
}

impl<'d, T: Instance> embassy_usb_driver::Driver<'d> for Driver<'d, T> {
    type EndpointOut = Endpoint<'d, Out>;
    type EndpointIn = Endpoint<'d, In>;
    type ControlPipe = ControlPipe<'d>;
    type Bus = Bus<'d, T>;

    fn alloc_endpoint_in(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<Self::EndpointIn, EndpointAllocError> {
        self.inner
            .alloc_endpoint_in(ep_type, ep_addr, max_packet_size, interval_ms)
    }
    fn alloc_endpoint_out(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<Self::EndpointOut, EndpointAllocError> {
        self.inner
            .alloc_endpoint_out(ep_type, ep_addr, max_packet_size, interval_ms)
    }
    fn start(self, control_max_packet_size: u16) -> (Self::Bus, Self::ControlPipe) {
        let (bus, control) = self.inner.start(control_max_packet_size);
        (
            Bus {
                inner: bus,
                _peri: self._peri,
                started: false,
            },
            ControlPipe { inner: control },
        )
    }
}

/// USB control pipe. A reset of the bus or a new request end the transfer in progress: the one of the driver would wait
/// for ever for a host that gave it up, as they do while they enumerate, and nothing would attend the bus meanwhile
pub struct ControlPipe<'d> {
    inner: OtgControlPipe<'d>,
}

/// Takes back the packet of the control endpoint that the host did not come for: the endpoint would stay busy with it,
/// and the driver waits for it before it writes the next one
fn drop_stale_answer() {
    /// It takes some cycles of the bus: far fewer
    const ATTEMPTS: u32 = 10_000;
    let (control, flags, fifo) = (regs().diepctl(0), regs().diepint(0), regs().grstctl());
    if !control.read().epena() {
        return;
    }
    control.modify(|w| w.set_snak(true));
    let _ = (0..ATTEMPTS).find(|_| flags.read().inepne());
    control.modify(|w| {
        w.set_snak(true);
        w.set_epdis(true);
    });
    let _ = (0..ATTEMPTS).find(|_| !control.read().epena());
    fifo.modify(|w| {
        w.set_txfnum(0);
        w.set_txfflsh(true);
    });
    let _ = (0..ATTEMPTS).find(|_| !fifo.read().txfflsh());
}

/// Runs a part of a transfer, unless the host leaves it
async fn unless_aborted<R>(transfer: impl Future<Output = R>) -> Result<R, EndpointError> {
    let mut transfer = pin!(transfer);
    poll_fn(|cx| {
        if let Poll::Ready(result) = transfer.as_mut().poll(cx) {
            return Poll::Ready(Ok(result));
        }
        // Both wake this task: the bus and the control pipe are of the same one, and it was waiting for the bus before
        let events = regs().gintsts().read();
        if events.usbrst() || events.enumdne() || SETUP.load(Ordering::Acquire) {
            return Poll::Ready(Err(EndpointError::Disabled));
        }
        Poll::Pending
    })
    .await
}

impl embassy_usb_driver::ControlPipe for ControlPipe<'_> {
    fn max_packet_size(&self) -> usize {
        self.inner.max_packet_size()
    }
    async fn setup(&mut self) -> [u8; 8] {
        let mut setup = pin!(self.inner.setup());
        // At once: a packet that comes right after is another one
        poll_fn(|cx| {
            critical_section::with(|_| {
                let request = setup.as_mut().poll(cx);
                if request.is_ready() {
                    SETUP.store(false, Ordering::Release);
                    drop_stale_answer();
                }
                request
            })
        })
        .await
    }
    async fn data_out(&mut self, buf: &mut [u8], first: bool, last: bool) -> Result<usize, EndpointError> {
        unless_aborted(self.inner.data_out(buf, first, last)).await?
    }
    async fn data_in(&mut self, data: &[u8], first: bool, last: bool) -> Result<(), EndpointError> {
        unless_aborted(self.inner.data_in(data, first, last)).await?
    }
    async fn accept(&mut self) {
        let _ = unless_aborted(self.inner.accept()).await;
    }
    async fn reject(&mut self) {
        self.inner.reject().await
    }
    async fn accept_set_address(&mut self, addr: u8) {
        let _ = unless_aborted(self.inner.accept_set_address(addr)).await;
    }
}

/// USB bus
pub struct Bus<'d, T: Instance> {
    inner: OtgBus<'d>,
    _peri: Peri<'d, T>,
    started: bool,
}

impl<T: Instance> Bus<'_, T> {
    fn init(&mut self) {
        init_phy();
        rcc::enable(rcc::AHB2, 1 << 8); // OTG
        // Off the bus long enough for the host to see it leave: the ROM (DFU) or the boot loader may
        // have been there until now
        regs().dctl().modify(|w| w.set_sdis(true));
        cpu::delay_us(20_000);
        rcc::reset(rcc::AHB2_RST, 1 << 8);
        regs().dctl().modify(|w| w.set_sdis(true));
        self.inner.core_soft_reset();
        self.inner.configure_as_device();
        self.inner.config_v2v3();
        // SAFETY: the handler is bound (proved by the binding of the constructor)
        unsafe { typelevel::OTG::enable() };
        self.inner.init_device();
    }
}

impl<T: Instance> embassy_usb_driver::Bus for Bus<'_, T> {
    async fn poll(&mut self) -> Event {
        if !self.started {
            self.init();
            self.started = true;
        }
        self.inner.poll().await
    }
    fn endpoint_set_stalled(&mut self, ep_addr: EndpointAddress, stalled: bool) {
        self.inner.endpoint_set_stalled(ep_addr, stalled)
    }
    fn endpoint_is_stalled(&mut self, ep_addr: EndpointAddress) -> bool {
        self.inner.endpoint_is_stalled(ep_addr)
    }
    fn endpoint_set_enabled(&mut self, ep_addr: EndpointAddress, enabled: bool) {
        self.inner.endpoint_set_enabled(ep_addr, enabled)
    }
    async fn enable(&mut self) {
        self.inner.enable().await
    }
    async fn disable(&mut self) {
        self.inner.disable().await
    }
    async fn remote_wakeup(&mut self) -> Result<(), Unsupported> {
        self.inner.remote_wakeup().await
    }
}

impl<T: Instance> Drop for Bus<'_, T> {
    fn drop(&mut self) {
        if self.started {
            disconnect();
            critical_section::with(|_| rcc::disable(rcc::AHB2, 1 << 8));
        }
    }
}

/// Leaves the bus: before handing the core over to another image
pub fn disconnect() {
    typelevel::OTG::disable();
    regs().dctl().modify(|w| w.set_sdis(true));
    regs().gahbcfg().modify(|w| w.set_gint(false));
}
