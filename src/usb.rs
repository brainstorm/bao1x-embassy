//! `embassy-usb` driver for the Baochip-1x's Corigine USB device controller.
//!
//! The controller works like an xHCI host controller seen from the other
//! side: work is queued as 16-byte TRBs on a ring per endpoint, a doorbell
//! starts it, and completions come back on one event ring. A *cycle bit* in
//! every TRB tells new entries from old ones. Rings, contexts and buffers
//! live in one block of IFRAM, the only memory the controller reaches.
//!
//! Endpoints are numbered by *PEI*: twice the endpoint number, plus one for
//! OUT.
//!
//! The bring-up sequence, the PHY table and several quirks marked below come
//! from the MIT-licensed TinyUSB port in the dabao-sdk and from Xous's
//! `bao1x-hal`; none of them are in the public documentation. See
//! `THIRD-PARTY.md` for their licenses.

use core::cell::RefCell;
use core::future::poll_fn;
use core::mem::{MaybeUninit, offset_of};
use core::ptr::addr_of_mut;
use core::sync::atomic::{Ordering, fence};
use core::task::Poll;

use critical_section::Mutex;
use embassy_sync::waitqueue::AtomicWaker;
use embassy_time::{Duration, Timer, with_timeout};
use embassy_usb_driver as driver;
use embassy_usb_driver::{
    Direction, EndpointAddress, EndpointAllocError, EndpointError, EndpointInfo, EndpointType,
    Event, Unsupported,
};
use embedded_hal::digital::OutputPin;

use crate::hal::interrupt;
use crate::pac::{Irqarray1, interrupt::ExternalInterrupt};

// ---------------------------------------------------------------- registers

const BASE: usize = 0x5020_2000;
const DEVCONFIG: usize = 0x410;
const EVENTCONFIG: usize = 0x414;
const USBCMD: usize = 0x420;
const USBSTS: usize = 0x424;
const DCBAPLO: usize = 0x428;
const DCBAPHI: usize = 0x42C;
const PORTSC: usize = 0x430;
const U3PORTPMSC: usize = 0x434;
const U2PORTPMSC: usize = 0x438;
const DOORBELL: usize = 0x440;
const EPENABLE: usize = 0x460;
const EPRUNNING: usize = 0x464;
const CMDPARA0: usize = 0x470;
const CMDPARA1: usize = 0x474;
const CMDCTRL: usize = 0x478;
const IMAN: usize = 0x500;
const IMOD: usize = 0x504;
const ERSTSZ: usize = 0x508;
const ERSTBALO: usize = 0x510;
const ERSTBAHI: usize = 0x514;
const ERDPLO: usize = 0x518;
const ERDPHI: usize = 0x51C;

const CMD_RUN: u32 = 1 << 0;
const CMD_SOFT_RESET: u32 = 1 << 1;
const CMD_INT_ENABLE: u32 = 1 << 2;
const CMD_SYS_ERR_ENABLE: u32 = 1 << 3;
const CMD_FORCE_TERMINATION: u32 = 1 << 11;

const STS_HALTED: u32 = 1 << 0;
const STS_SYSTEM_ERR: u32 = 1 << 2;
const STS_EINT: u32 = 1 << 3;

const IMAN_PENDING: u32 = 1 << 0;
const IMAN_ENABLE: u32 = 1 << 1;
const ERDP_BUSY: u32 = 1 << 3;

const PORT_CONNECTED: u32 = 1 << 0;
const PORT_RESET: u32 = 1 << 4;
const PORT_CONNECT_CHANGE: u32 = 1 << 17;
const PORT_RESET_CHANGE: u32 = 1 << 21;
const PORT_LINK_CHANGE: u32 = 1 << 22;
const LINK_U0: u32 = 0;
const LINK_U3: u32 = 3;

/// Connect, enable, power, reset, link and error changes, plus SETUP packets.
const EVENTS: u32 = 0b111_1011 | EVENT_SETUP;
const EVENT_SETUP: u32 = 1 << 16;

#[derive(Clone, Copy)]
enum Command {
    InitEp0 = 0,
    UpdateEp0 = 1,
    SetAddress = 2,
    ConfigEp = 4,
    SetHalt = 5,
    ClearHalt = 6,
    StopEp = 8,
}

/// PHY tuning, offsets from [`BASE`]. Without it the host sees a device that
/// never answers. Has to be in place before the first soft reset.
const PHY: [(usize, u32); 18] = [
    (0x0FC, 0x0000_0001),
    (0x084, 0x0140_1388),
    (0x0F4, 0x0000_F023),
    (0x088, 0x3B06_6409),
    (0x08C, 0x0D02_0407),
    (0x090, 0x0405_5050),
    (0x094, 0x0303_0A07),
    (0x098, 0x0513_1304),
    (0x09C, 0x3B4B_0D15),
    (0x0A0, 0x1416_8C6E),
    (0x0A4, 0x1806_0408),
    (0x0A8, 0x4B12_0C0F),
    (0x0AC, 0x0319_0D05),
    (0x0B0, 0x0808_0D09),
    (0x0B4, 0x2006_0B03),
    (0x0B8, 0x040A_8C0E),
    (0x0BC, 0x4408_7D5A),
    (0x110, 0x0000_0000),
];

fn read(offset: usize) -> u32 {
    // SAFETY: every offset used is a register of the controller, and reading
    // them has no effect on memory.
    unsafe { ((BASE + offset) as *const u32).read_volatile() }
}

fn write(offset: usize, value: u32) {
    // SAFETY: as in `read`. Addresses handed to the controller this way all
    // point into `DMA`.
    unsafe { ((BASE + offset) as *mut u32).write_volatile(value) }
    fence(Ordering::SeqCst);
}

/// Poll `done`, giving up after far longer than the hardware ever takes.
fn spin_until(mut done: impl FnMut() -> bool) -> bool {
    (0..1_000_000).any(|_| done())
}

fn command(command: Command, parameter: u32) {
    const ACTIVE: u32 = 1;
    let idle = || read(CMDCTRL) & ACTIVE == 0;
    spin_until(idle);
    write(CMDPARA0, parameter);
    write(CMDPARA1, 0);
    write(CMDCTRL, ACTIVE | (command as u32) << 4);
    spin_until(idle);
}

// --------------------------------------------------------------------- TRBs

#[repr(C, align(16))]
#[derive(Clone, Copy)]
struct Trb([u32; 4]);

const CYCLE: u32 = 1 << 0;
const LINK_TOGGLE: u32 = 1 << 1;
const INT_ON_SHORT: u32 = 1 << 2;
const INT_ON_DONE: u32 = 1 << 5;
const DIR_OUT: u32 = 1 << 16;
const STATUS_STALL: u32 = 1 << 19;
const STATUS_SET_ADDRESS: u32 = 1 << 20;

const TRB_NORMAL: u32 = 1;
const TRB_DATA: u32 = 3;
const TRB_STATUS: u32 = 4;
const TRB_LINK: u32 = 6;
const EVENT_TRANSFER: u32 = 32;
const EVENT_PORT: u32 = 34;
const EVENT_SETUP_PACKET: u32 = 40;

const DONE: u32 = 1;
const DONE_SHORT: u32 = 13;

const fn kind(trb: u32) -> u32 {
    trb << 10
}
const fn kind_of(dw3: u32) -> u32 {
    dw3 >> 10 & 0x3F
}

// --------------------------------------------------------------- DMA memory

/// Endpoint numbers 1 to 4, each with an IN and an OUT side.
const ENDPOINTS: usize = 8;
const RING: usize = 16;
const EVENT_RING: usize = 32;
/// The largest bulk packet, at high speed.
const PACKET: usize = 512;
const EP0_PACKET: usize = 64;

#[repr(C, align(256))]
struct Dma {
    segments: [Trb; 16],
    events: [Trb; EVENT_RING],
    contexts: [Trb; 32],
    ep0_ring: [Trb; RING],
    rings: [[Trb; RING]; ENDPOINTS],
    ep0_buffer: [u8; EP0_PACKET],
    buffers: [[u8; PACKET]; ENDPOINTS],
}

#[unsafe(link_section = ".udma_buffers.usb")]
static mut DMA: MaybeUninit<Dma> = MaybeUninit::uninit();

fn dma(offset: usize) -> *mut u8 {
    debug_assert!(offset < size_of::<Dma>());
    // SAFETY: every offset is that of a field or element of `Dma`.
    unsafe { addr_of_mut!(DMA).cast::<u8>().add(offset) }
}

fn trb(offset: usize, index: usize) -> *mut u32 {
    dma(offset + index * size_of::<Trb>()).cast()
}

/// Write a TRB, its control word last: that is what hands it over.
fn put(at: *mut u32, trb: [u32; 4]) {
    // SAFETY: `at` comes from `trb()`, so it is aligned and inside `DMA`.
    unsafe {
        at.write_volatile(trb[0]);
        at.add(1).write_volatile(trb[1]);
        at.add(2).write_volatile(trb[2]);
        fence(Ordering::SeqCst);
        at.add(3).write_volatile(trb[3]);
    }
    fence(Ordering::SeqCst);
}

fn get(at: *const u32) -> [u32; 4] {
    // SAFETY: as in `put`. The control word is read first, so the others are
    // at least as new.
    unsafe {
        let control = at.add(3).read_volatile();
        fence(Ordering::SeqCst);
        [
            at.read_volatile(),
            at.add(1).read_volatile(),
            at.add(2).read_volatile(),
            control,
        ]
    }
}

fn copy_in(offset: usize, data: &[u8]) {
    // SAFETY: callers check the length against the buffer at `offset`, and
    // the controller does not own the buffer while no TRB points to it.
    unsafe { dma(offset).copy_from_nonoverlapping(data.as_ptr(), data.len()) };
    fence(Ordering::SeqCst);
}

fn copy_out(offset: usize, data: &mut [u8]) {
    fence(Ordering::SeqCst);
    // SAFETY: as in `copy_in`.
    unsafe {
        data.as_mut_ptr()
            .copy_from_nonoverlapping(dma(offset), data.len())
    };
}

/// The producer side of a transfer ring. The last slot links back to the
/// first.
#[derive(Clone, Copy)]
struct Ring {
    offset: usize,
    next: usize,
    cycle: u32,
}

impl Ring {
    const fn new(offset: usize) -> Self {
        Self {
            offset,
            next: 0,
            cycle: CYCLE,
        }
    }

    fn address(&self) -> u32 {
        dma(self.offset) as u32
    }

    fn reset(&mut self) {
        self.next = 0;
        self.cycle = CYCLE;
        for i in 0..RING - 1 {
            put(trb(self.offset, i), [0; 4]);
        }
        put(
            trb(self.offset, RING - 1),
            [self.address(), 0, 0, kind(TRB_LINK) | LINK_TOGGLE],
        );
    }

    fn push(&mut self, buffer: u32, length: u32, control: u32) {
        put(
            trb(self.offset, self.next),
            [buffer, 0, length, control | self.cycle],
        );
        self.next += 1;
        if self.next == RING - 1 {
            let link = kind(TRB_LINK) | LINK_TOGGLE | self.cycle;
            put(trb(self.offset, self.next), [self.address(), 0, 0, link]);
            self.cycle ^= CYCLE;
            self.next = 0;
        }
    }
}

// -------------------------------------------------------------------- state

#[derive(Clone, Copy, PartialEq, Eq)]
enum Transfer {
    Idle,
    /// Queued, with this many bytes of room or data.
    Queued(usize),
    /// Finished, with this many bytes moved.
    Done(usize),
}

#[derive(Clone, Copy)]
struct Ep {
    ring: Ring,
    ep_type: EndpointType,
    max_packet: usize,
    enabled: bool,
    stalled: bool,
    transfer: Transfer,
}

struct State {
    running: bool,
    next_event: usize,
    event_cycle: u32,
    ep0: Ring,
    setup: Option<[u8; 8]>,
    setup_tag: u32,
    /// Bytes moved by the last data stage.
    ep0_data: Option<usize>,
    ep0_status: bool,
    /// A bus reset ended whatever control transfer was going on.
    ep0_aborted: bool,
    eps: [Ep; ENDPOINTS],
    reset: bool,
    suspended: bool,
    reported_suspended: bool,
}

static STATE: Mutex<RefCell<State>> = Mutex::new(RefCell::new(State::new()));
static BUS_WAKER: AtomicWaker = AtomicWaker::new();
static EP0_WAKER: AtomicWaker = AtomicWaker::new();
static EP_WAKERS: [AtomicWaker; ENDPOINTS] = [const { AtomicWaker::new() }; ENDPOINTS];

fn with<R>(f: impl FnOnce(&mut State) -> R) -> R {
    critical_section::with(|cs| f(&mut STATE.borrow_ref_mut(cs)))
}

/// Wait until `ready` returns a value.
///
/// The controller now and then leaves events in the ring without raising an
/// interrupt for them (a known quirk), so look for some every few
/// milliseconds as well.
async fn wait<R>(waker: &AtomicWaker, mut ready: impl FnMut(&mut State) -> Option<R>) -> R {
    loop {
        let event = poll_fn(|cx| {
            waker.register(cx.waker());
            with(&mut ready).map_or(Poll::Pending, Poll::Ready)
        });
        match with_timeout(Duration::from_millis(10), event).await {
            Ok(value) => return value,
            Err(_) => with(State::service),
        }
    }
}

impl State {
    const fn new() -> Self {
        let mut eps = [Ep {
            ring: Ring::new(0),
            ep_type: EndpointType::Bulk,
            max_packet: 0,
            enabled: false,
            stalled: false,
            transfer: Transfer::Idle,
        }; ENDPOINTS];
        let mut i = 0;
        while i < ENDPOINTS {
            eps[i].ring = Ring::new(offset_of!(Dma, rings) + i * RING * size_of::<Trb>());
            i += 1;
        }
        Self {
            running: false,
            next_event: 0,
            event_cycle: CYCLE,
            ep0: Ring::new(offset_of!(Dma, ep0_ring)),
            setup: None,
            setup_tag: 0,
            ep0_data: None,
            ep0_status: false,
            ep0_aborted: false,
            eps,
            reset: false,
            suspended: false,
            reported_suspended: false,
        }
    }

    /// Stop the controller and leave it stopped.
    fn halt(&mut self) {
        self.running = false;
        write(
            USBCMD,
            read(USBCMD) & !(CMD_INT_ENABLE | CMD_RUN | CMD_FORCE_TERMINATION),
        );
        spin_until(|| read(USBSTS) & STS_HALTED != 0);
    }

    fn soft_reset() -> bool {
        write(USBCMD, read(USBCMD) | CMD_SOFT_RESET);
        spin_until(|| read(USBCMD) & CMD_SOFT_RESET == 0)
    }

    /// Bring the controller up from any state. Returns whether it answered.
    fn start(&mut self, high_speed: bool) -> bool {
        self.halt();
        for (offset, value) in PHY {
            write(offset, value);
        }
        // The first reset takes the PHY table in. Reading the registers back
        // settles it, and the second reset starts the controller clean.
        if !Self::soft_reset() {
            return false;
        }
        for i in 0..72 {
            let _ = read(i * 4);
        }
        if !Self::soft_reset() {
            return false;
        }

        *self = Self {
            eps: self.eps,
            ..Self::new()
        };
        for ep in &mut self.eps {
            ep.enabled = false;
            ep.stalled = false;
            ep.transfer = Transfer::Idle;
        }
        // SAFETY: the controller is stopped, and all-zero is a valid `Dma`.
        unsafe { dma(0).write_bytes(0, size_of::<Dma>()) };
        fence(Ordering::SeqCst);

        let speed = if high_speed { 3 } else { 1 };
        write(DEVCONFIG, read(DEVCONFIG) & !0xF | speed);
        write(EVENTCONFIG, EVENTS);
        write(DCBAPLO, dma(offset_of!(Dma, contexts)) as u32);
        write(DCBAPHI, 0);

        let events = dma(offset_of!(Dma, events)) as u32;
        put(
            trb(offset_of!(Dma, segments), 0),
            [events, 0, EVENT_RING as u32, 0],
        );
        write(ERSTSZ, 1);
        write(ERSTBALO, dma(offset_of!(Dma, segments)) as u32);
        write(ERSTBAHI, 0);
        write(ERDPHI, 0);
        write(ERDPLO, events);
        write(IMAN, IMAN_ENABLE | IMAN_PENDING);
        write(IMOD, 0);

        self.ep0.reset();
        command(Command::InitEp0, self.ep0.address() | self.ep0.cycle);
        // No link power management.
        write(U3PORTPMSC, 0);
        write(U2PORTPMSC, 0);

        self.running = true;
        write(
            USBCMD,
            read(USBCMD) | CMD_RUN | CMD_INT_ENABLE | CMD_SYS_ERR_ENABLE,
        );
        // Quirk: EP0 only works in full after one address-setting status
        // stage, so give it one for address 0.
        self.set_address(0);
        true
    }

    fn set_address(&mut self, address: u8) {
        command(Command::SetAddress, u32::from(address));
        self.queue_status(STATUS_SET_ADDRESS);
    }

    fn queue_status(&mut self, flags: u32) {
        self.ep0_status = false;
        let control = kind(TRB_STATUS) | INT_ON_DONE | flags | self.setup_tag << 17;
        self.ep0.push(0, 0, control);
        // EP0 has one ring for both directions, started by doorbell 0.
        write(DOORBELL, 0);
    }

    fn queue_ep0_data(&mut self, length: usize, direction: u32) {
        self.ep0_data = None;
        let control =
            kind(TRB_DATA) | INT_ON_SHORT | INT_ON_DONE | direction | self.setup_tag << 17;
        let buffer = dma(offset_of!(Dma, ep0_buffer)) as u32;
        self.ep0.push(buffer, length as u32, control);
        write(DOORBELL, 0);
    }

    /// Whether the control transfer in progress is over because the host
    /// started another one or reset the bus.
    fn ep0_interrupted(&self) -> bool {
        self.setup.is_some() || self.ep0_aborted
    }

    /// Queue one packet on a non-control endpoint, from or into its buffer.
    fn queue(&mut self, i: usize, length: usize) {
        let ep = &mut self.eps[i];
        ep.transfer = Transfer::Queued(length);
        // Quirk: the TD size field (bit 18) has to be 1.
        ep.ring.push(
            dma(buffer(i)) as u32,
            length as u32 | 1 << 18,
            kind(TRB_NORMAL) | INT_ON_DONE,
        );
        write(DOORBELL, pei(i));
    }

    fn enable(&mut self, i: usize) {
        self.disable(i);
        let ep = &mut self.eps[i];
        ep.ring.reset();
        // In: isochronous 1, bulk 2, interrupt 3. Out: the same plus 4.
        let ep_type = ep.ep_type as u32 + 4 * (i as u32 & 1);
        let interval = if ep.ep_type == EndpointType::Interrupt {
            3
        } else {
            0
        };
        // Quirk: with a burst size of 0 the endpoint takes TRBs and never
        // moves a packet.
        const MAX_BURST: u32 = 15;
        put(
            trb(offset_of!(Dma, contexts), i),
            [
                (pei(i) / 2) << 3 | interval << 16,
                ep_type << 3 | MAX_BURST << 8 | (ep.max_packet as u32) << 16,
                ep.ring.address() | ep.ring.cycle,
                0,
            ],
        );
        command(Command::ConfigEp, 1 << pei(i));
        ep.enabled = spin_until(|| read(EPENABLE) & 1 << pei(i) != 0);
        ep.stalled = false;
        ep.transfer = Transfer::Idle;
        EP_WAKERS[i].wake();
    }

    fn disable(&mut self, i: usize) {
        let bit = 1 << pei(i);
        self.eps[i].enabled = false;
        if read(EPENABLE) & bit != 0 {
            if read(EPRUNNING) & bit != 0 {
                command(Command::StopEp, bit);
                spin_until(|| read(EPRUNNING) & bit == 0);
            }
            put(trb(offset_of!(Dma, contexts), i), [0; 4]);
            // Writing a one disables the endpoint.
            write(EPENABLE, bit);
        }
        EP_WAKERS[i].wake();
    }

    /// Work through the event ring. Runs from the interrupt and from [`wait`].
    fn service(&mut self) {
        if !self.running {
            return;
        }
        if read(USBSTS) & STS_SYSTEM_ERR != 0 {
            write(USBSTS, STS_SYSTEM_ERR);
        }
        loop {
            // Acknowledge first: an event after this raises a new interrupt.
            write(USBSTS, STS_EINT);
            write(IMAN, IMAN_ENABLE | IMAN_PENDING);

            let mut handled = false;
            loop {
                let event = get(trb(offset_of!(Dma, events), self.next_event));
                if event[3] & CYCLE != self.event_cycle {
                    break;
                }
                handled = true;
                self.handle(event);
                self.next_event += 1;
                if self.next_event == EVENT_RING {
                    self.next_event = 0;
                    self.event_cycle ^= CYCLE;
                }
            }
            if !handled {
                return;
            }
            let next = trb(offset_of!(Dma, events), self.next_event) as u32;
            write(ERDPHI, 0);
            write(ERDPLO, next | ERDP_BUSY);
        }
    }

    fn handle(&mut self, event: [u32; 4]) {
        match kind_of(event[3]) {
            EVENT_SETUP_PACKET => {
                let mut packet = [0; 8];
                packet[..4].copy_from_slice(&event[0].to_le_bytes());
                packet[4..].copy_from_slice(&event[1].to_le_bytes());
                self.setup = Some(packet);
                self.setup_tag = event[3] >> 21 & 3;
                self.ep0_data = None;
                self.ep0_status = false;
                self.ep0_aborted = false;
                EP0_WAKER.wake();
            }
            EVENT_TRANSFER => {
                let ok = matches!(event[2] >> 24, DONE | DONE_SHORT);
                let left = (event[2] & 0x1_FFFF) as usize;
                match event[3] >> 16 & 0x1F {
                    0 | 1 => self.ep0_done(event[0], left, ok),
                    pei => self.ep_done(pei as usize - 2, left, ok),
                }
            }
            EVENT_PORT => self.port_changed(),
            _ => {}
        }
    }

    /// EP0 reports both stages alike; the TRB it points to tells which.
    fn ep0_done(&mut self, source: u32, left: usize, ok: bool) {
        let index = (source.wrapping_sub(self.ep0.address()) / 16) as usize;
        if !ok || index >= RING {
            return;
        }
        let source = get(trb(self.ep0.offset, index));
        match kind_of(source[3]) {
            TRB_DATA => {
                let length = (source[2] & 0x3_FFFF) as usize;
                self.ep0_data = Some(length.saturating_sub(left));
            }
            TRB_STATUS => self.ep0_status = true,
            _ => {}
        }
        EP0_WAKER.wake();
    }

    fn ep_done(&mut self, i: usize, left: usize, ok: bool) {
        let Some(ep) = self.eps.get_mut(i) else {
            return;
        };
        if let Transfer::Queued(length) = ep.transfer {
            ep.transfer = if ok {
                Transfer::Done(length.saturating_sub(left))
            } else {
                Transfer::Idle
            };
            EP_WAKERS[i].wake();
        }
    }

    fn port_changed(&mut self) {
        let port = read(PORTSC);
        // The change bits clear when written back as ones.
        write(PORTSC, port);

        let reset = port & PORT_RESET_CHANGE != 0 && port & PORT_RESET == 0;
        let connected = port & PORT_CONNECT_CHANGE != 0 && port & PORT_CONNECTED != 0;
        if reset || connected {
            command(Command::UpdateEp0, (EP0_PACKET as u32) << 16);
        }
        if reset {
            self.reset = true;
            self.suspended = false;
            self.reported_suspended = false;
            self.setup = None;
            self.ep0_aborted = true;
            for i in 0..ENDPOINTS {
                self.eps[i].enabled = false;
                EP_WAKERS[i].wake();
            }
            EP0_WAKER.wake();
        } else if port & PORT_LINK_CHANGE != 0 {
            match port >> 5 & 0xF {
                LINK_U3 => self.suspended = true,
                LINK_U0 => self.suspended = false,
                _ => {}
            }
        }
        BUS_WAKER.wake();
        // Quirk: port events switch SETUP reporting off.
        write(EVENTCONFIG, read(EVENTCONFIG) | EVENT_SETUP);
    }
}

/// `eps[i]` belongs to PEI `i + 2`.
const fn pei(i: usize) -> u32 {
    i as u32 + 2
}

const fn buffer(i: usize) -> usize {
    offset_of!(Dma, buffers) + i * PACKET
}

fn index(address: EndpointAddress) -> Option<usize> {
    let out = usize::from(address.is_out());
    match address.index() {
        n @ 1..=4 => Some((n - 1) * 2 + out),
        _ => None,
    }
}

/// Interrupt bank 1, whose event 0 is the USB controller.
#[unsafe(no_mangle)]
fn irqarray1() {
    // SAFETY: this bank belongs to the driver once `Driver::new` took it, and
    // it stays masked before.
    let bank = unsafe { &*Irqarray1::ptr() };
    // SAFETY: writing a one acknowledges the event.
    bank.ev_pending().write(|w| unsafe { w.bits(1) });
    with(State::service);
}

// ------------------------------------------------------- embassy-usb traits

#[derive(Clone, Copy, Debug, Default)]
pub struct Config {
    /// Offer high speed. Bulk endpoints then need 512-byte packets, and the
    /// device does not work behind a full-speed hub.
    pub high_speed: bool,
}

/// The USB controller, before `embassy-usb` starts it.
pub struct Driver<P: OutputPin> {
    se0: P,
    config: Config,
    used: [bool; ENDPOINTS],
}

impl<P: OutputPin> Driver<P> {
    /// `se0` is the pin that shorts the data lines while low, so the host
    /// sees a disconnect: PC13 on the Dabao.
    pub fn new(_bank: Irqarray1, se0: P, config: Config) -> Self {
        Self {
            se0,
            config,
            used: [false; ENDPOINTS],
        }
    }

    fn alloc(
        &mut self,
        direction: Direction,
        ep_type: EndpointType,
        address: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<Endpoint, EndpointAllocError> {
        let max_packet = usize::from(max_packet_size);
        if ep_type == EndpointType::Control || max_packet > PACKET {
            return Err(EndpointAllocError);
        }
        let free = |address: &EndpointAddress| {
            address.direction() == direction && index(*address).is_some_and(|i| !self.used[i])
        };
        let addr = match address {
            Some(address) => Some(address).filter(free),
            None => (1..=4)
                .map(|n| EndpointAddress::from_parts(n, direction))
                .find(free),
        }
        .ok_or(EndpointAllocError)?;
        let i = index(addr).ok_or(EndpointAllocError)?;
        self.used[i] = true;
        with(|s| {
            s.eps[i].ep_type = ep_type;
            s.eps[i].max_packet = max_packet;
        });
        Ok(Endpoint {
            i,
            info: EndpointInfo {
                addr,
                ep_type,
                max_packet_size,
                interval_ms,
            },
        })
    }
}

impl<'a, P: OutputPin + 'a> driver::Driver<'a> for Driver<P> {
    type EndpointOut = Endpoint;
    type EndpointIn = Endpoint;
    type ControlPipe = ControlPipe;
    type Bus = Bus<P>;

    fn alloc_endpoint_out(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<Endpoint, EndpointAllocError> {
        self.alloc(
            Direction::Out,
            ep_type,
            ep_addr,
            max_packet_size,
            interval_ms,
        )
    }

    fn alloc_endpoint_in(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<Endpoint, EndpointAllocError> {
        self.alloc(
            Direction::In,
            ep_type,
            ep_addr,
            max_packet_size,
            interval_ms,
        )
    }

    fn start(self, _control_max_packet_size: u16) -> (Bus<P>, ControlPipe) {
        let bus = Bus {
            se0: self.se0,
            config: self.config,
            powered: false,
        };
        (bus, ControlPipe)
    }
}

pub struct Bus<P: OutputPin> {
    se0: P,
    config: Config,
    powered: bool,
}

impl<P: OutputPin> driver::Bus for Bus<P> {
    async fn enable(&mut self) {
        // Long enough for the host to notice that boot1's device is gone.
        let _ = self.se0.set_low();
        Timer::after_millis(200).await;
        let _ = self.se0.set_high();

        if with(|s| s.start(self.config.high_speed)) {
            // SAFETY: event 0 is the controller's, and its handler is above.
            unsafe {
                let bank = &*Irqarray1::ptr();
                bank.ev_pending().write(|w| w.bits(1));
                bank.ev_enable().write(|w| w.bits(1));
            }
            interrupt::enable(ExternalInterrupt::irqarray1);
        }
    }

    async fn disable(&mut self) {
        // SAFETY: zero disables every event of the bank.
        unsafe { (*Irqarray1::ptr()).ev_enable().write(|w| w.bits(0)) };
        with(|s| {
            s.halt();
            for i in 0..ENDPOINTS {
                s.eps[i].enabled = false;
                EP_WAKERS[i].wake();
            }
        });
        let _ = self.se0.set_low();
    }

    async fn poll(&mut self) -> Event {
        // The board is powered through this port, so power is always there.
        if !self.powered {
            self.powered = true;
            return Event::PowerDetected;
        }
        wait(&BUS_WAKER, |s| {
            if core::mem::take(&mut s.reset) {
                return Some(Event::Reset);
            }
            if s.suspended != s.reported_suspended {
                s.reported_suspended = s.suspended;
                return Some(if s.suspended {
                    Event::Suspend
                } else {
                    Event::Resume
                });
            }
            None
        })
        .await
    }

    fn endpoint_set_enabled(&mut self, address: EndpointAddress, enabled: bool) {
        if let Some(i) = index(address) {
            with(|s| if enabled { s.enable(i) } else { s.disable(i) });
        }
    }

    fn endpoint_set_stalled(&mut self, address: EndpointAddress, stalled: bool) {
        if let Some(i) = index(address) {
            with(|s| {
                let halt = if stalled {
                    Command::SetHalt
                } else {
                    Command::ClearHalt
                };
                command(halt, 1 << pei(i));
                s.eps[i].stalled = stalled;
            });
        }
    }

    fn endpoint_is_stalled(&mut self, address: EndpointAddress) -> bool {
        index(address).is_some_and(|i| with(|s| s.eps[i].stalled))
    }

    async fn remote_wakeup(&mut self) -> Result<(), Unsupported> {
        Err(Unsupported)
    }
}

/// An IN or OUT endpoint other than EP0.
pub struct Endpoint {
    i: usize,
    info: EndpointInfo,
}

impl driver::Endpoint for Endpoint {
    fn info(&self) -> &EndpointInfo {
        &self.info
    }

    async fn wait_enabled(&mut self) {
        let i = self.i;
        wait(&EP_WAKERS[i], |s| s.eps[i].enabled.then_some(())).await;
    }
}

impl driver::EndpointOut for Endpoint {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        let i = self.i;
        wait(&EP_WAKERS[i], |s| {
            let ep = s.eps[i];
            if !ep.enabled {
                return Some(Err(EndpointError::Disabled));
            }
            let result = match ep.transfer {
                Transfer::Queued(_) => return None,
                Transfer::Idle => None,
                Transfer::Done(n) => Some(match buf.get_mut(..n) {
                    Some(out) => {
                        copy_out(buffer(i), out);
                        Ok(n)
                    }
                    None => Err(EndpointError::BufferOverflow),
                }),
            };
            // Have the next packet arrive while this one is handled.
            s.queue(i, ep.max_packet);
            result
        })
        .await
    }
}

impl driver::EndpointIn for Endpoint {
    /// Returns once the packet is queued.
    async fn write(&mut self, buf: &[u8]) -> Result<(), EndpointError> {
        let i = self.i;
        if buf.len() > usize::from(self.info.max_packet_size) {
            return Err(EndpointError::BufferOverflow);
        }
        wait(&EP_WAKERS[i], |s| {
            if !s.eps[i].enabled {
                return Some(Err(EndpointError::Disabled));
            }
            if let Transfer::Queued(_) = s.eps[i].transfer {
                return None;
            }
            copy_in(buffer(i), buf);
            s.queue(i, buf.len());
            Some(Ok(()))
        })
        .await
    }
}

/// EP0.
pub struct ControlPipe;

impl ControlPipe {
    async fn data_done(&mut self) -> Result<usize, EndpointError> {
        wait(&EP0_WAKER, |s| {
            if s.ep0_interrupted() {
                return Some(Err(EndpointError::Disabled));
            }
            s.ep0_data.take().map(Ok)
        })
        .await
    }

    async fn status(&mut self, queue: impl FnOnce(&mut State)) {
        let queued = with(|s| {
            let go = !s.ep0_interrupted();
            if go {
                queue(s);
            }
            go
        });
        if queued {
            wait(&EP0_WAKER, |s| {
                (s.ep0_status || s.ep0_interrupted()).then_some(())
            })
            .await;
        }
    }
}

impl driver::ControlPipe for ControlPipe {
    fn max_packet_size(&self) -> usize {
        EP0_PACKET
    }

    async fn setup(&mut self) -> [u8; 8] {
        wait(&EP0_WAKER, |s| s.setup.take()).await
    }

    async fn data_out(
        &mut self,
        buf: &mut [u8],
        _first: bool,
        _last: bool,
    ) -> Result<usize, EndpointError> {
        let length = buf.len().min(EP0_PACKET);
        with(|s| {
            if s.ep0_interrupted() {
                return Err(EndpointError::Disabled);
            }
            s.queue_ep0_data(length, DIR_OUT);
            Ok(())
        })?;
        let n = self.data_done().await?.min(length);
        copy_out(offset_of!(Dma, ep0_buffer), &mut buf[..n]);
        Ok(n)
    }

    async fn data_in(
        &mut self,
        data: &[u8],
        _first: bool,
        last: bool,
    ) -> Result<(), EndpointError> {
        if data.len() > EP0_PACKET {
            return Err(EndpointError::BufferOverflow);
        }
        with(|s| {
            if s.ep0_interrupted() {
                return Err(EndpointError::Disabled);
            }
            copy_in(offset_of!(Dma, ep0_buffer), data);
            s.queue_ep0_data(data.len(), 0);
            Ok(())
        })?;
        self.data_done().await?;
        if last {
            self.status(|s| s.queue_status(DIR_OUT)).await;
        }
        Ok(())
    }

    async fn accept(&mut self) {
        self.status(|s| s.queue_status(0)).await;
    }

    async fn reject(&mut self) {
        with(|s| {
            if !s.ep0_interrupted() {
                s.queue_status(STATUS_STALL);
            }
        });
    }

    async fn accept_set_address(&mut self, address: u8) {
        self.status(|s| s.set_address(address)).await;
    }
}
