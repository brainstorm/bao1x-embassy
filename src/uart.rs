//! UART whose receiver runs continuously into a DMA ring.
//!
//! `bao1x-bm-hal`'s async `read` starts a transfer of the length asked for
//! and returns once all of it is in, which suits neither a console (a short
//! reply never arrives) nor a busy line (nothing receives between two reads).
//! Here DMA fills a ring for as long as the port exists and
//! [`Rx`] hands out whatever has arrived.
//!
//! The ring has no "some bytes are in" interrupt, so [`Rx`] looks at it every
//! [`POLL`] while it is empty.

use core::ptr::addr_of_mut;
use core::sync::atomic::{AtomicBool, Ordering, fence};

use embassy_time::{Duration, Timer};
use embedded_io_async::{ErrorKind, ErrorType, Read, Write};

use crate::hal::fugit::RateExtU32;
use crate::hal::uart::{Uart, UartConfig, UartInstance, UartPins};
use crate::hal::udma::UdmaCtrl;
use crate::hal::udma_buffer;
use crate::pac::udma_uart_0::RegisterBlock;

/// Received bytes held while nobody reads: 350 ms at 115200 baud.
const RING: usize = 4096;
const TX: usize = 256;
/// How often an empty ring is looked at.
pub const POLL: Duration = Duration::from_millis(2);
/// The UDMA peripheral clock boot1 sets up.
const CLOCK_HZ: u32 = 99_000_000;

#[repr(C, align(4))]
struct Buffers {
    ring: [u8; RING],
    tx: [u8; TX],
}

#[unsafe(link_section = ".udma_buffers.uart")]
static mut BUFFERS: Buffers = Buffers {
    ring: [0; RING],
    tx: [0; TX],
};
static TAKEN: AtomicBool = AtomicBool::new(false);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DataBits {
    Five,
    Six,
    Seven,
    Eight,
}

/// Line settings. The hardware has even parity or none.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    pub baud: u32,
    pub data_bits: DataBits,
    pub even_parity: bool,
    pub two_stop_bits: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Bytes arrived faster than they could be stored.
    Overrun,
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("receive overrun")
    }
}
impl core::error::Error for Error {}
impl embedded_io_async::Error for Error {
    fn kind(&self) -> ErrorKind {
        ErrorKind::Other
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OpenError {
    /// The clock cannot be divided down (or up) to the baud rate.
    Baud,
    /// The buffers serve one port, and it is open already.
    InUse,
}

/// The clock divider nearest to `baud`.
fn divider(baud: u32) -> Option<u16> {
    CLOCK_HZ
        .saturating_add(baud / 2)
        .checked_div(baud)
        .and_then(|d| u16::try_from(d).ok())
        .filter(|&d| d >= 4)
}

/// Whether [`open`] accepts `baud`.
#[must_use]
pub fn supports_baud(baud: u32) -> bool {
    divider(baud).is_some()
}

/// Open a port and start receiving.
// `udma_buffer!` expands to a `take` that hands out `&mut` from `&self`.
#[allow(clippy::mut_from_ref)]
pub fn open<I, R, T>(
    regs: I,
    ctrl: &mut UdmaCtrl,
    rx: R,
    tx: T,
    config: Config,
) -> Result<(Tx, Rx), OpenError>
where
    I: UartInstance,
    (R, T): UartPins<I>,
    R: crate::hal::uart::RxPin<I>,
    T: crate::hal::uart::TxPin<I>,
{
    udma_buffer!(UNUSED_RX, 4);
    udma_buffer!(UNUSED_TX, 4);

    let divider = divider(config.baud).ok_or(OpenError::Baud)?;
    if TAKEN.swap(true, Ordering::Relaxed) {
        return Err(OpenError::InUse);
    }

    let block: *const RegisterBlock = &*regs;
    // The HAL's constructor for the clock gate, the module reset and the pins.
    // Its own buffers stay unused: it writes only 12 bits of their address.
    let (Some(unused_rx), Some(unused_tx)) = (UNUSED_RX.take(), UNUSED_TX.take()) else {
        return Err(OpenError::InUse);
    };
    let mut hal_config = UartConfig::default();
    hal_config.baud = config.baud.Hz();
    let _ = Uart::new(
        regs,
        ctrl,
        rx,
        tx,
        unused_rx,
        unused_tx,
        hal_config,
        CLOCK_HZ.Hz(),
    );

    // SAFETY: the peripheral was moved in, so these handles are its only
    // users, and `Tx` and `Rx` keep to their own registers.
    let regs: &'static RegisterBlock = unsafe { &*block };
    // SAFETY: valid field values for this register.
    regs.reg_uart_setup().modify(|_, w| unsafe {
        w.r_uart_div()
            .bits(divider)
            .r_uart_bits()
            .bits(config.data_bits as u8)
            .r_uart_parity_en()
            .bit(config.even_parity)
            .r_uart_stop_bits()
            .bit(config.two_stop_bits)
    });

    let ring = addr_of_mut!(BUFFERS).cast::<u8>();
    // SAFETY: the ring is DMA-capable memory reserved for this for good.
    unsafe {
        regs.reg_rx_saddr().write(|w| w.bits(ring as u32));
        regs.reg_rx_size().write(|w| w.bits(RING as u32));
    }
    fence(Ordering::SeqCst);
    regs.reg_rx_cfg()
        .modify(|_, w| w.r_rx_continuous().set_bit().r_rx_en().set_bit());

    // Ten bit times a byte.
    let byte_us = (10_000_000 / config.baud).max(1);
    Ok((
        Tx { regs, byte_us },
        Rx {
            regs,
            ring,
            read: 0,
        },
    ))
}

/// The sending half.
pub struct Tx {
    regs: &'static RegisterBlock,
    byte_us: u32,
}

impl Tx {
    fn busy(&self) -> bool {
        self.regs.reg_tx_cfg().read().r_tx_en().bit_is_set()
    }

    async fn idle(&self) {
        while self.busy() {
            Timer::after_micros(u64::from(self.byte_us.clamp(20, 1000))).await;
        }
    }
}

impl ErrorType for Tx {
    type Error = Error;
}

impl Write for Tx {
    /// Returns once `buf` is handed to DMA.
    async fn write(&mut self, buf: &[u8]) -> Result<usize, Error> {
        if buf.is_empty() {
            return Ok(0);
        }
        self.idle().await;
        let n = buf.len().min(TX);
        // SAFETY: DMA is idle and `Tx` is the buffer's only user.
        unsafe {
            let tx = addr_of_mut!(BUFFERS.tx).cast::<u8>();
            tx.copy_from_nonoverlapping(buf.as_ptr(), n);
            fence(Ordering::SeqCst);
            self.regs.reg_tx_saddr().write(|w| w.bits(tx as u32));
            self.regs.reg_tx_size().write(|w| w.bits(n as u32));
        }
        fence(Ordering::SeqCst);
        self.regs.reg_tx_cfg().modify(|_, w| w.r_tx_en().set_bit());
        Ok(n)
    }

    async fn flush(&mut self) -> Result<(), Error> {
        self.idle().await;
        Ok(())
    }
}

/// The receiving half.
pub struct Rx {
    regs: &'static RegisterBlock,
    ring: *const u8,
    read: usize,
}

impl Rx {
    /// Where DMA writes next.
    fn write_index(&self) -> usize {
        let at = self.regs.reg_rx_saddr().read().bits() as usize & 0xFFFF;
        let base = self.ring as usize & 0xFFFF;
        match at.checked_sub(base) {
            Some(i) if i < RING => i,
            // Between two laps.
            _ => 0,
        }
    }

    /// Raw receive registers: address, bytes left, configuration.
    #[doc(hidden)]
    pub fn debug(&self) -> [u32; 4] {
        [
            self.ring as u32,
            self.regs.reg_rx_saddr().read().bits(),
            self.regs.reg_rx_size().read().bits(),
            self.regs.reg_rx_cfg().read().bits(),
        ]
    }
}

impl ErrorType for Rx {
    type Error = Error;
}

impl Read for Rx {
    /// Waits for at least one byte and returns what is there.
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Error> {
        if buf.is_empty() {
            return Ok(0);
        }
        loop {
            if self.regs.reg_error().read().r_err_overflow().bit_is_set() {
                return Err(Error::Overrun);
            }
            let write = self.write_index();
            if write != self.read {
                // Up to the end of the ring; the rest comes with the next call.
                let end = if write > self.read { write } else { RING };
                let n = (end - self.read).min(buf.len());
                fence(Ordering::SeqCst);
                for (i, byte) in buf[..n].iter_mut().enumerate() {
                    // SAFETY: inside the ring, and DMA has moved past it.
                    *byte = unsafe { self.ring.add(self.read + i).read_volatile() };
                }
                self.read = (self.read + n) % RING;
                return Ok(n);
            }
            Timer::after(POLL).await;
        }
    }
}
