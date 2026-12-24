//! SPI master on SPI2, at the pins the Dabao's header has next to each other:
//! PC0 clock, PC1 data out, PC2 data in.
//!
//! `bao1x-bm-hal` has an SPI driver too, but it writes only 12 bits of its DMA
//! addresses, and its writes return before the last bit is on the wire. Here
//! every transfer is full duplex, so the last byte being in means the bus is
//! idle and chip select may rise.
//!
//! Chip select is up to the caller, for example with `embedded-hal-bus`.

use core::convert::Infallible;
use core::ptr::addr_of_mut;
use core::sync::atomic::{Ordering, fence};

use embassy_futures::yield_now;
use embedded_hal_async::spi::{ErrorType, SpiBus};

use crate::hal::gpio::pin::{Alternate, Input, PC00, PC01, PC02, Pin};
use crate::hal::udma::UdmaCtrl;
use crate::pac::{Iox, UdmaSpim2};

/// The longest single DMA transfer: an Ethernet frame fits.
const CHUNK: usize = 2048;
/// Transfers up to this length are over too soon to be worth a task switch.
const SPIN: usize = 32;
/// The UDMA peripheral clock boot1 sets up.
const CLOCK_HZ: u32 = 99_000_000;

/// Set mode and clock divider.
const CMD_CONFIG: u32 = 0;
/// Full duplex, 8 bits a word, most significant bit first.
const CMD_FULL_DUPLEX: u32 = 0xC << 28 | 7 << 16;

#[repr(C, align(4))]
struct Buffers {
    command: u32,
    tx: [u8; CHUNK],
    rx: [u8; CHUNK],
}

#[unsafe(link_section = ".udma_buffers.spi")]
static mut BUFFERS: Buffers = Buffers {
    command: 0,
    tx: [0; CHUNK],
    rx: [0; CHUNK],
};

/// The bus, in SPI mode 0. Owning the peripheral makes it the only user of
/// the DMA buffers.
pub struct Spi {
    regs: UdmaSpim2,
}

impl Spi {
    /// `max_hz` is rounded down to what the clock divider can do, and up to
    /// its slowest, 194 kHz.
    pub fn new(
        regs: UdmaSpim2,
        ctrl: &mut UdmaCtrl,
        sck: Pin<PC00, Input>,
        mosi: Pin<PC01, Input>,
        miso: Pin<PC02, Input>,
        max_hz: u32,
    ) -> Self {
        ctrl.enable_clock::<UdmaSpim2>();
        ctrl.reset_module::<UdmaSpim2>();

        let _: Pin<_, Alternate<2>> = sck.into_mode();
        let _: Pin<_, Alternate<2>> = mosi.into_mode();
        let _: Pin<_, Alternate<2>> = miso.into_mode();
        // The pins are ours, but the register is shared with the rest of port C.
        critical_section::with(|_| {
            // SAFETY: only sets the output enables of the two pins taken above.
            unsafe {
                Iox::steal()
                    .sfr_gpiooe_crgoe2()
                    .modify(|r, w| w.bits(r.bits() | 0b11));
            }
        });

        // Commands are 32-bit words; data is bytes, the reset value.
        // SAFETY: a documented value of the transfer size field.
        regs.reg_cmd_cfg().write(|w| unsafe { w.bits(0b10 << 1) });
        let mut spi = Self { regs };
        let divider = CLOCK_HZ.div_ceil(max_hz.max(1).saturating_mul(2));
        spi.command(CMD_CONFIG | divider.clamp(1, 255));
        while spi.regs.reg_cmd_cfg().read().r_cmd_en().bit_is_set() {
            core::hint::spin_loop();
        }
        spi
    }

    /// Hand one command to the controller, which must be idle.
    fn command(&mut self, command: u32) {
        // SAFETY: `self` is the only user of the buffer, which is DMA-capable
        // and there for good.
        unsafe {
            let at = addr_of_mut!(BUFFERS.command);
            at.write_volatile(command);
            fence(Ordering::SeqCst);
            self.regs.reg_cmd_saddr().write(|w| w.bits(at as u32));
            self.regs.reg_cmd_size().write(|w| w.bits(4));
        }
        fence(Ordering::SeqCst);
        self.regs
            .reg_cmd_cfg()
            .modify(|_, w| w.r_cmd_en().set_bit());
    }

    fn busy(&self) -> bool {
        self.regs.reg_rx_cfg().read().r_rx_en().bit_is_set()
            || self.regs.reg_tx_cfg().read().r_tx_en().bit_is_set()
            || self.regs.reg_cmd_cfg().read().r_cmd_en().bit_is_set()
    }

    /// Exchange up to [`CHUNK`] bytes. `fill` prepares what to send.
    async fn exchange(&mut self, len: usize, fill: impl FnOnce(&mut [u8])) -> &[u8] {
        // A transfer whose future was dropped may still be running.
        while self.busy() {
            yield_now().await;
        }
        // SAFETY: DMA is idle and `self` is the buffers' only user.
        unsafe {
            let tx = addr_of_mut!(BUFFERS.tx);
            fill(&mut (&mut *tx)[..len]);
            fence(Ordering::SeqCst);
            let rx = addr_of_mut!(BUFFERS.rx);
            self.regs.reg_rx_saddr().write(|w| w.bits(rx as u32));
            self.regs.reg_rx_size().write(|w| w.bits(len as u32));
            self.regs.reg_tx_saddr().write(|w| w.bits(tx as u32));
            self.regs.reg_tx_size().write(|w| w.bits(len as u32));
        }
        fence(Ordering::SeqCst);
        self.regs.reg_rx_cfg().modify(|_, w| w.r_rx_en().set_bit());
        self.regs.reg_tx_cfg().modify(|_, w| w.r_tx_en().set_bit());
        self.command(CMD_FULL_DUPLEX | (len as u32 - 1));
        while self.busy() {
            if len > SPIN {
                yield_now().await;
            }
        }
        fence(Ordering::SeqCst);
        // SAFETY: DMA is done, and the borrow of `self` keeps it that way.
        unsafe { &(&*addr_of_mut!(BUFFERS.rx))[..len] }
    }
}

impl ErrorType for Spi {
    type Error = Infallible;
}

impl SpiBus for Spi {
    async fn read(&mut self, words: &mut [u8]) -> Result<(), Infallible> {
        for chunk in words.chunks_mut(CHUNK) {
            let received = self.exchange(chunk.len(), |tx| tx.fill(0)).await;
            chunk.copy_from_slice(received);
        }
        Ok(())
    }

    async fn write(&mut self, words: &[u8]) -> Result<(), Infallible> {
        for chunk in words.chunks(CHUNK) {
            self.exchange(chunk.len(), |tx| tx.copy_from_slice(chunk))
                .await;
        }
        Ok(())
    }

    async fn transfer(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), Infallible> {
        let both = read.len().min(write.len());
        let (read, read_rest) = read.split_at_mut(both);
        let (write, write_rest) = write.split_at(both);
        for (r, w) in read.chunks_mut(CHUNK).zip(write.chunks(CHUNK)) {
            r.copy_from_slice(self.exchange(w.len(), |tx| tx.copy_from_slice(w)).await);
        }
        self.read(read_rest).await?;
        self.write(write_rest).await
    }

    async fn transfer_in_place(&mut self, words: &mut [u8]) -> Result<(), Infallible> {
        for chunk in words.chunks_mut(CHUNK) {
            let received = self
                .exchange(chunk.len(), |tx| tx.copy_from_slice(chunk))
                .await;
            chunk.copy_from_slice(received);
        }
        Ok(())
    }

    /// Transfers are complete when they return.
    async fn flush(&mut self) -> Result<(), Infallible> {
        Ok(())
    }
}
