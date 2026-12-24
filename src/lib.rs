//! Embassy drivers for the Baochip-1x that `bao1x-bm-hal` does not have.
//!
//! * [`usb`]: `embassy-usb` driver for the Corigine device controller
//! * [`trng`]: random numbers from the hardware TRNG, through a CSPRNG
//! * [`rram`]: `embedded-storage` access to the on-chip non-volatile memory
//! * [`uart`]: a UART whose receiver runs continuously into a DMA ring
//! * [`spi`]: an SPI master
//! * [`gpio`]: waiting for a pin's level
//!
//! Pins, clocks, interrupt dispatch and the `embassy-time` driver come from
//! [`hal`]. All `unsafe` is in here; the public API is safe.
#![no_std]

pub mod gpio;
pub mod rram;
pub mod spi;
pub mod trng;
pub mod uart;
pub mod usb;

pub use bao1x_bm_hal as hal;
pub use bao1x_bm_hal::pac;

use core::arch::{asm, global_asm};

// The first instruction of the image, for a boot1 that starts it there. See
// `bao1x.x`.
global_asm!(
    ".section .bao1x_entry, \"ax\"",
    ".option push",
    ".option norvc",
    "la t0, _start",
    "jr t0",
    ".option pop",
    ".previous",
);

/// Take the peripherals and silence whatever boot1 left running.
///
/// Call first in `main`. boot1 uses interrupts of its own, and one still
/// enabled when this image unmasks external interrupts would land in the
/// default handler.
///
/// Returns `None` if the peripherals were already taken.
pub fn init() -> Option<pac::Peripherals> {
    let p = pac::Peripherals::take()?;
    // SAFETY: 0xBC0 is VexRiscv's external interrupt mask. Clearing it only
    // masks banks, and nothing in this image has enabled one yet.
    unsafe { asm!("csrw 0xBC0, zero") };
    // SAFETY: zero disables every event of the USB bank.
    p.irqarray1.ev_enable().write(|w| unsafe { w.bits(0) });
    Some(p)
}

/// Reset the chip, which starts boot1.
pub fn reset() -> ! {
    // SAFETY: a single write of the documented reset key, valid at any time.
    unsafe {
        (*pac::Sysctrl::ptr())
            .sfr_rcurst0()
            .write(|w| w.bits(0x55AA))
    };
    loop {
        core::hint::spin_loop();
    }
}
