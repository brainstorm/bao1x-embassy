//! The on-chip RRAM as storage.
//!
//! # What can go wrong
//!
//! boot0, boot1 and the security area share the array with user data, and a
//! stray write to any of them can destroy the board for good. So:
//!
//! * Addresses are offsets into the storage area, `0x6016_0000..0x603D_A000`.
//!   The bootloaders, the running image and the security area cannot be
//!   named, and [`write_page`] checks the final address once more.
//! * The controller commits to the last RRAM address touched, and an
//!   instruction fetch is a touch. The commit sequence runs from RAM, in one
//!   `asm!` block, with interrupts off.
//! * The controller's registers are only ever written, with constants that
//!   keep its access protection on. Reading them from application code has
//!   been reported to trip the tamper counter.

use core::ops::Range;

use embedded_storage::nor_flash::{
    ErrorType, NorFlash, NorFlashError, NorFlashErrorKind, ReadNorFlash,
};

use crate::{hal, pac};

const STORAGE_START: usize = 0x6016_0000;
const STORAGE_END: usize = 0x603D_A000;

/// Size of the storage area.
pub const STORAGE_SIZE: u32 = (STORAGE_END - STORAGE_START) as u32;
/// Bytes written at a time by the hardware.
pub const PAGE: usize = 32;

/// Access protection, set on every write of the control register.
const SECURITY_MODE: u32 = 0xFC00;
const CR_NORMAL: u32 = SECURITY_MODE;
const CR_COMMAND: u32 = SECURITY_MODE | 2;
const CMD_LOAD_BUFFER: u32 = 0x5200;
const CMD_WRITE_BUFFER: u32 = 0x9528;
const ATTEMPTS: usize = 2;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    OutOfBounds,
    NotAligned,
    /// The data read back differs from what was written.
    Verify,
}

impl NorFlashError for Error {
    fn kind(&self) -> NorFlashErrorKind {
        match self {
            Error::OutOfBounds => NorFlashErrorKind::OutOfBounds,
            Error::NotAligned => NorFlashErrorKind::NotAligned,
            Error::Verify => NorFlashErrorKind::Other,
        }
    }
}

#[repr(C, align(32))]
struct Page([u8; PAGE]);

/// Part of the storage area, addressed from 0.
pub struct Storage {
    _rrc: pac::Rrc,
    start: usize,
    len: usize,
}

impl Storage {
    /// `range` is in bytes from the start of the storage area and must be
    /// page-aligned.
    pub fn new(rrc: pac::Rrc, range: Range<u32>) -> Result<Self, Error> {
        if range.start >= range.end || range.end > STORAGE_SIZE {
            return Err(Error::OutOfBounds);
        }
        if !(range.start as usize).is_multiple_of(PAGE)
            || !(range.end as usize).is_multiple_of(PAGE)
        {
            return Err(Error::NotAligned);
        }
        Ok(Self {
            _rrc: rrc,
            start: STORAGE_START + range.start as usize,
            len: (range.end - range.start) as usize,
        })
    }

    fn address(&self, offset: u32, len: usize) -> Result<usize, Error> {
        let offset = offset as usize;
        match offset.checked_add(len) {
            Some(end) if end <= self.len => Ok(self.start + offset),
            _ => Err(Error::OutOfBounds),
        }
    }

    /// Replace `len` bytes at `offset`, `source` giving each one by its index.
    fn update(
        &mut self,
        offset: u32,
        len: usize,
        source: impl Fn(usize) -> u8,
    ) -> Result<(), Error> {
        let start = self.address(offset, len)?;
        let end = start + len;
        let mut page = start - start % PAGE;
        while page < end {
            let old = read_page(page);
            let mut new = Page(old.0);
            for (i, byte) in new.0.iter_mut().enumerate() {
                let at = page + i;
                if (start..end).contains(&at) {
                    *byte = source(at - start);
                }
            }
            if new.0 != old.0 {
                write_page(page, &new)?;
            }
            page += PAGE;
        }
        Ok(())
    }
}

fn read_bytes(address: usize, out: &mut [u8]) {
    hal::flush_data_cache();
    for (i, byte) in out.iter_mut().enumerate() {
        // SAFETY: callers pass a range inside the storage area, which is
        // always mapped and readable.
        *byte = unsafe { ((address + i) as *const u8).read_volatile() };
    }
}

fn read_page(address: usize) -> Page {
    let mut page = Page([0; PAGE]);
    read_bytes(address, &mut page.0);
    page
}

fn write_page(address: usize, page: &Page) -> Result<(), Error> {
    if !(STORAGE_START..=STORAGE_END - PAGE).contains(&address) {
        return Err(Error::OutOfBounds);
    }
    if !address.is_multiple_of(PAGE) {
        return Err(Error::NotAligned);
    }
    for _ in 0..ATTEMPTS {
        // SAFETY: the address was just checked, `page` is in RAM and aligned,
        // and nothing else runs until the commit is over.
        critical_section::with(|_| unsafe {
            commit(
                address as *mut u32,
                page.0.as_ptr().cast(),
                control_register(),
            )
        });
        if read_page(address).0 == page.0 {
            return Ok(());
        }
    }
    Err(Error::Verify)
}

fn control_register() -> *mut u32 {
    // SAFETY: takes the address of the register without accessing it.
    unsafe { (*pac::Rrc::ptr()).sfr_rrccr().as_ptr() }
}

/// Stage 32 bytes and commit them to `page`.
///
/// In `.data`, so it runs from RAM: nothing may touch RRAM between the first
/// store and the last but the stores themselves.
///
/// # Safety
///
/// `page` must be a page of the storage area, `data` must be 8 aligned words
/// in RAM, `control` the RRC control register, and interrupts must be off.
#[unsafe(link_section = ".data.rram_commit")]
#[inline(never)]
unsafe extern "C" fn commit(page: *mut u32, data: *const u32, control: *mut u32) {
    // SAFETY: per the contract above.
    unsafe {
        core::arch::asm!(
            "fence",
            "sw {normal}, 0({control})",
            "fence",
            "lw {t}, 0({data})",
            "sw {t}, 0({page})",
            "fence",
            "lw {t}, 4({data})",
            "sw {t}, 4({page})",
            "fence",
            "lw {t}, 8({data})",
            "sw {t}, 8({page})",
            "fence",
            "lw {t}, 12({data})",
            "sw {t}, 12({page})",
            "fence",
            "lw {t}, 16({data})",
            "sw {t}, 16({page})",
            "fence",
            "lw {t}, 20({data})",
            "sw {t}, 20({page})",
            "fence",
            "lw {t}, 24({data})",
            "sw {t}, 24({page})",
            "fence",
            "lw {t}, 28({data})",
            "sw {t}, 28({page})",
            "fence",
            "sw {command}, 0({control})",
            "fence",
            "sw {load}, 0({page})",
            "fence",
            "sw {write}, 0({page})",
            "fence",
            "sw {normal}, 0({control})",
            "fence",
            // Drop what the caches hold of the page.
            "fence.i",
            ".word 0x500f",
            "nop",
            "nop",
            "nop",
            "nop",
            "nop",
            t = out(reg) _,
            page = in(reg) page,
            data = in(reg) data,
            control = in(reg) control,
            normal = in(reg) CR_NORMAL,
            command = in(reg) CR_COMMAND,
            load = in(reg) CMD_LOAD_BUFFER,
            write = in(reg) CMD_WRITE_BUFFER,
            options(nostack),
        );
    }
}

impl ErrorType for Storage {
    type Error = Error;
}

impl ReadNorFlash for Storage {
    const READ_SIZE: usize = 1;

    fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Error> {
        read_bytes(self.address(offset, bytes.len())?, bytes);
        Ok(())
    }

    fn capacity(&self) -> usize {
        self.len
    }
}

/// RRAM needs no erase. [`erase`](NorFlash::erase) writes `0xFF` for code that
/// expects flash, and pages that already hold the right bytes are left alone.
impl NorFlash for Storage {
    const WRITE_SIZE: usize = 1;
    const ERASE_SIZE: usize = PAGE;

    fn erase(&mut self, from: u32, to: u32) -> Result<(), Error> {
        if !(from as usize).is_multiple_of(PAGE) || !(to as usize).is_multiple_of(PAGE) {
            return Err(Error::NotAligned);
        }
        let len = to.checked_sub(from).ok_or(Error::OutOfBounds)?;
        self.update(from, len as usize, |_| 0xFF)
    }

    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Error> {
        self.update(offset, bytes.len(), |i| bytes[i])
    }
}
