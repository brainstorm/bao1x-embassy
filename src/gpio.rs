//! Waiting for a pin's level, through the GPIO interrupt.
//!
//! The chip watches up to eight pins at a time, one per slot. The interrupts
//! are level triggered and switch themselves off when they fire, so a level
//! that is there before the wait starts is not missed.

use core::convert::Infallible;
use core::future::poll_fn;
use core::sync::atomic::{AtomicU8, Ordering};
use core::task::Poll;

use embassy_sync::waitqueue::AtomicWaker;
use embedded_hal::digital::{ErrorType, InputPin};
use embedded_hal_async::digital::Wait;

use crate::hal::gpio::pin::{self, Input, Pin, PinId};
use crate::hal::interrupt;
use crate::pac::interrupt::ExternalInterrupt;
use crate::pac::{Iox, Irqarray10};

const SLOTS: usize = 8;
static NEXT_SLOT: AtomicU8 = AtomicU8::new(0);
static WAKERS: [AtomicWaker; SLOTS] = [const { AtomicWaker::new() }; SLOTS];

const MODE_HIGH: u32 = 2 << 7;
const MODE_LOW: u32 = 3 << 7;
const ENABLE: u32 = 1 << 9;

/// A pin the interrupt can watch.
pub trait InterruptPin: PinId {
    /// 16 per port, port A first.
    const SELECT: u32;
}

macro_rules! interrupt_pins {
    ($($pin:ident = $select:expr),* $(,)?) => {
        $(impl InterruptPin for pin::$pin { const SELECT: u32 = $select; })*
    };
}

// The Dabao's header.
interrupt_pins! {
    PB01 = 17, PB02 = 18, PB03 = 19, PB04 = 20, PB05 = 21,
    PB11 = 27, PB12 = 28, PB13 = 29, PB14 = 30,
    PC00 = 32, PC01 = 33, PC02 = 34, PC03 = 35, PC07 = 39,
    PC08 = 40, PC09 = 41, PC10 = 42, PC11 = 43, PC12 = 44,
}

/// The eight slots' control registers follow each other.
fn slot_register(slot: usize) -> *mut u32 {
    debug_assert!(slot < SLOTS);
    // SAFETY: the address stays inside the register block.
    unsafe { (*Iox::ptr()).sfr_intcr_crint0().as_ptr().add(slot) }
}

#[unsafe(no_mangle)]
#[allow(non_snake_case)]
fn irqarray10() {
    // SAFETY: this handler is the only user of the bank, and slots are only
    // changed here and in critical sections.
    unsafe {
        for (slot, waker) in WAKERS.iter().enumerate() {
            // Which slot fired does not matter: the futures look at their pin.
            let register = slot_register(slot);
            if register.read_volatile() & ENABLE != 0 {
                register.write_volatile(0);
                waker.wake();
            }
        }
        let iox = &*Iox::ptr();
        let fired = iox.sfr_intfr().read().bits();
        iox.sfr_intfr().write(|w| w.bits(fired));
        let bank = &*Irqarray10::ptr();
        let pending = bank.ev_pending().read().bits();
        bank.ev_pending().write(|w| w.bits(pending));
    }
}

/// An input that can be waited for.
pub struct AsyncInput<I: InterruptPin> {
    pin: Pin<I, Input>,
    slot: usize,
}

impl<I: InterruptPin> AsyncInput<I> {
    /// Takes one of the eight slots for good; `None` if they are all in use.
    pub fn new(pin: Pin<I, Input>) -> Option<Self> {
        let slot = NEXT_SLOT
            .try_update(Ordering::Relaxed, Ordering::Relaxed, |n| {
                (usize::from(n) < SLOTS).then_some(n + 1)
            })
            .ok()?;
        critical_section::with(|_| {
            // SAFETY: turns on the one event `irqarray10` handles.
            unsafe {
                (*Irqarray10::ptr())
                    .ev_enable()
                    .modify(|_, w| w.ioxirq().set_bit());
            }
            interrupt::enable(ExternalInterrupt::irqarray10);
        });
        Some(Self {
            pin,
            slot: usize::from(slot),
        })
    }

    async fn wait_for(&mut self, high: bool) {
        let mode = if high { MODE_HIGH } else { MODE_LOW };
        poll_fn(|cx| {
            WAKERS[self.slot].register(cx.waker());
            if self.pin.is_high() == Ok(high) {
                return Poll::Ready(());
            }
            critical_section::with(|_| {
                // SAFETY: the slot is this pin's own.
                unsafe { slot_register(self.slot).write_volatile(I::SELECT | mode | ENABLE) }
            });
            Poll::Pending
        })
        .await;
    }
}

impl<I: InterruptPin> ErrorType for AsyncInput<I> {
    type Error = Infallible;
}

impl<I: InterruptPin> InputPin for AsyncInput<I> {
    fn is_high(&mut self) -> Result<bool, Infallible> {
        self.pin.is_high()
    }

    fn is_low(&mut self) -> Result<bool, Infallible> {
        self.pin.is_low()
    }
}

/// Edges are two levels in a row, so pulses shorter than a task switch can be
/// missed.
impl<I: InterruptPin> Wait for AsyncInput<I> {
    async fn wait_for_high(&mut self) -> Result<(), Infallible> {
        self.wait_for(true).await;
        Ok(())
    }

    async fn wait_for_low(&mut self) -> Result<(), Infallible> {
        self.wait_for(false).await;
        Ok(())
    }

    async fn wait_for_rising_edge(&mut self) -> Result<(), Infallible> {
        self.wait_for(false).await;
        self.wait_for(true).await;
        Ok(())
    }

    async fn wait_for_falling_edge(&mut self) -> Result<(), Infallible> {
        self.wait_for(true).await;
        self.wait_for(false).await;
        Ok(())
    }

    async fn wait_for_any_edge(&mut self) -> Result<(), Infallible> {
        let high = self.pin.is_high()?;
        self.wait_for(!high).await;
        Ok(())
    }
}
