//! Exercises every driver and reports over a USB serial port.
//!
//! Send `!r` to reset into boot1, `!s` for a storage test (writes 64 bytes at
//! storage offset 0x10_0000), `!u` to send a line on UART2 and show the
//! receive registers, `!b` for 256 KiB of counting bytes, `!i` to time an SPI
//! transfer and compare what comes back (join PC1 and PC2 for a loopback), `!g`
//! for the interrupt of PC7, which it drives itself: leave that pin open. The `!` keeps a
//! terminal that echoes this output back from triggering commands. Resets by itself if no host configures the device
//! within 20 s, so a board with bootwait enabled can be flashed again.
#![no_std]
#![no_main]

use bao1x_embassy::gpio::AsyncInput;
use bao1x_embassy::hal::gpio::Pins;
use bao1x_embassy::hal::gpio::pin::{Output, PC13, Pin};
use bao1x_embassy::hal::udma::UdmaCtrl;
use bao1x_embassy::pac::Iox;
use bao1x_embassy::rram::Storage;
use bao1x_embassy::spi::Spi;
use bao1x_embassy::trng::Trng;
use bao1x_embassy::uart::{self, DataBits, Rx, Tx};
use bao1x_embassy::{init, reset, usb};
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_futures::select::{Either3, select3};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use embassy_usb::UsbDevice;
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embedded_hal_async::digital::Wait;
use embedded_hal_async::spi::SpiBus;
use embedded_io_async::{Read, Write};
use embedded_storage::nor_flash::{NorFlash, ReadNorFlash};
use static_cell::StaticCell;

type Usb = usb::Driver<Pin<PC13, Output>>;

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    reset()
}

#[embassy_executor::task]
async fn usb_task(mut device: UsbDevice<'static, Usb>) {
    device.run().await;
}

struct Line {
    buf: [u8; 256],
    len: usize,
}
impl core::fmt::Write for Line {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let n = s.len().min(self.buf.len() - self.len);
        self.buf[self.len..self.len + n].copy_from_slice(&s.as_bytes()[..n]);
        self.len += n;
        Ok(())
    }
}

macro_rules! say {
    ($acm:expr, $($arg:tt)*) => {{
        use core::fmt::Write as _;
        let mut line = Line { buf: [0; 256], len: 0 };
        let _ = write!(line, $($arg)*);
        let _ = write!(line, "\r\n");
        for chunk in line.buf[..line.len].chunks(63) {
            let _ = $acm.write_packet(chunk).await;
        }
    }};
}

fn storage_test(storage: &mut Storage) -> Result<(), bao1x_embassy::rram::Error> {
    // Unaligned on purpose, and across two pages.
    let pattern: [u8; 40] = core::array::from_fn(|i| i as u8 ^ 0xA5);
    let mut back = [0; 64];
    storage.erase(0, 64)?;
    storage.read(0, &mut back)?;
    if back != [0xFF; 64] {
        return Err(bao1x_embassy::rram::Error::Verify);
    }
    storage.write(5, &pattern)?;
    storage.read(0, &mut back)?;
    let around = back[..5].iter().chain(&back[45..]).all(|&b| b == 0xFF);
    if back[5..45] != pattern || !around {
        return Err(bao1x_embassy::rram::Error::Verify);
    }
    storage.erase(0, 64)
}

/// Pull PC7 low, or let go of it.
fn drive_pc7(low: bool) {
    critical_section::with(|_| {
        // SAFETY: only touches PC7, which nothing else here drives.
        unsafe {
            let iox = Iox::steal();
            iox.sfr_gpioout_crgo2()
                .modify(|r, w| w.bits(r.bits() & !(1 << 7)));
            iox.sfr_gpiooe_crgoe2().modify(|r, w| {
                w.bits(if low {
                    r.bits() | 1 << 7
                } else {
                    r.bits() & !(1 << 7)
                })
            });
        }
    });
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = init().unwrap();
    let pins = Pins::new(p.iox);

    static CONFIG: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL: StaticCell<[u8; 64]> = StaticCell::new();
    static ACM: StaticCell<State> = StaticCell::new();
    let driver = usb::Driver::new(p.irqarray1, pins.pc13.into_output(), usb::Config::default());
    let mut config = embassy_usb::Config::new(0xc0de, 0xcafe);
    config.product = Some("bao1x-embassy selftest");
    let mut builder = embassy_usb::Builder::new(
        driver,
        config,
        CONFIG.init([0; 256]),
        BOS.init([0; 256]),
        &mut [],
        CONTROL.init([0; 64]),
    );
    let mut acm = CdcAcmClass::new(&mut builder, ACM.init(State::new()), 64);
    spawner.spawn(usb_task(builder.build()).unwrap());

    let mut trng = Trng::new(p.trng);
    let mut storage = Storage::new(p.rrc, 0x10_0000..0x10_1000).unwrap();
    let mut ctrl = UdmaCtrl::new(p.udma_ctrl);
    let (mut tx, mut rx): (Tx, Rx) = uart::open(
        p.udma_uart_2,
        &mut ctrl,
        pins.pb13.into_mode(),
        pins.pb14.into_mode(),
        uart::Config {
            baud: 115_200,
            data_bits: DataBits::Eight,
            even_parity: false,
            two_stop_bits: false,
        },
    )
    .unwrap();

    let mut miso = pins.pc02;
    miso.set_pullup(true);
    let mut spi = Spi::new(
        p.udma_spim_2,
        &mut ctrl,
        pins.pc00,
        pins.pc01,
        miso,
        25_000_000,
    );
    let mut pc7 = pins.pc07;
    pc7.set_pullup(true);
    let mut pc7 = AsyncInput::new(pc7).unwrap();

    if with_timeout(Duration::from_secs(20), acm.wait_connection())
        .await
        .is_err()
    {
        reset();
    }

    let mut command = [0; 64];
    let mut serial = [0; 64];
    let mut seconds = 0u32;
    let mut spi_buf: Option<&'static mut [u8; 2048]> = None;
    loop {
        match select3(
            Timer::after_secs(1),
            acm.read_packet(&mut command),
            rx.read(&mut serial),
        )
        .await
        {
            Either3::First(()) => {
                seconds += 1;
                let mut random = [0u8; 16];
                let filled = trng.as_mut().map(|t| (t.raw(), t.fill_bytes(&mut random)));
                say!(
                    acm,
                    "tick {seconds} ms={} raw/fill={filled:x?} {random:02x?}",
                    Instant::now().as_millis()
                );
            }
            Either3::Second(Ok(n)) => {
                for pair in command[..n].windows(2).filter(|p| p[0] == b'!') {
                    match pair[1] {
                        b'r' => {
                            say!(acm, "reset");
                            Timer::after_millis(50).await;
                            reset()
                        }
                        b's' => {
                            let r = storage_test(&mut storage);
                            say!(acm, "storage: {r:?}")
                        }
                        b'b' => {
                            let start = Instant::now();
                            let mut packet = [0u8; 64];
                            for i in 0..4096u32 {
                                packet.fill(i as u8);
                                let _ = acm.write_packet(&packet).await;
                            }
                            say!(
                                acm,
                                "\r\nbulk: 256 KiB in {} ms",
                                start.elapsed().as_millis()
                            );
                        }
                        b'i' => {
                            static BUF: StaticCell<[u8; 2048]> = StaticCell::new();
                            let buf = match &mut spi_buf {
                                Some(buf) => buf,
                                none => none.insert(BUF.init([0; 2048])),
                            };
                            for len in [1, 32, 1514, 2048] {
                                for (i, b) in buf.iter_mut().enumerate() {
                                    *b = (i * 7) as u8 ^ 0x5A;
                                }
                                let start = Instant::now();
                                for _ in 0..20 {
                                    let _ = spi.write(&buf[..len]).await;
                                }
                                let us = start.elapsed().as_micros() / 20;
                                let _ = spi.transfer_in_place(&mut buf[..len]).await;
                                let same = buf[..len]
                                    .iter()
                                    .enumerate()
                                    .filter(|&(i, &b)| b == (i * 7) as u8 ^ 0x5A)
                                    .count();
                                let ones = buf[..len].iter().filter(|&&b| b == 0xFF).count();
                                say!(acm, "spi {len}: {us} us, back {same}, 0xFF {ones}");
                            }
                        }
                        b'g' => {
                            for low in [true, false] {
                                let start = Instant::now();
                                let wait = async {
                                    if low {
                                        let _ = pc7.wait_for_low().await;
                                    } else {
                                        let _ = pc7.wait_for_high().await;
                                    }
                                    start.elapsed().as_micros()
                                };
                                let change = async {
                                    Timer::after_millis(20).await;
                                    drive_pc7(low);
                                };
                                let r = with_timeout(Duration::from_secs(1), join(wait, change));
                                let r = r.await.map(|(us, ())| us);
                                say!(acm, "gpio low={low}: {r:?} us after 20 ms");
                            }
                        }
                        b'u' => {
                            let r = tx.write_all(b"hello from uart2\r\n").await;
                            say!(acm, "uart tx {r:?} rx regs {:x?}", rx.debug());
                        }
                        _ => {}
                    }
                }
            }
            Either3::Second(Err(_)) => {
                let _ = with_timeout(Duration::from_secs(20), acm.wait_connection()).await;
            }
            Either3::Third(r) => {
                let n = r.unwrap_or(0);
                say!(
                    acm,
                    "uart rx {r:?}: {:?}",
                    core::str::from_utf8(&serial[..n])
                );
            }
        }
    }
}
