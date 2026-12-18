// SPDX-License-Identifier: GPL-3.0-or-later
//! ILI9488 320x480 LCD on SPI1, which it shares with the SD card (and the XPT2046 touch
//! controller), drawn by the CPU in 18-bit colour (the ILI9488 takes 3 bytes a pixel over SPI).
//!
//! Pins as the board's LovyanGFX setup: SCLK GPIO10, MOSI GPIO11, MISO GPIO12, CS GPIO9, DC GPIO8,
//! RST GPIO15, backlight GPIO18 (high = on), touch CS GPIO16.  The pins are made outputs by the
//! caller; this module drives them through SIO.
//!
//! Sharing SPI1: the SD card's driver owns the SPI peripheral and expects to find its clock and
//! format as it left them.  Each display transfer, made only between card operations, waits for
//! the bus to go idle, saves the clock and format registers, sets its own, and afterwards empties
//! the receive FIFO and puts them back (as the board's C++ `Bus_SPI_Shared` does).
//!
//! The display and touch controller are run by core 1 and the card by core 0, so each display
//! transfer and each card operation holds [`bus_lock`] (one card operation is many SPI calls).

use core::convert::Infallible;
use core::sync::atomic::{AtomicU32, AtomicU8, Ordering};
use embedded_graphics::pixelcolor::{Rgb565, RgbColor};
use embedded_graphics::prelude::*;
use embedded_graphics::primitives::Rectangle;
use rp235x_hal as hal;

pub const PIN_DC: u32 = 8;
pub const PIN_CS: u32 = 9;
pub const PIN_RST: u32 = 15;
pub const PIN_TOUCH_CS: u32 = 16;
pub const PIN_BL: u32 = 18;

/// SPI clock = clk_peri / (CPSR * (1 + SCR)), CPSR even: 250 MHz / 8 = 31.25 MHz for the LCD
/// (/ 6 would be 41.7 MHz, more than the 37.5 MHz it was tested at), / 100 = 2.5 MHz for the touch
/// controller.
const LCD_CPSR: u32 = 8;
const TOUCH_CPSR: u32 = 100;

// SSPSR bits
const TNF: u32 = 1 << 1;
const RNE: u32 = 1 << 2;
const BSY: u32 = 1 << 4;

fn spi() -> &'static hal::pac::spi0::RegisterBlock {
    unsafe { &*hal::pac::SPI1::ptr() }
}
fn pin_hi(n: u32) {
    unsafe { &*hal::pac::SIO::ptr() }.gpio_out_set().write(|w| unsafe { w.bits(1 << n) });
}
fn pin_lo(n: u32) {
    unsafe { &*hal::pac::SIO::ptr() }.gpio_out_clr().write(|w| unsafe { w.bits(1 << n) });
}
fn wait_idle() {
    while spi().sspsr().read().bits() & BSY != 0 {}
}
fn tx(b: u8) {
    let s = spi();
    while s.sspsr().read().bits() & TNF == 0 {}
    s.sspdr().write(|w| unsafe { w.bits(b as u32) });
}

/// Owner of SPI1 (0 free, else core number + 1) and how many times it has taken it.
static BUS_OWNER: AtomicU8 = AtomicU8::new(0);
static BUS_DEPTH: AtomicU32 = AtomicU32::new(0);

fn core_tag() -> u8 {
    unsafe { &*hal::pac::SIO::ptr() }.cpuid().read().bits() as u8 + 1
}

/// Take SPI1 for this core, waiting while the other core has it (may be taken again by the same
/// core; each take needs a [`bus_unlock`]).
pub fn bus_lock() {
    let me = core_tag();
    if BUS_OWNER.load(Ordering::Acquire) != me {
        while BUS_OWNER.compare_exchange_weak(0, me, Ordering::Acquire, Ordering::Relaxed).is_err() {
            core::hint::spin_loop();
        }
    }
    BUS_DEPTH.fetch_add(1, Ordering::Relaxed);
}
pub fn bus_unlock() {
    if BUS_DEPTH.fetch_sub(1, Ordering::Relaxed) == 1 {
        BUS_OWNER.store(0, Ordering::Release);
    }
}

/// SPI1 held by this core until dropped.
pub struct BusGuard(());
impl BusGuard {
    pub fn new() -> Self {
        bus_lock();
        BusGuard(())
    }
}
impl Drop for BusGuard {
    fn drop(&mut self) {
        bus_unlock();
    }
}

/// One transfer to the display (or the touch controller): the SPI set for it and its CS low, all
/// put back when dropped.
struct Xfer {
    cr0: u32,
    cpsr: u32,
    cs: u32,
}
impl Xfer {
    fn new() -> Self {
        Self::to(PIN_CS, LCD_CPSR)
    }
    fn to(cs: u32, cpsr: u32) -> Self {
        bus_lock();
        let s = spi();
        wait_idle();
        let x = Xfer { cr0: s.sspcr0().read().bits(), cpsr: s.sspcpsr().read().bits(), cs };
        s.sspcpsr().write(|w| unsafe { w.bits(cpsr) });
        s.sspcr0().write(|w| unsafe { w.bits(7) }); // mode 0, 8 bits, SCR 0
        pin_lo(cs);
        x
    }
    fn cmd(&self, c: u8, data: &[u8]) {
        wait_idle();
        pin_lo(PIN_DC);
        tx(c);
        wait_idle();
        pin_hi(PIN_DC);
        for &d in data {
            tx(d);
        }
    }
}
impl Drop for Xfer {
    fn drop(&mut self) {
        let s = spi();
        wait_idle();
        pin_hi(self.cs);
        while s.sspsr().read().bits() & RNE != 0 {
            let _ = s.sspdr().read().bits();
        }
        s.sspicr().write(|w| unsafe { w.bits(3) }); // receive overrun / timeout
        s.sspcpsr().write(|w| unsafe { w.bits(self.cpsr) });
        s.sspcr0().write(|w| unsafe { w.bits(self.cr0) });
        bus_unlock();
    }
}

/// Exchange `data` with the XPT2046 touch controller (full duplex: each byte sent is replaced by
/// the byte received).
pub fn touch_xfer(data: &mut [u8]) {
    let x = Xfer::to(PIN_TOUCH_CS, TOUCH_CPSR);
    let s = spi();
    while s.sspsr().read().bits() & RNE != 0 {
        let _ = s.sspdr().read().bits();
    }
    for b in data.iter_mut() {
        tx(*b);
        while s.sspsr().read().bits() & RNE == 0 {}
        *b = s.sspdr().read().bits() as u8;
    }
    drop(x);
}

pub fn delay_us(us: u64) {
    let t = unsafe { &*hal::pac::TIMER0::ptr() };
    let t0 = t.timerawl().read().bits();
    while (t.timerawl().read().bits().wrapping_sub(t0) as u64) < us {}
}

pub struct Lcd {
    /// 1 or 3: landscape, one way up or the other.
    rot: u8,
}

impl Lcd {
    /// Reset and set up the panel (about 0.4 s), clear it, then turn the backlight on.  SPI1 must
    /// already be running (the SD card's setup does that) and the pins must be outputs.
    pub fn new(rot: u8) -> Self {
        pin_hi(PIN_TOUCH_CS);
        pin_hi(PIN_CS);
        pin_lo(PIN_BL);
        pin_hi(PIN_RST);
        delay_us(5_000);
        pin_lo(PIN_RST);
        delay_us(20_000);
        pin_hi(PIN_RST);
        delay_us(150_000);
        {
            let x = Xfer::new();
            x.cmd(0x01, &[]); // software reset
        }
        delay_us(150_000);
        {
            let x = Xfer::new();
            x.cmd(0xE0, &[0x00, 0x03, 0x09, 0x08, 0x16, 0x0A, 0x3F, 0x78, 0x4C, 0x09, 0x0A, 0x08, 0x16, 0x1A, 0x0F]);
            x.cmd(0xE1, &[0x00, 0x16, 0x19, 0x03, 0x0F, 0x05, 0x32, 0x45, 0x46, 0x04, 0x0E, 0x0D, 0x35, 0x37, 0x0F]);
            x.cmd(0xC0, &[0x17, 0x15]); // power control 1
            x.cmd(0xC1, &[0x41]); // power control 2
            x.cmd(0xC5, &[0x00, 0x12, 0x80]); // VCOM
            x.cmd(0x3A, &[0x66]); // 18 bits a pixel (the only SPI format besides 3-bit)
            x.cmd(0xB0, &[0x00]); // interface mode
            x.cmd(0xB1, &[0xA0]); // frame rate 60 Hz
            x.cmd(0xB4, &[0x02]); // 2-dot inversion
            x.cmd(0xB6, &[0x02, 0x02, 0x3B]); // display function
            x.cmd(0xB7, &[0xC6]); // entry mode
            x.cmd(0xF7, &[0xA9, 0x51, 0x2C, 0x82]); // adjust control 3
            x.cmd(0x11, &[]); // sleep out
        }
        delay_us(120_000);
        {
            let x = Xfer::new();
            x.cmd(0x29, &[]); // display on
        }
        let mut lcd = Lcd { rot: 1 };
        lcd.set_rotation(rot);
        lcd.fill_rect(0, 0, lcd.width(), lcd.height(), Rgb565::BLACK);
        pin_hi(PIN_BL);
        lcd
    }

    /// 1 or 3 (landscape, either way up).
    pub fn set_rotation(&mut self, rot: u8) {
        self.rot = if rot == 3 { 3 } else { 1 };
        // MV (+ MX, MY for 3), BGR order: as LovyanGFX's rotations 1 and 3 with rgb_order false
        let mad = if self.rot == 3 { 0xE8 } else { 0x28 };
        let x = Xfer::new();
        x.cmd(0x36, &[mad]);
    }

    pub fn width(&self) -> u16 {
        480
    }
    pub fn height(&self) -> u16 {
        320
    }

    fn window(x: &Xfer, x0: u16, y0: u16, x1: u16, y1: u16) {
        x.cmd(0x2A, &[(x0 >> 8) as u8, x0 as u8, (x1 >> 8) as u8, x1 as u8]);
        x.cmd(0x2B, &[(y0 >> 8) as u8, y0 as u8, (y1 >> 8) as u8, y1 as u8]);
        x.cmd(0x2C, &[]);
    }

    fn px(c: Rgb565) {
        tx(c.r() << 3);
        tx(c.g() << 2);
        tx(c.b() << 3);
    }

    pub fn fill_rect(&mut self, x0: u16, y0: u16, w: u16, h: u16, c: Rgb565) {
        if w == 0 || h == 0 {
            return;
        }
        // a few rows at a time (about 1.5 ms for the full width), letting the card in between
        const ROWS: u16 = 16;
        let (r, g, b) = (c.r() << 3, c.g() << 2, c.b() << 3);
        let mut y = y0;
        while y < y0 + h {
            let n = ROWS.min(y0 + h - y);
            let x = Xfer::new();
            Self::window(&x, x0, y, x0 + w - 1, y + n - 1);
            for _ in 0..w as u32 * n as u32 {
                tx(r);
                tx(g);
                tx(b);
            }
            drop(x);
            y += n;
        }
    }
}

impl OriginDimensions for Lcd {
    fn size(&self) -> Size {
        Size::new(self.width() as u32, self.height() as u32)
    }
}

impl DrawTarget for Lcd {
    type Color = Rgb565;
    type Error = Infallible;

    fn draw_iter<I: IntoIterator<Item = Pixel<Rgb565>>>(&mut self, pixels: I) -> Result<(), Infallible> {
        let (w, h) = (self.width() as i32, self.height() as i32);
        let x = Xfer::new();
        for Pixel(p, c) in pixels {
            if p.x >= 0 && p.y >= 0 && p.x < w && p.y < h {
                Self::window(&x, p.x as u16, p.y as u16, p.x as u16, p.y as u16);
                Self::px(c);
            }
        }
        Ok(())
    }

    fn fill_contiguous<I: IntoIterator<Item = Rgb565>>(&mut self, area: &Rectangle, colors: I) -> Result<(), Infallible> {
        let screen = self.bounding_box();
        if area.size.width == 0 || area.size.height == 0 {
            return Ok(());
        }
        if screen.intersection(area) != *area {
            // partly off the screen: pixel by pixel, clipped
            return self.draw_iter(area.points().zip(colors).map(|(p, c)| Pixel(p, c)));
        }
        let br = area.bottom_right().unwrap();
        let x = Xfer::new();
        Self::window(&x, area.top_left.x as u16, area.top_left.y as u16, br.x as u16, br.y as u16);
        for c in colors.into_iter().take((area.size.width * area.size.height) as usize) {
            Self::px(c);
        }
        Ok(())
    }

    fn fill_solid(&mut self, area: &Rectangle, color: Rgb565) -> Result<(), Infallible> {
        let a = self.bounding_box().intersection(area);
        if a.size.width > 0 && a.size.height > 0 {
            self.fill_rect(a.top_left.x as u16, a.top_left.y as u16, a.size.width as u16, a.size.height as u16, color);
        }
        Ok(())
    }
}
