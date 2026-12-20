// SPDX-License-Identifier: GPL-3.0-or-later
//! Q65 receiver for the Raspberry Pi Pico 2: captures every T/R period from the ADC and decodes it
//! on the board with the radio app's decoder, keeping the audio on an SD card.
//!
//! Audio: an ADC input (GPIO26..28) sampled at 96 kHz by DMA into a ring, filtered and decimated to
//! 8 kHz 16-bit in a 2 ms timer interrupt (`q65bench::dsp`).  At each UTC period boundary the
//! interrupt starts putting `period - 2` s of audio (Q65-15: 14.9 s; JT4 / JT65: 51 s; identify: 60 s) into a RAM queue; the main code moves the queue
//! to a slot of `Q65AUDIO.PCM` on the SD card, and decodes each finished slot (`q65bench::decode_rx`,
//! blind then the tone-rank match of the AP messages) while the next period is queued and
//! written.  JT4, JT65 and PI4 (one-minute modes) are decoded from the same captures by
//! `q65bench::modes` (the `jtmodes` decoders: audio read from the card, a 160 KiB work area).
//! The decoder's spill store is `Q65SPEC.TMP` on the card, as on the radio.  Only the main
//! code touches the card: it empties the queue between decoder steps and whenever the decoder calls
//! back (every few ms, except during a belief-propagation run of about 1.9 s, which the 10 s queue
//! covers along with the card's own write delays).
//!
//! SD card on SPI1: SCK GPIO10, card's DI (MOSI) GPIO11, card's DO (MISO) GPIO12, CS GPIO22.  FAT16
//! or FAT32, first partition; the two files are made (4.4 MB) the first time.
//!
//! Time comes from a GPS (NMEA + PPS) or the USB serial port: the `s` / `t` sync
//! (tools/q65time.ps1, tools/q65rx.ps1).
//!
//! Settings (mode, search range, AP messages, input, auto start, clock rate) are kept in the
//! second-last 4 KiB sector of flash: the receiver starts by itself at every power-up (auto start
//! is on by default; `h` turns it off, `g` on again), as
//! soon as the SD card is ready and it has the time (from a GPS or the PC).  Changes apply from the
//! next period and are saved at once.
//!
//! Commands (type them and press Enter):
//!   m30B          mode: Q65 period 15 / 30 / 60 and submode A..E (default 30B); or JT4A..JT4G,
//!                 JT65A..JT65C, PI4 (one-minute modes; AP messages are for Q65 only)
//!   f600 1800     frequency search range, Hz (default 600 to 1800)
//!   xCQ GB3MHZ JO02   use an AP message (up to 3; listed if new); x alone stops using them
//!   e / e+MSG / eN / e-N   AP (a priori) messages kept in `EXPECT.TXT` on the card: list, add one (not
//!                 in use), use / stop using number N, delete number N (also the AP messages page)
//!   g             go: decode every period, now and after every power-up (once the clock is set)
//!   h             halt, and no auto start
//!   s / tU T / t  clock: read the timer, sync (UTC U us was timer T us), show the time
//!   z             set the clock to 00:00:00 by hand (today's date if it had one; also a settings button)
//!   i             status: settings, clock, SD card, capture and memory figures
//!   d             send the last capture: `DATA <bytes> <unix s>`, the bytes, `END`
//!   ds            save the last capture on the card as DDHHMMSS.WAV (UTC day and start time; also
//!                 the Settings page's Save audio button)
//!   l             level meter once a second (Enter stops it)
//!   aN            ADC input N: 0 = GPIO26 (pin 31), 1 = GPIO27 (pin 32), 2 = GPIO28 (pin 34, the default)
//!   r             turn the LCD picture upside down
//!   w1 / w0 / w   CW ID on / off / toggle: the period after a decode is read as Morse instead
//!                 (PI4: every minute's ID from 25 s); off, no CW is read at all (`q65bench::cw`)
//!   id            identify: capture the next whole minute and try every mode, period and submode on
//!                 it (`q65bench::identify`; a few minutes); reports the mode and offers it (`id`
//!                 again, or the Settings page's Identify button, stops it)
//!   cal R S X0 X1 Y0 Y1   touch calibration (sent by the screen's calibration page)
//!   (s, t, i, d and the settings commands work while running; l stops with the next line)
//!   Enter         the menu: current settings, clock, SD card and GPS, then the commands
//! Each period gives one line: `RX hh:mm:ss <mode> <message> <freq> <dt> <snr> <decode time>`, or
//! `no decode`.  A fault or panic is saved in the watchdog scratch registers and the board restarts;
//! the menu then reports it.
#![no_std]
#![no_main]
#![feature(alloc_error_handler)]

extern crate alloc;

#[path = "../lcd.rs"]
mod lcd;
#[path = "../touch.rs"]
mod touch;

use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;
use core::cell::{Cell, UnsafeCell};
use core::fmt::Write as _;
use core::mem::MaybeUninit;
use core::ptr::{addr_of, addr_of_mut, read_volatile, write_volatile};
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, AtomicUsize, Ordering};

use embedded_hal_bus::spi::ExclusiveDevice;
use embedded_sdmmc::sdcard::spi::AcquireOpts;
use embedded_sdmmc::{Block, BlockDevice, BlockIdx, Mode as FileMode, RawDirectory, RawFile, SdCard, TimeSource, Timestamp, VolumeIdx, VolumeManager};
use hal::fugit::RateExtU32;
use hal::gpio::{bank0, FunctionSioOutput, FunctionSpi, Pin, PullDown, PullUp};
use hal::pac::interrupt;
use hal::Clock as _;
use q65bench::clock::{hms, next_boundary, Clock as UtcClock};
use q65bench::dsp::{to_s16, Decimator, Level, FS_IN, FS_OUT};
use q65bench::gps::{checksum_ok, parse_rmc};
use q65bench::{codeword, decode_rx, Platform, RxConfig};
use q65bench::modes::{mode_name, parse_mode, Family};
use q65bench::{SampleSource, SpectraStore};
use embedded_graphics::mono_font::{ascii::FONT_10X20, MonoTextStyleBuilder};
use embedded_graphics::pixelcolor::{Rgb565, RgbColor};
use embedded_graphics::prelude::*;
use embedded_graphics::primitives::{PrimitiveStyleBuilder, Rectangle, RoundedRectangle, StrokeAlignment};
use embedded_graphics::text::{Baseline, Text};
use lcd::Lcd;
use touch::{Cal, Touch, CAL_POINTS};
use rp235x_hal as hal;
use usb_device::{class_prelude::*, prelude::*};
use usbd_serial::SerialPort;

#[link_section = ".start_block"]
#[used]
pub static IMAGE_DEF: hal::block::ImageDef = hal::block::ImageDef::secure_exe();

const XTAL_FREQ_HZ: u32 = 12_000_000;

/// Decoder heap: the PC check measures 211.4 KB for 30B and 212.7 KB for 60D.
const HEAP_BYTES: usize = 220 * 1024;
#[global_allocator]
static HEAP: Heap = Heap::empty();
use embedded_alloc::LlffHeap as Heap;
static mut HEAP_MEM: [MaybeUninit<u8>; HEAP_BYTES] = [MaybeUninit::uninit(); HEAP_BYTES];

/// DMA ring of raw ADC samples: 8192 x u16 = 16 KiB (85 ms at 96 kHz), aligned for the DMA's
/// address wrap.  It is the top 16 KiB of main RAM: build.rs starts the stack below it.
const RING_LEN: usize = 8192;
const RING_BITS: u8 = 14; // log2(16 KiB)
const RING: *mut u16 = 0x2007_C000 as *mut u16;

/// Queue of 8 kHz audio (and the records that frame each capture) from the interrupt to the SD
/// card: 160 KiB = 10 s.  The interrupt advances `Q_HEAD`, the main code `Q_TAIL` (both count bytes
/// from start and wrap at usize).
const Q_LEN: usize = 160 * 1024;
static mut QUEUE: [u8; Q_LEN] = [0; Q_LEN];
static Q_HEAD: AtomicUsize = AtomicUsize::new(0);
static Q_TAIL: AtomicUsize = AtomicUsize::new(0);
/// Queue records: capture start (magic, unix s, period, bytes that follow) and end (magic, stats).
const REC_START: u32 = 0x5136_5354; // "Q6ST"
const REC_END: u32 = 0x5136_454e; // "Q6EN"
const START_LEN: usize = 20;
const END_LEN: usize = 16;

/// `Q65AUDIO.PCM`: 4 slots of the longest capture (identify's whole minute), in 512-byte blocks.
const N_SLOTS: u32 = 4;
const SLOT_BYTES: u32 = (ID_CAP_S * FS_OUT * 2).div_ceil(512) * 512;
/// Identify's capture, s: the whole minute.
const ID_CAP_S: u32 = q65bench::identify::CAPTURE_S as u32;
const AUDIO_BYTES: u32 = N_SLOTS * SLOT_BYTES;
/// `Q65SPEC.TMP`: the decoder's spill store (3 candidates need 344 KB).
const SPEC_BYTES: u32 = 512 * 1024;

/// ADC clock (48 MHz) / 500 = 96 kHz.
const ADC_DIV_INT: u16 = 499;
const DMA_CH: usize = 0;
/// Signal-path interrupt interval.
const TICK_US: u32 = 2000;

/// Delay through the decimating filters, in 96 kHz input samples: (29-1)/2 at 96 kHz plus
/// (77-1)/2 at 24 kHz.
const FILTER_DELAY_IN: u64 = 14 + 38 * 4;

fn timer_us() -> u64 {
    let t = unsafe { &*hal::pac::TIMER0::ptr() };
    loop {
        let hi = t.timerawh().read().bits();
        let lo = t.timerawl().read().bits();
        if t.timerawh().read().bits() == hi {
            return ((hi as u64) << 32) | lo as u64;
        }
    }
}

// ---------------------------------------------------------------------------------------------
// the signal path, owned by the timer interrupt (main touches it only with interrupts off)

#[derive(Clone, Copy)]
enum RecState {
    Idle,
    /// Queueing starts once input sample `start_at` has passed through the filters.
    Armed { start_at: u64, utc_s: i64 },
    Rec { left: u32 },
}

struct Rx {
    rd: usize,
    in_total: u64,
    dec: Decimator,
    clock: UtcClock,
    /// 0 = not capturing.
    period: u32,
    /// Milliseconds captured from each period boundary (see [`ModeSel::cap_ms`]).
    cap_ms: u32,
    state: RecState,
    /// Bytes of audio lost to a full queue and still to be queued as silence (keeps the length).
    owed: u32,
    /// The end record of the last capture, when the queue had no room for it yet.
    end_pending: Option<[u32; 4]>,
    // per capture
    late: u32,
    clipped: u32,
    lost: u32,
    // since boot
    isr_max_us: u32,
    isr_count: u32,
    level: Option<Level>,
    gps: Gps,
    /// The clock was set by hand (`z`) and has had no GPS or PC sync since.
    manual: bool,
    /// One capture only (identify's minute): `period` goes to 0 as it starts.
    once: bool,
}

static mut RX: MaybeUninit<Rx> = MaybeUninit::uninit();

fn q_free() -> usize {
    Q_LEN - Q_HEAD.load(Ordering::Relaxed).wrapping_sub(Q_TAIL.load(Ordering::Acquire))
}
/// Queue `b` whole, or nothing.
fn q_push(b: &[u8]) -> bool {
    if q_free() < b.len() {
        return false;
    }
    let q = addr_of_mut!(QUEUE) as *mut u8;
    let h = Q_HEAD.load(Ordering::Relaxed);
    for (i, &x) in b.iter().enumerate() {
        unsafe { q.add(h.wrapping_add(i) % Q_LEN).write(x) };
    }
    Q_HEAD.store(h.wrapping_add(b.len()), Ordering::Release);
    true
}
/// Bytes queued.
fn q_len() -> usize {
    Q_HEAD.load(Ordering::Acquire).wrapping_sub(Q_TAIL.load(Ordering::Relaxed))
}
/// Copy out the next `out.len()` queued bytes (they must be there) and drop them.
fn q_pop(out: &mut [u8]) {
    let q = addr_of!(QUEUE) as *const u8;
    let t = Q_TAIL.load(Ordering::Relaxed);
    for (i, o) in out.iter_mut().enumerate() {
        *o = unsafe { q.add(t.wrapping_add(i) % Q_LEN).read() };
    }
    Q_TAIL.store(t.wrapping_add(out.len()), Ordering::Release);
}

impl Rx {
    /// Queue silence owed for lost audio, then a pending end record.
    fn settle(&mut self) {
        const Z: [u8; 64] = [0; 64];
        while self.owed > 0 {
            let n = (self.owed as usize).min(Z.len());
            if !q_push(&Z[..n]) {
                return;
            }
            self.owed -= n as u32;
        }
        if let Some(e) = self.end_pending {
            let mut b = [0u8; END_LEN];
            for (i, v) in e.iter().enumerate() {
                b[i * 4..i * 4 + 4].copy_from_slice(&v.to_le_bytes());
            }
            if q_push(&b) {
                self.end_pending = None;
            }
        }
    }

    /// The timer interrupt's work: everything the DMA has written since the last call.
    fn service(&mut self) {
        self.isr_count = self.isr_count.wrapping_add(1);
        let t_wr = timer_us();
        let wr = dma_pos();
        let lag = (wr + RING_LEN - self.rd) & (RING_LEN - 1);
        if lag > RING_LEN * 3 / 4 {
            self.late += 1;
        }
        self.settle();
        self.gps.tick(t_wr);
        // arm for the next boundary at least 20 ms away (10 runs of this interrupt), once the last
        // capture is fully queued
        if self.period > 0 && matches!(self.state, RecState::Idle) && self.owed == 0 && self.end_pending.is_none() {
            if let Some(now_utc) = self.clock.utc_us(t_wr) {
                let bnd = next_boundary(now_utc + 20_000, self.period);
                let t_bnd = self.clock.timer_at(bnd).unwrap_or(t_wr);
                let start_at = self.in_total + lag as u64 + t_bnd.saturating_sub(t_wr) * FS_IN as u64 / 1_000_000;
                self.state = RecState::Armed { start_at, utc_s: bnd / 1_000_000 };
            }
        }
        while self.rd != wr {
            let raw = unsafe { read_volatile(RING.add(self.rd)) } & 0x0fff;
            self.rd = (self.rd + 1) & (RING_LEN - 1);
            self.in_total += 1;
            if let Some(lv) = &mut self.level {
                lv.raw(raw);
            }
            if matches!(self.state, RecState::Rec { .. }) && (raw == 0 || raw == 4095) {
                self.clipped += 1;
            }
            let Some(y) = self.dec.push(raw) else { continue };
            if let Some(lv) = &mut self.level {
                lv.out(y);
            }
            if let RecState::Armed { start_at, utc_s } = self.state {
                if self.in_total >= start_at + FILTER_DELAY_IN {
                    let total = self.cap_ms.min(self.period * 1000) * (FS_OUT / 1000) * 2;
                    let mut h = [0u8; START_LEN];
                    h[0..4].copy_from_slice(&REC_START.to_le_bytes());
                    h[4..12].copy_from_slice(&utc_s.to_le_bytes());
                    h[12..16].copy_from_slice(&self.period.to_le_bytes());
                    h[16..20].copy_from_slice(&total.to_le_bytes());
                    // no room even for the start record: skip this period
                    self.state = if q_push(&h) { RecState::Rec { left: total } } else { RecState::Idle };
                    if self.once && matches!(self.state, RecState::Rec { .. }) {
                        self.once = false;
                        self.period = 0;
                    }
                    self.late = 0;
                    self.clipped = 0;
                    self.lost = 0;
                }
            }
            if let RecState::Rec { left } = self.state {
                if self.owed > 0 {
                    self.settle();
                }
                if self.owed > 0 || !q_push(&to_s16(y).to_le_bytes()) {
                    self.owed += 2;
                    self.lost += 2;
                }
                let left = left - 2;
                if left == 0 {
                    self.end_pending = Some([REC_END, self.late, self.clipped, self.lost]);
                    self.settle();
                    self.state = RecState::Idle;
                } else {
                    self.state = RecState::Rec { left };
                }
            }
        }
        self.isr_max_us = self.isr_max_us.max((timer_us() - t_wr) as u32);
    }
}

// ---------------------------------------------------------------------------------------------
// GPS time: NMEA on UART1 (GPIO4 TX to the GPS, GPIO5 RX from it) and PPS on GPIO3.
//
// The PPS interrupt (highest priority) notes the timer at each rising edge.  The UART interrupt,
// at the timer interrupt's priority so the two never run at once, collects NMEA lines; an RMC
// line with status A that names second T, arriving after the edge that started T and one second
// after the edge that started T-1, syncs the clock: UTC was T at that edge.

const GPS_BAUDS: [u32; 5] = [9600, 38400, 115200, 4800, 57600];
/// Try the next baud rate after this long without a line that passes its checksum.
const GPS_BAUD_WAIT_US: u64 = 3_000_000;
/// While the GPS synced the clock this recently, syncs from the PC are refused.
const GPS_HOLD_US: u64 = 5_000_000;
const GPS_LINE: usize = 100;

/// Low 32 bits of the timer at the last PPS edge, and the number of edges.
static PPS_T: AtomicU32 = AtomicU32::new(0);
static PPS_N: AtomicU32 = AtomicU32::new(0);

struct Gps {
    baud: usize,
    baud_since: u64,
    /// Timer at the last line that passed its checksum (0: none at this baud yet).
    good_at: u64,
    lines: u32,
    bad: u32,
    rmc: u32,
    /// Status of the last RMC line (A = fix).
    fix: bool,
    buf: [u8; GPS_LINE],
    n: usize,
    /// The last RMC with a fix: its second and the PPS edge (timer us) and edge count it went with.
    prev: Option<(i64, u64, u32)>,
    syncs: u32,
    /// Timer at the edge of the last sync (0: never).
    sync_at: u64,
    /// Clock error the last sync corrected (None: the first sync).
    last_err: Option<i64>,
    /// Largest correction since the clock rate was measured, us.
    worst_err: i64,
}

fn uart1() -> &'static hal::pac::uart0::RegisterBlock {
    unsafe { &*hal::pac::UART1::ptr() }
}

/// UART1 8N1 at `baud`, receive and receive-timeout interrupts on.
fn gps_set_baud(baud: u32, clk_hz: u32) {
    let u = uart1();
    u.uartcr().write(|w| unsafe { w.bits(0) });
    let div = (8 * clk_hz as u64 / baud as u64) as u32;
    let (ibrd, fbrd) = match div >> 7 {
        0 => (1, 0),
        i if i >= 65535 => (65535, 0),
        i => (i, (div & 0x7f).div_ceil(2)),
    };
    u.uartibrd().write(|w| unsafe { w.bits(ibrd) });
    u.uartfbrd().write(|w| unsafe { w.bits(fbrd) });
    // 8 bits, FIFOs on (this write also latches the divisors)
    u.uartlcr_h().write(|w| unsafe { w.bits(0x70) });
    u.uarticr().write(|w| unsafe { w.bits(0x7ff) });
    u.uartimsc().write(|w| unsafe { w.bits(1 << 4 | 1 << 6) }); // RXIM, RTIM
    u.uartcr().write(|w| unsafe { w.bits(1 | 1 << 8 | 1 << 9) }); // UARTEN, TXE, RXE
}

/// The timer at the last PPS edge (from its low 32 bits; edges are a second apart), and the count.
fn pps_edge(now: u64) -> (u64, u32) {
    let n = PPS_N.load(Ordering::Acquire);
    let lo = PPS_T.load(Ordering::Acquire);
    (now.wrapping_sub((now as u32).wrapping_sub(lo) as u64), n)
}

static mut GPS_CLK_HZ: u32 = 0;

impl Gps {
    fn new(now: u64) -> Self {
        Gps {
            baud: 0,
            baud_since: now,
            good_at: 0,
            lines: 0,
            bad: 0,
            rmc: 0,
            fix: false,
            buf: [0; GPS_LINE],
            n: GPS_LINE + 1,
            prev: None,
            syncs: 0,
            sync_at: 0,
            last_err: None,
            worst_err: 0,
        }
    }

    /// From the timer interrupt: hunt for the baud rate while no good lines arrive.
    fn tick(&mut self, now: u64) {
        let quiet = now.saturating_sub(self.good_at.max(self.baud_since)) > GPS_BAUD_WAIT_US;
        if quiet {
            self.baud = (self.baud + 1) % GPS_BAUDS.len();
            self.baud_since = now;
            self.good_at = 0;
            self.n = GPS_LINE + 1;
            self.prev = None;
            gps_set_baud(GPS_BAUDS[self.baud], unsafe { GPS_CLK_HZ });
        }
    }

    fn has_time(&self, now: u64) -> bool {
        self.sync_at != 0 && now.saturating_sub(self.sync_at) < GPS_HOLD_US
    }
}

impl Rx {
    /// From the UART interrupt: take the received bytes, act on complete lines.
    fn gps_rx(&mut self) {
        let u = uart1();
        u.uarticr().write(|w| unsafe { w.bits(0x7ff) });
        while u.uartfr().read().bits() & (1 << 4) == 0 {
            let d = u.uartdr().read().bits();
            let c = d as u8;
            let g = &mut self.gps;
            if d & 0xf00 != 0 {
                // framing / parity / break / overrun: drop the line
                g.n = GPS_LINE + 1;
                continue;
            }
            if c == b'$' {
                g.n = 0;
            }
            if c == b'\r' || c == b'\n' {
                if g.n > 0 && g.n <= GPS_LINE {
                    self.gps_line();
                }
                self.gps.n = GPS_LINE + 1;
                continue;
            }
            if g.n < GPS_LINE {
                g.buf[g.n] = c;
                g.n += 1;
            } else {
                g.n = GPS_LINE + 1;
            }
        }
    }

    fn gps_line(&mut self) {
        let now = timer_us();
        let g = &mut self.gps;
        let line = &g.buf[..g.n];
        if !checksum_ok(line) {
            g.bad += 1;
            return;
        }
        g.lines += 1;
        g.good_at = now;
        let Some(r) = parse_rmc(line) else { return };
        g.rmc += 1;
        g.fix = r.valid;
        if !r.valid || r.frac_ms != 0 {
            g.prev = None;
            return;
        }
        let (edge, n) = pps_edge(now);
        // the edge that started this second: within the last second, and new
        let fresh = n > 0 && now - edge < 1_000_000 && g.prev.is_none_or(|p| p.2 != n);
        if !fresh {
            g.prev = None;
            return;
        }
        let ok = matches!(g.prev, Some((s, e, _)) if s + 1 == r.utc_s && edge.wrapping_sub(e).abs_diff(1_000_000) < 1000);
        g.prev = Some((r.utc_s, edge, n));
        if !ok {
            return;
        }
        let rep = self.clock.sync(r.utc_s * 1_000_000, edge);
        self.manual = false;
        let g = &mut self.gps;
        g.syncs += 1;
        g.sync_at = edge;
        g.last_err = rep.error_us;
        if rep.rate_updated {
            g.worst_err = 0;
        }
        if let Some(e) = rep.error_us {
            g.worst_err = g.worst_err.max(e.abs());
        }
        // a clock that moved noticeably: arm again against the corrected one
        if rep.error_us.is_none_or(|e| e.abs() > 1000) && matches!(self.state, RecState::Armed { .. }) {
            self.state = RecState::Idle;
        }
    }
}

#[interrupt]
fn UART1_IRQ() {
    with_rx(|r| r.gps_rx());
}

/// PPS rising edge on GPIO3.
#[interrupt]
fn IO_IRQ_BANK0() {
    let t = unsafe { &*hal::pac::TIMER0::ptr() }.timerawl().read().bits();
    let io = unsafe { &*hal::pac::IO_BANK0::ptr() };
    io.intr(0).write(|w| unsafe { w.bits(1 << 15) }); // GPIO3 EDGE_HIGH
    PPS_T.store(t, Ordering::Release);
    PPS_N.fetch_add(1, Ordering::AcqRel);
}

/// Run `f` on the signal-path state with the timer interrupt held off and core 1 (the display,
/// which reads the clock) kept out: a critical section, which takes the RP2350's hardware spinlock.
fn with_rx<R>(f: impl FnOnce(&mut Rx) -> R) -> R {
    critical_section::with(|_| f(unsafe { (*addr_of_mut!(RX)).assume_init_mut() }))
}

#[interrupt]
fn TIMER0_IRQ_0() {
    let t = unsafe { &*hal::pac::TIMER0::ptr() };
    t.intr().write(|w| unsafe { w.bits(1) });
    let next = t.timerawl().read().bits().wrapping_add(TICK_US);
    t.alarm0().write(|w| unsafe { w.bits(next) });
    with_rx(|r| r.service());
}

// ---------------------------------------------------------------------------------------------
// the SD card (main code only)

type SdSck = Pin<bank0::Gpio10, FunctionSpi, PullDown>;
type SdMosi = Pin<bank0::Gpio11, FunctionSpi, PullDown>;
type SdMiso = Pin<bank0::Gpio12, FunctionSpi, PullUp>;
type SdCs = Pin<bank0::Gpio22, FunctionSioOutput, PullDown>;
type SdBus = hal::spi::Spi<hal::spi::Enabled, hal::pac::SPI1, (SdMosi, SdMiso, SdSck), 8>;
type Delay = hal::Timer<hal::timer::CopyableTimer0>;
type SdDev = ExclusiveDevice<SdBus, SdCs, Delay>;
type Card = SdCard<SdDev, Delay>;
type Vm = VolumeManager<Disk, FixedTime>;

/// The card as the FAT code sees it.  A card formatted without a partition table (a FAT boot
/// sector in block 0, as Windows formats small cards) is shown with a one-entry partition table
/// in front of it: block 0 is made up, block n is the card's block n - 1.
struct Disk {
    card: Card,
    /// Partition type of the made-up table (0 = the card has a real one).
    floppy_type: u8,
    card_blocks: u32,
    /// First block of the last read (to map where a file lies).
    last_read: Cell<u32>,
}
impl Disk {
    fn mbr(&self) -> Block {
        let mut b = Block::new();
        let e = &mut b.contents[446..462];
        e[0] = 0x00; // not bootable
        e[4] = self.floppy_type;
        e[8..12].copy_from_slice(&1u32.to_le_bytes()); // starts at block 1
        e[12..16].copy_from_slice(&self.card_blocks.to_le_bytes());
        b.contents[510] = 0x55;
        b.contents[511] = 0xAA;
        b
    }
}
impl BlockDevice for Disk {
    type Error = embedded_sdmmc::SdCardError;
    // each holds SPI1 against the display (core 1) for the whole operation
    fn read(&self, blocks: &mut [Block], start: BlockIdx) -> Result<(), Self::Error> {
        let _bus = lcd::BusGuard::new();
        self.last_read.set(start.0);
        if self.floppy_type == 0 {
            return self.card.read(blocks, start);
        }
        let (blocks, first) = if start.0 == 0 && !blocks.is_empty() {
            blocks[0] = self.mbr();
            (&mut blocks[1..], 1)
        } else {
            (blocks, start.0)
        };
        if blocks.is_empty() {
            return Ok(());
        }
        self.card.read(blocks, BlockIdx(first - 1))
    }
    fn write(&self, blocks: &[Block], start: BlockIdx) -> Result<(), Self::Error> {
        let _bus = lcd::BusGuard::new();
        if self.floppy_type == 0 {
            return self.card.write(blocks, start);
        }
        // writes to the made-up table go nowhere
        let (blocks, first) = if start.0 == 0 && !blocks.is_empty() { (&blocks[1..], 1) } else { (blocks, start.0) };
        if blocks.is_empty() {
            return Ok(());
        }
        self.card.write(blocks, BlockIdx(first - 1))
    }
    fn num_blocks(&self) -> Result<embedded_sdmmc::BlockCount, Self::Error> {
        let n = {
            let _bus = lcd::BusGuard::new();
            self.card.num_blocks()?
        };
        Ok(embedded_sdmmc::BlockCount(n.0 + (self.floppy_type != 0) as u32))
    }
}

/// File times: no calendar yet.
struct FixedTime;
impl TimeSource for FixedTime {
    fn get_timestamp(&self) -> Timestamp {
        Timestamp { year_since_1970: 56, zero_indexed_month: 0, zero_indexed_day: 0, hours: 0, minutes: 0, seconds: 0 }
    }
}

struct Sd {
    vm: Vm,
    root: RawDirectory,
    audio: RawFile,
    spec: RawFile,
    card_mb: u32,
    /// Where the two files lie on the card: (file block, card block, blocks) runs, so the decoder
    /// reads the audio and reads and writes its spill rows with multi-block transfers instead of
    /// block by block through the FAT code (the FAT code still writes the audio).
    audio_runs: Vec<(u32, u32, u32)>,
    spec_runs: Vec<(u32, u32, u32)>,
    /// For the status line.
    pieces: String,
}

type SdErr = embedded_sdmmc::SdCardError;

/// Read (`write` false) or write blocks `fb ..` of a mapped file straight from / to the card.
fn file_blocks(vm: &Vm, runs: &[(u32, u32, u32)], fb: u32, rd: Option<&mut [Block]>, wr: Option<&[Block]>) -> Result<(), SdErr> {
    let len = rd.as_ref().map_or(0, |b| b.len()).max(wr.map_or(0, |b| b.len())) as u32;
    let (mut rd, wr) = (rd, wr);
    let mut i = 0u32;
    while i < len {
        let f = fb + i;
        let Some(&(rf, rdb, rn)) = runs.iter().find(|r| f >= r.0 && f < r.0 + r.2) else {
            return Err(SdErr::BadState);
        };
        let k = (rf + rn - f).min(len - i);
        let at = BlockIdx(rdb + (f - rf));
        let (a, z) = (i as usize, (i + k) as usize);
        match (&mut rd, wr) {
            (Some(b), _) => vm.device(|d| d.read(&mut b[a..z], at))?,
            (None, Some(b)) => vm.device(|d| d.write(&b[a..z], at))?,
            _ => {}
        }
        i += k;
    }
    Ok(())
}

impl Sd {
    fn audio_read(&self, fb: u32, blocks: &mut [Block]) -> Result<(), SdErr> {
        file_blocks(&self.vm, &self.audio_runs, fb, Some(blocks), None)
    }
    fn spec_read(&self, fb: u32, blocks: &mut [Block]) -> Result<(), SdErr> {
        file_blocks(&self.vm, &self.spec_runs, fb, Some(blocks), None)
    }
    fn spec_write(&self, fb: u32, blocks: &[Block]) -> Result<(), SdErr> {
        file_blocks(&self.vm, &self.spec_runs, fb, None, Some(blocks))
    }
}

/// Where `file` (`bytes` long) lies on the card: read one byte of each of its blocks through the
/// FAT code and note which card block came in.
fn map_file(b: &mut Board, vm: &Vm, file: RawFile, bytes: u32) -> Result<Vec<(u32, u32, u32)>, String> {
    let mut runs: Vec<(u32, u32, u32)> = Vec::new();
    let mut one = [0u8; 1];
    for fb in 0..bytes / 512 {
        vm.file_seek_from_start(file, fb * 512)
            .and_then(|_| vm.read(file, &mut one))
            .map_err(|e| format!("mapping: {:?}", e))?;
        let db = vm.device(|d| d.last_read.get());
        match runs.last_mut() {
            Some((f, d, n)) if *f + *n == fb && *d + *n == db => *n += 1,
            _ => runs.push((fb, db, 1)),
        }
        if fb % 256 == 0 {
            b.poll();
        }
    }
    Ok(runs)
}

/// `EXPECT.TXT`: the AP messages, one a line, `*` before those in use; `#` lines are notes.
/// None if there is no such file; also the number of lines that were not messages.
fn lib_read(sd: &Sd) -> Result<Option<(Vec<(String, bool)>, usize)>, String> {
    let f = match sd.vm.open_file_in_dir(sd.root, LIB_FILE, FileMode::ReadOnly) {
        Ok(f) => f,
        Err(embedded_sdmmc::Error::NotFound) => return Ok(None),
        Err(e) => return Err(format!("{:?}", e)),
    };
    let mut buf = [0u8; 4096];
    let mut n = 0;
    let r = loop {
        match sd.vm.read(f, &mut buf[n..]) {
            Ok(0) => break Ok(()),
            Ok(k) => n += k,
            Err(embedded_sdmmc::Error::EndOfFile) => break Ok(()),
            Err(e) => break Err(format!("{:?}", e)),
        }
        if n == buf.len() {
            break Ok(());
        }
    };
    let _ = sd.vm.close_file(f);
    r?;
    let mut lib: Vec<(String, bool)> = Vec::new();
    let mut bad = 0;
    for l in buf[..n].split(|&c| c == b'\n') {
        let l = core::str::from_utf8(l).unwrap_or("").trim();
        if l.is_empty() || l.starts_with('#') {
            continue;
        }
        let (used, m) = match l.strip_prefix('*') {
            Some(m) => (true, norm_msg(m)),
            None => (false, norm_msg(l)),
        };
        if msg_problem(&m).is_some() || lib.len() >= LIB_MAX {
            bad += 1;
        } else if !lib.iter().any(|e| e.0 == m) {
            let used = used && lib.iter().filter(|e| e.1).count() < 3;
            lib.push((m, used));
        }
    }
    Ok(Some((lib, bad)))
}

fn lib_write(sd: &Sd, lib: &[(String, bool)]) -> Result<(), String> {
    let mut t = String::from("# Q65 receiver: AP (a priori) messages, one a line; * marks those in use (up to 3)\r\n");
    for (m, used) in lib {
        let _ = write!(t, "{}{}\r\n", if *used { "* " } else { "" }, m);
    }
    let f = sd.vm.open_file_in_dir(sd.root, LIB_FILE, FileMode::ReadWriteCreateOrTruncate).map_err(|e| format!("{:?}", e))?;
    let r = sd.vm.write(f, t.as_bytes());
    let c = sd.vm.close_file(f);
    r.and(c).map_err(|e| format!("{:?}", e))
}

/// The decoder's AP messages: those in use.  True if they changed.
fn lib_apply(st: &mut Settings, lib: &[(String, bool)]) -> bool {
    let new: Vec<(String, [i32; 63])> =
        lib.iter().filter(|e| e.1).filter_map(|e| codeword(&e.0).map(|c| (e.0.clone(), c))).take(3).collect();
    let same = new.len() == st.expect.len() && new.iter().zip(st.expect.iter()).all(|(a, b)| a.0 == b.0);
    st.expect = new;
    !same
}

fn lib_print(b: &mut Board, lib: &[(String, bool)]) {
    b.print(&format!("-- AP messages ({}; * = in use, up to 3):", LIB_FILE));
    if lib.is_empty() {
        b.print("   none (e+MESSAGE adds one)");
    }
    for (i, (m, used)) in lib.iter().enumerate() {
        b.print(&format!("  {:>2} {} {}", i + 1, if *used { "*" } else { " " }, m));
    }
}

/// Day of the month (1..31) of a UTC time in s (the civil calendar, from days since 1970).
fn day_of_month(utc_s: i64) -> u32 {
    let z = utc_s.div_euclid(86_400) + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    (doy - (153 * mp + 2) / 5 + 1) as u32
}

/// The capture `d` on the card as a WAV file, DDHHMMSS.WAV (UTC day of the month and start time),
/// in the root folder; replaces a file of that name.  The audio queue is kept moving meanwhile.
/// Returns the file name.
fn save_capture(sd: &Sd, d: &Done) -> Result<String, String> {
    let t = d.utc_s.rem_euclid(86_400);
    let name = format!("{:02}{:02}{:02}{:02}.WAV", day_of_month(d.utc_s), t / 3600, (t / 60) % 60, t % 60);
    let e = |e: embedded_sdmmc::Error<SdErr>| format!("{:?}", e);
    let f = sd.vm.open_file_in_dir(sd.root, name.as_str(), FileMode::ReadWriteCreateOrTruncate).map_err(e)?;
    let mut h = [0u8; 44];
    let mut put = |o: usize, v: &[u8]| h[o..o + v.len()].copy_from_slice(v);
    put(0, b"RIFF");
    put(4, &(36 + d.bytes).to_le_bytes());
    put(8, b"WAVEfmt ");
    put(16, &16u32.to_le_bytes());
    put(20, &1u16.to_le_bytes()); // PCM
    put(22, &1u16.to_le_bytes()); // mono
    put(24, &FS_OUT.to_le_bytes());
    put(28, &(FS_OUT * 2).to_le_bytes());
    put(32, &2u16.to_le_bytes());
    put(34, &16u16.to_le_bytes());
    put(36, b"data");
    put(40, &d.bytes.to_le_bytes());
    let mut r = sd.vm.write(f, &h).map_err(e);
    let mut buf = alloc::vec![0u8; 4096];
    let mut at = 0u32;
    while r.is_ok() && at < d.bytes {
        let n = (d.bytes - at).min(buf.len() as u32) as usize;
        // pump() moves the audio file's position: seek each time
        r = sd
            .vm
            .file_seek_from_start(sd.audio, d.slot * SLOT_BYTES + at)
            .and_then(|_| sd.vm.read(sd.audio, &mut buf[..n]))
            .and_then(|_| sd.vm.write(f, &buf[..n]))
            .map_err(e);
        pump();
        at += n as u32;
    }
    let c = sd.vm.close_file(f).map_err(e);
    r.and(c).map(|_| name)
}

/// What the main code knows about the queue's captures and the card.
#[derive(Clone, Copy)]
struct Done {
    utc_s: i64,
    slot: u32,
    bytes: u32,
    period: u32,
    late: u32,
    clipped: u32,
    lost: u32,
}

enum WState {
    Header,
    Data { utc_s: i64, period: u32, total: u32, done: u32, slot: u32 },
    Trailer { utc_s: i64, period: u32, total: u32, slot: u32 },
}

struct Writer {
    st: WState,
    /// A finished capture waiting to be decoded.
    pending: Option<Done>,
    /// The slot being decoded or sent (never written meanwhile).
    busy: Option<u32>,
    /// The last minute identify looked at, kept for `di` (the receiver needs only two slots).
    keep: Option<u32>,
    next_slot: u32,
    missed: u32,
    sd_errors: u32,
    last_error: Option<String>,
    q_peak: usize,
    write_max_us: u32,
}

static mut SD: Option<Sd> = None;
static mut WR: Writer = Writer {
    st: WState::Header,
    pending: None,
    busy: None,
    keep: None,
    next_slot: 0,
    missed: 0,
    sd_errors: 0,
    last_error: None,
    q_peak: 0,
    write_max_us: 0,
};

/// The card, once it is set up (main code only).
fn sd() -> Option<&'static Sd> {
    unsafe { (*addr_of!(SD)).as_ref() }
}
fn wr() -> &'static mut Writer {
    unsafe { &mut *addr_of_mut!(WR) }
}

fn sd_error<E: core::fmt::Debug>(what: &str, e: E) {
    let w = wr();
    w.sd_errors += 1;
    w.last_error = Some(format!("{}: {:?}", what, e));
}

/// Move what the interrupt has queued to the card: called from the main loop and from the decoder's
/// callbacks.  Writes whole 512-byte blocks of a slot (the last one of a capture may be short).
fn pump() {
    let Some(sd) = sd() else {
        // no card: drop the audio so the interrupt never stalls
        let n = q_len();
        Q_TAIL.store(Q_TAIL.load(Ordering::Relaxed).wrapping_add(n), Ordering::Release);
        return;
    };
    let w = wr();
    w.q_peak = w.q_peak.max(q_len());
    loop {
        let avail = q_len();
        match w.st {
            WState::Header => {
                if avail < START_LEN {
                    return;
                }
                let mut h = [0u8; START_LEN];
                q_pop(&mut h);
                let magic = u32::from_le_bytes(h[0..4].try_into().unwrap());
                if magic != REC_START {
                    // lost framing (should not happen): drop the queue
                    let n = q_len();
                    Q_TAIL.store(Q_TAIL.load(Ordering::Relaxed).wrapping_add(n), Ordering::Release);
                    sd_error("queue", magic);
                    return;
                }
                let utc_s = i64::from_le_bytes(h[4..12].try_into().unwrap());
                let period = u32::from_le_bytes(h[12..16].try_into().unwrap());
                let total = u32::from_le_bytes(h[16..20].try_into().unwrap());
                let mut slot = w.next_slot % N_SLOTS;
                for _ in 0..N_SLOTS {
                    if Some(slot) != w.busy && Some(slot) != w.keep && w.pending.map(|d| d.slot) != Some(slot) {
                        break;
                    }
                    slot = (slot + 1) % N_SLOTS;
                }
                w.next_slot = (slot + 1) % N_SLOTS;
                w.st = WState::Data { utc_s, period, total, done: 0, slot };
            }
            WState::Data { utc_s, period, total, done, slot } => {
                if done == total {
                    w.st = WState::Trailer { utc_s, period, total, slot };
                    continue;
                }
                let n = ((total - done) as usize).min(512 - done as usize % 512);
                if avail < n {
                    return;
                }
                let mut blk = [0u8; 512];
                q_pop(&mut blk[..n]);
                let t0 = timer_us();
                let r = sd
                    .vm
                    .file_seek_from_start(sd.audio, slot * SLOT_BYTES + done)
                    .and_then(|_| sd.vm.write(sd.audio, &blk[..n]));
                if let Err(e) = r {
                    sd_error("audio write", e);
                }
                w.write_max_us = w.write_max_us.max((timer_us() - t0) as u32);
                w.st = WState::Data { utc_s, period, total, done: done + n as u32, slot };
            }
            WState::Trailer { utc_s, period, total, slot } => {
                if avail < END_LEN {
                    return;
                }
                let mut e = [0u8; END_LEN];
                q_pop(&mut e);
                let v = |i: usize| u32::from_le_bytes(e[i * 4..i * 4 + 4].try_into().unwrap());
                if w.pending.is_some() {
                    w.missed += 1;
                }
                w.pending = Some(Done { utc_s, slot, bytes: total, period, late: v(1), clipped: v(2), lost: v(3) });
                w.st = WState::Header;
            }
        }
    }
}

/// A capture in `Q65AUDIO.PCM`, read by the decoder: s16 -> f32 / 32768, as the radio app.  Reads
/// go straight to the card, 16 KiB at a time, through a cache.
const PCM_CACHE: usize = 32;
struct PcmCache {
    first: u32,
    n: u32,
    blocks: [Block; PCM_CACHE],
}
struct SdPcm {
    off: u32,
    samples: usize,
    cache: core::cell::RefCell<PcmCache>,
}
impl SdPcm {
    fn new(off: u32, samples: usize) -> Self {
        Self { off, samples, cache: core::cell::RefCell::new(PcmCache { first: 0, n: 0, blocks: core::array::from_fn(|_| Block::new()) }) }
    }
}
impl SampleSource for SdPcm {
    fn len(&self) -> usize {
        self.samples
    }
    fn read_block(&self, start: usize, out: &mut [f32]) -> usize {
        pump();
        let n = if start >= self.samples { 0 } else { out.len().min(self.samples - start) };
        out[n..].iter_mut().for_each(|v| *v = 0.0);
        let Some(sd) = sd() else {
            out[..n].iter_mut().for_each(|v| *v = 0.0);
            return n;
        };
        let end_block = (self.off + 2 * self.samples as u32).div_ceil(512);
        let mut c = self.cache.borrow_mut();
        for (i, o) in out[..n].iter_mut().enumerate() {
            let p = self.off + 2 * (start + i) as u32;
            let fb = p / 512;
            if fb < c.first || fb >= c.first + c.n {
                let k = (end_block - fb).min(PCM_CACHE as u32);
                if let Err(e) = sd.audio_read(fb, &mut c.blocks[..k as usize]) {
                    sd_error("audio read", e);
                }
                c.first = fb;
                c.n = k;
            }
            let blk = &c.blocks[(fb - c.first) as usize].contents;
            let j = (p % 512) as usize;
            *o = i16::from_le_bytes([blk[j], blk[j + 1]]) as f32 * (1.0 / 32768.0);
        }
        n
    }
}

/// Largest spill row moved in one transfer (the decoder's rows are 7 KiB).
const ROW_MAX: usize = 8192;

/// The decoder's spill store in `Q65SPEC.TMP` (an SD file on the radio too).
struct SdStore {
    ncols: usize,
    nrows: usize,
    dropped: Cell<usize>,
}
fn as_bytes(v: &[f32]) -> &[u8] {
    unsafe { core::slice::from_raw_parts(v.as_ptr() as *const u8, v.len() * 4) }
}
fn as_bytes_mut(v: &mut [f32]) -> &mut [u8] {
    unsafe { core::slice::from_raw_parts_mut(v.as_mut_ptr() as *mut u8, v.len() * 4) }
}
impl SpectraStore for SdStore {
    fn begin(&mut self, ncols: usize) {
        self.ncols = ncols;
        self.nrows = 0;
    }
    fn append_row(&mut self, row: &[f32]) {
        pump();
        let rb = self.ncols * 4;
        let Some(sd) = sd() else { return };
        if (self.nrows + 1) * rb > SPEC_BYTES as usize {
            self.dropped.set(self.dropped.get() + 1);
        } else if rb % 512 == 0 && rb <= ROW_MAX {
            // whole blocks: one multi-block write
            let mut blks: [Block; ROW_MAX / 512] = core::array::from_fn(|_| Block::new());
            let nb = rb / 512;
            let bytes = as_bytes(&row[..self.ncols]);
            for (i, bl) in blks[..nb].iter_mut().enumerate() {
                bl.contents.copy_from_slice(&bytes[i * 512..(i + 1) * 512]);
            }
            if let Err(e) = sd.spec_write((self.nrows * nb) as u32, &blks[..nb]) {
                sd_error("spill write", e);
            }
        } else if let Err(e) = sd
            .vm
            .file_seek_from_start(sd.spec, (self.nrows * rb) as u32)
            .and_then(|_| sd.vm.write(sd.spec, as_bytes(&row[..self.ncols])))
        {
            sd_error("spill write", e);
        }
        self.nrows += 1;
    }
    fn read_row(&self, idx: usize, out: &mut [f32]) {
        pump();
        let rb = self.ncols * 4;
        let Some(sd) = sd() else { return };
        if (idx + 1) * rb > SPEC_BYTES as usize {
            out.iter_mut().for_each(|v| *v = 0.0);
            return;
        }
        if rb % 512 == 0 && rb <= ROW_MAX {
            let mut blks: [Block; ROW_MAX / 512] = core::array::from_fn(|_| Block::new());
            let nb = rb / 512;
            if let Err(e) = sd.spec_read((idx * nb) as u32, &mut blks[..nb]) {
                sd_error("spill read", e);
            }
            let bytes = as_bytes_mut(&mut out[..self.ncols]);
            for (i, bl) in blks[..nb].iter().enumerate() {
                bytes[i * 512..(i + 1) * 512].copy_from_slice(&bl.contents);
            }
            return;
        }
        if let Err(e) = sd
            .vm
            .file_seek_from_start(sd.spec, (idx * rb) as u32)
            .and_then(|_| sd.vm.read(sd.spec, as_bytes_mut(&mut out[..self.ncols])).map(|_| ()))
        {
            sd_error("spill read", e);
        }
    }
    fn nrows(&self) -> usize {
        self.nrows
    }
    fn ncols(&self) -> usize {
        self.ncols
    }
}

/// Make `file` at least `bytes` long (zeros), polling USB.
fn extend_file(b: &mut Board, vm: &Vm, file: RawFile, bytes: u32, name: &str) -> Result<(), String> {
    let len = vm.file_length(file).map_err(|e| format!("{:?}", e))?;
    if len >= bytes {
        return Ok(());
    }
    b.print(&format!("-- making {} ({} KB) on the SD card ...", name, bytes / 1024));
    vm.file_seek_from_end(file, 0).map_err(|e| format!("{:?}", e))?;
    let z = [0u8; 512];
    let mut at = len;
    let t0 = timer_us();
    while at < bytes {
        let n = (bytes - at).min(512 - at % 512);
        vm.write(file, &z[..n as usize]).map_err(|e| format!("{:?}", e))?;
        at += n;
        b.poll();
        pump();
    }
    vm.flush_file(file).map_err(|e| format!("{:?}", e))?;
    b.print(&format!("   done in {:.1} s", (timer_us() - t0) as f32 / 1e6));
    Ok(())
}

/// Start the card and open (making them the first time) the two files.
fn sd_start(b: &mut Board, card: Card, peri_hz: u32) -> Result<(), String> {
    // SPI1 held against the display while the card is set up directly
    let bus = lcd::BusGuard::new();
    let bytes = card.num_bytes().map_err(|e| format!("card: {:?}", e))?;
    // block 0 at 400 kHz, then the fastest speed that reads it the same
    let mut slow = [Block::new()];
    card.read(&mut slow, BlockIdx(0)).map_err(|e| format!("block 0: {:?}", e))?;
    let c = &slow[0].contents;
    let mut s = String::from("   block 0: partition 1");
    for x in &c[446..462] {
        let _ = write!(s, " {:02x}", x);
    }
    let _ = write!(s, "; signature {:02x} {:02x}; starts {:02x} {:02x} {:02x}", c[510], c[511], c[0], c[1], c[2]);
    b.print(&s);
    let mut speed = 0;
    for mhz in [25u32, 18, 12, 8, 4, 1] {
        card.spi(|d| d.bus_mut().set_baudrate(peri_hz.Hz(), mhz.MHz()));
        let mut fast = [Block::new()];
        let ok = (0..4).all(|_| card.read(&mut fast, BlockIdx(0)).is_ok() && fast[0].contents == slow[0].contents);
        if ok {
            speed = mhz;
            break;
        }
        b.print(&format!("   block 0 reads differently at {} MHz", mhz));
    }
    if speed == 0 {
        return Err(String::from("block 0 reads differently at every speed above 400 kHz"));
    }
    // a FAT boot sector in block 0 (jump, 512-byte sectors) where a partition table would be
    let floppy = (c[0] == 0xEB || c[0] == 0xE9) && c[11] == 0x00 && c[12] == 0x02 && (c[446] & 0x7F) != 0;
    let floppy_type = if !floppy {
        0
    } else if &c[82..87] == b"FAT32" {
        0x0C
    } else {
        0x06
    };
    b.print(&format!(
        "   SPI clock {} MHz; {}",
        speed,
        match floppy_type {
            0 => "partition table",
            0x0C => "no partition table, FAT32 from block 0",
            _ => "no partition table, FAT12/16 from block 0",
        }
    ));
    drop(bus);
    let card_blocks = (bytes / 512) as u32;
    let vm: Vm = VolumeManager::new(Disk { card, floppy_type, card_blocks, last_read: Cell::new(0) }, FixedTime);
    let vol = vm.open_raw_volume(VolumeIdx(0)).map_err(|e| format!("volume: {:?}", e))?;
    let root = vm.open_root_dir(vol).map_err(|e| format!("root: {:?}", e))?;
    let audio = vm
        .open_file_in_dir(root, "Q65AUDIO.PCM", FileMode::ReadWriteCreateOrAppend)
        .map_err(|e| format!("Q65AUDIO.PCM: {:?}", e))?;
    let spec = vm
        .open_file_in_dir(root, "Q65SPEC.TMP", FileMode::ReadWriteCreateOrAppend)
        .map_err(|e| format!("Q65SPEC.TMP: {:?}", e))?;
    extend_file(b, &vm, audio, AUDIO_BYTES, "Q65AUDIO.PCM")?;
    extend_file(b, &vm, spec, SPEC_BYTES, "Q65SPEC.TMP")?;
    // the link at 25 MHz: write a pattern to the spill file and read it back
    let mut pat = [0u8; 2048];
    let seed = timer_us() as u32;
    for (i, v) in pat.iter_mut().enumerate() {
        *v = (seed.wrapping_mul(2_654_435_761).wrapping_add(i as u32 * 40_503) >> 13) as u8;
    }
    let mut back = [0u8; 2048];
    vm.file_seek_from_start(spec, 0)
        .and_then(|_| vm.write(spec, &pat))
        .and_then(|_| vm.file_seek_from_start(spec, 0))
        .and_then(|_| vm.read(spec, &mut back))
        .map_err(|e| format!("check: {:?}", e))?;
    // (the one-block cache moved on to blocks 0, 1, 2 before block 3 came back: all four were read)
    if pat != back {
        let bad = pat.iter().zip(back.iter()).filter(|(a, b)| a != b).count();
        return Err(format!("read-back check failed ({} of 2048 bytes differ)", bad));
    }
    let t0 = timer_us();
    let audio_runs = map_file(b, &vm, audio, AUDIO_BYTES)?;
    let spec_runs = map_file(b, &vm, spec, SPEC_BYTES)?;
    let pieces = format!("files in {} + {} pieces on the card", audio_runs.len(), spec_runs.len());
    b.print(&format!("   {} (mapped in {:.1} s)", pieces, (timer_us() - t0) as f32 / 1e6));
    let card_mb = (bytes / 1_000_000) as u32;
    unsafe { *addr_of_mut!(SD) = Some(Sd { vm, root, audio, spec, card_mb, audio_runs, spec_runs, pieces }) };
    Ok(())
}

// ---------------------------------------------------------------------------------------------
// settings, kept in the second-last 4 KiB sector of flash

/// Flash offset of the settings sector (the firmware is far below it).  Not the last sector: every
/// UF2 carries the RP2350-E10 workaround block for 0x10ffff00, which on 4 MB of flash lands at
/// 0x3fff00 and so erases the last sector at each drag-and-drop flash.
const SET_OFFS: u32 = 0x003F_E000;
const XIP_BASE: u32 = 0x1000_0000;
const SET_MAGIC: u32 = 0x5336_3551; // "Q65S"
const SET_VERSION: u32 = 1;
const SET_BYTES: usize = 256; // one flash page
const PPM_MAGIC: u32 = 0x4d50_5051; // "QPPM"
const LCD_MAGIC: u32 = 0x4443_4c51; // "QLCD"
const TCH_MAGIC: u32 = 0x4843_5451; // "QTCH"
const CW_MAGIC: u32 = 0x4957_4351; // "QCWI"
const MOD_MAGIC: u32 = 0x444f_4d51; // "QMOD"
/// Save a newly measured clock rate when it differs from the kept one by more than this, ppm.
const PPM_SAVE_STEP: f32 = 1.0;
const MSG_MAX: usize = 39;
/// Most AP messages kept in `EXPECT.TXT` (up to 3 of them in use).
const LIB_MAX: usize = 50;
const LIB_FILE: &str = "EXPECT.TXT";

/// Boot ROM flash functions, looked up before they are needed (the lookup code is in flash).
#[derive(Clone, Copy)]
struct FlashFns {
    connect: unsafe extern "C" fn(),
    exit_xip: unsafe extern "C" fn(),
    erase: unsafe extern "C" fn(u32, usize, u32, u8),
    program: unsafe extern "C" fn(u32, *const u8, usize),
    flush: unsafe extern "C" fn(),
}
static mut FLASH_FNS: MaybeUninit<FlashFns> = MaybeUninit::uninit();

/// Erase the 4 KiB sector at flash offset `offs` and program its first page from `data`, then
/// restore the fast XIP read set up at boot.  Runs from RAM and touches no flash: the caller holds
/// interrupts off (the timer interrupt's code is in flash), about 50 ms, less than the ADC ring holds.
#[inline(never)]
#[link_section = ".data.ramfunc"]
unsafe fn flash_page_write(f: *const FlashFns, offs: u32, data: *const u8) {
    const QMI: usize = 0x400d_0000;
    let m0 = [(QMI + 0x0c) as *mut u32, (QMI + 0x10) as *mut u32, (QMI + 0x14) as *mut u32]; // TIMING, RFMT, RCMD
    let (t, rf, rc) = (read_volatile(m0[0]), read_volatile(m0[1]), read_volatile(m0[2]));
    let f = read_volatile(f);
    (f.connect)();
    (f.exit_xip)();
    (f.erase)(offs, 4096, 4096, 0x20);
    (f.program)(offs, data, SET_BYTES);
    (f.flush)();
    write_volatile(m0[0], t);
    write_volatile(m0[1], rf);
    write_volatile(m0[2], rc);
}

fn fnv1a(b: &[u8]) -> u32 {
    b.iter().fold(0x811c_9dc5u32, |h, &x| (h ^ x as u32).wrapping_mul(0x0100_0193))
}

impl Settings {
    fn defaults() -> Self {
        Settings { period: 30, submode: 1, fmin: 600.0, fmax: 1800.0, expect: Vec::new(), adc: 2, auto: true, ppm: None, rot: 1, cal: None, cw: false, fam: Family::Q65, jsub: 1 }
    }
    fn to_bytes(&self) -> [u8; SET_BYTES] {
        let mut b = [0xFFu8; SET_BYTES];
        let mut put = |o: usize, v: u32| b[o..o + 4].copy_from_slice(&v.to_le_bytes());
        put(0, SET_MAGIC);
        put(4, SET_VERSION);
        put(8, self.period);
        put(12, self.submode as u32);
        put(16, self.fmin.to_bits());
        put(20, self.fmax.to_bits());
        put(24, self.adc as u32);
        put(28, self.auto as u32);
        put(32, self.expect.len() as u32);
        for i in 0..3 {
            let o = 36 + i * (MSG_MAX + 1);
            b[o..o + MSG_MAX + 1].fill(0);
            if let Some((m, _)) = self.expect.get(i) {
                let m = m.as_bytes();
                b[o..o + m.len().min(MSG_MAX)].copy_from_slice(&m[..m.len().min(MSG_MAX)]);
            }
        }
        let end = 36 + 3 * (MSG_MAX + 1);
        let crc = fnv1a(&b[..end]);
        b[end..end + 4].copy_from_slice(&crc.to_le_bytes());
        if let Some(ppm) = self.ppm {
            let o = end + 4;
            b[o..o + 4].copy_from_slice(&PPM_MAGIC.to_le_bytes());
            b[o + 4..o + 8].copy_from_slice(&ppm.to_bits().to_le_bytes());
            let crc = fnv1a(&b[o..o + 8]);
            b[o + 8..o + 12].copy_from_slice(&crc.to_le_bytes());
        }
        let o = end + 16;
        b[o..o + 4].copy_from_slice(&LCD_MAGIC.to_le_bytes());
        b[o + 4..o + 8].copy_from_slice(&(self.rot as u32).to_le_bytes());
        let crc = fnv1a(&b[o..o + 8]);
        b[o + 8..o + 12].copy_from_slice(&crc.to_le_bytes());
        if let Some(c) = self.cal {
            let o = end + 28;
            let v = [TCH_MAGIC, c.rot as u32 | (c.swap as u32) << 8, c.x_lo as u32, c.x_hi as u32, c.y_lo as u32, c.y_hi as u32];
            for (i, x) in v.iter().enumerate() {
                b[o + i * 4..o + i * 4 + 4].copy_from_slice(&x.to_le_bytes());
            }
            let crc = fnv1a(&b[o..o + 24]);
            b[o + 24..o + 28].copy_from_slice(&crc.to_le_bytes());
        }
        let o = end + 60;
        b[o..o + 4].copy_from_slice(&CW_MAGIC.to_le_bytes());
        b[o + 4..o + 8].copy_from_slice(&(self.cw as u32).to_le_bytes());
        let crc = fnv1a(&b[o..o + 8]);
        b[o + 8..o + 12].copy_from_slice(&crc.to_le_bytes());
        let o = end + 72;
        b[o..o + 4].copy_from_slice(&MOD_MAGIC.to_le_bytes());
        b[o + 4..o + 8].copy_from_slice(&(self.fam.code() | (self.jsub as u32) << 8).to_le_bytes());
        let crc = fnv1a(&b[o..o + 8]);
        b[o + 8..o + 12].copy_from_slice(&crc.to_le_bytes());
        b
    }
    /// The settings in flash, if there are valid ones.
    fn load() -> Option<Self> {
        let b: &[u8] = unsafe { core::slice::from_raw_parts((XIP_BASE + SET_OFFS) as *const u8, SET_BYTES) };
        let get = |o: usize| u32::from_le_bytes(b[o..o + 4].try_into().unwrap());
        let end = 36 + 3 * (MSG_MAX + 1);
        if get(0) != SET_MAGIC || get(4) != SET_VERSION || get(end) != fnv1a(&b[..end]) {
            return None;
        }
        let period = get(8);
        let submode = get(12);
        let adc = get(24);
        let n = get(32) as usize;
        if !matches!(period, 15 | 30 | 60) || submode > 4 || adc > 2 || n > 3 {
            return None;
        }
        let mut expect = Vec::new();
        for i in 0..n {
            let o = 36 + i * (MSG_MAX + 1);
            let raw = &b[o..o + MSG_MAX];
            let len = raw.iter().position(|&c| c == 0).unwrap_or(MSG_MAX);
            let msg = String::from(core::str::from_utf8(&raw[..len]).ok()?);
            let cw = codeword(&msg)?;
            expect.push((msg, cw));
        }
        let o = end + 4;
        let ppm = (get(o) == PPM_MAGIC && get(o + 8) == fnv1a(&b[o..o + 8]))
            .then(|| f32::from_bits(get(o + 4)))
            .filter(|p| p.abs() <= 500.0);
        let o = end + 16;
        let rot = if get(o) == LCD_MAGIC && get(o + 8) == fnv1a(&b[o..o + 8]) && get(o + 4) == 3 { 3 } else { 1 };
        let o = end + 28;
        let cal = (get(o) == TCH_MAGIC && get(o + 24) == fnv1a(&b[o..o + 24])).then(|| Cal {
            rot: if get(o + 4) & 0xff == 3 { 3 } else { 1 },
            swap: get(o + 4) >> 8 & 1 == 1,
            x_lo: get(o + 8) as i32,
            x_hi: get(o + 12) as i32,
            y_lo: get(o + 16) as i32,
            y_hi: get(o + 20) as i32,
        });
        let o = end + 60;
        let cw = get(o) == CW_MAGIC && get(o + 8) == fnv1a(&b[o..o + 8]) && get(o + 4) == 1;
        // the mode family (Q65 if the record is not there: settings from before JT4 / JT65 / PI4)
        let o = end + 72;
        let (fam, jsub) = if get(o) == MOD_MAGIC && get(o + 8) == fnv1a(&b[o..o + 8]) {
            let v = get(o + 4);
            (Family::from_code(v & 0xff).unwrap_or(Family::Q65), ((v >> 8) as u8).min(6))
        } else {
            (Family::Q65, 1)
        };
        Some(Settings {
            fam,
            jsub,
            cw,
            cal,
            rot,
            ppm,
            period,
            submode: submode as u8,
            fmin: f32::from_bits(get(16)),
            fmax: f32::from_bits(get(20)),
            expect,
            adc: adc as u8,
            auto: get(28) == 1,
        })
    }
    /// Keep these settings in flash (nothing is written if they are already there).
    fn save(&self) -> bool {
        let page = self.to_bytes();
        let now: &[u8] = unsafe { core::slice::from_raw_parts((XIP_BASE + SET_OFFS) as *const u8, SET_BYTES) };
        if now == &page[..] {
            return false;
        }
        // core 1 runs from flash too: it waits in RAM while the flash is written
        if !core1_park() {
            return false;
        }
        cortex_m::interrupt::free(|_| unsafe { flash_page_write(addr_of!(FLASH_FNS) as *const FlashFns, SET_OFFS, page.as_ptr()) });
        PARK.store(0, Ordering::Release);
        true
    }
}

// ---------------------------------------------------------------------------------------------
// core 1: the touch screen and display

/// Core 1's stack (in words).
static CORE1_STACK: hal::multicore::Stack<4096> = hal::multicore::Stack::new();
static CORE1_UP: AtomicBool = AtomicBool::new(false);
/// Core 1 parked for a flash write: 0 running, 1 asked to park, 2 going to park, 3 parked in RAM.
static PARK: AtomicU8 = AtomicU8::new(0);

/// Core 1: the touch screen, clock rows, animation and redraws, about every millisecond.
fn core1_main() {
    loop {
        if PARK.compare_exchange(1, 2, Ordering::AcqRel, Ordering::Relaxed).is_ok() {
            unsafe { core1_parked(PARK.as_ptr()) };
        }
        // (skipped while core 0 holds the screen)
        if let Some(mut s) = SCREEN.try_lock() {
            s.service();
        }
        lcd::delay_us(1000);
    }
}

/// Core 1 waits here, in RAM, touching no flash, until the flash write is done.
#[inline(never)]
#[link_section = ".data.ramfunc"]
unsafe fn core1_parked(park: *mut u8) {
    write_volatile(park, 3);
    cortex_m::asm::dsb();
    while read_volatile(park) != 0 {}
    cortex_m::asm::dsb();
}

/// Park core 1 in RAM (true once it is there; false if it did not come within a second, when the
/// flash is left alone).  Core 0 must not hold the screen meanwhile.
fn core1_park() -> bool {
    if !CORE1_UP.load(Ordering::Acquire) {
        return true;
    }
    PARK.store(1, Ordering::Release);
    let t0 = timer_us();
    loop {
        match PARK.load(Ordering::Acquire) {
            3 => return true,
            1 if timer_us() - t0 > 1_000_000 => {
                if PARK.compare_exchange(1, 0, Ordering::AcqRel, Ordering::Relaxed).is_ok() {
                    return false;
                }
            }
            _ => {}
        }
    }
}

// ---------------------------------------------------------------------------------------------
// board

type Bus = hal::usb::UsbBus;

struct Board {
    usb: UsbDevice<'static, Bus>,
    serial: SerialPort<'static, Bus>,
    /// Typed while identify runs: a part line, and whole lines to run afterwards.
    typed: String,
    later: Vec<String>,
    /// Identify is running (only then does [`Platform::stop`] look for a stop), it has been told to
    /// stop, and when the serial port and taps were last looked at.
    identifying: bool,
    stopping: bool,
    stop_at: u64,
}

impl Board {
    fn poll(&mut self) {
        self.usb.poll(&mut [&mut self.serial]);
    }
    /// Write all of `data`; gives up when nothing has been taken for 250 ms.
    fn write_all(&mut self, mut data: &[u8]) {
        let mut t0 = timer_us();
        while !data.is_empty() {
            self.poll();
            if self.usb.state() != UsbDeviceState::Configured || timer_us() - t0 > 250_000 {
                return;
            }
            match self.serial.write(data) {
                Ok(n) if n > 0 => {
                    data = &data[n..];
                    t0 = timer_us();
                }
                Ok(_) | Err(UsbError::WouldBlock) => {}
                Err(_) => return,
            }
        }
        let _ = self.serial.flush();
    }
    fn print(&mut self, s: &str) {
        self.write_all(s.as_bytes());
        self.write_all(b"\r\n");
    }
}

impl Platform for Board {
    fn now_us(&mut self) -> u64 {
        timer_us()
    }
    fn print(&mut self, s: &str) {
        Board::print(self, s)
    }
    fn idle(&mut self) {
        self.poll();
        pump();
    }
    /// Identify stops for the Identify button, a tap on the main page's top row, or `id` typed;
    /// other lines typed meanwhile run afterwards.  Looked at every 20 ms at most (the decoders
    /// ask every 2 ms or so); once stopping, it stays so until identify returns.
    fn stop(&mut self) -> bool {
        if !self.identifying {
            return false;
        }
        if self.stopping {
            return true;
        }
        let now = timer_us();
        if now - self.stop_at < STOP_POLL_US {
            return false;
        }
        self.stop_at = now;
        self.poll();
        let mut buf = [0u8; 64];
        let n = self.serial.read(&mut buf).unwrap_or(0);
        for &c in &buf[..n] {
            if c != b'\r' && c != b'\n' {
                if self.typed.len() < 64 {
                    self.typed.push(c as char);
                }
            } else if !self.typed.trim().is_empty() {
                let l = core::mem::take(&mut self.typed);
                self.later.push(l);
            }
        }
        let typed = self.later.iter().position(|l| l.trim() == "id").map(|i| self.later.remove(i)).is_some();
        let tapped = {
            let mut t = TAPS.lock();
            t.iter().position(|c| c == "id").map(|i| t.remove(i)).is_some()
        };
        if typed || tapped {
            self.stopping = true;
            self.print("-- identify: stopping");
        }
        self.stopping
    }
}

// ---------------------------------------------------------------------------------------------
// the LCD: 480 x 320 landscape, 48 x 16 characters of 10 x 20, with the XPT2046 touch screen

const COLS: usize = 48;
/// Columns of the top two rows (the Menu button is to their right).
const TOP_COLS: usize = 37;
const ROW_H: i32 = 20;
/// The decode list: rows from this y down to the bottom.
const LIST_Y: i32 = 80;
const LIST_ROWS: usize = 12;
const GREY: Rgb565 = Rgb565::new(14, 28, 14);
/// Menu button and settings pages: dark blue lettering on cyan; buttons dark blue, green when
/// selected, with white lettering.  The main page keeps white and colours on black.
const BG: Rgb565 = Rgb565::CYAN;
const FG: Rgb565 = Rgb565::new(0, 0, 16);
const BTN: Rgb565 = FG;
const BTN_ON: Rgb565 = Rgb565::new(0, 40, 0);
/// Buttons: corner radius and white outline width, in pixels.
const BTN_RADIUS: u32 = 10;
const BTN_EDGE: u32 = 2;
const BAR_Y: u16 = 47;
const BAR_H: u16 = 6;
/// Touch polling interval.
const TOUCH_POLL_US: u64 = 30_000;
/// A press on the main page's decode list (or its heading) held this long clears the list.
const LONG_PRESS_US: u64 = 1_000_000;
/// The decoding animation at the end of row 0: segments of a bar, a light running to and fro.
/// Row 0's text keeps to `ANIM_COLS` while it shows.
const ANIM_X: u16 = 332;
const ANIM_Y: u16 = 4;
const ANIM_SEGS: u16 = 5;
const ANIM_SEG_W: u16 = 6;
const ANIM_GAP: u16 = 2;
const ANIM_H: u16 = 12;
const ANIM_COLS: usize = 33;
/// How often identify looks for a stop (serial and taps), us.
const STOP_POLL_US: u64 = 20_000;
const ANIM_FRAME_US: u64 = 100_000;

#[derive(Clone, Copy, PartialEq)]
enum Page {
    Main,
    Settings,
    /// Calibration: waiting for the tap on target n.
    Cal(usize),
    /// The AP messages kept in `EXPECT.TXT`.
    Expect,
    /// The keyboard, for a new AP message.
    Keys,
}

#[derive(Clone, Copy, PartialEq)]
enum Act {
    Menu,
    Back,
    Fam(Family),
    Period(u32),
    Sub(u8),
    Flip,
    Calibrate,
    Zero,
    Cw,
    Expect,
    /// Row n of the AP messages shown.
    Row(u8),
    Up,
    Down,
    Add,
    Delete,
    Key(u8),
    Bksp,
    Cancel,
    Ok,
    /// Identify the mode (or stop identifying).
    Identify,
    /// Save the last capture on the card.
    Save,
}

/// x, y, w, h, label, action
type Btn = (i32, i32, i32, i32, &'static str, Act);

const MAIN_BTNS: [Btn; 1] = [(376, 0, 104, 44, "Menu", Act::Menu)];
/// Settings page rows: mode, period (Q65 only), submode; the other buttons below them.
const SET_MODE_Y: i32 = 54;
const SET_PERIOD_Y: i32 = 110;
const SET_SUB_Y: i32 = 166;
const SET_ROW_H: i32 = 48;
const SUB_LABELS: [&str; 7] = ["A", "B", "C", "D", "E", "F", "G"];

/// The settings page's buttons for this mode (the submode row has as many as the family has).
fn set_btns(sel: &ModeSel) -> Vec<Btn> {
    let mut v: Vec<Btn> = Vec::new();
    v.push((100, 0, 120, 44, "Identify", Act::Identify));
    v.push((230, 0, 136, 44, "Save audio", Act::Save));
    v.push((376, 0, 104, 44, "Back", Act::Back));
    for (i, f) in Family::ALL.iter().enumerate() {
        v.push((130 + i as i32 * 86, SET_MODE_Y, 80, SET_ROW_H, f.name(), Act::Fam(*f)));
    }
    if sel.fam == Family::Q65 {
        v.push((130, SET_PERIOD_Y, 90, SET_ROW_H, "15 s", Act::Period(15)));
        v.push((230, SET_PERIOD_Y, 90, SET_ROW_H, "30 s", Act::Period(30)));
        v.push((330, SET_PERIOD_Y, 90, SET_ROW_H, "60 s", Act::Period(60)));
    }
    let n = sel.fam.submodes() as i32;
    // 5 fit at 70 px apart, 7 at 49
    let (w, pitch) = if n > 5 { (46, 49) } else { (60, 70) };
    for i in 0..n {
        v.push((130 + i * pitch, SET_SUB_Y, w, SET_ROW_H, SUB_LABELS[i as usize], Act::Sub(i as u8)));
    }
    v.push((10, 236, 90, 56, "CW ID", Act::Cw));
    v.push((110, 236, 80, 56, "Flip", Act::Flip));
    v.push((200, 236, 120, 56, "Calibrate", Act::Calibrate));
    v.push((330, 236, 140, 56, "AP messages", Act::Expect));
    v
}
const EXP_BTNS: [Btn; 5] = [
    (376, 0, 104, 44, "Back", Act::Back),
    (400, 52, 70, 84, "Up", Act::Up),
    (400, 184, 70, 84, "Down", Act::Down),
    (10, 276, 120, 40, "Add", Act::Add),
    (140, 276, 120, 40, "Delete", Act::Delete),
];
/// AP messages shown at once, and how far Up / Down move.
const EXP_ROWS: usize = 5;
const EXP_STEP: usize = 4;
const EXP_ROW_Y: i32 = 52;
const EXP_ROW_PITCH: i32 = 44;
/// Delete mode: the message rows turn red.
const BTN_DEL: Rgb565 = Rgb565::new(22, 0, 0);
/// Keyboard rows: keys, and the row's indent in pixels.
const KEY_ROWS: [(&str, i32); 4] = [("1234567890", 0), ("QWERTYUIOP", 0), ("ASDFGHJKL/", 0), ("ZXCVBNM-+", 24)];

fn key_btns() -> Vec<Btn> {
    let mut v = Vec::new();
    for (r, &(keys, indent)) in KEY_ROWS.iter().enumerate() {
        for i in 0..keys.len() {
            v.push((2 + indent + i as i32 * 48, 52 + r as i32 * 52, 44, 46, &keys[i..i + 1], Act::Key(keys.as_bytes()[i])));
        }
    }
    v.push((2, 260, 190, 50, "Space", Act::Key(b' ')));
    v.push((200, 260, 86, 50, "Del", Act::Bksp));
    v.push((294, 260, 90, 50, "Cancel", Act::Cancel));
    v.push((392, 260, 86, 50, "OK", Act::Ok));
    v
}

/// A typed message as kept: upper case, single spaces.
fn norm_msg(m: &str) -> String {
    m.split_whitespace().collect::<Vec<_>>().join(" ").to_ascii_uppercase()
}

/// Why a message cannot be an AP one, if it cannot.
fn msg_problem(m: &str) -> Option<&'static str> {
    if m.len() > MSG_MAX {
        Some("too long")
    } else if codeword(m).is_none() {
        Some("cannot be encoded")
    } else {
        None
    }
}

struct Screen {
    lcd: Lcd,
    touch: Touch,
    /// Touch calibration (None until done once).
    cal: Option<Cal>,
    rot: u8,
    page: Page,
    /// Redraw the page at the next service.
    dirty: bool,
    /// Raw readings at the calibration targets so far.
    cal_raw: [(i32, i32); 3],
    last_poll: u64,
    /// Oldest first: the newest is drawn at the bottom and the list scrolls up when full.
    list: Vec<(String, Rgb565)>,
    /// The AP messages (in use or not), as the main code last gave them, plus taps since.
    lib: Vec<(String, bool)>,
    /// First AP message shown.
    lib_top: usize,
    /// Delete mode: the next tap on a message deletes it.
    deleting: bool,
    /// The new message being typed.
    entry: String,
    /// A line for the AP messages page or the keyboard (empty: the usual one).
    note: String,
    /// What rows 0 and 1 show now (redrawn only when it changes).
    shown: [(String, Rgb565); 2],
    /// Timer second of the last update.
    last_s: u64,
    // set by the main code
    sel: ModeSel,
    running: bool,
    /// Auto start on: starts by itself once it has the time.
    auto: bool,
    decoding: bool,
    cw: bool,
    /// Drawing time: longest update, and the total during the current / last decode.
    draw_max_us: u32,
    dec_draw_us: u32,
    last_dec_draw_us: u32,
    /// Decoding animation: frame number and when it was drawn.
    anim_frame: u32,
    anim_at: u64,
    /// Identify: 0 off, 1 waiting for / capturing its minute, 2 trying the modes.
    ident: u8,
    /// Redraw only what changed on the Settings or AP messages page (a full redraw, `dirty`,
    /// fills the whole screen, about 100 ms, then every button).
    refresh: bool,
    /// The Settings page's buttons as drawn, and whether each is lit.
    drawn: Vec<(Btn, bool)>,
    /// When a press on the main page's decode list began (held for [`LONG_PRESS_US`], it clears
    /// the list).
    list_press: Option<u64>,
}

/// The screen, run by core 1 (touch, clock, animation, redraws) and changed by core 0 through
/// short-lived [`scr`] guards.  A spinlock: 0 free, else the holder's core number + 1.
struct Shared<T> {
    owner: AtomicU8,
    v: UnsafeCell<MaybeUninit<T>>,
}
unsafe impl<T> Sync for Shared<T> {}
struct Held<'a, T>(&'a Shared<T>);
impl<T> Shared<T> {
    const fn new() -> Self {
        Shared { owner: AtomicU8::new(0), v: UnsafeCell::new(MaybeUninit::uninit()) }
    }
    /// Once, before anything takes it.
    fn init(&self, v: T) {
        unsafe { (*self.v.get()).write(v) };
    }
    fn try_lock(&self) -> Option<Held<'_, T>> {
        let me = core_tag();
        if self.owner.compare_exchange(0, me, Ordering::Acquire, Ordering::Relaxed).is_ok() {
            Some(Held(self))
        } else {
            None
        }
    }
    fn lock(&self) -> Held<'_, T> {
        let me = core_tag();
        // taken twice by one core (two guards alive in one statement) would wait for ever
        assert!(self.owner.load(Ordering::Relaxed) != me, "screen held twice");
        loop {
            if let Some(h) = self.try_lock() {
                return h;
            }
            core::hint::spin_loop();
        }
    }
}
impl<T> core::ops::Deref for Held<'_, T> {
    type Target = T;
    fn deref(&self) -> &T {
        unsafe { (*self.0.v.get()).assume_init_ref() }
    }
}
impl<T> core::ops::DerefMut for Held<'_, T> {
    fn deref_mut(&mut self) -> &mut T {
        unsafe { (*self.0.v.get()).assume_init_mut() }
    }
}
impl<T> Drop for Held<'_, T> {
    fn drop(&mut self) {
        self.0.owner.store(0, Ordering::Release);
    }
}

fn core_tag() -> u8 {
    unsafe { &*hal::pac::SIO::ptr() }.cpuid().read().bits() as u8 + 1
}

static SCREEN: Shared<Screen> = Shared::new();
/// Commands from the buttons, for the main code to run as if typed (apart from the screen, so
/// that identify's stop check never waits for a redraw).
static TAPS: Shared<Vec<String>> = Shared::new();

/// The screen, held until the guard goes (one at a time: never two in one statement).
fn scr() -> Held<'static, Screen> {
    SCREEN.lock()
}
fn tap_cmd(c: String) {
    TAPS.lock().push(c);
}

impl Screen {
    fn new(lcd: Lcd) -> Self {
        Screen {
            lcd,
            touch: Touch::new(),
            cal: None,
            rot: 1,
            page: Page::Main,
            dirty: true,
            cal_raw: [(0, 0); 3],
            last_poll: 0,
            list: Vec::new(),
            lib: Vec::new(),
            lib_top: 0,
            deleting: false,
            entry: String::new(),
            note: String::new(),
            shown: [(String::new(), Rgb565::BLACK), (String::new(), Rgb565::BLACK)],
            last_s: u64::MAX,
            sel: ModeSel { fam: Family::Q65, period: 30, qsub: 1, jsub: 1 },
            running: false,
            auto: true,
            decoding: false,
            cw: false,
            draw_max_us: 0,
            dec_draw_us: 0,
            last_dec_draw_us: 0,
            anim_frame: 0,
            anim_at: 0,
            ident: 0,
            refresh: false,
            drawn: Vec::new(),
            list_press: None,
        }
    }

    fn set_decoding(&mut self, on: bool) {
        if on {
            self.dec_draw_us = 0;
            self.anim_frame = 0;
            self.anim_at = 0;
        } else {
            self.last_dec_draw_us = self.dec_draw_us;
        }
        self.decoding = on;
        self.last_s = u64::MAX;
        // the Settings page's "(changes apply after this decode)" note
        self.refresh |= self.page == Page::Settings;
    }

    /// `s` at (x, y), padded to `cols` characters.
    fn text_at(&mut self, x: i32, y: i32, s: &str, fg: Rgb565, bg: Rgb565, cols: usize) {
        let style = MonoTextStyleBuilder::new().font(&FONT_10X20).text_color(fg).background_color(bg).build();
        let mut t = String::from(s);
        t.truncate(cols);
        while t.len() < cols {
            t.push(' ');
        }
        let _ = Text::with_baseline(&t, Point::new(x, y), style, Baseline::Top).draw(&mut self.lcd);
    }

    fn text(&mut self, row_y: i32, s: &str, c: Rgb565) {
        self.text_at(0, row_y, s, c, Rgb565::BLACK, COLS);
    }

    fn button(&mut self, b: &Btn, on: bool) {
        let (x, y, w, h, label, _) = *b;
        if w == 0 {
            return;
        }
        self.button_at(x, y, w, h, label, if on { BTN_ON } else { BTN }, false);
    }

    /// A button: rounded, white edged, the label centred (or at the left).
    fn button_at(&mut self, x: i32, y: i32, w: i32, h: i32, label: &str, bg: Rgb565, left: bool) {
        let style = PrimitiveStyleBuilder::new()
            .fill_color(bg)
            .stroke_color(Rgb565::WHITE)
            .stroke_width(BTN_EDGE)
            .stroke_alignment(StrokeAlignment::Inside)
            .build();
        let r = Rectangle::new(Point::new(x + 2, y + 2), Size::new(w as u32 - 4, h as u32 - 4));
        let _ = RoundedRectangle::with_equal_corners(r, Size::new(BTN_RADIUS, BTN_RADIUS)).into_styled(style).draw(&mut self.lcd);
        let n = label.len().min((w as usize - 12) / 10);
        let tx = if left { x + 12 } else { x + (w - n as i32 * 10) / 2 };
        self.text_at(tx, y + (h - 20) / 2, label, Rgb565::WHITE, bg, n);
    }

    fn lib_in_use(&self) -> usize {
        self.lib.iter().filter(|e| e.1).count()
    }

    /// The typed message line of the keyboard (or a note in red there).
    fn draw_entry(&mut self) {
        if self.note.is_empty() {
            let skip = (self.entry.len() + 1).saturating_sub(36);
            let t = format!("{}_", &self.entry[skip..]);
            self.text_at(6, 12, &t, FG, Rgb565::WHITE, 36);
        } else {
            let t = self.note.clone();
            self.text_at(6, 12, &t, Rgb565::RED, Rgb565::WHITE, 36);
        }
    }

    /// The whole page, after a clear.
    /// The Settings page's buttons and whether each is lit.
    fn set_state(&self) -> Vec<(Btn, bool)> {
        let (p, sub) = (self.sel.period, self.sel.sub());
        set_btns(&self.sel)
            .into_iter()
            .map(|b| {
                let on = match b.5 {
                    Act::Fam(f) => f == self.sel.fam,
                    Act::Period(x) => x == p,
                    Act::Sub(x) => x == sub,
                    Act::Cw => self.cw,
                    Act::Identify => self.ident > 0,
                    _ => false,
                };
                (b, on)
            })
            .collect()
    }

    /// The AP messages page's rows and the note under them; `clear` first paints over the rows'
    /// area (after a scroll, a delete or a change of colour all round).
    fn draw_exp_rows(&mut self, clear: bool) {
        if clear {
            self.lcd.fill_rect(0, EXP_ROW_Y as u16, 392, (EXP_ROWS as i32 * EXP_ROW_PITCH) as u16, BG);
        }
        for i in 0..EXP_ROWS {
            let Some((m, used)) = self.lib.get(self.lib_top + i).cloned() else { break };
            let bg = if self.deleting { BTN_DEL } else if used { BTN_ON } else { BTN };
            self.button_at(10, EXP_ROW_Y + i as i32 * EXP_ROW_PITCH, 380, 40, &m, bg, true);
        }
        if self.lib.is_empty() {
            self.text_at(30, 140, "None yet: tap Add to type one", FG, BG, 29);
        }
        let note = if !self.note.is_empty() {
            self.note.clone()
        } else if self.deleting {
            String::from("Tap one to delete it")
        } else {
            format!("{} of 3 in use", self.lib_in_use())
        };
        self.text_at(270, 286, &note, FG, BG, 20);
    }

    /// Only what changed: on the Settings page, a row whose buttons moved, came or went is painted
    /// over and drawn again, and otherwise only the buttons whose lit state changed are drawn; on
    /// the AP messages page, the rows and the note.  A command that only repeats what a tap already
    /// showed draws nothing.
    fn refresh_page(&mut self) {
        self.refresh = false;
        let t = timer_us();
        match self.page {
            Page::Settings => {
                let new = self.set_state();
                // the rows: top bar, mode, period, submode, bottom (by their y)
                let mut rows: Vec<i32> = new.iter().chain(self.drawn.iter()).map(|(b, _)| b.1).collect();
                rows.sort_unstable();
                rows.dedup();
                for y in rows {
                    let old_row: Vec<&Btn> = self.drawn.iter().filter(|(b, _)| b.1 == y).map(|(b, _)| b).collect();
                    let new_row: Vec<(Btn, bool)> = new.iter().filter(|(b, _)| b.1 == y).cloned().collect();
                    let same_layout = old_row.len() == new_row.len() && old_row.iter().zip(new_row.iter()).all(|(o, (n, _))| *o == n);
                    if same_layout {
                        for (b, on) in new_row.iter() {
                            if !self.drawn.iter().any(|(o, was)| o == b && was == on) {
                                self.button(b, *on);
                            }
                        }
                    } else {
                        // the row's height: its tallest button, old or new
                        let h = old_row.iter().map(|b| b.3).chain(new_row.iter().map(|(b, _)| b.3)).max().unwrap_or(0);
                        self.lcd.fill_rect(0, y as u16, self.lcd.width(), h as u16, BG);
                        self.set_row_label(y);
                        for (b, on) in new_row.iter() {
                            self.button(b, *on);
                        }
                    }
                }
                self.drawn = new;
                let note = if self.decoding { "(changes apply after this decode)" } else { "" };
                self.text_at(10, 298, note, FG, BG, 33);
            }
            Page::Expect => {
                self.button(&EXP_BTNS[4], self.deleting);
                self.draw_exp_rows(true);
            }
            _ => {}
        }
        let us = (timer_us() - t) as u32;
        self.draw_max_us = self.draw_max_us.max(us);
        if self.decoding {
            self.dec_draw_us += us;
        }
    }

    /// The Settings page's text in the row at `y` (after the row was painted over).
    fn set_row_label(&mut self, y: i32) {
        let ty = (SET_ROW_H - 20) / 2;
        if y == 0 {
            self.text_at(10, 12, "Settings", FG, BG, 8);
        } else if y == SET_MODE_Y {
            self.text_at(10, y + ty, "Mode", FG, BG, 4);
        } else if y == SET_PERIOD_Y {
            self.text_at(10, y + ty, "Period", FG, BG, 6);
            if self.sel.fam != Family::Q65 {
                self.text_at(130, y + ty, "1 minute", FG, BG, 8);
            }
        } else if y == SET_SUB_Y && self.sel.fam.submodes() > 0 {
            self.text_at(10, y + ty, "Submode", FG, BG, 7);
        }
    }

    fn redraw(&mut self) {
        self.dirty = false;
        self.refresh = false;
        let (w, h) = (self.lcd.width(), self.lcd.height());
        self.lcd.fill_rect(0, 0, w, h, if self.page == Page::Main { Rgb565::BLACK } else { BG });
        self.shown = [(String::new(), Rgb565::BLACK), (String::new(), Rgb565::BLACK)];
        match self.page {
            Page::Main => {
                let head = format!("{:<9}{:<23}{:>4} {:>5} {:>3}", "UTC", "Message", "Hz", "DT", "dB");
                self.text(LIST_Y - ROW_H - 2, &head, Rgb565::WHITE);
                self.draw_list();
                self.button(&MAIN_BTNS[0], false);
                self.last_s = u64::MAX;
                self.tick();
            }
            Page::Settings => {
                self.text_at(10, 12, "Settings", FG, BG, 8);
                if self.decoding {
                    self.text_at(10, 298, "(changes apply after this decode)", FG, BG, 33);
                }
                let ty = (SET_ROW_H - 20) / 2;
                self.text_at(10, SET_MODE_Y + ty, "Mode", FG, BG, 4);
                self.text_at(10, SET_PERIOD_Y + ty, "Period", FG, BG, 6);
                if self.sel.fam != Family::Q65 {
                    self.text_at(130, SET_PERIOD_Y + ty, "1 minute", FG, BG, 8);
                }
                if self.sel.fam.submodes() > 0 {
                    self.text_at(10, SET_SUB_Y + ty, "Submode", FG, BG, 7);
                }
                self.drawn = self.set_state();
                for (b, on) in self.drawn.clone().iter() {
                    self.button(b, *on);
                }
            }
            Page::Expect => {
                self.text_at(10, 12, "AP messages", FG, BG, 11);
                for b in EXP_BTNS.iter() {
                    let on = b.5 == Act::Delete && self.deleting;
                    self.button(b, on);
                }
                self.draw_exp_rows(false);
            }
            Page::Keys => {
                for b in key_btns().iter() {
                    self.button(b, false);
                }
                self.draw_entry();
            }
            Page::Cal(n) => {
                let (tx, ty) = CAL_POINTS[n];
                self.lcd.fill_rect((tx - 12) as u16, ty as u16 - 1, 25, 3, FG);
                self.lcd.fill_rect(tx as u16 - 1, (ty - 12) as u16, 3, 25, FG);
                self.text_at(90, 130, "Touch the centre of the cross", FG, BG, 29);
                self.text_at(90, 160, format!("({} of 3; a stylus helps)", n + 1).as_str(), FG, BG, 26);
            }
        }
    }

    fn draw_list(&mut self) {
        for i in 0..LIST_ROWS {
            let (t, c) = self.list.get(i).cloned().unwrap_or((String::new(), Rgb565::BLACK));
            self.text(LIST_Y + i as i32 * ROW_H, &t, c);
        }
    }

    fn add(&mut self, line: String, c: Rgb565) {
        if self.list.len() == LIST_ROWS {
            self.list.remove(0);
        }
        self.list.push((line, c));
        if self.page == Page::Main {
            self.draw_list();
        }
    }

    fn set_row(&mut self, i: usize, t: String, c: Rgb565) {
        if self.shown[i].0 != t || self.shown[i].1 != c {
            // row 0 leaves room for the decoding animation while it shows
            let cols = if i == 0 && self.decoding { ANIM_COLS } else { TOP_COLS };
            self.text_at(0, i as i32 * (ROW_H + 2), &t, c, Rgb565::BLACK, cols);
            self.shown[i] = (t, c);
        }
    }

    /// Often (main loop, decoder callbacks): the touch screen, a pending redraw, the clock.
    fn service(&mut self) {
        let now = timer_us();
        if now - self.last_poll >= TOUCH_POLL_US {
            self.last_poll = now;
            let thr = if matches!(self.page, Page::Cal(_)) { touch::Z_CALIBRATE } else { touch::Z_THRESHOLD };
            if let Some(raw) = self.touch.tap(now, thr) {
                self.on_tap(raw);
            }
            // a long press on the decode list clears it
            if let Some(t0) = self.list_press {
                if !self.touch.pressed() || self.page != Page::Main {
                    self.list_press = None;
                } else if timer_us().saturating_sub(t0) >= LONG_PRESS_US {
                    self.list_press = None;
                    self.list.clear();
                    self.draw_list();
                }
            }
        }
        if self.dirty {
            self.redraw();
        } else if self.refresh {
            self.refresh_page();
        }
        self.tick();
        self.animate(now);
    }

    /// While decoding, on the main page: the next frame of the animation (a light running to and
    /// fro along a row of segments, with a dimmer one trailing).
    fn animate(&mut self, now: u64) {
        if !self.decoding || self.page != Page::Main || now - self.anim_at < ANIM_FRAME_US {
            return;
        }
        self.anim_at = now;
        if self.anim_frame == 0 {
            // whatever row 0's longer text left there
            let x0 = ANIM_COLS as u16 * 10;
            self.lcd.fill_rect(x0, 0, TOP_COLS as u16 * 10 - x0, ROW_H as u16, Rgb565::BLACK);
        }
        let n = ANIM_SEGS as i32;
        let f = (self.anim_frame % (2 * (n as u32 - 1))) as i32;
        let (pos, back) = if f < n { (f, -1) } else { (2 * (n - 1) - f, 1) };
        self.anim_frame = self.anim_frame.wrapping_add(1);
        for i in 0..n {
            let c = if i == pos {
                Rgb565::new(0, 63, 31)
            } else if i == pos + back {
                Rgb565::new(0, 32, 16)
            } else {
                Rgb565::new(4, 8, 4)
            };
            let x = ANIM_X + i as u16 * (ANIM_SEG_W + ANIM_GAP);
            self.lcd.fill_rect(x, ANIM_Y, ANIM_SEG_W, ANIM_H, c);
        }
        let us = (timer_us() - now) as u32;
        self.draw_max_us = self.draw_max_us.max(us);
        self.dec_draw_us += us;
    }

    fn on_tap(&mut self, raw: (i32, i32)) {
        if let Page::Cal(n) = self.page {
            self.cal_raw[n] = raw;
            if n < 2 {
                self.page = Page::Cal(n + 1);
            } else if let Some(c) = Cal::from_taps(&self.cal_raw, self.rot) {
                self.cal = Some(c);
                tap_cmd(format!("cal {} {} {} {} {} {}", c.rot, c.swap as u8, c.x_lo, c.x_hi, c.y_lo, c.y_hi));
                self.page = Page::Settings;
            } else {
                self.page = Page::Cal(0); // made no sense: again
            }
            self.dirty = true;
            return;
        }
        let Some(cal) = self.cal else {
            // not calibrated yet: any touch starts the calibration
            self.page = Page::Cal(0);
            self.dirty = true;
            return;
        };
        let (x, y) = cal.map(raw, self.rot, self.lcd.width() as i32, self.lcd.height() as i32);
        let mut btns: Vec<Btn> = match self.page {
            Page::Main => MAIN_BTNS.to_vec(),
            Page::Settings => set_btns(&self.sel),
            Page::Expect => EXP_BTNS.to_vec(),
            Page::Keys => key_btns(),
            Page::Cal(_) => Vec::new(),
        };
        if self.page == Page::Expect {
            for i in 0..EXP_ROWS.min(self.lib.len().saturating_sub(self.lib_top)) {
                btns.push((10, EXP_ROW_Y + i as i32 * EXP_ROW_PITCH, 380, 40, "", Act::Row(i as u8)));
            }
        }
        if self.page == Page::Main && self.ident > 0 {
            // the top row, while identify waits, captures or runs: stop it
            btns.push((0, 0, TOP_COLS as i32 * 10, ROW_H + 2, "", Act::Identify));
        } else if self.page == Page::Main && waiting_for_time() {
            // the clock rows, while there is no GPS or PC time: set the clock to 00:00:00
            btns.push((0, 0, TOP_COLS as i32 * 10, 2 * ROW_H + 2, "", Act::Zero));
        }
        if self.page == Page::Main && y >= LIST_Y - ROW_H - 2 {
            self.list_press = Some(timer_us());
        }
        let Some(act) = btns.iter().find(|b| x >= b.0 && x < b.0 + b.2 && y >= b.1 && y < b.1 + b.3).map(|b| b.5) else {
            return;
        };
        self.note.clear();
        let page0 = self.page;
        match act {
            Act::Menu => self.page = Page::Settings,
            Act::Back => {
                self.deleting = false;
                self.page = if self.page == Page::Expect { Page::Settings } else { Page::Main };
            }
            Act::Expect => {
                self.lib_top = 0;
                self.page = Page::Expect;
            }
            Act::Row(i) => {
                let n = self.lib_top + i as usize;
                if self.deleting {
                    tap_cmd(format!("e-{}", n + 1));
                    self.lib.remove(n);
                    self.deleting = false;
                    self.lib_top = self.lib_top.min(self.lib.len().saturating_sub(EXP_ROWS));
                } else if !self.lib[n].1 && self.lib_in_use() >= 3 {
                    self.note = String::from("3 in use already");
                } else {
                    tap_cmd(format!("e{}", n + 1));
                    self.lib[n].1 = !self.lib[n].1;
                }
            }
            Act::Up => self.lib_top = self.lib_top.saturating_sub(EXP_STEP),
            Act::Down => self.lib_top = (self.lib_top + EXP_STEP).min(self.lib.len().saturating_sub(EXP_ROWS)),
            Act::Delete => self.deleting = !self.deleting,
            Act::Add => {
                self.deleting = false;
                if self.lib.len() >= LIB_MAX {
                    self.note = String::from("The list is full");
                } else {
                    self.entry.clear();
                    self.page = Page::Keys;
                }
            }
            Act::Key(c) => {
                // only the typed line changes: no page redraw
                if self.entry.len() < MSG_MAX && !(c == b' ' && (self.entry.is_empty() || self.entry.ends_with(' '))) {
                    self.entry.push(c as char);
                }
                self.draw_entry();
                return;
            }
            Act::Bksp => {
                self.entry.pop();
                self.draw_entry();
                return;
            }
            Act::Cancel => self.page = Page::Expect,
            Act::Ok => {
                let m = norm_msg(&self.entry);
                if m.is_empty() {
                    self.page = Page::Expect;
                } else if self.lib.iter().any(|e| e.0 == m) {
                    self.note = String::from("Already in the list");
                } else if let Some(p) = msg_problem(&m) {
                    self.note = format!("That message {}", p);
                } else {
                    // in use at once if there is room
                    let used = self.lib_in_use() < 3;
                    tap_cmd(format!("{}{}", if used { "x" } else { "e+" }, m));
                    self.lib.push((m, used));
                    self.lib_top = self.lib.len().saturating_sub(EXP_ROWS);
                    self.page = Page::Expect;
                }
                if !self.note.is_empty() {
                    self.draw_entry();
                    return;
                }
            }
            Act::Fam(f) => {
                self.sel.fam = f;
                tap_cmd(format!("m{}", self.sel.name()));
            }
            Act::Period(p) => {
                self.sel.period = p;
                tap_cmd(format!("m{}", self.sel.name()));
            }
            Act::Sub(s) => {
                if self.sel.fam == Family::Q65 {
                    self.sel.qsub = s;
                } else {
                    self.sel.jsub = s;
                }
                tap_cmd(format!("m{}", self.sel.name()));
            }
            Act::Flip => tap_cmd(String::from("r")),
            Act::Calibrate => self.page = Page::Cal(0),
            // the time of the tap, as a decode may hold up the command for a while; the clock line
            // shows the new time at once
            Act::Zero => {
                tap_cmd(format!("z {}", timer_us()));
                self.last_s = u64::MAX;
            }
            Act::Cw => {
                self.cw = !self.cw;
                tap_cmd(String::from(if self.cw { "w1" } else { "w0" }));
            }
            Act::Identify => {
                // straight back to the main page, whose top row shows identify's progress
                tap_cmd(String::from("id"));
                self.page = Page::Main;
            }
            Act::Save => {
                // back to the main page, where a line says what was saved
                tap_cmd(String::from("ds"));
                self.page = Page::Main;
            }
        }
        // the same page: only what changed (Flip turns the whole picture)
        if self.page == page0 && matches!(self.page, Page::Settings | Page::Expect) && act != Act::Flip {
            self.refresh = true;
        } else {
            self.dirty = true;
        }
    }

    /// Once a second on the main page: the clock, the time source, the period bar.
    fn tick(&mut self) {
        let now = timer_us();
        if now / 1_000_000 == self.last_s || self.page != Page::Main {
            return;
        }
        self.last_s = now / 1_000_000;
        self.update(now);
        let us = (timer_us() - now) as u32;
        self.draw_max_us = self.draw_max_us.max(us);
        if self.decoding {
            self.dec_draw_us += us;
        }
    }

    fn update(&mut self, now: u64) {
        let (utc, gps_time, ppm, manual) = with_rx(|r| (r.clock.utc_us(now), r.gps.has_time(now), r.clock.ppm(), r.manual));
        let mut r0 = String::new();
        match utc {
            Some(u) => {
                let _ = hms(u, &mut r0);
                r0.truncate(8);
            }
            None => r0.push_str("--:--:--"),
        }
        let state = if self.ident == 2 {
            "Identifying: tap to stop"
        } else if self.ident == 1 {
            if with_rx(|r| matches!(r.state, RecState::Rec { .. }) && r.period == 0) {
                "ID capturing: tap to stop"
            } else {
                "ID waiting: tap to stop"
            }
        } else if self.decoding {
            "Decoding"
        } else if self.running {
            "Capturing"
        } else if self.auto {
            "Waiting"
        } else {
            "Halted (g starts)"
        };
        if self.ident > 0 {
            // (no "UTC": the row has room for 33 characters beside the animation)
            let _ = write!(r0, " {}", state);
        } else {
            let _ = write!(r0, " UTC  {}  {}", self.sel.name(), state);
        }
        self.set_row(0, r0, Rgb565::WHITE);

        let (r1, c1) = if sd().is_none() {
            (String::from("SD card not ready"), Rgb565::RED)
        } else if utc.is_none() {
            (String::from("NO TIME: tap here to set 00:00:00"), Rgb565::RED)
        } else if manual {
            (String::from("Time set by hand: tap to set 00:00:00"), Rgb565::RED)
        } else if gps_time {
            (format!("GPS time (PPS)  {:+.2} ppm", ppm), Rgb565::GREEN)
        } else if self.cal.is_none() {
            (String::from("Touch the screen to calibrate it"), GREY)
        } else {
            // time from the PC: nothing to say
            (String::new(), Rgb565::BLACK)
        };
        self.set_row(1, r1, c1);

        // how far through the period
        let w = self.lcd.width();
        let done = match (utc, self.running || self.ident == 1) {
            (Some(u), true) => {
                let p = if self.ident == 1 { 60_000_000 } else { self.sel.cap_period() as i64 * 1_000_000 };
                (u.rem_euclid(p) * w as i64 / p) as u16
            }
            _ => 0,
        };
        self.lcd.fill_rect(0, BAR_Y, done, BAR_H, Rgb565::new(0, 32, 31));
        self.lcd.fill_rect(done, BAR_Y, w - done, BAR_H, Rgb565::new(12, 25, 12));
    }
}

/// No time yet, or only a hand-set one: the main page's clock rows set 00:00:00 when tapped.
fn waiting_for_time() -> bool {
    with_rx(|r| !r.clock.is_synced() || r.manual)
}

fn led(on: bool) {
    let sio = unsafe { &*hal::pac::SIO::ptr() };
    if on {
        sio.gpio_out_set().write(|w| unsafe { w.bits(1 << 25) });
    } else {
        sio.gpio_out_clr().write(|w| unsafe { w.bits(1 << 25) });
    }
}

/// Start the ADC free-running on channel 0 at 96 kHz into the DMA ring (endless mode: it never stops).
fn start_adc_dma() {
    let adc = unsafe { &*hal::pac::ADC::ptr() };
    let dma = unsafe { &*hal::pac::DMA::ptr() };
    adc.cs().modify(|_, w| w.start_many().clear_bit());
    while adc.cs().read().ready().bit_is_clear() {}
    adc.fcs().write(|w| unsafe { w.en().set_bit().dreq_en().set_bit().thresh().bits(1) });
    while adc.fcs().read().level().bits() > 0 {
        let _ = adc.fifo().read();
    }
    adc.div().write(|w| unsafe { w.int().bits(ADC_DIV_INT).frac().bits(0) });

    let ch = dma.ch(DMA_CH);
    ch.ch_read_addr().write(|w| unsafe { w.bits(adc.fifo().as_ptr() as u32) });
    ch.ch_write_addr().write(|w| unsafe { w.bits(RING as u32) });
    ch.ch_trans_count().write(|w| unsafe {
        w.mode().variant(hal::pac::dma::ch::ch_trans_count::MODE_A::ENDLESS).count().bits(1)
    });
    ch.ch_ctrl_trig().write(|w| unsafe {
        w.data_size()
            .variant(hal::pac::dma::ch::ch_ctrl_trig::DATA_SIZE_A::SIZE_HALFWORD)
            .incr_read()
            .clear_bit()
            .incr_write()
            .set_bit()
            .ring_size()
            .bits(RING_BITS)
            .ring_sel()
            .set_bit()
            .chain_to()
            .bits(DMA_CH as u8)
            .treq_sel()
            .variant(hal::pac::dma::ch::ch_ctrl_trig::TREQ_SEL_A::ADC)
            .irq_quiet()
            .set_bit()
            .en()
            .set_bit()
    });
    adc.cs().modify(|_, w| unsafe { w.ainsel().bits(0).en().set_bit().start_many().set_bit() });
}

/// Switch the free-running ADC to input `ch` (0..2); takes effect from the next conversion.
fn select_adc(ch: u8) {
    let adc = unsafe { &*hal::pac::ADC::ptr() };
    adc.cs().modify(|_, w| unsafe { w.ainsel().bits(ch) });
}

/// Index in the ring the DMA will write next.
fn dma_pos() -> usize {
    let dma = unsafe { &*hal::pac::DMA::ptr() };
    let wa = dma.ch(DMA_CH).ch_write_addr().read().bits() as usize;
    ((wa - RING as usize) / 2) & (RING_LEN - 1)
}

/// Board pin of each ADC input.
const PIN_NAME: [&str; 3] = ["GPIO26, pin 31", "GPIO27, pin 32", "GPIO28, pin 34"];

// ---------------------------------------------------------------------------------------------
// stack use: the free RAM below the stack is filled with a pattern at start

const PAINT: u32 = 0x5A5A_A5A5;
extern "C" {
    static mut __sheap: u32;
    static _stack_start: u32;
}
/// Fill the free stack with the pattern, and set the stack limit (MSPLIM) to its bottom so an
/// overflow faults (and is reported) instead of overwriting the decoder's memory.
#[inline(always)]
fn paint_stack() {
    let lo = addr_of_mut!(__sheap) as usize;
    unsafe { core::arch::asm!("msr MSPLIM, {0}", in(reg) (lo + 7) & !7) };
    let sp = cortex_m::register::msp::read() as usize;
    let mut p = lo;
    while p + 256 < sp {
        unsafe { write_volatile(p as *mut u32, PAINT) };
        p += 4;
    }
}
/// (bytes of stack ever used, bytes available)
fn stack_use() -> (usize, usize) {
    let lo = addr_of_mut!(__sheap) as usize;
    let hi = addr_of!(_stack_start) as usize;
    let mut p = lo;
    while p < hi && unsafe { read_volatile(p as *const u32) } == PAINT {
        p += 4;
    }
    (hi - p, hi - lo)
}

// ---------------------------------------------------------------------------------------------

struct Settings {
    period: u32,
    submode: u8,
    fmin: f32,
    fmax: f32,
    expect: Vec<(String, [i32; 63])>,
    /// ADC input 0..2
    adc: u8,
    /// Decode every period from power-up, as soon as the clock and the SD card are ready.
    auto: bool,
    /// The timer's rate error measured last time, ppm (kept after the settings' checksum, so
    /// settings written before it was added still load).
    ppm: Option<f32>,
    /// LCD rotation, 1 or 3 (landscape either way up).
    rot: u8,
    /// Touch screen calibration.
    cal: Option<Cal>,
    /// CW ID: the period after a decode is read as Morse (PI4: each minute's ID from 25 s); off,
    /// no CW is read.
    cw: bool,
    /// Mode family; `period` and `submode` are the Q65 ones, `jsub` the JT4 / JT65 submode (each
    /// is kept while another family is in use).
    fam: Family,
    jsub: u8,
}

impl Settings {
    fn sel(&self) -> ModeSel {
        ModeSel { fam: self.fam, period: self.period, qsub: self.submode, jsub: self.jsub }
    }
    /// The mode's name: `Q65-30B`, `JT4G`, `JT65B`, `PI4`.
    fn mode(&self) -> String {
        self.sel().name()
    }
    /// The capture period: JT4, JT65 and PI4 are one-minute modes.
    fn cap_period(&self) -> u32 {
        self.sel().cap_period()
    }
}

/// The mode chosen: family, Q65 period and submode, and the JT4 / JT65 submode.
#[derive(Clone, Copy, PartialEq)]
struct ModeSel {
    fam: Family,
    period: u32,
    qsub: u8,
    jsub: u8,
}

impl ModeSel {
    fn sub(&self) -> u8 {
        match self.fam {
            Family::Q65 => self.qsub,
            Family::Pi4 => 0,
            f => self.jsub.min(f.submodes() - 1),
        }
    }
    fn name(&self) -> String {
        mode_name(self.fam, self.period, self.sub())
    }
    fn cap_period(&self) -> u32 {
        if self.fam == Family::Q65 {
            self.period
        } else {
            60
        }
    }
    /// Milliseconds captured from the boundary, so the decode starts as soon as the signal can
    /// have ended: Q65-30 / Q65-60 to 2 s before the period ends (DT up to +2 / +6 s); Q65-15
    /// 14.9 s, as its frame ends at 13.25 s with DT 0 (DT up to +1.65 s; the next capture is armed
    /// only once its boundary is 20 ms away, so it can't be the whole 15 s); JT4 and JT65 (about 47 s from 1 s after the
    /// minute) 51 s, keeping DT up to about +3 s whole (EME delay is 2.5 s); PI4 58 s, for its
    /// CW ID from 25 s.
    fn cap_ms(&self) -> u32 {
        match self.fam {
            Family::Q65 if self.period == 15 => 14_900,
            Family::Q65 => (self.period - 2) * 1000,
            Family::Jt4 | Family::Jt65 => JT_CAP_S * 1000,
            Family::Pi4 => 58_000,
        }
    }
}

/// JT4 / JT65 capture length, s.
const JT_CAP_S: u32 = 51;
/// PI4: the CW ID is read from here (s from the minute; the PI4 frame ends at 24.33 s and the ID
/// starts at 25 s).
const PI4_CW_FROM_S: f32 = 24.8;

/// A capture from sample `from` on (the PI4 beacon's CW ID).
struct Skip<'a, S: SampleSource> {
    src: &'a S,
    from: usize,
}

impl<S: SampleSource> SampleSource for Skip<'_, S> {
    fn len(&self) -> usize {
        self.src.len().saturating_sub(self.from)
    }
    fn read_block(&self, start: usize, out: &mut [f32]) -> usize {
        self.src.read_block(self.from + start, out)
    }
}

/// Width of the label / command column in the menu (the longest label is 12).
const COL: usize = 14;

/// One menu row: `  label         text`, the text lined up after the label column (a longer
/// label still gets one space).
fn row(b: &mut Board, label: &str, text: &str) {
    b.print(&format!("  {:<w$} {}", label, text, w = COL - 1));
}

fn menu(b: &mut Board, st: &Settings, sd_msg: &str) {
    let now = timer_us();
    b.print("");
    b.print("================================ Q65 receiver ================================");
    row(b, "Mode", &format!("{}, search {:.0}-{:.0} Hz", st.mode(), st.fmin, st.fmax));
    row(b, "Input", &format!("ADC{} ({})", st.adc, PIN_NAME[st.adc as usize]));
    row(b, "Auto start", if st.auto { "on" } else { "off (g turns it on)" });
    if st.expect.is_empty() {
        row(b, "AP messages", "none in use");
    } else {
        for (i, e) in st.expect.iter().enumerate() {
            row(b, if i == 0 { "AP messages" } else { "" }, &e.0);
        }
    }
    row(b, "CW ID", if st.cw { "on" } else { "off" });
    let (utc, gps_time, manual) = with_rx(|r| (r.clock.utc_us(now), r.gps.has_time(now), r.manual));
    let mut c = String::new();
    match utc {
        Some(u) => {
            let _ = hms(u, &mut c);
            c.truncate(c.len() - 4);
            c.push_str(if gps_time { " UTC from the GPS" } else if manual { " (set by hand)" } else { " UTC from the PC" });
        }
        None => c.push_str("not set (GPS, q65time.ps1 -Sync, or z)"),
    }
    row(b, "Clock", &c);
    row(b, "Clock rate", &st.ppm.map_or(String::from("not measured yet"), |p| format!("{:+.2} ppm (kept in flash)", p)));
    row(b, "SD card", sd_msg);
    for (i, l) in gps_status(now).iter().enumerate() {
        row(b, if i == 0 { "GPS" } else { "" }, l);
    }
    if let Some(f) = last_fault() {
        b.print(&f);
    }
    b.print("");
    b.print("Mode");
    row(b, "m30B", "Q65: period 15 / 30 / 60, submode A-E");
    row(b, "mJT65B", "one-minute modes: JT4A-JT4G, JT65A-JT65C, PI4");
    row(b, "f600 1800", "search range, Hz (lowest tone; JT65: the sync tone)");
    b.print("AP (a priori) messages, Q65 only");
    row(b, "xMSG", "use MSG, e.g. xCQ GB3MHZ JO02 (up to 3); x alone: use none");
    row(b, "e", "list the messages kept in EXPECT.TXT on the card");
    row(b, "e+MSG", "add MSG to the list");
    row(b, "eN", "use / stop using message N");
    row(b, "e-N", "delete message N");
    b.print("Receiver");
    row(b, "g", "go: decode every period, now and after every power-up");
    row(b, "h", "halt, and no auto start");
    row(b, "w1 / w0", "CW ID on / off");
    row(b, "id", "identify an unknown beacon's mode (id again stops)");
    row(b, "a0 / a1 / a2", "ADC input GPIO26 / GPIO27 / GPIO28");
    row(b, "r", "turn the display upside down");
    b.print("Clock");
    row(b, "t", "show the time");
    row(b, "z", "set the clock to 00:00:00 by hand");
    row(b, "s / tU T", "PC sync (used by q65time.ps1)");
    b.print("Audio and status");
    row(b, "i", "status report");
    row(b, "l", "level meter (Enter stops it)");
    row(b, "d / di", "send the last capture / identify's capture over USB");
    row(b, "ds", "save the last capture on the card as a WAV file");
    b.print("");
    b.print("Settings are kept in flash and apply from the next period.  Enter: this menu.");
}

fn status(b: &mut Board, st: &Settings, running: bool, sd_msg: &str) {
    {
        let vsel = (unsafe { (*hal::pac::POWMAN::ptr()).vreg().read().bits() } >> 4) & 0x1f;
        let qmi = unsafe { read_volatile(0x400d_000c as *const u32) };
        b.print(&format!(
            "-- CPU {} MHz, core {:.2} V, flash SCK {:.1} MHz (QMI clkdiv {}, rxdelay {})",
            SYS_MHZ,
            0.55 + 0.05 * vsel as f32,
            SYS_MHZ as f32 / (qmi & 0xff) as f32,
            qmi & 0xff,
            (qmi >> 8) & 7
        ));
    }
    let draw = {
        let s = scr();
        (s.draw_max_us, s.last_dec_draw_us)
    };
    b.print(&format!(
        "-- display: longest update {:.1} ms; {:.0} ms of drawing during the last decode",
        draw.0 as f32 / 1000.0,
        draw.1 as f32 / 1000.0
    ));
    let (clock, isr, cnt) = with_rx(|r| (r.clock, r.isr_max_us, r.isr_count));
    let now = timer_us();
    let mut s = format!(
        "-- {} {} (auto start {}); ",
        st.mode(),
        if running { "running" } else { "stopped" },
        if st.auto { "on" } else { "off" }
    );
    match clock.utc_us(now) {
        Some(u) => {
            let _ = hms(u, &mut s);
            let _ = write!(s, " UTC, rate {:+.2} ppm, synced {} s ago", clock.ppm(), clock.age_us(now) / 1_000_000);
        }
        None => s.push_str("clock not synced"),
    }
    b.print(&s);
    for (i, l) in gps_status(now).iter().enumerate() {
        b.print(&format!("{}{}", if i == 0 { "   GPS: " } else { "        " }, l));
    }
    let w = wr();
    b.print(&format!(
        "   SD card: {}; longest block write {:.1} ms; errors {}{}",
        sd_msg,
        w.write_max_us as f32 / 1000.0,
        w.sd_errors,
        w.last_error.as_ref().map_or(String::new(), |e| format!(" (last: {})", e))
    ));
    b.print(&format!(
        "   audio queue: peak {} of {} KiB; signal interrupt longest {:.1} ms ({} runs); missed decodes {}",
        w.q_peak / 1024,
        Q_LEN / 1024,
        isr as f32 / 1000.0,
        cnt,
        w.missed
    ));
    let (used, avail) = stack_use();
    b.print(&format!(
        "   memory: heap {} of {} KiB used now; stack peak {} of {} B",
        HEAP.used() / 1024,
        HEAP_BYTES / 1024,
        used,
        avail
    ));
}

/// The GPS state in up to three short lines: NMEA, PPS, clock syncs.
fn gps_status(now: u64) -> Vec<String> {
    let (g, ppm) = with_rx(|r| {
        let g = &r.gps;
        (
            (GPS_BAUDS[g.baud], g.good_at != 0, g.lines, g.bad, g.rmc, g.fix, g.syncs, g.sync_at, g.last_err, g.worst_err),
            r.clock.ppm(),
        )
    });
    let (baud, locked, lines, bad, rmc, fix, syncs, sync_at, last_err, worst) = g;
    let (edge, pps) = pps_edge(now);
    if !locked && lines == 0 && pps == 0 {
        return alloc::vec![format!("none seen (no NMEA at {} baud yet, no PPS)", baud)];
    }
    let mut v = Vec::new();
    v.push(if !locked && lines == 0 {
        format!("no NMEA yet (trying {} baud)", baud)
    } else {
        format!("{} baud, {} lines ({} bad), {} RMC, {}", baud, lines, bad, rmc, if fix { "fix" } else { "NO FIX" })
    });
    v.push(if pps > 0 {
        format!("PPS: {} edges, last {:.1} s ago", pps, now.saturating_sub(edge) as f32 / 1e6)
    } else {
        String::from("PPS: no edges")
    });
    v.push(if syncs > 0 {
        format!(
            "{} syncs, last {:.1} s ago, corrected {} us (worst {}), {:+.3} ppm",
            syncs,
            now.saturating_sub(sync_at) as f32 / 1e6,
            last_err.map_or(String::from("-"), |e| format!("{}", e)),
            worst,
            ppm
        )
    } else {
        String::from("not syncing the clock")
    });
    v
}

/// The line for one decoded period.
fn print_rx(b: &mut Board, st: &Settings, d: &Done, r: &q65bench::RxResult, dropped: usize) {
    let mut s = String::from("RX ");
    let _ = hms(d.utc_s * 1_000_000, &mut s);
    s.truncate(s.len() - 4); // no milliseconds
    let _ = write!(s, " {}  ", mode_name(Family::Q65, d.period, st.submode));
    // DT as WSJT-X and the radio app show it: from the TX start, 0.5 s into a 15 / 30 s period and
    // 1 s into a 60 s one (the decoder's dt_s is from the period start)
    let tx0 = if d.period == 60 { 1.0 } else { 0.5 };
    match &r.decoded {
        Some(x) => {
            let _ = write!(
                s,
                "{}  {:.0} Hz  dt {:.2} s  snr {:.1} dB{}",
                x.text,
                x.freq_hz,
                x.dt_s - tx0,
                x.snr_db,
                if r.template { "  (T)" } else { "" }
            );
        }
        None => s.push_str("no decode"),
    }
    let _ = write!(s, "  [{:.1} s]", r.ms as f32 / 1000.0);
    if d.lost > 0 || d.late > 0 {
        let _ = write!(s, "  AUDIO GAPS: lost {} ms, late {}", d.lost / 16, d.late);
    }
    if d.clipped > 0 {
        let _ = write!(s, "  clipped {}", d.clipped);
    }
    if dropped > 0 {
        let _ = write!(s, "  spill file too small ({} rows)", dropped);
    }
    b.print(&s);

    let mut tm = String::new();
    let _ = hms(d.utc_s * 1_000_000, &mut tm);
    tm.truncate(8);
    // only decodes go on the screen
    if let Some(x) = &r.decoded {
        let (line, c) = (
            format!(
                "{} {:<22.22} {:>4.0} {:>+5.1} {:>3.0}{}",
                tm,
                x.text,
                x.freq_hz,
                x.dt_s - tx0,
                x.snr_db,
                if r.template { "T" } else { "" }
            ),
            if r.template { Rgb565::YELLOW } else { Rgb565::GREEN },
        );
        scr().add(line, c);
    }
}

/// The lines for a JT4 / JT65 / PI4 period: one per decode (the decoder's DT is already from the
/// TX start).  None: not decoded, as the capture is not a minute long.
fn print_jt(b: &mut Board, st: &Settings, d: &Done, r: Option<&q65bench::modes::JtResult>) {
    let mut head = String::from("RX ");
    let _ = hms(d.utc_s * 1_000_000, &mut head);
    head.truncate(head.len() - 4);
    let _ = write!(head, " {}  ", st.mode());
    let mut tail = String::new();
    if let Some(r) = r {
        let _ = write!(tail, "  [{:.1} s]", r.ms as f32 / 1000.0);
    }
    if d.lost > 0 || d.late > 0 {
        let _ = write!(tail, "  AUDIO GAPS: lost {} ms, late {}", d.lost / 16, d.late);
    }
    if d.clipped > 0 {
        let _ = write!(tail, "  clipped {}", d.clipped);
    }
    let Some(r) = r else {
        b.print(&format!("{}not decoded: a {} s capture (the mode changed){}", head, d.period, tail));
        return;
    };
    if r.decodes.is_empty() {
        b.print(&format!("{}no decode{}", head, tail));
        return;
    }
    let mut tm = String::new();
    let _ = hms(d.utc_s * 1_000_000, &mut tm);
    tm.truncate(8);
    for x in &r.decodes {
        b.print(&format!(
            "{}{}  {:.0} Hz  dt {:.2} s  snr {:.1} dB{}",
            head, x.text, x.freq_hz, x.dt_s, x.snr_db, tail
        ));
        scr().add(
            format!("{} {:<22.22} {:>4.0} {:>+5.1} {:>3.0}", tm, x.text, x.freq_hz, x.dt_s, x.snr_db),
            Rgb565::GREEN,
        );
    }
}

/// After identify (done or stopped): back to the receiver's own captures if it was running.
/// Returns whether it is running.
fn resume(_b: &mut Board, st: &Settings, was_running: bool) -> bool {
    with_rx(|r| {
        r.once = false;
        if was_running {
            r.period = st.cap_period();
            r.cap_ms = st.sel().cap_ms();
        } else {
            r.period = 0;
        }
        if matches!(r.state, RecState::Armed { .. }) {
            r.state = RecState::Idle;
        }
    });
    {
        let mut s = scr();
        s.ident = 0;
        s.last_s = u64::MAX;
        s.refresh = true;
    }
    was_running
}

/// Identify's result: a line, one on the screen; a mode found is switched to.
fn print_id(b: &mut Board, st: &Settings, d: &Done, r: &q65bench::identify::IdResult) {
    let mut tm = String::new();
    let _ = hms(d.utc_s * 1_000_000, &mut tm);
    tm.truncate(8);
    let mut tail = format!("  [{} decodes tried, {:.0} s]", r.tries, r.ms as f32 / 1000.0);
    if d.lost > 0 || d.late > 0 {
        let _ = write!(tail, "  AUDIO GAPS: lost {} ms, late {}", d.lost / 16, d.late);
    }
    if d.clipped > 0 {
        let _ = write!(tail, "  clipped {}", d.clipped);
    }
    match (&r.found, &r.cw) {
        (Some(f), _) => {
            let from = if f.period_s < 60 { format!(" (the period from {} s)", f.window_s) } else { String::new() };
            b.print(&format!(
                "ID {} {}{}  {}  {:.0} Hz  dt {:.2} s  snr {:.1} dB{}",
                tm, f.mode, from, f.text, f.freq_hz, f.dt_s, f.snr_db, tail
            ));
            let mut cmds = alloc::vec![format!("m{}", f.mode)];
            if f.freq_hz < st.fmin || f.freq_hz > st.fmax {
                // the same width of search range, around the frequency found
                let w = st.fmax - st.fmin;
                let lo = (f.freq_hz - w / 2.0).clamp(100.0, 3500.0 - w);
                cmds.push(format!("f{:.0} {:.0}", lo, lo + w));
            }
            b.print(&format!("-- switching to it: {}", cmds.join("  then  ")));
            scr().add(
                format!("{} {:<22.22} {:>4.0} {:>+5.1} {:>3.0}", tm, format!("{} {}", f.mode, f.text), f.freq_hz, f.dt_s, f.snr_db),
                Rgb565::YELLOW,
            );
            // run next, as if typed (after any typed while identify ran)
            b.later.extend(cmds);
        }
        (None, Some(c)) => {
            b.print(&format!("ID {} no mode decoded; CW: {}  {:.0} Hz  {:.0} wpm{}", tm, c.text, c.mark_hz, c.wpm, tail));
            scr().add(format!("{} {:<22.22} {:>4.0} {:>5} {:>3.0}", tm, format!("Identify: CW {}", c.text), c.mark_hz, "CW", c.snr_db), Rgb565::YELLOW);
        }
        (None, None) => {
            let what = if r.stopped { "stopped" } else if r.signal.is_none() { "no signal stands out" } else { "nothing decoded" };
            b.print(&format!("ID {} not identified: {}{}", tm, what, tail));
            scr().add(format!("{} Identify: {}", tm, what), Rgb565::RED);
        }
    }
}

/// The line for a CW ID read (none is printed when nothing reads as Morse).
fn print_cw(b: &mut Board, d: &Done, x: &q65bench::cw::CwResult, ms: u32) {
    let mut s = String::from("RX ");
    let _ = hms(d.utc_s * 1_000_000, &mut s);
    s.truncate(s.len() - 4);
    s.push_str(" CW  ");
    let _ = write!(s, "{}  {:.0} Hz", x.text, x.mark_hz);
    match x.space_hz {
        Some(f) => {
            let _ = write!(s, "  shift {:+.0} Hz", f - x.mark_hz);
        }
        None => s.push_str("  on-off"),
    }
    let _ = write!(s, "  {:.0} wpm  snr {:.1} dB", x.wpm, x.snr_db);
    let _ = write!(s, "  [{:.1} s]", ms as f32 / 1000.0);
    if d.lost > 0 || d.late > 0 {
        let _ = write!(s, "  AUDIO GAPS: lost {} ms, late {}", d.lost / 16, d.late);
    }
    if d.clipped > 0 {
        let _ = write!(s, "  clipped {}", d.clipped);
    }
    b.print(&s);
    let mut tm = String::new();
    let _ = hms(d.utc_s * 1_000_000, &mut tm);
    tm.truncate(8);
    scr().add(format!("{} {:<22.22} {:>4.0} {:>5} {:>3.0}", tm, x.text, x.mark_hz, "CW", x.snr_db), Rgb565::CYAN);
}

/// System clock: PLL_SYS VCO 1500 MHz / 6 / 1 = 250 MHz (the HAL's default is 150 MHz).  clk_peri
/// follows it (SD card and GPS UART dividers are worked out from it; the LCD's are in lcd.rs);
/// USB and ADC stay on PLL_USB's 48 MHz, the timer on the 12 MHz crystal.
const SYS_MHZ: u32 = 250;
const PLL_SYS_CFG: hal::pll::PLLConfig =
    hal::pll::PLLConfig { vco_freq: hal::fugit::HertzU32::MHz(1500), refdiv: 1, post_div1: 6, post_div2: 1 };
/// Core voltage for it: 1.15 V (VSEL 0b01100; the default is 1.10 V).
const CORE_VSEL: u32 = 0b01100;
/// The clock the flash timing set up at boot was meant for (the HAL's 150 MHz).
const BOOT_FLASH_MHZ: u32 = 150;

/// Slow the flash interface's SCK and read sample delay by `num / den` (rounding up), so the
/// flash sees no faster a clock after the system clock rises by that factor.  Runs from RAM
/// with the flash idle (interrupts are still off at boot).
#[inline(never)]
#[link_section = ".data.ramfunc"]
unsafe fn qmi_slow_down(num: u32, den: u32) {
    const M0_TIMING: *mut u32 = 0x400d_000c as *mut u32;
    for _ in 0..2000 {
        cortex_m::asm::nop(); // past the chip select cooldown
    }
    let v = read_volatile(M0_TIMING);
    let div = match v & 0xff {
        0 => 256,
        d => d,
    };
    let rx = (v >> 8) & 7;
    let nd = (div * num).div_ceil(den).min(255);
    let nr = (rx * num).div_ceil(den).min(7);
    write_volatile(M0_TIMING, (v & !0x7ff) | (nr << 8) | nd);
    // an uncached flash read, so the new timing is in effect before the clock rises
    let _ = read_volatile(0x1400_0000 as *const u32);
    cortex_m::asm::dsb();
    cortex_m::asm::isb();
}

/// The HAL's init_clocks_and_plls, at SYS_MHZ: the core voltage and the flash timing first.
#[allow(clippy::too_many_arguments)]
fn init_clocks(
    xosc_dev: hal::pac::XOSC,
    clocks_dev: hal::pac::CLOCKS,
    pll_sys_dev: hal::pac::PLL_SYS,
    pll_usb_dev: hal::pac::PLL_USB,
    powman: &hal::pac::POWMAN,
    resets: &mut hal::pac::RESETS,
    watchdog: &mut hal::Watchdog,
) -> hal::clocks::ClocksManager {
    use hal::clocks::ClocksManager;
    use hal::pll::{common_configs::PLL_USB_48MHZ, setup_pll_blocking};
    use hal::xosc::setup_xosc_blocking;
    // POWMAN writes need the password in the top half; then wait for the regulator to settle
    let v = powman.vreg().read().bits() & !(0x1f << 4) & 0xffff;
    powman.vreg().write(|w| unsafe { w.bits(0x5afe_0000 | v | (CORE_VSEL << 4)) });
    while powman.vreg().read().update_in_progress().bit_is_set() {}
    for _ in 0..200_000 {
        cortex_m::asm::nop(); // >1 ms on the boot clock
    }
    unsafe { qmi_slow_down(SYS_MHZ, BOOT_FLASH_MHZ) };
    let xosc = setup_xosc_blocking(xosc_dev, XTAL_FREQ_HZ.Hz()).unwrap();
    watchdog.enable_tick_generation((XTAL_FREQ_HZ / 1_000_000) as u16);
    let mut clocks = ClocksManager::new(clocks_dev);
    let pll_sys = setup_pll_blocking(pll_sys_dev, xosc.operating_frequency(), PLL_SYS_CFG, &mut clocks, resets).unwrap();
    let pll_usb = setup_pll_blocking(pll_usb_dev, xosc.operating_frequency(), PLL_USB_48MHZ, &mut clocks, resets).unwrap();
    clocks.init_default(&xosc, &pll_sys, &pll_usb).unwrap();
    clocks
}

#[hal::entry]
fn main() -> ! {
    paint_stack();
    unsafe { HEAP.init(addr_of_mut!(HEAP_MEM) as usize, HEAP_BYTES) }

    let mut pac = hal::pac::Peripherals::take().unwrap();
    let mut watchdog = hal::Watchdog::new(pac.WATCHDOG);
    let clocks = init_clocks(pac.XOSC, pac.CLOCKS, pac.PLL_SYS, pac.PLL_USB, &pac.POWMAN, &mut pac.RESETS, &mut watchdog);
    let timer = hal::Timer::new_timer0(pac.TIMER0, &mut pac.RESETS, &clocks);

    let mut sio = hal::Sio::new(pac.SIO);
    let pins = hal::gpio::Pins::new(pac.IO_BANK0, pac.PADS_BANK0, sio.gpio_bank0, &mut pac.RESETS);
    let _led_pin = pins.gpio25.into_push_pull_output();
    // Pico 2: GPIO23 high puts the SMPS in PWM mode (less supply ripple into the ADC)
    let mut smps_ps = pins.gpio23.into_push_pull_output();
    use embedded_hal::digital::OutputPin;
    let _ = smps_ps.set_high();
    // LCD and touch controller on the SD card's SPI bus: both deselected before the card starts
    let _lcd_dc = pins.gpio8.into_push_pull_output_in_state(hal::gpio::PinState::Low);
    let _lcd_cs = pins.gpio9.into_push_pull_output_in_state(hal::gpio::PinState::High);
    let _lcd_rst = pins.gpio15.into_push_pull_output_in_state(hal::gpio::PinState::High);
    let _touch_cs = pins.gpio16.into_push_pull_output_in_state(hal::gpio::PinState::High);
    let _lcd_bl = pins.gpio18.into_push_pull_output_in_state(hal::gpio::PinState::Low);
    let loaded = Settings::load();

    let _adc = hal::Adc::new(pac.ADC, &mut pac.RESETS);
    let _adc_pin0 = hal::adc::AdcPin::new(pins.gpio26.into_floating_input()).unwrap();
    let _adc_pin1 = hal::adc::AdcPin::new(pins.gpio27.into_floating_input()).unwrap();
    let _adc_pin2 = hal::adc::AdcPin::new(pins.gpio28.into_floating_input()).unwrap();
    pac.RESETS.reset().modify(|_, w| w.dma().clear_bit());
    while pac.RESETS.reset_done().read().dma().bit_is_clear() {}

    // SD card on SPI1, 400 kHz until the card is up
    let sck: SdSck = pins.gpio10.into_function();
    let mosi: SdMosi = pins.gpio11.into_function();
    let miso: SdMiso = pins.gpio12.into_pull_up_input().into_function();
    let cs: SdCs = pins.gpio22.into_push_pull_output_in_state(hal::gpio::PinState::High);
    let peri_hz = clocks.peripheral_clock.freq().to_Hz();
    let spi: SdBus = hal::spi::Spi::new(pac.SPI1, (mosi, miso, sck)).init(
        &mut pac.RESETS,
        clocks.peripheral_clock.freq(),
        400.kHz(),
        embedded_hal::spi::MODE_0,
    );
    // the card wants at least 74 clocks with CS high before its first command
    let mut spi = spi;
    {
        use embedded_hal::spi::SpiBus;
        let _ = spi.write(&[0xFF; 10]);
        let _ = spi.flush();
    }
    // the LCD, before USB starts (its reset takes about 0.45 s)
    let lcd = Lcd::new(loaded.as_ref().map_or(1, |s| s.rot));
    let sd_dev: SdDev = ExclusiveDevice::new(spi, cs, timer).unwrap();
    // CRC off (the SPI-mode default): the test card rejects CMD59; sd_start checks a block instead
    let mut card = Some(SdCard::new_with_options(sd_dev, timer, AcquireOpts { use_crc: false, acquire_retries: 50 }));

    let bus: &'static UsbBusAllocator<Bus> = cortex_m::singleton!(: UsbBusAllocator<Bus> =
        UsbBusAllocator::new(hal::usb::UsbBus::new(
            pac.USB,
            pac.USB_DPRAM,
            clocks.usb_clock,
            true,
            &mut pac.RESETS,
        )))
    .unwrap();
    let serial = SerialPort::new(bus);
    let usb = UsbDeviceBuilder::new(bus, UsbVidPid(0x16c0, 0x27dd))
        .strings(&[StringDescriptors::default()
            .manufacturer("q65-pico")
            .product("Q65 receiver")
            .serial_number("Q65RX")])
        .unwrap()
        .max_packet_size_0(64)
        .unwrap()
        .device_class(2)
        .build();
    SCREEN.init(Screen::new(lcd));
    TAPS.init(Vec::new());
    let mut b = Board { usb, serial, typed: String::new(), later: Vec::new(), identifying: false, stopping: false, stop_at: 0 };

    start_adc_dma();
    unsafe {
        (*addr_of_mut!(RX)).write(Rx {
            rd: dma_pos(),
            in_total: 0,
            dec: Decimator::new(),
            clock: UtcClock::new(),
            period: 0,
            state: RecState::Idle,
            owed: 0,
            cap_ms: 28_000,
            end_pending: None,
            late: 0,
            clipped: 0,
            lost: 0,
            isr_max_us: 0,
            isr_count: 0,
            level: None,
            gps: Gps::new(timer_us()),
            manual: false,
            once: false,
        });
    }
    // GPS: UART1 on GPIO4 (TX) / GPIO5 (RX), PPS on GPIO3
    let _gps_tx = pins.gpio4.into_function::<hal::gpio::FunctionUart>();
    let _gps_rx = pins.gpio5.into_pull_up_input().into_function::<hal::gpio::FunctionUart>();
    let _pps = pins.gpio3.into_pull_down_input();
    pac.RESETS.reset().modify(|_, w| w.uart1().clear_bit());
    while pac.RESETS.reset_done().read().uart1().bit_is_clear() {}
    unsafe { GPS_CLK_HZ = peri_hz };
    gps_set_baud(GPS_BAUDS[0], peri_hz);
    {
        let io = unsafe { &*hal::pac::IO_BANK0::ptr() };
        io.intr(0).write(|w| unsafe { w.bits(1 << 15) });
        io.proc0_inte(0).modify(|r, w| unsafe { w.bits(r.bits() | 1 << 15) });
    }
    // PPS first (its timestamp is what matters); the timer and the UART share a level, so they
    // never interrupt each other and both may use RX
    unsafe {
        let mut cp = cortex_m::Peripherals::steal();
        cp.NVIC.set_priority(hal::pac::Interrupt::IO_IRQ_BANK0, 0x00);
        cp.NVIC.set_priority(hal::pac::Interrupt::TIMER0_IRQ_0, 0x80);
        cp.NVIC.set_priority(hal::pac::Interrupt::UART1_IRQ, 0x80);
        cortex_m::peripheral::NVIC::unmask(hal::pac::Interrupt::IO_IRQ_BANK0);
        cortex_m::peripheral::NVIC::unmask(hal::pac::Interrupt::UART1_IRQ);
    }
    // the signal path: TIMER0 alarm 0 every 2 ms
    {
        let t = unsafe { &*hal::pac::TIMER0::ptr() };
        t.inte().modify(|r, w| unsafe { w.bits(r.bits() | 1) });
        t.alarm0().write(|w| unsafe { w.bits(t.timerawl().read().bits().wrapping_add(TICK_US)) });
        unsafe {
            cortex_m::peripheral::NVIC::unmask(hal::pac::Interrupt::TIMER0_IRQ_0);
            // the boot ROM starts the image with interrupts masked (PRIMASK set)
            cortex_m::interrupt::enable();
        }
    }

    // the boot ROM's flash functions, for writing the settings
    unsafe {
        use hal::rom_data as r;
        (*addr_of_mut!(FLASH_FNS)).write(FlashFns {
            connect: r::connect_internal_flash::ptr(),
            exit_xip: r::flash_exit_xip::ptr(),
            erase: r::flash_range_erase::ptr(),
            program: r::flash_range_program::ptr(),
            flush: r::flash_flush_cache::ptr(),
        });
    }
    let (mut st, from_flash) = match loaded {
        Some(s) => (s, true),
        None => (Settings::defaults(), false),
    };
    select_adc(st.adc);
    if let Some(p) = st.ppm {
        with_rx(|r| r.clock.set_rate(p as f64));
    }
    {
        let mut s = scr();
        s.sel = st.sel();
        s.cw = st.cw;
        s.auto = st.auto;
        s.rot = st.rot;
        s.cal = st.cal;
    }
    // the AP messages: those in flash until EXPECT.TXT is read
    let mut lib: Vec<(String, bool)> = st.expect.iter().map(|e| (e.0.clone(), true)).collect();
    {
        let mut s = scr();
        s.lib = lib.clone();
        s.redraw();
    }
    // from here core 1 runs the screen
    {
        let mut mc = hal::multicore::Multicore::new(&mut pac.PSM, &mut pac.PPB, &mut sio.fifo);
        let cores = mc.cores();
        if cores[1].spawn(CORE1_STACK.take().unwrap(), core1_main).is_ok() {
            CORE1_UP.store(true, Ordering::Release);
        } else {
            b.print("!! core 1 did not start: the screen is not running");
        }
    }
    let mut running = false;
    let mut said_waiting = false;
    let mut metering = false;
    let mut last: Option<Done> = None;
    // identify's last minute (its slot is kept for `di`)
    let mut id_last: Option<Done> = None;
    // CW ID periods: those of this parity (period number = unix s / period); set from each decode
    // to the other parity, so the period after a decode is read as Morse.  A CW period with no
    // Morse is decoded in the mode too, so a decode there moves the CW periods to the other parity.
    let mut cw_parity: i64 = 1;
    // identify under way: whether the receiver was running before (it carries on afterwards)
    let mut ident: Option<bool> = None;
    let mut line = String::new();
    let mut was_open = false;
    let mut sd_msg = String::from("starting");
    let t_boot = timer_us();

    loop {
        b.poll();
        pump();
        let now = timer_us();

        // ---- the SD card, once USB is up (making the files the first time takes a while) ----
        if card.is_some() && now - t_boot > 1_500_000 {
            let c = card.take().unwrap();
            sd_msg = match sd_start(&mut b, c, peri_hz) {
                Ok(()) => {
                    let s = sd().unwrap();
                    format!("{} MB, Q65AUDIO.PCM + Q65SPEC.TMP ready ({})", s.card_mb, s.pieces)
                }
                Err(e) => format!("NOT READY ({}); check it and restart", e),
            };
            b.print(&format!("-- SD card: {}", sd_msg));
            b.print(if from_flash { "-- settings from flash" } else { "-- default settings (none in flash yet)" });
            if let Some(s) = sd() {
                match lib_read(s) {
                    Ok(Some((l, bad))) => {
                        lib = l;
                        let n = lib.iter().filter(|e| e.1).count();
                        b.print(&format!("-- {}: {} AP messages, {} in use", LIB_FILE, lib.len(), n));
                        if bad > 0 {
                            b.print(&format!("!! {}: {} lines skipped (too long, cannot be encoded, or over {})", LIB_FILE, bad, LIB_MAX));
                        }
                        if lib_apply(&mut st, &lib) && st.save() {
                            b.print("-- settings saved in flash");
                        }
                    }
                    Ok(None) => match lib_write(s, &lib) {
                        Ok(()) => b.print(&format!("-- {} made, with the AP messages from flash", LIB_FILE)),
                        Err(e) => b.print(&format!("!! {} not written: {}", LIB_FILE, e)),
                    },
                    Err(e) => b.print(&format!("!! {} not read: {}", LIB_FILE, e)),
                }
                let mut s = scr();
                s.lib = lib.clone();
                if s.page == Page::Expect {
                    s.dirty = true;
                }
                drop(s);
            }
        }

        // ---- keep a newly measured clock rate for the next power-up ----
        if let Some(p) = with_rx(|r| r.clock.rate_measured().then(|| r.clock.ppm() as f32)) {
            if st.ppm.is_none_or(|k| (k - p).abs() > PPM_SAVE_STEP) {
                st.ppm = Some(p);
                if st.save() {
                    b.print(&format!("-- clock rate {:+.2} ppm saved in flash", p));
                }
            }
        }

        // ---- auto start: as soon as the card and the clock are ready ----
        if st.auto && !running && ident.is_none() && sd().is_some() {
            if with_rx(|r| r.clock.is_synced()) {
                let (p, c) = (st.cap_period(), st.sel().cap_ms());
                with_rx(|r| {
                    r.period = p;
                    r.cap_ms = c;
                });
                running = true;
                b.print(&format!("-- auto start: decoding every {} period", st.mode()));
            } else if !said_waiting {
                said_waiting = true;
                b.print("-- auto start: waiting for the time (GPS fix with PPS, q65time.ps1 -Sync, or tap the clock for 00:00:00)");
            }
        }

        // ---- a finished capture: decode it ----
        if let Some(d) = wr().pending.take() {
            // identify's whole minute: every mode tried on it
            if d.bytes == ID_CAP_S * FS_OUT * 2 {
                let Some(was_running) = ident.take() else {
                    b.print("-- identify's capture not used (identify was stopped)");
                    continue;
                };
                wr().busy = Some(d.slot);
                led(true);
                {
                    let mut s = scr();
                    s.ident = 2;
                    s.set_decoding(true);
                }
                b.print("-- identify: trying the modes on the minute (a few minutes; id or the Identify button stops it)");
                let src = SdPcm::new(d.slot * SLOT_BYTES, d.bytes as usize / 2);
                let mut store = SdStore { ncols: 0, nrows: 0, dropped: Cell::new(0) };
                (b.identifying, b.stopping) = (true, false);
                let r = q65bench::identify::identify(&mut b, &src, &mut store, st.fmin, st.fmax, true);
                (b.identifying, b.stopping) = (false, false);
                wr().busy = None;
                led(false);
                scr().set_decoding(false);
                running = resume(&mut b, &st, was_running);
                print_id(&mut b, &st, &d, &r);
                wr().keep = Some(d.slot);
                (last, id_last) = (Some(d), Some(d));
                continue;
            }
            wr().busy = Some(d.slot);
            led(true);
            scr().set_decoding(true);
            // (PI4: the CW ID is read every minute instead, after the PI4 frame)
            if st.cw && st.fam != Family::Pi4 && (d.utc_s / d.period as i64) % 2 == cw_parity {
                let t0 = timer_us();
                let src = SdPcm::new(d.slot * SLOT_BYTES, d.bytes as usize / 2);
                let r = q65bench::cw::decode(&src);
                let ms = ((timer_us() - t0) / 1000) as u32;
                if let Some(x) = &r {
                    print_cw(&mut b, &d, x, ms);
                    wr().busy = None;
                    led(false);
                    scr().set_decoding(false);
                    last = Some(d);
                    continue;
                }
                // no Morse: decoded in the mode as well, so a beacon that sends its ID in the other
                // periods (odd or even) is decoded once and the CW periods move to suit it
            }
            if st.fam != Family::Q65 {
                let src = SdPcm::new(d.slot * SLOT_BYTES, d.bytes as usize / 2);
                // a capture of another length: the mode changed while it was made
                let r = (d.period == 60).then(|| q65bench::modes::decode(&mut b, &src, st.fam, st.sel().sub(), st.fmin, st.fmax));
                // PI4 with CW ID on: the beacon's CW ID, from 25 s in the same minute (the slot
                // still kept)
                let cw = (st.cw && st.fam == Family::Pi4 && d.period == 60).then(|| {
                    let t0 = timer_us();
                    let r = q65bench::cw::decode(&Skip { src: &src, from: (PI4_CW_FROM_S * FS_OUT as f32) as usize });
                    (r, ((timer_us() - t0) / 1000) as u32)
                });
                wr().busy = None;
                led(false);
                scr().set_decoding(false);
                print_jt(&mut b, &st, &d, r.as_ref());
                if let Some((Some(x), ms)) = &cw {
                    print_cw(&mut b, &d, x, *ms);
                }
                if r.is_some_and(|r| !r.decodes.is_empty()) {
                    cw_parity = (d.utc_s / d.period as i64 + 1) % 2;
                }
                last = Some(d);
                continue;
            }
            let cfg = RxConfig {
                period_s: d.period,
                submode: st.submode,
                fmin: st.fmin,
                fmax: st.fmax,
                expect: st.expect.iter().map(|e| e.1).collect(),
            };
            let src = SdPcm::new(d.slot * SLOT_BYTES, d.bytes as usize / 2);
            let mut store = SdStore { ncols: 0, nrows: 0, dropped: Cell::new(0) };
            let r = decode_rx(&mut b, &src, &mut store, &cfg);
            wr().busy = None;
            led(false);
            scr().set_decoding(false);
            print_rx(&mut b, &st, &d, &r, store.dropped.get());
            if r.decoded.is_some() {
                cw_parity = (d.utc_s / d.period as i64 + 1) % 2;
            }
            last = Some(d);
            continue;
        }

        // ---- level meter ----
        if metering {
            let rep = with_rx(|r| match &mut r.level {
                Some(lv) if lv.count() >= FS_OUT => {
                    let rep = lv.report(r.dec.dc);
                    r.level = Some(Level::new());
                    Some(rep)
                }
                _ => None,
            });
            if let Some(r) = rep {
                b.print(&format!(
                    "dc {:.3} V  rms {:.1} mV ({:.1} dBFS)  peak {:.1} dBFS  raw {}..{}{}  hum 50/100/150 Hz {:.0}/{:.0}/{:.0} dBFS",
                    r.dc_volts,
                    r.rms_mv,
                    r.rms_dbfs,
                    r.peak_dbfs,
                    r.raw_min,
                    r.raw_max,
                    if r.raw_clips > 0 { format!(" CLIPPING x{}", r.raw_clips) } else { String::new() },
                    r.hum_dbfs[0],
                    r.hum_dbfs[1],
                    r.hum_dbfs[2]
                ));
            }
        }

        {
            let mut s = scr();
            if s.running != running {
                s.running = running;
                s.last_s = u64::MAX;
                if s.page == Page::Settings {
                    s.dirty = true;
                }
            }
        }

        // heartbeat: one flash every 2 s, two while running
        let ph = now % 2_000_000;
        led(ph < 50_000 || (running && (200_000..250_000).contains(&ph)));

        // ---- commands ----
        let open = b.serial.dtr();
        if open && !was_open {
            menu(&mut b, &st, &sd_msg);
        }
        was_open = open;
        let mut buf = [0u8; 64];
        let n = b.serial.read(&mut buf).unwrap_or(0);
        // the touch screen's buttons give the same commands as the serial port
        let mut cmds: Vec<(String, u64)> = b.later.drain(..).chain(core::mem::take(&mut *TAPS.lock())).map(|c| (c, timer_us())).collect();
        if !b.typed.is_empty() {
            line.push_str(&core::mem::take(&mut b.typed));
        }
        for &c in &buf[..n] {
            if c != b'\r' && c != b'\n' {
                if line.len() < 64 {
                    line.push(c as char);
                }
                continue;
            }
            cmds.push((core::mem::take(&mut line), timer_us()));
        }
        // settings changed by this batch: shown and saved once, after it
        let mut batch_changed = false;
        for (cmd, t_rx) in cmds {
            let cmd = cmd.trim();
            // commands that also work while running
            if cmd == "s" {
                let u = with_rx(|r| r.clock.utc_us(t_rx));
                b.print(&format!("TICK {} {}", t_rx, u.map_or(String::from("-"), |u| format!("{}", u))));
                continue;
            }
            if let Some(args) = cmd.strip_prefix('t') {
                let mut it = args.split_whitespace().map(|v| v.parse::<i64>());
                match (it.next(), it.next()) {
                    (None, _) => {
                        let (u, ppm, age) = with_rx(|r| (r.clock.utc_us(t_rx), r.clock.ppm(), r.clock.age_us(t_rx)));
                        b.print(&match u {
                            Some(u) => {
                                let mut s = String::new();
                                let _ = hms(u, &mut s);
                                format!("TIME {} {} UTC  rate {:+.2} ppm  last sync {} s ago", u, s, ppm, age / 1_000_000)
                            }
                            None => String::from("TIME - (not synced)"),
                        });
                    }
                    (Some(Ok(_)), Some(Ok(_))) if with_rx(|r| r.gps.has_time(t_rx)) => {
                        b.print("SYNC ignored: the GPS has the time");
                    }
                    (Some(Ok(u)), Some(Ok(t))) if t >= 0 && (t as u64) <= t_rx => {
                        let r = with_rx(|r| {
                            let rep = r.clock.sync(u, t as u64);
                            r.manual = false;
                            // re-arm against the corrected clock
                            if matches!(r.state, RecState::Armed { .. }) {
                                r.state = RecState::Idle;
                            }
                            rep
                        });
                        b.print(&format!(
                            "SYNC error_us={} ppm={:+.2}{}",
                            r.error_us.map_or(String::from("-"), |e| format!("{}", e)),
                            r.ppm,
                            if r.rate_updated { " (rate measured)" } else { "" }
                        ));
                    }
                    _ => b.print(&format!("?? {}  (t, or t<utc_us> <timer_us>)", cmd)),
                }
                continue;
            }
            if let Some(a) = cmd.strip_prefix('z') {
                let t = a.trim().parse::<u64>().ok().filter(|&t| t <= t_rx).unwrap_or(t_rx);
                let u = with_rx(|r| {
                    let day = r.clock.utc_us(t).map_or(0, |u| u.div_euclid(86_400_000_000) * 86_400_000_000);
                    r.clock.set(day, t);
                    r.manual = true;
                    if matches!(r.state, RecState::Armed { .. }) {
                        r.state = RecState::Idle;
                    }
                    r.clock.utc_us(t_rx)
                });
                let mut s = String::new();
                if let Some(u) = u {
                    let _ = hms(u, &mut s);
                }
                b.print(&format!("TIME set by hand to 00:00:00 (now {} UTC)", s));
                continue;
            }
            if cmd == "i" {
                status(&mut b, &st, running, &sd_msg);
                continue;
            }
            if cmd == "id" {
                if let Some(was_running) = ident.take() {
                    running = resume(&mut b, &st, was_running);
                    b.print("-- identify stopped");
                } else if sd().is_none() {
                    b.print(&format!("?? identify needs the SD card: {}", sd_msg));
                } else if !with_rx(|r| r.clock.is_synced()) {
                    b.print("?? identify needs the time (GPS, q65time.ps1 -Sync, or tap the clock for 00:00:00)");
                } else {
                    ident = Some(running);
                    running = false;
                    with_rx(|r| {
                        r.period = 60;
                        r.cap_ms = ID_CAP_S * 1000;
                        r.once = true;
                        if matches!(r.state, RecState::Armed { .. }) {
                            r.state = RecState::Idle;
                        }
                    });
                    {
                        let mut s = scr();
                        s.ident = 1;
                        s.last_s = u64::MAX;
                        s.refresh = true;
                    }
                    b.print("-- identify: the next whole minute is captured, then every mode, period and submode is tried on it");
                    b.print("   (a few minutes; id or the Identify button stops it; the receiver carries on afterwards)");
                }
                continue;
            }
            if cmd == "ds" {
                let t0 = timer_us();
                match (last, sd()) {
                    (Some(d), Some(sd)) => {
                        wr().busy = Some(d.slot);
                        let r = save_capture(sd, &d);
                        wr().busy = None;
                        let mut tm = String::new();
                        let _ = hms(d.utc_s * 1_000_000, &mut tm);
                        tm.truncate(8);
                        match r {
                            Ok(name) => {
                                let secs = (timer_us() - t0) as f32 / 1e6;
                                b.print(&format!("-- saved the {} capture as {} ({} KB, {:.1} s)", tm, name, d.bytes / 1024, secs));
                                scr().add(format!("{} audio saved: {}", tm, name), Rgb565::YELLOW);
                            }
                            Err(e) => {
                                sd_error("save", &e);
                                b.print(&format!("?? saving the {} capture failed: {}", tm, e));
                                scr().add(format!("{} audio not saved: {:.24}", tm, e), Rgb565::RED);
                            }
                        }
                    }
                    (None, _) => {
                        b.print("?? no capture yet");
                        scr().add(String::from("No capture to save yet"), Rgb565::RED);
                    }
                    (_, None) => {
                        b.print("?? no SD card");
                        scr().add(String::from("No SD card: audio not saved"), Rgb565::RED);
                    }
                }
                continue;
            }
            if cmd == "d" || cmd == "di" {
                match (if cmd == "di" { id_last } else { last }, sd()) {
                    (Some(d), Some(sd)) => {
                        wr().busy = Some(d.slot);
                        b.print(&format!("DATA {} {}", d.bytes, d.utc_s));
                        let mut blk = [0u8; 512];
                        let mut at = 0u32;
                        while at < d.bytes {
                            let n = (d.bytes - at).min(512) as usize;
                            let r = sd
                                .vm
                                .file_seek_from_start(sd.audio, d.slot * SLOT_BYTES + at)
                                .and_then(|_| sd.vm.read(sd.audio, &mut blk[..n]));
                            if let Err(e) = r {
                                sd_error("dump read", e);
                            }
                            b.write_all(&blk[..n]);
                            pump();
                            at += n as u32;
                        }
                        b.print("");
                        b.print(&format!("END lost={} late={} clipped={}", d.lost, d.late, d.clipped));
                        wr().busy = None;
                    }
                    _ => b.print(if cmd == "di" { "?? no identify yet" } else { "?? no capture yet" }),
                }
                continue;
            }
            if metering {
                metering = false;
                with_rx(|r| r.level = None);
                b.print("-- level meter stopped");
                continue;
            }
            let mut changed = false;
            let mut lib_changed = false;
            if cmd == "g" {
                st.auto = true;
                changed = true;
                if let Some(w) = ident.as_mut() {
                    *w = true;
                    b.print(&format!("-- decoding every {} period once identify is done; auto start on", st.mode()));
                } else if running {
                    b.print(&format!("-- decoding every {} period (already running); auto start on", st.mode()));
                } else if sd().is_none() {
                    b.print(&format!("-- auto start on; waiting for the SD card: {}", sd_msg));
                } else if !with_rx(|r| r.clock.is_synced()) {
                    said_waiting = true;
                    b.print("-- auto start on; waiting for the time (GPS fix with PPS, or q65time.ps1 -Sync)");
                } else {
                    let (p, c) = (st.cap_period(), st.sel().cap_ms());
                    with_rx(|r| {
                        r.period = p;
                        r.cap_ms = c;
                    });
                    running = true;
                    b.print(&format!("-- decoding every {} period; auto start on", st.mode()));
                }
            } else if cmd == "h" {
                st.auto = false;
                changed = true;
                running = false;
                if ident.take().is_some() {
                    {
                        let mut s = scr();
                        s.ident = 0;
                        s.refresh = true;
                    }
                    b.print("-- identify stopped");
                }
                with_rx(|r| {
                    r.once = false;
                    r.period = 0;
                    if matches!(r.state, RecState::Armed { .. }) {
                        r.state = RecState::Idle;
                    }
                });
                b.print("-- halted, auto start off (a capture in progress still finishes and is decoded)");
            } else if let Some(m) = cmd.strip_prefix('m') {
                match parse_mode(m) {
                    Some((fam, p, sub)) => {
                        st.fam = fam;
                        match fam {
                            Family::Q65 => {
                                st.period = p;
                                st.submode = sub;
                            }
                            Family::Pi4 => {}
                            _ => st.jsub = sub,
                        }
                        let (p, c) = (st.cap_period(), st.sel().cap_ms());
                        changed = true;
                        if running {
                            // from the next boundary of the new period
                            with_rx(|r| {
                                r.period = p;
                                r.cap_ms = c;
                                if matches!(r.state, RecState::Armed { .. }) {
                                    r.state = RecState::Idle;
                                }
                            });
                        }
                        b.print(&format!("-- mode {}", st.mode()));
                    }
                    _ => b.print("?? mode: Q65 period (15, 30, 60) and submode (A-E), e.g. m30B; or JT4A..JT4G, JT65A..JT65C, PI4"),
                }
            } else if let Some(f) = cmd.strip_prefix('f') {
                let v: Vec<f32> = f.split_whitespace().filter_map(|x| x.parse().ok()).collect();
                if v.len() == 2 && v[0] >= 100.0 && v[1] > v[0] && v[1] <= 3500.0 {
                    st.fmin = v[0];
                    st.fmax = v[1];
                    changed = true;
                    b.print(&format!("-- search {:.0} to {:.0} Hz", st.fmin, st.fmax));
                } else {
                    b.print("?? f<low Hz> <high Hz>, e.g. f600 1800");
                }
            } else if let Some(x) = cmd.strip_prefix('x') {
                let msg = norm_msg(x);
                let in_use = lib.iter().filter(|e| e.1).count();
                if msg.is_empty() {
                    lib.iter_mut().for_each(|e| e.1 = false);
                    lib_changed = true;
                    b.print("-- no AP messages in use (still listed: e shows them)");
                } else if let Some(p) = msg_problem(&msg) {
                    b.print(&format!("?? {} {}", msg, p));
                } else {
                    match lib.iter().position(|e| e.0 == msg) {
                        Some(i) if lib[i].1 => b.print(&format!("-- AP {} (already)", msg)),
                        _ if in_use >= 3 => b.print("?? three AP messages in use already (x alone stops using them)"),
                        Some(i) => {
                            lib[i].1 = true;
                            lib_changed = true;
                            b.print(&format!("-- AP {}", msg));
                        }
                        None if lib.len() >= LIB_MAX => b.print(&format!("?? {} messages listed already (e-N deletes one)", LIB_MAX)),
                        None => {
                            lib.push((msg.clone(), true));
                            lib_changed = true;
                            b.print(&format!("-- AP {}", msg));
                        }
                    }
                }
            } else if let Some(a) = cmd.strip_prefix('e') {
                let a = a.trim();
                let num = |t: &str| t.trim().parse::<usize>().ok().filter(|&n| n >= 1 && n <= lib.len()).map(|n| n - 1);
                if a.is_empty() {
                    lib_print(&mut b, &lib);
                } else if let Some(m) = a.strip_prefix('+') {
                    let msg = norm_msg(m);
                    if let Some(p) = msg_problem(&msg).or(msg.is_empty().then_some("is empty")) {
                        b.print(&format!("?? {} {}", msg, p));
                    } else if lib.iter().any(|e| e.0 == msg) {
                        b.print(&format!("-- {} is listed already", msg));
                    } else if lib.len() >= LIB_MAX {
                        b.print(&format!("?? {} messages listed already (e-N deletes one)", LIB_MAX));
                    } else {
                        lib.push((msg.clone(), false));
                        lib_changed = true;
                        b.print(&format!("-- listed {} (not in use: e{} uses it)", msg, lib.len()));
                    }
                } else if let Some(t) = a.strip_prefix('-') {
                    match num(t) {
                        Some(i) => {
                            let (m, _) = lib.remove(i);
                            lib_changed = true;
                            b.print(&format!("-- deleted {}", m));
                        }
                        None => b.print("?? e-N deletes message N of the list (e shows it)"),
                    }
                } else {
                    match num(a) {
                        Some(i) if !lib[i].1 && lib.iter().filter(|e| e.1).count() >= 3 => {
                            b.print("?? three AP messages in use already (eN on one of them stops using it)")
                        }
                        Some(i) => {
                            lib[i].1 = !lib[i].1;
                            lib_changed = true;
                            b.print(&format!("-- {} {}", if lib[i].1 { "AP" } else { "not using" }, lib[i].0));
                        }
                        None => b.print("?? e (list), e+MESSAGE (add), eN (use / stop using N), e-N (delete N)"),
                    }
                }
            } else if let Some(a) = cmd.strip_prefix("cal ") {
                // touch calibration (sent by the calibration page): rot swap x_lo x_hi y_lo y_hi
                let v: Vec<i32> = a.split_whitespace().filter_map(|x| x.parse().ok()).collect();
                if v.len() == 6 && (v[0] == 1 || v[0] == 3) && v[3] != v[2] && v[5] != v[4] {
                    let c = Cal { rot: v[0] as u8, swap: v[1] == 1, x_lo: v[2], x_hi: v[3], y_lo: v[4], y_hi: v[5] };
                    st.cal = Some(c);
                    scr().cal = Some(c);
                    changed = true;
                    b.print(&format!("-- touch calibrated: {:?}", c));
                } else {
                    b.print("?? cal <rot> <swap> <x_lo> <x_hi> <y_lo> <y_hi>");
                }
            } else if matches!(cmd, "w" | "w0" | "w1") {
                st.cw = match cmd {
                    "w1" => true,
                    "w0" => false,
                    _ => !st.cw,
                };
                changed = true;
                b.print(&format!(
                    "-- CW ID {}",
                    if st.cw { "on: the period after a decode is read as Morse (PI4: each minute's ID from 25 s)" } else { "off: no CW is read" }
                ));
            } else if cmd == "r" {
                st.rot = if st.rot == 3 { 1 } else { 3 };
                {
                    let mut s = scr();
                    s.rot = st.rot;
                    s.lcd.set_rotation(st.rot);
                    s.redraw();
                }
                changed = true;
                b.print(&format!("-- display rotation {}", st.rot));
            } else if cmd == "l" {
                b.print("-- level meter: aim for band noise of about 20-100 mV rms (-35 to -20 dBFS) and no CLIPPING;");
                b.print("   dc should sit near 1.65 V.  Enter stops it.");
                with_rx(|r| r.level = Some(Level::new()));
                metering = true;
            } else if let Some(n) = cmd.strip_prefix('a').and_then(|s| s.parse::<u8>().ok()).filter(|&n| n <= 2) {
                st.adc = n;
                select_adc(n);
                changed = true;
                b.print(&format!("-- input ADC{} ({})", n, PIN_NAME[n as usize]));
            } else if cmd.is_empty() {
                menu(&mut b, &st, &sd_msg);
            } else {
                b.print(&format!("?? {}  (press Enter for the menu)", cmd));
            }
            if lib_changed {
                changed |= lib_apply(&mut st, &lib);
                if let Some(s) = sd() {
                    if let Err(e) = lib_write(s, &lib) {
                        b.print(&format!("!! {} not written: {}", LIB_FILE, e));
                    }
                } else {
                    b.print(&format!("!! no SD card: the list is not kept in {} (those in use are kept in flash)", LIB_FILE));
                }
                // (the screen has made the change itself when it came from a tap)
                let mut s = scr();
                if s.lib != lib {
                    s.lib = lib.clone();
                    if s.page == Page::Expect {
                        s.lib_top = s.lib_top.min(lib.len().saturating_sub(EXP_ROWS));
                        s.dirty = true;
                    }
                }
            }
            batch_changed |= changed;
        }
        if batch_changed {
            // taps have shown their changes already (and taps made since are still to come):
            // the screen is told only of changes typed, or from identify
            let mut s = scr();
            if TAPS.lock().is_empty() && (s.sel != st.sel() || s.cw != st.cw || s.auto != st.auto) {
                s.sel = st.sel();
                s.cw = st.cw;
                s.auto = st.auto;
                s.last_s = u64::MAX;
                s.refresh = true;
            }
            drop(s);
            if st.save() {
                b.print("-- settings saved in flash");
            }
        }
    }
}

// ---------------------------------------------------------------------------------------------
// crash record: watchdog SCRATCH0..3 (4..7 belong to the boot ROM), then a reset

const FAULT_MAGIC: u32 = 0xFA17_0000;
const KIND_HARDFAULT: u32 = 1;
const KIND_PANIC: u32 = 2;

fn save_crash(kind: u32, a: u32, b: u32, c: u32) {
    let wd = unsafe { &*hal::pac::WATCHDOG::ptr() };
    wd.scratch0().write(|w| unsafe { w.bits(FAULT_MAGIC | kind) });
    wd.scratch1().write(|w| unsafe { w.bits(a) });
    wd.scratch2().write(|w| unsafe { w.bits(b) });
    wd.scratch3().write(|w| unsafe { w.bits(c) });
}

fn last_fault() -> Option<String> {
    let wd = unsafe { &*hal::pac::WATCHDOG::ptr() };
    let m = wd.scratch0().read().bits();
    if m & 0xFFFF_0000 != FAULT_MAGIC {
        return None;
    }
    let (a, b, c) = (wd.scratch1().read().bits(), wd.scratch2().read().bits(), wd.scratch3().read().bits());
    Some(match m & 0xFFFF {
        KIND_HARDFAULT => format!("!! crashed before the restart: HardFault pc=0x{:08x} cfsr=0x{:08x} bfar=0x{:08x}", a, b, c),
        KIND_PANIC => format!("!! crashed before the restart: panic at line {} col {} ({})", a, b,
            if c == 1 { "out of memory" } else { "see the source line" }),
        _ => format!("!! crashed before the restart (record 0x{:08x})", m),
    })
}

#[cortex_m_rt::exception]
unsafe fn HardFault(ef: &cortex_m_rt::ExceptionFrame) -> ! {
    let cfsr = unsafe { core::ptr::read_volatile(0xE000_ED28 as *const u32) };
    let bfar = unsafe { core::ptr::read_volatile(0xE000_ED38 as *const u32) };
    save_crash(KIND_HARDFAULT, ef.pc(), cfsr, bfar);
    cortex_m::peripheral::SCB::sys_reset()
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    let (line, col) = info.location().map(|l| (l.line(), l.column())).unwrap_or((0, 0));
    save_crash(KIND_PANIC, line, col, 0);
    cortex_m::peripheral::SCB::sys_reset()
}

#[alloc_error_handler]
fn oom(_l: core::alloc::Layout) -> ! {
    save_crash(KIND_PANIC, 0, 0, 1);
    cortex_m::peripheral::SCB::sys_reset()
}

#[link_section = ".bi_entries"]
#[used]
pub static PICOTOOL_ENTRIES: [hal::binary_info::EntryAddr; 4] = [
    hal::binary_info::rp_cargo_bin_name!(),
    hal::binary_info::rp_cargo_version!(),
    hal::binary_info::rp_program_description!(c"Q65 receiver"),
    hal::binary_info::rp_program_build_attribute!(),
];
