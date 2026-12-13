// SPDX-License-Identifier: GPL-3.0-or-later
//! Q65 receiver for the Raspberry Pi Pico 2: captures every T/R period from the ADC and decodes it
//! on the board with the radio app's decoder.
//!
//! Audio: an ADC input (GPIO26..28) sampled at 96 kHz by DMA into a ring, filtered and decimated to
//! 8 kHz 16-bit in a 2 ms timer interrupt (`q65bench::dsp`).  At each UTC period boundary the
//! interrupt starts writing `period - 2` s of audio into a slot of flash (4 KiB sectors erased and
//! programmed from RAM while the decoder waits); when the slot is full the main loop decodes it
//! (`q65bench::decode_rx`, blind then the tone-rank match of the `expect` messages) while the next
//! period is captured into another slot.  RAM holds the decoder (heap, spill store); the captures
//! are too big for it.
//!
//! Time comes from the USB serial port for now (a GPS later): the same `s` / `t` sync as the
//! capture firmware (tools/q65time.ps1, tools/q65rx.ps1).
//!
//! Commands (type them and press Enter):
//!   m30B          mode: period 15 / 30 / 60 and submode A..E (default 30B)
//!   f600 1800     frequency search range, Hz (default 600 to 1800)
//!   xCQ GB3MHZ JO02   add an expected message (up to 3); x alone clears them
//!   g             go: decode every period (needs the clock synced); any line but s, t, i, d stops it
//!   s / tU T / t  clock: read the timer, sync (UTC U us was timer T us), show the time
//!   i             status: settings, clock, capture and memory figures
//!   d             send the last capture: `DATA <bytes> <unix s>`, the bytes, `END`
//!   l             level meter once a second (Enter stops it)
//!   aN            ADC input N: 0 = GPIO26 (pin 31, the default), 1 = GPIO27 (pin 32), 2 = GPIO28 (pin 34)
//!   Enter         the menu
//! Each period gives one line: `RX hh:mm:ss <mode> <message> <freq> <dt> <snr> <decode time>`, or
//! `no decode`.  A fault or panic is saved in the watchdog scratch registers and the board restarts;
//! the menu then reports it.
#![no_std]
#![no_main]
#![feature(alloc_error_handler)]

extern crate alloc;

use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;
use core::fmt::Write as _;
use core::mem::MaybeUninit;
use core::ptr::{addr_of, addr_of_mut, read_volatile, write_volatile};

use embedded_alloc::LlffHeap as Heap;
use hal::pac::interrupt;
use q65bench::clock::{hms, next_boundary, Clock as UtcClock};
use q65bench::dsp::{to_s16, Decimator, Level, FS_IN, FS_OUT};
use q65bench::{codeword, decode_rx, Platform, RxConfig};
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
static mut HEAP_MEM: [MaybeUninit<u8>; HEAP_BYTES] = [MaybeUninit::uninit(); HEAP_BYTES];

/// The decoder's spill store (an SD file on the radio).
static mut STORE: [f32; q65bench::STORE_F32] = [0.0; q65bench::STORE_F32];

/// DMA ring of raw ADC samples: 8192 x u16 = 16 KiB (85 ms at 96 kHz), aligned for the DMA's
/// address wrap.  It is the top 16 KiB of main RAM: build.rs starts the stack below it.
const RING_LEN: usize = 8192;
const RING_BITS: u8 = 14; // log2(16 KiB)
const RING: *mut u16 = 0x2007_C000 as *mut u16;

/// One flash sector of 8 kHz s16 audio waiting to be programmed: SRAM8 (4 KiB at 0x2008_0000, just
/// above the stack, used by nothing else).
const SECTOR: usize = 4096;
const STAGE: *mut u8 = 0x2008_0000 as *mut u8;

/// Flash area for the captures (offsets from the start of flash): 1 MiB .. 4 MiB.  The firmware
/// must end below it (checked at start).
const CAP_BASE: u32 = 0x0010_0000;
const CAP_END: u32 = 0x0040_0000;
const XIP_BASE: u32 = 0x1000_0000;

/// ADC clock (48 MHz) / 500 = 96 kHz.
const ADC_DIV_INT: u16 = 499;
const DMA_CH: usize = 0;
/// Signal-path interrupt interval.
const TICK_US: u32 = 2000;
/// A flash write longer than this may have let the DMA ring wrap (3/4 of its 85 ms).
const RING_SAFE_US: u32 = 64_000;

/// Delay through the decimating filters, in 96 kHz input samples: (29-1)/2 at 96 kHz plus
/// (77-1)/2 at 24 kHz.
const FILTER_DELAY_IN: u64 = 14 + 38 * 4;

// ---------------------------------------------------------------------------------------------
// flash programming from RAM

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

/// Erase one 4 KiB sector at flash offset `offs` and program it from `data`, then restore the
/// fast XIP read set up at boot.  Runs from RAM and touches no flash: nothing else may run meanwhile
/// (it is called from the only interrupt; the main code just waits).
#[inline(never)]
#[link_section = ".data.ramfunc"]
unsafe fn flash_sector_write(f: *const FlashFns, offs: u32, data: *const u8) {
    const QMI: usize = 0x400d_0000;
    let m0 = [(QMI + 0x0c) as *mut u32, (QMI + 0x10) as *mut u32, (QMI + 0x14) as *mut u32]; // TIMING, RFMT, RCMD
    let (t, rf, rc) = (read_volatile(m0[0]), read_volatile(m0[1]), read_volatile(m0[2]));
    let f = read_volatile(f);
    (f.connect)();
    (f.exit_xip)();
    (f.erase)(offs, SECTOR, SECTOR as u32, 0x20);
    (f.program)(offs, data, SECTOR);
    (f.flush)();
    write_volatile(m0[0], t);
    write_volatile(m0[1], rf);
    write_volatile(m0[2], rc);
}

// ---------------------------------------------------------------------------------------------
// the capture state, owned by the timer interrupt (main touches it only with interrupts off)

#[derive(Clone, Copy)]
enum RecState {
    Idle,
    /// Writing starts once input sample `start_at` has passed through the filters.
    Armed { start_at: u64, utc_s: i64, slot: u32 },
    Rec { utc_s: i64, slot: u32, written: u32 },
}

/// A finished capture for the main loop.
#[derive(Clone, Copy)]
struct Done {
    utc_s: i64,
    slot: u32,
    bytes: u32,
    period: u32,
    /// Flash writes in this capture that took longer than the ring can cover.
    slow_writes: u32,
    late: u32,
    clipped: u32,
}

struct Rx {
    rd: usize,
    in_total: u64,
    dec: Decimator,
    clock: UtcClock,
    /// 0 = not capturing.
    period: u32,
    state: RecState,
    next_slot: u32,
    /// The slot the main loop is reading (never written meanwhile).
    busy_slot: Option<u32>,
    done: Option<Done>,
    /// Finished captures the main loop never took (it was still decoding).
    missed: u32,
    stage_len: usize,
    // per capture
    slow_writes: u32,
    late: u32,
    clipped: u32,
    // since boot
    flash_writes: u32,
    flash_max_us: u32,
    isr_max_us: u32,
    isr_count: u32,
    level: Option<Level>,
}

static mut RX: MaybeUninit<Rx> = MaybeUninit::uninit();

fn slot_bytes(period: u32) -> u32 {
    let b = (period - 2) * FS_OUT * 2;
    b.div_ceil(SECTOR as u32) * SECTOR as u32
}
fn n_slots(period: u32) -> u32 {
    (CAP_END - CAP_BASE) / slot_bytes(period)
}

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

impl Rx {
    /// Program the staged sector at `offs` (the rest of a last, partial sector is zeros).
    fn write_stage(&mut self, offs: u32) {
        let stage = STAGE;
        for i in self.stage_len..SECTOR {
            unsafe { stage.add(i).write(0) };
        }
        let t0 = timer_us();
        unsafe { flash_sector_write(addr_of!(FLASH_FNS) as *const FlashFns, offs, stage) };
        let dt = (timer_us() - t0) as u32;
        self.flash_writes += 1;
        self.flash_max_us = self.flash_max_us.max(dt);
        if dt > RING_SAFE_US {
            self.slow_writes += 1;
        }
        self.stage_len = 0;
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
        // arm for the next boundary at least 100 ms away
        if self.period > 0 && matches!(self.state, RecState::Idle) {
            if let Some(now_utc) = self.clock.utc_us(t_wr) {
                let bnd = next_boundary(now_utc + 100_000, self.period);
                let t_bnd = self.clock.timer_at(bnd).unwrap_or(t_wr);
                let start_at = self.in_total + lag as u64 + t_bnd.saturating_sub(t_wr) * FS_IN as u64 / 1_000_000;
                let n = n_slots(self.period);
                let mut slot = self.next_slot % n;
                for _ in 0..n {
                    if Some(slot) != self.busy_slot && self.done.map(|d| d.slot) != Some(slot) {
                        break;
                    }
                    slot = (slot + 1) % n;
                }
                self.next_slot = (slot + 1) % n;
                self.state = RecState::Armed { start_at, utc_s: bnd / 1_000_000, slot };
            }
        }
        let stage = STAGE;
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
            match self.state {
                RecState::Armed { start_at, utc_s, slot } if self.in_total >= start_at + FILTER_DELAY_IN => {
                    self.state = RecState::Rec { utc_s, slot, written: 0 };
                    self.stage_len = 0;
                    self.slow_writes = 0;
                    self.late = 0;
                    self.clipped = 0;
                }
                _ => {}
            }
            if let RecState::Rec { utc_s, slot, written } = self.state {
                let b = to_s16(y).to_le_bytes();
                unsafe {
                    stage.add(self.stage_len).write(b[0]);
                    stage.add(self.stage_len + 1).write(b[1]);
                }
                self.stage_len += 2;
                let total = (self.period - 2) * FS_OUT * 2;
                let written = written + 2;
                let base = CAP_BASE + slot * slot_bytes(self.period);
                if self.stage_len == SECTOR || written == total {
                    self.write_stage(base + (written - 1) / SECTOR as u32 * SECTOR as u32);
                }
                if written == total {
                    if self.done.is_some() {
                        self.missed += 1;
                    }
                    self.done = Some(Done {
                        utc_s,
                        slot,
                        bytes: total,
                        period: self.period,
                        slow_writes: self.slow_writes,
                        late: self.late,
                        clipped: self.clipped,
                    });
                    self.state = RecState::Idle;
                } else {
                    self.state = RecState::Rec { utc_s, slot, written };
                }
            }
        }
        self.isr_max_us = self.isr_max_us.max((timer_us() - t_wr) as u32);
    }
}

/// Run `f` on the capture state with the timer interrupt held off.
fn with_rx<R>(f: impl FnOnce(&mut Rx) -> R) -> R {
    cortex_m::interrupt::free(|_| f(unsafe { (*addr_of_mut!(RX)).assume_init_mut() }))
}

#[interrupt]
fn TIMER0_IRQ_0() {
    let t = unsafe { &*hal::pac::TIMER0::ptr() };
    t.intr().write(|w| unsafe { w.bits(1) });
    let next = t.timerawl().read().bits().wrapping_add(TICK_US);
    t.alarm0().write(|w| unsafe { w.bits(next) });
    unsafe { (*addr_of_mut!(RX)).assume_init_mut() }.service();
}

// ---------------------------------------------------------------------------------------------
// board

type Bus = hal::usb::UsbBus;

struct Board {
    usb: UsbDevice<'static, Bus>,
    serial: SerialPort<'static, Bus>,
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
    }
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
    static __flash_binary_end: u32;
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
}

impl Settings {
    fn mode(&self) -> String {
        format!("{}{}", self.period, (b'A' + self.submode) as char)
    }
}

fn menu(b: &mut Board, st: &Settings, ch: u8) {
    b.print("");
    b.print(&format!(
        "Q65 receiver: Q65-{}  {:.0}-{:.0} Hz  ADC{} ({})  expect: {}",
        st.mode(),
        st.fmin,
        st.fmax,
        ch,
        PIN_NAME[ch as usize],
        if st.expect.is_empty() { String::from("-") } else { st.expect.iter().map(|e| e.0.as_str()).collect::<Vec<_>>().join(" / ") }
    ));
    b.print("  m30B  mode (period 15/30/60, submode A-E)     f600 1800  search range, Hz");
    b.print("  xCQ GB3MHZ JO02  add an expected message (x alone clears)");
    b.print("  g     go: decode every period (the clock must be synced); any line but s/t/i/d stops");
    b.print("  s / t<utc_us> <timer_us> / t   clock (q65time.ps1 -Sync sets it)");
    b.print("  i  status    d  send the last capture    l  level meter    a0/a1/a2  input GPIO26/27/28");
    if let Some(f) = last_fault() {
        b.print(&f);
    }
}

fn status(b: &mut Board, st: &Settings, running: bool) {
    let (clock, fw, fmax, isr, missed, n) =
        with_rx(|r| (r.clock, r.flash_writes, r.flash_max_us, r.isr_max_us, r.missed, n_slots(st.period)));
    let now = timer_us();
    let mut s = format!("-- Q65-{} {}; ", st.mode(), if running { "running" } else { "stopped" });
    match clock.utc_us(now) {
        Some(u) => {
            let _ = hms(u, &mut s);
            let _ = write!(s, " UTC, rate {:+.2} ppm, synced {} s ago", clock.ppm(), clock.age_us(now) / 1_000_000);
        }
        None => s.push_str("clock not synced"),
    }
    b.print(&s);
    b.print(&format!(
        "   flash: {} slots of {} KiB; {} sector writes, longest {:.1} ms; signal interrupt longest {:.1} ms; missed decodes {}",
        n,
        slot_bytes(st.period) / 1024,
        fw,
        fmax as f32 / 1000.0,
        isr as f32 / 1000.0,
        missed
    ));
    {
        let t = unsafe { &*hal::pac::TIMER0::ptr() };
        let (cnt, rd, tot) = with_rx(|r| (r.isr_count, r.rd, r.in_total));
        let irq_on = cortex_m::register::primask::read().is_active();
        let iser0 = unsafe { read_volatile(0xE000_E100 as *const u32) };
        let dma = unsafe { &*hal::pac::DMA::ptr() };
        b.print(&format!(
            "   diag: irq {} (iser0 0x{:x}) inte {} intr {} armed {} alarm0 {} now {}; isr {}; dma wr {} rd {} in {} ctrl 0x{:08x} adc cs 0x{:08x}",
            if irq_on { "on" } else { "MASKED" },
            iser0,
            t.inte().read().bits(),
            t.intr().read().bits(),
            t.armed().read().bits(),
            t.alarm0().read().bits(),
            t.timerawl().read().bits(),
            cnt,
            dma_pos(),
            rd,
            tot,
            dma.ch(DMA_CH).ch_ctrl_trig().read().bits(),
            unsafe { &*hal::pac::ADC::ptr() }.cs().read().bits()
        ));
    }
    let (used, avail) = stack_use();
    b.print(&format!(
        "   memory: heap {} of {} KiB used now; stack peak {} of {} B",
        HEAP.used() / 1024,
        HEAP_BYTES / 1024,
        used,
        avail
    ));
}

#[hal::entry]
fn main() -> ! {
    paint_stack();
    unsafe { HEAP.init(addr_of_mut!(HEAP_MEM) as usize, HEAP_BYTES) }

    let mut pac = hal::pac::Peripherals::take().unwrap();
    let mut watchdog = hal::Watchdog::new(pac.WATCHDOG);
    let clocks = hal::clocks::init_clocks_and_plls(
        XTAL_FREQ_HZ,
        pac.XOSC,
        pac.CLOCKS,
        pac.PLL_SYS,
        pac.PLL_USB,
        &mut pac.RESETS,
        &mut watchdog,
    )
    .unwrap();
    let _timer = hal::Timer::new_timer0(pac.TIMER0, &mut pac.RESETS, &clocks);

    let sio = hal::Sio::new(pac.SIO);
    let pins = hal::gpio::Pins::new(pac.IO_BANK0, pac.PADS_BANK0, sio.gpio_bank0, &mut pac.RESETS);
    let _led_pin = pins.gpio25.into_push_pull_output();
    // Pico 2: GPIO23 high puts the SMPS in PWM mode (less supply ripple into the ADC)
    let mut smps_ps = pins.gpio23.into_push_pull_output();
    use embedded_hal::digital::OutputPin;
    let _ = smps_ps.set_high();

    let _adc = hal::Adc::new(pac.ADC, &mut pac.RESETS);
    let _adc_pin0 = hal::adc::AdcPin::new(pins.gpio26.into_floating_input()).unwrap();
    let _adc_pin1 = hal::adc::AdcPin::new(pins.gpio27.into_floating_input()).unwrap();
    let _adc_pin2 = hal::adc::AdcPin::new(pins.gpio28.into_floating_input()).unwrap();
    pac.RESETS.reset().modify(|_, w| w.dma().clear_bit());
    while pac.RESETS.reset_done().read().dma().bit_is_clear() {}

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
    let mut b = Board { usb, serial };

    // the boot ROM's flash functions, for the interrupt's flash writes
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
    let fw_end = addr_of!(__flash_binary_end) as u32;
    let fw_fits = fw_end <= XIP_BASE + CAP_BASE;

    start_adc_dma();
    unsafe {
        (*addr_of_mut!(RX)).write(Rx {
            rd: dma_pos(),
            in_total: 0,
            dec: Decimator::new(),
            clock: UtcClock::new(),
            period: 0,
            state: RecState::Idle,
            next_slot: 0,
            busy_slot: None,
            done: None,
            missed: 0,
            stage_len: 0,
            slow_writes: 0,
            late: 0,
            clipped: 0,
            flash_writes: 0,
            flash_max_us: 0,
            isr_max_us: 0,
            isr_count: 0,
            level: None,
        });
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

    let store: &'static mut [f32] = unsafe { &mut *addr_of_mut!(STORE) };
    let mut st = Settings { period: 30, submode: 1, fmin: 600.0, fmax: 1800.0, expect: Vec::new() };
    let mut ch: u8 = 0;
    let mut running = false;
    let mut metering = false;
    let mut last: Option<Done> = None;
    let mut line = String::new();
    let mut was_open = false;

    loop {
        b.poll();
        let now = timer_us();

        // ---- a finished capture: decode it ----
        let done = with_rx(|r| {
            let d = r.done.take();
            if let Some(d) = d {
                r.busy_slot = Some(d.slot);
            }
            d
        });
        if let Some(d) = done {
            led(true);
            let pcm: &'static [u8] = unsafe {
                core::slice::from_raw_parts((XIP_BASE + CAP_BASE + d.slot * slot_bytes(d.period)) as *const u8, d.bytes as usize)
            };
            let cfg = RxConfig {
                period_s: d.period,
                submode: st.submode,
                fmin: st.fmin,
                fmax: st.fmax,
                expect: st.expect.iter().map(|e| e.1).collect(),
            };
            let r = decode_rx(&mut b, pcm, &cfg, store);
            with_rx(|r| r.busy_slot = None);
            led(false);
            let mut s = String::from("RX ");
            let _ = hms(d.utc_s * 1_000_000, &mut s);
            s.truncate(s.len() - 4); // no milliseconds
            let _ = write!(s, " Q65-{}  ", st.mode());
            match &r.decoded {
                Some(x) => {
                    let _ = write!(
                        s,
                        "{}  {:.0} Hz  dt {:.2} s  snr {:.1} dB{}",
                        x.text,
                        x.freq_hz,
                        x.dt_s,
                        x.snr_db,
                        if r.template { "  (T)" } else { "" }
                    );
                }
                None => s.push_str("no decode"),
            }
            let _ = write!(s, "  [{:.1} s]", r.ms as f32 / 1000.0);
            if d.slow_writes > 0 || d.late > 0 {
                let _ = write!(s, "  AUDIO GAPS: slow flash writes {}, late {}", d.slow_writes, d.late);
            }
            if d.clipped > 0 {
                let _ = write!(s, "  clipped {}", d.clipped);
            }
            if r.store_dropped > 0 {
                let _ = write!(s, "  spill store too small ({} rows)", r.store_dropped);
            }
            b.print(&s);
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

        // heartbeat: one flash every 2 s, two while running
        let ph = now % 2_000_000;
        led(ph < 50_000 || (running && (200_000..250_000).contains(&ph)));

        // ---- commands ----
        let open = b.serial.dtr();
        if open && !was_open {
            menu(&mut b, &st, ch);
        }
        was_open = open;
        let mut buf = [0u8; 64];
        let n = b.serial.read(&mut buf).unwrap_or(0);
        for &c in &buf[..n] {
            if c != b'\r' && c != b'\n' {
                if line.len() < 64 {
                    line.push(c as char);
                }
                continue;
            }
            let t_rx = timer_us();
            let cmd = core::mem::take(&mut line);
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
                    (Some(Ok(u)), Some(Ok(t))) if t >= 0 && (t as u64) <= t_rx => {
                        let r = with_rx(|r| {
                            let rep = r.clock.sync(u, t as u64);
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
            if cmd == "i" {
                status(&mut b, &st, running);
                if !fw_fits {
                    b.print("!! the firmware overlaps the capture area of flash");
                }
                continue;
            }
            if cmd == "d" {
                match last {
                    Some(d) => {
                        with_rx(|r| r.busy_slot = Some(d.slot));
                        let pcm: &[u8] = unsafe {
                            core::slice::from_raw_parts((XIP_BASE + CAP_BASE + d.slot * slot_bytes(d.period)) as *const u8, d.bytes as usize)
                        };
                        b.print(&format!("DATA {} {}", d.bytes, d.utc_s));
                        for chunk in pcm.chunks(512) {
                            b.write_all(chunk);
                        }
                        b.print("");
                        b.print(&format!("END slow_writes={} late={} clipped={}", d.slow_writes, d.late, d.clipped));
                        with_rx(|r| r.busy_slot = None);
                    }
                    None => b.print("?? no capture yet"),
                }
                continue;
            }
            if running {
                running = false;
                with_rx(|r| {
                    r.period = 0;
                    if matches!(r.state, RecState::Armed { .. }) {
                        r.state = RecState::Idle;
                    }
                });
                b.print("-- stopped (a capture in progress still finishes and is decoded)");
                continue;
            }
            if metering {
                metering = false;
                with_rx(|r| r.level = None);
                b.print("-- level meter stopped");
                continue;
            }
            if cmd == "g" {
                if !fw_fits {
                    b.print("!! the firmware overlaps the capture area of flash");
                } else if !with_rx(|r| r.clock.is_synced()) {
                    b.print("?? the clock is not synced (q65time.ps1 -Sync, or s then t<utc_us> <timer_us>)");
                } else {
                    let p = st.period;
                    with_rx(|r| {
                        r.period = p;
                        r.next_slot %= n_slots(p);
                    });
                    running = true;
                    b.print(&format!("-- decoding every Q65-{} period; any line but s, t, i, d stops", st.mode()));
                }
            } else if let Some(m) = cmd.strip_prefix('m') {
                let (num, sub) = m.split_at(m.len().saturating_sub(1));
                let sub = sub.bytes().next().map(|c| c.to_ascii_uppercase());
                match (num.parse::<u32>(), sub) {
                    (Ok(p @ (15 | 30 | 60)), Some(c @ b'A'..=b'E')) => {
                        st.period = p;
                        st.submode = c - b'A';
                        with_rx(|r| r.next_slot = 0);
                        b.print(&format!("-- mode Q65-{}", st.mode()));
                    }
                    _ => b.print("?? mode is period (15, 30, 60) and submode (A-E), e.g. m30B"),
                }
            } else if let Some(f) = cmd.strip_prefix('f') {
                let v: Vec<f32> = f.split_whitespace().filter_map(|x| x.parse().ok()).collect();
                if v.len() == 2 && v[0] >= 100.0 && v[1] > v[0] && v[1] <= 3500.0 {
                    st.fmin = v[0];
                    st.fmax = v[1];
                    b.print(&format!("-- search {:.0} to {:.0} Hz", st.fmin, st.fmax));
                } else {
                    b.print("?? f<low Hz> <high Hz>, e.g. f600 1800");
                }
            } else if let Some(x) = cmd.strip_prefix('x') {
                let msg = x.trim().to_ascii_uppercase();
                if msg.is_empty() {
                    st.expect.clear();
                    b.print("-- no expected messages");
                } else if st.expect.len() >= 3 {
                    b.print("?? three expected messages already (x alone clears them)");
                } else {
                    match codeword(&msg) {
                        Some(cw) => {
                            b.print(&format!("-- expect {}", msg));
                            st.expect.push((msg, cw));
                        }
                        None => b.print(&format!("?? cannot encode {}", msg)),
                    }
                }
            } else if cmd == "l" {
                b.print("-- level meter: aim for band noise of about 20-100 mV rms (-35 to -20 dBFS) and no CLIPPING;");
                b.print("   dc should sit near 1.65 V.  Enter stops it.");
                with_rx(|r| r.level = Some(Level::new()));
                metering = true;
            } else if let Some(n) = cmd.strip_prefix('a').and_then(|s| s.parse::<u8>().ok()).filter(|&n| n <= 2) {
                ch = n;
                select_adc(ch);
                b.print(&format!("-- input ADC{} ({})", ch, PIN_NAME[ch as usize]));
            } else if cmd.is_empty() {
                menu(&mut b, &st, ch);
            } else {
                b.print(&format!("?? {}", cmd));
                menu(&mut b, &st, ch);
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
