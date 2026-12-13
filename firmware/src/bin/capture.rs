// SPDX-License-Identifier: GPL-3.0-or-later
//! Q65 audio capture for the Raspberry Pi Pico 2: an ADC input (GPIO26..28) sampled at 96 kHz by DMA into a ring
//! buffer, filtered and decimated to 8 kHz 16-bit (`q65bench::dsp`), and sent over USB serial.
//!
//! Commands (type them and press Enter):
//!   l     level meter, once a second (Enter again stops it)
//!   aN    read ADC input N: 0 = GPIO26 (pin 31, the default), 1 = GPIO27 (pin 32), 2 = GPIO28 (pin 34)
//!   cN    send N seconds of 8 kHz s16 audio now: a line `DATA <bytes>`, the bytes, then a line `END ...`
//!   s     "TICK <timer_us> <utc_us>": the board's timer and its UTC (`-` until synced), for a sync
//!   tU T  sync the clock: UTC was U (us since 1970) when the timer read T (from a TICK)
//!   t     "TIME ...": the clock's UTC, rate correction and time since the last sync
//!   pN    capture every N s period (15, 30, 60) on the clock: at each UTC boundary send N-2 s of
//!         audio headed `DATA <bytes> <unix seconds of the boundary>`.  s and t still work between
//!         captures (the PC resyncs there); any other line stops it.  (tools/q65capture.ps1 uses s, t, p.)
//!   Enter the menu
//! The LED flashes briefly every 2 s while idle and stays on while audio is being sent.  A fault or
//! panic is saved in the watchdog scratch registers and the board restarts; the menu then reports it.
#![no_std]
#![no_main]
#![feature(alloc_error_handler)]

extern crate alloc;

use alloc::format;
use alloc::string::String;
use core::mem::MaybeUninit;
use core::ptr::addr_of_mut;

use embedded_alloc::LlffHeap as Heap;
use hal::Clock;
use q65bench::clock::{hms, next_boundary, Clock as UtcClock};
use q65bench::dsp::{to_s16, Decimator, Level, FS_IN, FS_OUT};
use rp235x_hal as hal;
use usb_device::{class_prelude::*, prelude::*};
use usbd_serial::SerialPort;

#[link_section = ".start_block"]
#[used]
pub static IMAGE_DEF: hal::block::ImageDef = hal::block::ImageDef::secure_exe();

const XTAL_FREQ_HZ: u32 = 12_000_000;

const HEAP_BYTES: usize = 32 * 1024;
#[global_allocator]
static HEAP: Heap = Heap::empty();
static mut HEAP_MEM: [MaybeUninit<u8>; HEAP_BYTES] = [MaybeUninit::uninit(); HEAP_BYTES];

/// DMA ring of raw ADC samples: 8192 x u16 = 16 KiB (85 ms at 96 kHz), aligned for the DMA's
/// address wrap.
const RING_LEN: usize = 8192;
const RING_BITS: u8 = 14; // log2(16 KiB)
#[repr(C, align(16384))]
struct Ring([u16; RING_LEN]);
static mut RING: Ring = Ring([0; RING_LEN]);

/// Outgoing audio bytes waiting for USB: 128 KiB = 8 s at 8 kHz s16.
const OUT_LEN: usize = 128 * 1024;
static mut OUT: [u8; OUT_LEN] = [0; OUT_LEN];

/// ADC clock (48 MHz) / 500 = 96 kHz.
const ADC_DIV_INT: u16 = 499;
const DMA_CH: usize = 0;

type Bus = hal::usb::UsbBus;

struct Board {
    usb: UsbDevice<'static, Bus>,
    serial: SerialPort<'static, Bus>,
    timer: hal::Timer<hal::timer::CopyableTimer0>,
}

impl Board {
    fn now(&self) -> u64 {
        self.timer.get_counter().ticks()
    }
    fn poll(&mut self) {
        self.usb.poll(&mut [&mut self.serial]);
    }
    /// Write all of `data`; gives up when nothing has been taken for 250 ms.
    fn write_all(&mut self, mut data: &[u8]) {
        let mut t0 = self.now();
        while !data.is_empty() {
            self.poll();
            if self.usb.state() != UsbDeviceState::Configured || self.now() - t0 > 250_000 {
                return;
            }
            match self.serial.write(data) {
                Ok(n) if n > 0 => {
                    data = &data[n..];
                    t0 = self.now();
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
    // stop and empty the ADC FIFO
    adc.cs().modify(|_, w| w.start_many().clear_bit());
    while adc.cs().read().ready().bit_is_clear() {}
    adc.fcs().write(|w| unsafe { w.en().set_bit().dreq_en().set_bit().thresh().bits(1) });
    while adc.fcs().read().level().bits() > 0 {
        let _ = adc.fifo().read();
    }
    adc.div().write(|w| unsafe { w.int().bits(ADC_DIV_INT).frac().bits(0) });

    let ch = dma.ch(DMA_CH);
    ch.ch_read_addr().write(|w| unsafe { w.bits(adc.fifo().as_ptr() as u32) });
    ch.ch_write_addr().write(|w| unsafe { w.bits(addr_of_mut!(RING) as u32) });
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
    // channel 0, free-running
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
    ((wa - addr_of_mut!(RING) as usize) / 2) & (RING_LEN - 1)
}

enum Mode {
    Idle,
    Level,
    Send { left: u32 },
    /// Waiting for the next period boundary: output starts once input sample `start_at` has passed
    /// through the filters.
    Armed { start_at: u64, utc_s: i64 },
}

/// Delay through the decimating filters, in 96 kHz input samples: (29-1)/2 at 96 kHz plus
/// (77-1)/2 at 24 kHz.
const FILTER_DELAY_IN: u64 = 14 + 38 * 4;

/// Output byte FIFO over `OUT`.
struct OutFifo {
    head: usize,
    tail: usize,
    len: usize,
    dropped: u32,
}
impl OutFifo {
    fn push(&mut self, b: &[u8]) {
        let buf = unsafe { &mut *addr_of_mut!(OUT) };
        for &x in b {
            if self.len == OUT_LEN {
                self.dropped += 1;
                continue;
            }
            buf[self.head] = x;
            self.head = (self.head + 1) % OUT_LEN;
            self.len += 1;
        }
    }
    /// Hand as much as USB takes.
    fn drain(&mut self, b: &mut Board) {
        let buf = unsafe { &*addr_of_mut!(OUT) };
        while self.len > 0 {
            let end = if self.tail + self.len <= OUT_LEN { self.tail + self.len } else { OUT_LEN };
            match b.serial.write(&buf[self.tail..end]) {
                Ok(n) if n > 0 => {
                    self.tail = (self.tail + n) % OUT_LEN;
                    self.len -= n;
                }
                _ => break,
            }
        }
    }
}

/// Board pin of each ADC input.
const PIN_NAME: [&str; 3] = ["GPIO26, pin 31", "GPIO27, pin 32", "GPIO28, pin 34"];

fn menu(b: &mut Board, adc_mhz: u32, ch: u8) {
    b.print("");
    b.print(&format!(
        "Q65 capture: ADC{} ({}) at {} kHz -> 8 kHz 16-bit (ADC clock {} MHz)",
        ch,
        PIN_NAME[ch as usize],
        FS_IN / 1000,
        adc_mhz
    ));
    b.print("  l + Enter   level meter once a second (Enter stops it)");
    b.print("  c30 + Enter send 30 s of audio now");
    b.print("  s / t<utc_us> <timer_us> / t   clock: read the timer, sync, show the time");
    b.print("  p30 + Enter capture every 30 s period on the clock (15 / 30 / 60; q65capture.ps1 does this)");
    b.print("  a0 / a1 / a2 + Enter  input GPIO26 (pin 31) / GPIO27 (pin 32) / GPIO28 (pin 34)");
    if let Some(f) = last_fault() {
        b.print(&f);
    }
}

#[hal::entry]
fn main() -> ! {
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
    let timer = hal::Timer::new_timer0(pac.TIMER0, &mut pac.RESETS, &clocks);

    let sio = hal::Sio::new(pac.SIO);
    let pins = hal::gpio::Pins::new(pac.IO_BANK0, pac.PADS_BANK0, sio.gpio_bank0, &mut pac.RESETS);
    let _led_pin = pins.gpio25.into_push_pull_output();
    // Pico 2: GPIO23 high puts the SMPS in PWM mode (less supply ripple into the ADC)
    let mut smps_ps = pins.gpio23.into_push_pull_output();
    use embedded_hal::digital::OutputPin;
    let _ = smps_ps.set_high();

    // ADC: the HAL powers it up and makes GPIO26 an analogue input (digital input off, RP2350-E9)
    let _adc = hal::Adc::new(pac.ADC, &mut pac.RESETS);
    // all three inputs analogue (digital input off), so any of them can be selected
    let _adc_pin0 = hal::adc::AdcPin::new(pins.gpio26.into_floating_input()).unwrap();
    let _adc_pin1 = hal::adc::AdcPin::new(pins.gpio27.into_floating_input()).unwrap();
    let _adc_pin2 = hal::adc::AdcPin::new(pins.gpio28.into_floating_input()).unwrap();
    pac.RESETS.reset().modify(|_, w| w.dma().clear_bit());
    while pac.RESETS.reset_done().read().dma().bit_is_clear() {}
    let adc_mhz = clocks.adc_clock.freq().to_MHz();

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
            .product("Q65 audio capture")
            .serial_number("Q65CAP")])
        .unwrap()
        .max_packet_size_0(64)
        .unwrap()
        .device_class(2)
        .build();
    let mut b = Board { usb, serial, timer };

    start_adc_dma();
    let ring = unsafe { &*addr_of_mut!(RING) };
    let mut rd = dma_pos();
    let mut dec = Decimator::new();
    let mut ch: u8 = 0;
    let mut lv = Level::new();
    let mut out = OutFifo { head: 0, tail: 0, len: 0, dropped: 0 };
    let mut mode = Mode::Idle;
    let mut line = String::new();
    let mut was_open = false;
    // ring lag statistics: samples behind the DMA at the worst moment, and times it got dangerous
    let mut max_lag = 0usize;
    let mut late = 0u32;
    let mut send_clipped = 0u32;
    let mut in_count = 0u32;
    let mut rate_t0 = b.now();
    let mut rate = 0u32;
    // UTC clock and the autonomous capture period (0 = off)
    let mut clock = UtcClock::new();
    let mut period: u32 = 0;
    // input samples read from the ring since start (sample n was taken at n / 96 kHz)
    let mut in_total: u64 = 0;

    loop {
        b.poll();

        // ---- the signal path: everything the DMA has written since the last pass ----
        let t_wr = b.now();
        let wr = dma_pos();
        let lag = (wr + RING_LEN - rd) & (RING_LEN - 1);
        // input sample in_total + lag is about to be written at timer t_wr
        if period > 0 && matches!(mode, Mode::Idle) {
            if let Some(now_utc) = clock.utc_us(t_wr) {
                // arm for the next boundary at least 100 ms away
                let bnd = next_boundary(now_utc + 100_000, period);
                let t_bnd = clock.timer_at(bnd).unwrap_or(t_wr);
                let start_at = in_total + lag as u64 + (t_bnd.saturating_sub(t_wr)) * FS_IN as u64 / 1_000_000;
                mode = Mode::Armed { start_at, utc_s: bnd / 1_000_000 };
            }
        }
        max_lag = max_lag.max(lag);
        if lag > RING_LEN * 3 / 4 {
            late += 1;
        }
        while rd != wr {
            let raw = unsafe { core::ptr::read_volatile(&ring.0[rd]) } & 0x0fff;
            rd = (rd + 1) & (RING_LEN - 1);
            in_count += 1;
            in_total += 1;
            if matches!(mode, Mode::Level) {
                lv.raw(raw);
            }
            if matches!(mode, Mode::Send { .. }) && (raw == 0 || raw == 4095) {
                send_clipped += 1;
            }
            if let Some(y) = dec.push(raw) {
                if let Mode::Armed { start_at, utc_s } = mode {
                    if in_total >= start_at + FILTER_DELAY_IN {
                        let left = (period - 2) * FS_OUT;
                        b.print(&format!("DATA {} {}", left * 2, utc_s));
                        out = OutFifo { head: 0, tail: 0, len: 0, dropped: 0 };
                        late = 0;
                        max_lag = 0;
                        send_clipped = 0;
                        mode = Mode::Send { left };
                        led(true);
                    }
                }
                match &mut mode {
                    Mode::Level => lv.out(y),
                    Mode::Send { left } if *left > 0 => {
                        out.push(&to_s16(y).to_le_bytes());
                        *left -= 1;
                    }
                    _ => {}
                }
            }
        }
        let now = b.now();
        if now - rate_t0 >= 1_000_000 {
            rate = (in_count as u64 * 1_000_000 / (now - rate_t0)) as u32;
            in_count = 0;
            rate_t0 = now;
        }

        // ---- output ----
        match &mode {
            Mode::Send { left } => {
                out.drain(&mut b);
                if *left == 0 && out.len == 0 {
                    let end = format!(
                        "END dropped={} late={} max_lag={} clipped={} rate={}",
                        out.dropped, late, max_lag, send_clipped, rate
                    );
                    b.print("");
                    b.print(&end);
                    mode = Mode::Idle;
                    led(false);
                }
            }
            Mode::Level => {
                if lv.count() >= FS_OUT {
                    let r = lv.report(dec.dc);
                    let s = format!(
                        "dc {:.3} V  rms {:.1} mV ({:.1} dBFS)  peak {:.1} dBFS  raw {}..{}{}  hum 50/100/150 Hz {:.0}/{:.0}/{:.0} dBFS  {} Hz{}",
                        r.dc_volts,
                        r.rms_mv,
                        r.rms_dbfs,
                        r.peak_dbfs,
                        r.raw_min,
                        r.raw_max,
                        if r.raw_clips > 0 { format!(" CLIPPING x{}", r.raw_clips) } else { String::new() },
                        r.hum_dbfs[0],
                        r.hum_dbfs[1],
                        r.hum_dbfs[2],
                        rate,
                        if late > 0 { format!("  late {}", late) } else { String::new() }
                    );
                    b.print(&s);
                }
            }
            Mode::Idle | Mode::Armed { .. } => {
                // heartbeat: one flash every 2 s, two while capturing periods
                let ph = now % 2_000_000;
                led(ph < 50_000 || (period > 0 && (200_000..250_000).contains(&ph)));
            }
        }

        // ---- commands (line based; ignored while audio is being sent) ----
        if matches!(mode, Mode::Send { .. }) {
            continue;
        }
        let open = b.serial.dtr();
        if open && !was_open {
            menu(&mut b, adc_mhz, ch);
        }
        was_open = open;
        let mut buf = [0u8; 32];
        let n = match b.serial.read(&mut buf) {
            Ok(n) => n,
            Err(_) => 0,
        };
        for &c in &buf[..n] {
            if c != b'\r' && c != b'\n' {
                if line.len() < 48 {
                    line.push(c as char);
                }
                continue;
            }
            let t_rx = b.now();
            let cmd = core::mem::take(&mut line);
            let cmd = cmd.trim();
            // time commands, which also work between periodic captures
            if cmd == "s" {
                let u = match clock.utc_us(t_rx) {
                    Some(u) => format!("{}", u),
                    None => String::from("-"),
                };
                b.print(&format!("TICK {} {}", t_rx, u));
                continue;
            }
            if let Some(args) = cmd.strip_prefix('t') {
                let mut it = args.split_whitespace().map(|v| v.parse::<i64>());
                match (it.next(), it.next()) {
                    (None, _) => {
                        let s = match clock.utc_us(t_rx) {
                            Some(u) => {
                                let mut s = String::new();
                                let _ = hms(u, &mut s);
                                format!("TIME {} {} UTC  rate {:+.2} ppm  last sync {} s ago", u, s, clock.ppm(), clock.age_us(t_rx) / 1_000_000)
                            }
                            None => String::from("TIME - (not synced)"),
                        };
                        b.print(&s);
                    }
                    (Some(Ok(u)), Some(Ok(t))) if t >= 0 && (t as u64) <= t_rx => {
                        let r = clock.sync(u, t as u64);
                        let err = match r.error_us {
                            Some(e) => format!("{}", e),
                            None => String::from("-"),
                        };
                        b.print(&format!("SYNC error_us={} ppm={:+.2}{}", err, r.ppm, if r.rate_updated { " (rate measured)" } else { "" }));
                        // re-arm the periodic capture against the corrected clock
                        if matches!(mode, Mode::Armed { .. }) {
                            mode = Mode::Idle;
                        }
                    }
                    _ => b.print(&format!("?? {}  (t, or t<utc_us> <timer_us>)", cmd)),
                }
                continue;
            }
            if period > 0 {
                period = 0;
                mode = Mode::Idle;
                b.print("-- periodic capture stopped");
                continue;
            }
            if matches!(mode, Mode::Level) {
                mode = Mode::Idle;
                b.print("-- level meter stopped");
                continue;
            }
            if cmd == "l" || cmd == "L" {
                b.print("-- level meter: aim for band noise of about 20-100 mV rms (-35 to -20 dBFS) and no CLIPPING;");
                b.print("   dc should sit near 1.65 V.  Enter stops it.");
                lv = Level::new();
                late = 0;
                mode = Mode::Level;
            } else if let Some(secs) = cmd.strip_prefix('c').and_then(|s| s.parse::<u32>().ok()) {
                let secs = secs.clamp(1, 120);
                let left = secs * FS_OUT;
                b.print(&format!("DATA {}", left * 2));
                out = OutFifo { head: 0, tail: 0, len: 0, dropped: 0 };
                late = 0;
                max_lag = 0;
                send_clipped = 0;
                mode = Mode::Send { left };
                led(true);
                break;
            } else if let Some(p) = cmd.strip_prefix('p').and_then(|s| s.parse::<u32>().ok()) {
                if !matches!(p, 15 | 30 | 60) {
                    b.print("?? period must be 15, 30 or 60");
                } else if !clock.is_synced() {
                    b.print("?? the clock is not synced (s, then t<utc_us> <timer_us>)");
                } else {
                    period = p;
                    b.print(&format!("-- capturing every {} s period ({} s each); any line but s / t stops", p, p - 2));
                }
            } else if let Some(n) = cmd.strip_prefix('a').and_then(|s| s.parse::<u8>().ok()).filter(|&n| n <= 2) {
                ch = n;
                select_adc(ch);
                dec = Decimator::new();
                b.print(&format!("-- input ADC{} ({})", ch, PIN_NAME[ch as usize]));
            } else if cmd.is_empty() {
                menu(&mut b, adc_mhz, ch);
            } else {
                b.print(&format!("?? {}", cmd));
                menu(&mut b, adc_mhz, ch);
            }
        }
    }
}

// ---- crash record: watchdog SCRATCH0..3 survive the restart (4..7 belong to the boot ROM) ----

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
    hal::binary_info::rp_program_description!(c"Q65 audio capture"),
    hal::binary_info::rp_program_build_attribute!(),
];
