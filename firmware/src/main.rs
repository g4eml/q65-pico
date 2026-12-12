// SPDX-License-Identifier: GPL-3.0-or-later
//! Q65 decode benchmark for the Raspberry Pi Pico 2 (RP2350, Cortex-M33 at 150 MHz).
//!
//! Decodes the stored captures of `q65bench::CASES` (in flash) with the radio app's Q65 decoder and
//! prints the log and timings over USB serial.  Open the serial port in a terminal and press:
//!   Enter  run every case (log lines for each decoder stage)
//!   q      run every case, results only
//!   c      run every case with the captures read through the flash cache (default: uncached, so
//!          the capture streaming does not evict the decoder's code from the 16 KB XIP cache)
//! The LED is on while a decode runs; a fast blink means the firmware panicked.
#![no_std]
#![no_main]

extern crate alloc;

use core::mem::MaybeUninit;
use core::ptr::addr_of_mut;

use embedded_alloc::LlffHeap as Heap;
use q65bench::Platform;
use hal::Clock;
use rp235x_hal as hal;
use usb_device::{class_prelude::*, prelude::*};
use usbd_serial::SerialPort;

#[link_section = ".start_block"]
#[used]
pub static IMAGE_DEF: hal::block::ImageDef = hal::block::ImageDef::secure_exe();

/// Pico 2 crystal.
const XTAL_FREQ_HZ: u32 = 12_000_000;

/// Decoder heap.  The PC check measured a peak of 212.7 KB (Q65-60D); 224 KiB leaves room for the
/// allocator's fragmentation.
const HEAP_BYTES: usize = 224 * 1024;
#[global_allocator]
static HEAP: Heap = Heap::empty();
static mut HEAP_MEM: [MaybeUninit<u8>; HEAP_BYTES] = [MaybeUninit::uninit(); HEAP_BYTES];

/// The decoder's spill store (an SD file on the radio): 224 KiB, the most any case writes.
static mut STORE: [f32; q65bench::STORE_F32] = [0.0; q65bench::STORE_F32];

/// Offset from the cached XIP window (0x1000_0000) to the RP2350's non-caching, non-allocating
/// alias (0x1400_0000).
const XIP_NOCACHE_OFFSET: usize = 0x0400_0000;

type Bus = hal::usb::UsbBus;
type MapFn = fn(&'static [u8]) -> &'static [u8];

struct Board {
    usb: UsbDevice<'static, Bus>,
    serial: SerialPort<'static, Bus>,
    timer: hal::Timer<hal::timer::CopyableTimer0>,
}

impl Board {
    fn poll(&mut self) {
        self.usb.poll(&mut [&mut self.serial]);
    }
    /// Write all of `data`, polling USB; gives up after 1 s if the terminal is not reading.
    fn write_all(&mut self, mut data: &[u8]) {
        let t0 = self.timer.get_counter().ticks();
        while !data.is_empty() {
            self.poll();
            if !self.serial.dtr() || self.timer.get_counter().ticks() - t0 > 1_000_000 {
                return;
            }
            match self.serial.write(data) {
                Ok(n) => data = &data[n..],
                Err(UsbError::WouldBlock) => {}
                Err(_) => return,
            }
        }
        let _ = self.serial.flush();
    }
    /// Last key pressed in the terminal, if any.
    fn key(&mut self) -> Option<u8> {
        self.poll();
        let mut b = [0u8; 16];
        match self.serial.read(&mut b) {
            Ok(n) if n > 0 => Some(b[n - 1]),
            _ => None,
        }
    }
}

impl q65bench::Platform for Board {
    fn now_us(&mut self) -> u64 {
        self.timer.get_counter().ticks()
    }
    fn print(&mut self, s: &str) {
        self.write_all(s.as_bytes());
        self.write_all(b"\r\n");
    }
    fn idle(&mut self) {
        self.poll();
    }
}

fn led(on: bool) {
    // GPIO25 through SIO (configured as an output in main)
    let sio = unsafe { &*hal::pac::SIO::ptr() };
    if on {
        sio.gpio_out_set().write(|w| unsafe { w.bits(1 << 25) });
    } else {
        sio.gpio_out_clr().write(|w| unsafe { w.bits(1 << 25) });
    }
}

/// Flush denormals to zero, as the radio app does around the decode (FPSCR.FZ, bit 24).
fn set_flush_to_zero() {
    unsafe {
        let mut v: u32;
        core::arch::asm!("vmrs {0}, fpscr", out(reg) v);
        v |= 1 << 24;
        core::arch::asm!("vmsr fpscr, {0}", in(reg) v);
    }
}

fn uncached(s: &'static [u8]) -> &'static [u8] {
    let a = s.as_ptr() as usize;
    if (0x1000_0000..0x1400_0000).contains(&a) {
        unsafe { core::slice::from_raw_parts((a + XIP_NOCACHE_OFFSET) as *const u8, s.len()) }
    } else {
        s
    }
}
fn cached(s: &'static [u8]) -> &'static [u8] {
    s
}

#[hal::entry]
fn main() -> ! {
    unsafe { HEAP.init(addr_of_mut!(HEAP_MEM) as usize, HEAP_BYTES) }
    set_flush_to_zero();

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
            .product("Q65 decode benchmark")
            .serial_number("Q65BENCH")])
        .unwrap()
        .max_packet_size_0(64)
        .unwrap()
        .device_class(2)
        .build();
    let mut b = Board { usb, serial, timer };
    let store: &'static mut [f32] = unsafe { &mut *addr_of_mut!(STORE) };
    let sys_mhz = clocks.system_clock.freq().to_MHz();

    let mut was_open = false;
    loop {
        let open = b.serial.dtr();
        if open && !was_open {
            // the terminal has just opened the port: let it settle, then say hello
            let t0 = b.timer.get_counter().ticks();
            while b.timer.get_counter().ticks() - t0 < 300_000 {
                b.poll();
            }
            b.print("");
            b.print(&alloc::format!("Q65 decode benchmark, RP2350 Cortex-M33 at {} MHz", sys_mhz));
            b.print("Enter = run all cases with stage log, q = results only, c = captures through the flash cache");
        }
        was_open = open;
        if let Some(k) = b.key() {
            let (verbose, through_cache) = match k {
                b'\r' | b'\n' => (true, false),
                b'q' | b'Q' => (false, false),
                b'c' | b'C' => (true, true),
                _ => continue,
            };
            let map: MapFn = if through_cache { cached } else { uncached };
            b.print(&alloc::format!(
                "-- {} MHz, captures read {}",
                sys_mhz,
                if through_cache { "through the XIP cache" } else { "uncached" }
            ));
            led(true);
            q65bench::run_all(&mut b, store, verbose, map);
            led(false);
            b.print("-- done; Enter / q / c to run again");
        }
    }
}

#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    // fast blink, about 10 Hz at 150 MHz
    loop {
        led(true);
        cortex_m::asm::delay(7_500_000);
        led(false);
        cortex_m::asm::delay(7_500_000);
    }
}

/// Program metadata for `picotool info`
#[link_section = ".bi_entries"]
#[used]
pub static PICOTOOL_ENTRIES: [hal::binary_info::EntryAddr; 4] = [
    hal::binary_info::rp_cargo_bin_name!(),
    hal::binary_info::rp_cargo_version!(),
    hal::binary_info::rp_program_description!(c"Q65 decode benchmark"),
    hal::binary_info::rp_program_build_attribute!(),
];
