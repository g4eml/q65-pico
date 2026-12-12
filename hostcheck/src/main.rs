// SPDX-License-Identifier: GPL-3.0-or-later
//! Runs the Pico benchmark on the PC: `hostcheck [-v]`.  Prints the same log and table as the
//! firmware, plus the peak heap of each decode, so the Pico's heap and store sizes can be checked.
use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::Instant;

static CUR: AtomicUsize = AtomicUsize::new(0);
static PEAK: AtomicUsize = AtomicUsize::new(0);
struct Counting;
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        let p = unsafe { System.alloc(l) };
        if !p.is_null() {
            let c = CUR.fetch_add(l.size(), Ordering::Relaxed) + l.size();
            PEAK.fetch_max(c, Ordering::Relaxed);
        }
        p
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        CUR.fetch_sub(l.size(), Ordering::Relaxed);
        unsafe { System.dealloc(p, l) }
    }
}
#[global_allocator]
static GA: Counting = Counting;

struct Pc(Instant);
impl q65bench::Platform for Pc {
    fn now_us(&mut self) -> u64 {
        self.0.elapsed().as_micros() as u64
    }
    fn print(&mut self, s: &str) {
        println!("{s}");
    }
}

fn main() {
    let verbose = std::env::args().any(|a| a == "-v");
    // the same size as the firmware's store
    let mut store = vec![0f32; q65bench_store_len()];
    let mut p = Pc(Instant::now());
    for c in q65bench::CASES {
        let base = CUR.load(Ordering::Relaxed);
        PEAK.store(base, Ordering::Relaxed);
        q65bench::run_case(&mut p, c, &mut store, verbose, |b| b);
        println!("   heap peak: {} B", PEAK.load(Ordering::Relaxed) - base);
    }
}

fn q65bench_store_len() -> usize {
    q65bench::STORE_F32
}
