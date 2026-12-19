// SPDX-License-Identifier: GPL-3.0-or-later
//! Shared by the Pico 2 firmware (the receiver, the capture) and the PC check (hostcheck): the stored
//! test cases, the capture readers, the spill store, the DSP, clock, GPS, CW, JT modes and identify.
//!
//! Each case is a stored 8 kHz s16 capture decoded by the unmodified
//! `q65beacon` decoder with the radio app's settings: `BlindThenRank`, i.e. a blind decode first and,
//! when that fails, the tone-rank match against the `expect=` message.  The decoder's SD-card spill
//! store is a RAM buffer here.  Every log line the decoder writes is printed with the milliseconds
//! since the decode started, as the radio's `Q65DBG.TXT` does.
#![no_std]
extern crate alloc;

pub mod clock;
pub mod cw;
pub mod dsp;
pub mod gps;
pub mod identify;
pub mod modes;

pub use q65beacon::{Decoded, SampleSource, SpectraStore};

use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;
use core::fmt::Write;
use q65beacon::mfsk_core as mc;
use q65beacon::{DebugLog, Mode, Params};

/// What the benchmark needs from the board (or the PC).
pub trait Platform {
    /// Microseconds from any fixed point.
    fn now_us(&mut self) -> u64;
    /// Print one line (the platform adds the line end).
    fn print(&mut self, s: &str);
    /// Called often during a decode (rate-limited to about every 2 ms): keep USB alive etc.
    fn idle(&mut self) {}
    /// Asked often during a long job (identify: its measurement, between its tries, and inside
    /// each decoder about every 2 ms): true stops it, and stays true until the job ends.
    fn stop(&mut self) -> bool {
        false
    }
}

/// One benchmark case.
pub struct Case {
    pub name: &'static str,
    pub what: &'static str,
    /// Raw little-endian s16 mono samples at 8 kHz, starting at the period start.
    pub pcm: &'static [u8],
    pub period_s: u32,
    pub submode: u8,
    pub fmin: f32,
    pub fmax: f32,
    /// The `expect=` message (tone-rank match when the blind decode fails).
    pub expect: &'static str,
    /// The IC-9700's time for the same kind of decode, for comparison (ms), if known.
    pub radio_ms: Option<u32>,
}

pub static CASES: &[Case] = &[
    Case {
        name: "gb3mhz_30b",
        what: "real GB3MHZ capture (IC-9700, 23 Nov), decodes blind",
        pcm: include_bytes!("../../data/gb3mhz_30b.pcm"),
        period_s: 30,
        submode: 1,
        fmin: 600.0,
        fmax: 1800.0,
        expect: "CQ GB3MHZ JO02",
        radio_ms: Some(3504),
    },
    Case {
        name: "gb3mhz_30b_t1",
        what: "real GB3MHZ off-air (Pico receiver, 19 Dec 2026), aircraft multipath, decodes blind",
        pcm: include_bytes!("../../data/gb3mhz_30b_t1.pcm"),
        period_s: 30,
        submode: 1,
        fmin: 600.0,
        fmax: 1800.0,
        expect: "CQ GB3MHZ JO02",
        radio_ms: None,
    },
    Case {
        name: "gb3mhz_30b_t2",
        what: "real GB3MHZ off-air (Pico receiver, 19 Dec 2026), aircraft multipath, decodes blind",
        pcm: include_bytes!("../../data/gb3mhz_30b_t2.pcm"),
        period_s: 30,
        submode: 1,
        fmin: 600.0,
        fmax: 1800.0,
        expect: "CQ GB3MHZ JO02",
        radio_ms: None,
    },
    Case {
        name: "gb3mhz_30b_weak",
        what: "real GB3MHZ off-air (Pico receiver, 19 Dec 2026), -10 dB, decodes blind",
        pcm: include_bytes!("../../data/gb3mhz_30b_weak.pcm"),
        period_s: 30,
        submode: 1,
        fmin: 600.0,
        fmax: 1800.0,
        expect: "CQ GB3MHZ JO02",
        radio_ms: None,
    },
    Case {
        name: "noise_30b",
        what: "noise only, Q65-30B: blind fails on all candidates, then template",
        pcm: include_bytes!("../../data/noise_30b.pcm"),
        period_s: 30,
        submode: 1,
        fmin: 600.0,
        fmax: 1800.0,
        expect: "CQ GB3MHZ JO02",
        radio_ms: Some(16089),
    },
    Case {
        name: "noise_15b",
        what: "noise only, Q65-15B: the tightest deadline",
        pcm: include_bytes!("../../data/noise_15b.pcm"),
        period_s: 15,
        submode: 1,
        fmin: 600.0,
        fmax: 1800.0,
        expect: "CQ G4ABC IO91",
        radio_ms: None,
    },
    Case {
        name: "sim_60d",
        what: "synthetic Q65-60D at -18 dB, 1000 Hz",
        pcm: include_bytes!("../../data/sim_60d.pcm"),
        period_s: 60,
        submode: 3,
        fmin: 600.0,
        fmax: 1800.0,
        expect: "CQ G4ABC IO91",
        radio_ms: None,
    },
    Case {
        name: "noise_60d",
        what: "noise only, Q65-60D",
        pcm: include_bytes!("../../data/noise_60d.pcm"),
        period_s: 60,
        submode: 3,
        fmin: 600.0,
        fmax: 1800.0,
        expect: "CQ G4ABC IO91",
        radio_ms: None,
    },
];

/// The capture in flash: s16 -> f32 scaled by 1/32768, exactly as the radio app's `cb_pcm_read`.
/// Counts the samples the decoder reads.
pub struct PcmI16 {
    bytes: &'static [u8],
    reads: core::cell::Cell<usize>,
}
impl PcmI16 {
    pub fn new(bytes: &'static [u8]) -> Self {
        Self { bytes, reads: core::cell::Cell::new(0) }
    }
}
impl SampleSource for PcmI16 {
    fn len(&self) -> usize {
        self.bytes.len() / 2
    }
    fn read_block(&self, start: usize, out: &mut [f32]) -> usize {
        let len = self.len();
        let n = if start >= len { 0 } else { out.len().min(len - start) };
        self.reads.set(self.reads.get() + n);
        for (i, o) in out.iter_mut().enumerate() {
            *o = if i < n {
                let b = 2 * (start + i);
                i16::from_le_bytes([self.bytes[b], self.bytes[b + 1]]) as f32 * (1.0 / 32768.0)
            } else {
                0.0
            };
        }
        n
    }
}

/// The decoder's spill store (an SD file on the radio) over a fixed RAM buffer.
pub struct RamStore<'a> {
    buf: &'a mut [f32],
    ncols: usize,
    nrows: usize,
    /// Rows that did not fit (the decode then reads zeros for them: results are not valid).
    pub dropped: usize,
    /// Most f32 ever held.
    pub peak: usize,
}
impl<'a> RamStore<'a> {
    pub fn new(buf: &'a mut [f32]) -> Self {
        Self { buf, ncols: 0, nrows: 0, dropped: 0, peak: 0 }
    }
}
impl SpectraStore for RamStore<'_> {
    fn begin(&mut self, ncols: usize) {
        self.ncols = ncols;
        self.nrows = 0;
    }
    fn append_row(&mut self, row: &[f32]) {
        let o = self.nrows * self.ncols;
        if o + self.ncols <= self.buf.len() {
            self.buf[o..o + self.ncols].copy_from_slice(&row[..self.ncols]);
            self.peak = self.peak.max(o + self.ncols);
        } else {
            self.dropped += 1;
        }
        self.nrows += 1;
    }
    fn read_row(&self, idx: usize, out: &mut [f32]) {
        let o = idx * self.ncols;
        if o + self.ncols <= self.buf.len() {
            out.copy_from_slice(&self.buf[o..o + self.ncols]);
        } else {
            out.iter_mut().for_each(|v| *v = 0.0);
        }
    }
    fn nrows(&self) -> usize {
        self.nrows
    }
    fn ncols(&self) -> usize {
        self.ncols
    }
}

/// Bytes kept of one decode's stage log (the longest case writes about 1.3 KB).
const LOG_BYTES: usize = 4096;

/// Keeps each decoder log line as `+<ms> <line>` in a buffer allocated before the decode (printed
/// after it, so USB output does not add to the measured time) and polls the platform while the
/// decoder runs.
struct TimedLog<'p, P: Platform> {
    p: &'p mut P,
    t0: u64,
    last_idle: u64,
    last_progress: u64,
    verbose: bool,
    buf: String,
    truncated: bool,
}
impl<P: Platform> DebugLog for TimedLog<'_, P> {
    fn line(&mut self, s: &str) {
        if self.verbose {
            let us = self.p.now_us() - self.t0;
            let mut l: heapless_line::Line = heapless_line::Line::new();
            let _ = write!(l, "  +{}.{} {}", us / 1000, (us / 100) % 10, s);
            if self.buf.len() + l.as_str().len() + 1 <= self.buf.capacity() {
                self.buf.push_str(l.as_str());
                self.buf.push('\n');
            } else {
                self.truncated = true;
            }
        }
    }
    fn aborted(&mut self) -> bool {
        let now = self.p.now_us();
        if now - self.last_idle >= 2000 {
            self.last_idle = now;
            self.p.idle();
        }
        // a sign of life every 5 s (the stage log is printed after the decode)
        if now - self.last_progress >= 5_000_000 {
            self.last_progress = now;
            let mut l = heapless_line::Line::new();
            let _ = write!(l, "  ... {} s", (now - self.t0) / 1_000_000);
            self.p.print(l.as_str());
        }
        false
    }
}

/// A fixed-size line formatter on the stack, so logging allocates nothing during the decode.
mod heapless_line {
    pub struct Line {
        b: [u8; 256],
        n: usize,
    }
    impl Line {
        pub fn new() -> Self {
            Self { b: [0; 256], n: 0 }
        }
        pub fn as_str(&self) -> &str {
            core::str::from_utf8(&self.b[..self.n]).unwrap_or("")
        }
    }
    impl core::fmt::Write for Line {
        fn write_str(&mut self, s: &str) -> core::fmt::Result {
            // keep whole characters only (the decoder writes ASCII)
            for c in s.chars() {
                let mut t = [0u8; 4];
                let e = c.encode_utf8(&mut t).as_bytes();
                if self.n + e.len() > self.b.len() {
                    return Ok(());
                }
                self.b[self.n..self.n + e.len()].copy_from_slice(e);
                self.n += e.len();
            }
            Ok(())
        }
    }
}

/// `DX`, `NA`, `POTA` (1-4 letters) or `001`..`999` after a `CQ`.
fn is_cq_suffix(s: &str) -> bool {
    let b = s.as_bytes();
    (!b.is_empty() && b.len() <= 3 && b.iter().all(u8::is_ascii_digit))
        || (!b.is_empty() && b.len() <= 4 && b.iter().all(u8::is_ascii_uppercase))
}

/// The 77 bits of a standard message: `FIRST SECOND [THIRD]`, the first `CQ` (also `CQ DX`,
/// `CQ 123`), `QRZ`, `DE` or a standard callsign, the second a standard callsign, the third a
/// 4-character locator, a report (`-15`, `R+05`), `RRR`, `RR73` or `73`.  None for anything else,
/// also for extra words.
pub fn pack_msg(msg: &str) -> Option<[u8; 77]> {
    let w: Vec<&str> = msg.split_whitespace().collect();
    let (first, rest) = match w.as_slice() {
        ["CQ", sfx, rest @ ..] if rest.len() >= 1 && is_cq_suffix(sfx) => (format!("CQ {}", sfx), rest),
        [first, rest @ ..] => (String::from(*first), rest),
        [] => return None,
    };
    match rest {
        [second] => mc::msg::wsjt77::pack77(&first, second, ""),
        [second, third] => mc::msg::wsjt77::pack77(&first, second, third),
        _ => None,
    }
}

/// The 63-symbol codeword of a message, as the radio app builds it for an `expect=` line.
pub fn codeword(msg: &str) -> Option<[i32; 63]> {
    let bits = pack_msg(msg)?;
    let info = mc::msg::q65::pack77_to_symbols(&bits);
    let mut codec = mc::fec::qra::Q65Codec::new(&mc::fec::qra15_65_64::QRA15_65_64_IRR_E23);
    let mut cw = [0i32; 63];
    codec.encode(&info, &mut cw);
    Some(cw)
}

/// The outcome of one case.
pub struct Outcome {
    pub ms: u32,
    pub text: Option<String>,
    pub template: bool,
    pub store_bytes: usize,
    pub store_dropped: usize,
}

/// Run one case and print its log and result.
/// `map` gives the capture bytes to read (the Pico maps them to the flash's uncached alias).
pub fn run_case<P: Platform>(
    p: &mut P,
    c: &Case,
    store_buf: &mut [f32],
    verbose: bool,
    map: fn(&'static [u8]) -> &'static [u8],
) -> Outcome {
    let tpl = codeword(c.expect);
    let tpls: &[[i32; 63]] = match &tpl {
        Some(cw) => core::slice::from_ref(cw),
        None => &[],
    };
    let params = Params {
        period_s: c.period_s,
        submode: c.submode,
        nominal_start_sample: 0,
        sample_rate: 8000,
        freq_min_hz: c.fmin,
        freq_max_hz: c.fmax,
        ..Params::default()
    };
    let src = PcmI16 { bytes: map(c.pcm), reads: core::cell::Cell::new(0) };
    let mut store = RamStore::new(store_buf);
    p.print(&format!("== {}: {} (expect={})", c.name, c.what, c.expect));
    // flash read speed: one pass through the whole capture as the decoder reads it
    let probe_us = {
        let mut blk = [0f32; 256];
        let t = p.now_us();
        let mut i = 0;
        while i < src.len() {
            src.read_block(i, &mut blk);
            i += blk.len();
        }
        p.now_us() - t
    };
    let total = src.len();
    src.reads.set(0);
    p.print(&format!(
        "   capture: {} samples, one pass {} ms ({:.2} us/sample)",
        total,
        probe_us / 1000,
        probe_us as f32 / total as f32
    ));
    let mut buf = String::new();
    if verbose {
        buf.reserve_exact(LOG_BYTES);
    }
    let t0 = p.now_us();
    let (res, buf, truncated) = {
        let mut log = TimedLog { p: &mut *p, t0, last_idle: t0, last_progress: t0, verbose, buf, truncated: false };
        let r = q65beacon::decode(&src, &mut store, &mut log, &params, Mode::BlindThenRank(tpls));
        (r, log.buf, log.truncated)
    };
    let ms = ((p.now_us() - t0) / 1000) as u32;
    for l in buf.lines() {
        p.print(l);
    }
    if truncated {
        p.print("  (stage log truncated)");
    }
    drop(buf);
    let out = Outcome {
        ms,
        template: res.as_ref().is_some_and(|d| d.llh > 0.0),
        text: res.as_ref().map(|d| d.text.clone()),
        store_bytes: store.peak * 4,
        store_dropped: store.dropped,
    };
    let mut l = String::new();
    match &res {
        Some(d) => {
            let _ = write!(
                l,
                "   result: {} {:.0} Hz dt {:.2} s snr {:.1} dB{}",
                d.text,
                d.freq_hz,
                d.dt_s,
                d.snr_db,
                if out.template { " (T)" } else { "" }
            );
        }
        None => l.push_str("   result: no decode"),
    }
    p.print(&l);
    let mut l = format!("   time: {} ms", ms);
    if let Some(r) = c.radio_ms {
        let _ = write!(l, " (IC-9700: {} ms)", r);
    }
    let _ = write!(l, "; spill store {} B", out.store_bytes);
    if out.store_dropped > 0 {
        let _ = write!(l, " - STORE TOO SMALL, {} rows dropped, result not valid", out.store_dropped);
    }
    p.print(&l);
    let reads = src.reads.get();
    p.print(&format!(
        "   capture reads: {} samples ({:.1} passes), about {} ms of the time",
        reads,
        reads as f32 / total as f32,
        (reads as u64 * probe_us / total as u64) / 1000
    ));
    out
}

/// Run every case and print a summary table.
pub fn run_all<P: Platform>(p: &mut P, store_buf: &mut [f32], verbose: bool, map: fn(&'static [u8]) -> &'static [u8]) {
    let mut rows: Vec<(&'static str, Outcome)> = Vec::new();
    for c in CASES {
        let o = run_case(p, c, store_buf, verbose, map);
        rows.push((c.name, o));
    }
    p.print("== summary");
    for (name, o) in &rows {
        let r = match (&o.text, o.template) {
            (Some(t), true) => format!("{} (T)", t),
            (Some(t), false) => t.clone(),
            (None, _) => String::from("no decode"),
        };
        p.print(&format!("   {:<11} {:>7} ms  {}", name, o.ms, r));
    }
}

/// Size of the spill store in f32 (the firmware's static buffer; the PC check uses the same).
pub const STORE_F32: usize = 229_376 / 4;

/// What the receiver decodes each period with (the radio app's Q65 settings).
pub struct RxConfig {
    pub period_s: u32,
    /// 0..=4 = A..E
    pub submode: u8,
    pub fmin: f32,
    pub fmax: f32,
    /// Codewords of the `expect=` messages (tone-rank match when the blind decode fails).
    pub expect: Vec<[i32; 63]>,
}

/// The outcome of one receiver decode.
pub struct RxResult {
    pub decoded: Option<q65beacon::Decoded>,
    /// The decode came from the tone-rank match, not the blind decode.
    pub template: bool,
    pub ms: u32,
}

/// Polls the platform while the decoder runs; keeps no log.
struct QuietLog<'p, P: Platform> {
    p: &'p mut P,
    last_idle: u64,
}
impl<P: Platform> DebugLog for QuietLog<'_, P> {
    fn line(&mut self, _s: &str) {}
    fn aborted(&mut self) -> bool {
        let now = self.p.now_us();
        if now - self.last_idle >= 2000 {
            self.last_idle = now;
            self.p.idle();
        }
        self.p.stop()
    }
}

/// Decode one period: `src` is 8 kHz audio starting at the period boundary; `store` the spill store.
pub fn decode_rx<P: Platform, S: SampleSource, T: SpectraStore>(p: &mut P, src: &S, store: &mut T, cfg: &RxConfig) -> RxResult {
    let params = Params {
        period_s: cfg.period_s,
        submode: cfg.submode,
        nominal_start_sample: 0,
        sample_rate: 8000,
        freq_min_hz: cfg.fmin,
        freq_max_hz: cfg.fmax,
        ..Params::default()
    };
    let t0 = p.now_us();
    let decoded = {
        let mut log = QuietLog { p: &mut *p, last_idle: t0 };
        q65beacon::decode(src, store, &mut log, &params, Mode::BlindThenRank(&cfg.expect))
    };
    let ms = ((p.now_us() - t0) / 1000) as u32;
    RxResult { template: decoded.as_ref().is_some_and(|d| d.llh > 0.0), decoded, ms }
}

/// The text of a message's 77 bits (for checking `pack_msg`).
pub fn unpack_msg(bits: &[u8; 77]) -> Option<String> {
    mc::msg::wsjt77::unpack77(bits)
}
