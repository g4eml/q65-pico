// SPDX-License-Identifier: GPL-3.0-or-later
//! Q65 decode benchmark shared by the Pico 2 firmware and the PC check.
//!
//! Each case is a stored 8 kHz s16 capture (in flash on the Pico) decoded by the unmodified
//! `q65beacon` decoder with the radio app's settings: `BlindThenRank`, i.e. a blind decode first and,
//! when that fails, the tone-rank match against the `expect=` message.  The decoder's SD-card spill
//! store is a RAM buffer here.  Every log line the decoder writes is printed with the milliseconds
//! since the decode started, as the radio's `Q65DBG.TXT` does.
#![no_std]
extern crate alloc;

use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;
use core::fmt::Write;
use q65beacon::mfsk_core as mc;
use q65beacon::{DebugLog, Mode, Params, SampleSource, SpectraStore};

/// What the benchmark needs from the board (or the PC).
pub trait Platform {
    /// Microseconds from any fixed point.
    fn now_us(&mut self) -> u64;
    /// Print one line (the platform adds the line end).
    fn print(&mut self, s: &str);
    /// Called often during a decode (rate-limited to about every 2 ms): keep USB alive etc.
    fn idle(&mut self) {}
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
pub struct PcmI16 {
    bytes: &'static [u8],
}
impl SampleSource for PcmI16 {
    fn len(&self) -> usize {
        self.bytes.len() / 2
    }
    fn read_block(&self, start: usize, out: &mut [f32]) -> usize {
        let len = self.len();
        let n = if start >= len { 0 } else { out.len().min(len - start) };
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

/// Prints each decoder log line as `+<ms> <line>` and polls the platform while the decoder runs.
struct TimedLog<'p, P: Platform> {
    p: &'p mut P,
    t0: u64,
    last_idle: u64,
    verbose: bool,
}
impl<P: Platform> DebugLog for TimedLog<'_, P> {
    fn line(&mut self, s: &str) {
        if self.verbose {
            let us = self.p.now_us() - self.t0;
            let mut l = String::new();
            let _ = write!(l, "  +{}.{} {}", us / 1000, (us / 100) % 10, s);
            self.p.print(&l);
        }
    }
    fn aborted(&mut self) -> bool {
        let now = self.p.now_us();
        if now - self.last_idle >= 2000 {
            self.last_idle = now;
            self.p.idle();
        }
        false
    }
}

/// The 63-symbol codeword of a message, as the radio app builds it for an `expect=` line.
pub fn codeword(msg: &str) -> Option<[i32; 63]> {
    let w: Vec<&str> = msg.split_whitespace().collect();
    if w.len() < 2 {
        return None;
    }
    let bits = mc::msg::wsjt77::pack77(w[0], w[1], w.get(2).copied().unwrap_or(""))?;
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
    let src = PcmI16 { bytes: map(c.pcm) };
    let mut store = RamStore::new(store_buf);
    p.print(&format!("== {}: {} (expect={})", c.name, c.what, c.expect));
    let t0 = p.now_us();
    let res = {
        let mut log = TimedLog { p: &mut *p, t0, last_idle: t0, verbose };
        q65beacon::decode(&src, &mut store, &mut log, &params, Mode::BlindThenRank(tpls))
    };
    let ms = ((p.now_us() - t0) / 1000) as u32;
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
