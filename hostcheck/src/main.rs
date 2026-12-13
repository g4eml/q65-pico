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
    let args: Vec<String> = std::env::args().collect();
    match args.get(1).map(String::as_str) {
        Some("dsp") => dsp_test(),
        Some("decode") => decode_files(&args[2..]),
        _ => bench(args.iter().any(|a| a == "-v")),
    }
}

/// The benchmark cases, as on the Pico.
fn bench(verbose: bool) {
    // the same size as the firmware's store
    let mut store = vec![0f32; q65bench::STORE_F32];
    let mut p = Pc(Instant::now());
    for c in q65bench::CASES {
        let base = CUR.load(Ordering::Relaxed);
        PEAK.store(base, Ordering::Relaxed);
        q65bench::run_case(&mut p, c, &mut store, verbose, |b| b);
        println!("   heap peak: {} B", PEAK.load(Ordering::Relaxed) - base);
    }
}

fn leak_str(s: String) -> &'static str {
    Box::leak(s.into_boxed_str())
}

/// Decode an 8 kHz s16 capture (little-endian bytes) as the radio app would.
fn decode_pcm(name: String, pcm: Vec<u8>, period_s: u32, submode: u8, expect: &str, verbose: bool) -> Option<String> {
    let c = q65bench::Case {
        name: leak_str(name),
        what: "",
        pcm: Box::leak(pcm.into_boxed_slice()),
        period_s,
        submode,
        fmin: 600.0,
        fmax: 1800.0,
        expect: leak_str(expect.to_string()),
        radio_ms: None,
    };
    let mut store = vec![0f32; q65bench::STORE_F32];
    let mut p = Pc(Instant::now());
    q65bench::run_case(&mut p, &c, &mut store, verbose, |b| b).text
}

/// `hostcheck decode [--period 15|30|60] [--sub A..E] [--expect "MSG"] [-v] file.wav...`
/// (8 kHz mono 16-bit WAV files, as q65capture.ps1 writes them).
fn decode_files(args: &[String]) {
    let mut period = 30u32;
    let mut sub = 1u8;
    let mut expect = String::from("CQ GB3MHZ JO02");
    let mut verbose = false;
    let mut files = Vec::new();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--period" => { i += 1; period = args[i].parse().expect("--period 15|30|60"); }
            "--sub" => { i += 1; sub = args[i].as_bytes()[0].to_ascii_uppercase() - b'A'; }
            "--expect" => { i += 1; expect = args[i].clone(); }
            "-v" => verbose = true,
            f => files.push(f.to_string()),
        }
        i += 1;
    }
    let mut decoded = 0;
    for f in &files {
        let pcm = read_wav_8k(f);
        let secs = pcm.len() as f32 / 16000.0;
        let r = decode_pcm(f.clone(), pcm, period, sub, &expect, verbose);
        if r.is_some() {
            decoded += 1;
        }
        println!("   ({:.1} s of audio)", secs);
    }
    println!("== {} of {} decoded", decoded, files.len());
}

/// The sample bytes of an 8 kHz mono 16-bit PCM WAV.
fn read_wav_8k(path: &str) -> Vec<u8> {
    let d = std::fs::read(path).unwrap_or_else(|e| panic!("{path}: {e}"));
    assert!(&d[0..4] == b"RIFF" && &d[8..12] == b"WAVE", "{path}: not a WAV file");
    let mut pos = 12;
    let mut fmt_ok = false;
    while pos + 8 <= d.len() {
        let id = &d[pos..pos + 4];
        let sz = u32::from_le_bytes(d[pos + 4..pos + 8].try_into().unwrap()) as usize;
        let body = &d[pos + 8..(pos + 8 + sz).min(d.len())];
        if id == b"fmt " {
            let tag = u16::from_le_bytes([body[0], body[1]]);
            let ch = u16::from_le_bytes([body[2], body[3]]);
            let rate = u32::from_le_bytes(body[4..8].try_into().unwrap());
            let bits = u16::from_le_bytes([body[14], body[15]]);
            assert!(tag == 1 && ch == 1 && rate == 8000 && bits == 16, "{path}: need 8 kHz mono 16-bit PCM");
            fmt_ok = true;
        } else if id == b"data" {
            assert!(fmt_ok, "{path}: data before fmt");
            return body.to_vec();
        }
        pos += 8 + sz + (sz & 1);
    }
    panic!("{path}: no data chunk");
}

/// Run 96 kHz ADC counts through the capture path; returns 8 kHz s16 little-endian bytes.
fn capture_path(raw: &[u16]) -> Vec<u8> {
    let mut d = q65bench::dsp::Decimator::new();
    let mut out = Vec::with_capacity(raw.len() / 6);
    for &r in raw {
        if let Some(y) = d.push(r) {
            out.extend_from_slice(&q65bench::dsp::to_s16(y).to_le_bytes());
        }
    }
    out
}

fn quantize(x: f64) -> u16 {
    (x + 2048.0).round().clamp(0.0, 4095.0) as u16
}

/// Output/input amplitude of a sine through the capture path, dB.
fn tone_gain_db(f: f64) -> f64 {
    let amp = 1000.0;
    let n = 96_000 * 2;
    let mut seed = 1u32;
    let raw: Vec<u16> = (0..n)
        .map(|i| {
            // 1 LSB of triangular dither so quantization does not hide deep stopband levels
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            let a = (seed >> 8) as f64 / 16777216.0;
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            let b = (seed >> 8) as f64 / 16777216.0;
            quantize(amp * (2.0 * std::f64::consts::PI * f * i as f64 / 96_000.0).sin() + a - b)
        })
        .collect();
    let out = capture_path(&raw);
    let s: Vec<f64> = out.chunks(2).skip(8000).map(|b| i16::from_le_bytes([b[0], b[1]]) as f64 / 16.0).collect();
    // amplitude at f's alias in the 8 kHz output, by correlation over 1 s
    let mut fa = f % 8000.0;
    if fa > 4000.0 {
        fa = 8000.0 - fa;
    }
    let (mut re, mut im) = (0.0, 0.0);
    for (k, &v) in s.iter().enumerate() {
        let ph = 2.0 * std::f64::consts::PI * fa * k as f64 / 8000.0;
        re += v * ph.cos();
        im += v * ph.sin();
    }
    let a = 2.0 * (re * re + im * im).sqrt() / s.len() as f64;
    20.0 * (a / amp).max(1e-9).log10()
}

fn dsp_test() {
    println!("== tone response of the capture path (1000-count sine at 96 kHz, 1 LSB dither)");
    let mut ok = true;
    for &(f, lo, hi) in &[
        (50.0, -0.1, 0.1),
        (1000.0, -0.1, 0.1),
        (2900.0, -0.1, 0.1),
        (3200.0, -0.1, 0.1),
        (4800.0, -200.0, -70.0),
        (6000.0, -200.0, -70.0),
        (20800.0, -200.0, -70.0),
        (23000.0, -200.0, -70.0),
        (47000.0, -200.0, -70.0),
    ] {
        let g = tone_gain_db(f);
        let pass = g >= lo && g <= hi;
        ok &= pass;
        println!("   {:>6} Hz: {:>7.2} dB {}", f, g, if pass { "ok" } else { "FAIL" });
    }

    println!("== level meter (1 s of a 1000-count 1 kHz sine plus a 100-count 50 Hz sine)");
    let mut d = q65bench::dsp::Decimator::new();
    let mut lv = q65bench::dsp::Level::new();
    let mut rep = None;
    for i in 0..96_000 * 3 {
        let t = i as f64 / 96_000.0;
        let x = 1000.0 * (2.0 * std::f64::consts::PI * 1000.0 * t).sin() + 100.0 * (2.0 * std::f64::consts::PI * 50.0 * t).sin() + 300.0;
        let r = quantize(x);
        lv.raw(r);
        if let Some(y) = d.push(r) {
            lv.out(y);
            if lv.count() == 8000 {
                rep = Some(lv.report(d.dc));
            }
        }
    }
    let r = rep.unwrap();
    let want_rms = 20.0 * ((1000.0f64.powi(2) + 100.0f64.powi(2)).sqrt() / 2048.0).log10();
    println!(
        "   dc {:.3} V (want {:.3}), rms {:.1} mV {:.2} dBFS (want {:.2}), peak {:.2} dBFS, raw {}..{}, clips {}",
        r.dc_volts, (2048.0 + 300.0) / 4096.0 * 3.3, r.rms_mv, r.rms_dbfs, want_rms, r.peak_dbfs, r.raw_min, r.raw_max, r.raw_clips
    );
    println!(
        "   hum 50/100/150 Hz: {:.1} / {:.1} / {:.1} dBFS (want {:.1} / low / low)",
        r.hum_dbfs[0], r.hum_dbfs[1], r.hum_dbfs[2], 20.0 * (100.0f64 / 2048.0).log10()
    );
    ok &= (r.rms_dbfs as f64 - want_rms).abs() < 0.2 && (r.hum_dbfs[0] as f64 + 26.2).abs() < 0.5;

    println!("== end to end: stored captures -> 96 kHz 12-bit ADC samples -> capture path -> decoder");
    for c in q65bench::CASES.iter().filter(|c| c.name == "gb3mhz_30b" || c.name == "sim_60d") {
        let x: Vec<f64> = c.pcm.chunks(2).map(|b| i16::from_le_bytes([b[0], b[1]]) as f64 / 16.0).collect();
        // linear interpolation x12 (its images are removed by the capture path's filters)
        let mut seed = 7u32;
        let mut raw = Vec::with_capacity(x.len() * 12);
        for k in 0..x.len() {
            let a = x[k];
            let b = if k + 1 < x.len() { x[k + 1] } else { a };
            for j in 0..12 {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                let dither = (seed >> 8) as f64 / 16777216.0 - 0.5;
                raw.push(quantize(a + (b - a) * j as f64 / 12.0 + dither));
            }
        }
        let pcm = capture_path(&raw);
        let got = decode_pcm(format!("{} via ADC path", c.name), pcm, c.period_s, c.submode, c.expect, false);
        let want = q65bench::run_case(&mut Pc(Instant::now()), c, &mut vec![0f32; q65bench::STORE_F32], false, |b| b).text;
        let pass = got.is_some() && got == want;
        ok &= pass;
        println!("   {}: {:?} (direct: {:?}) {}", c.name, got, want, if pass { "ok" } else { "FAIL" });
    }
    println!("== {}", if ok { "all ok" } else { "FAILURES" });
}
