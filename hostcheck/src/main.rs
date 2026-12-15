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
        Some("clock") => clock_test(),
        Some("decode") => decode_files(&args[2..]),
        Some("rx") => rx_files(&args[2..]),
        Some("gps") => gps_test(),
        Some("cw") => cw_files(&args[2..]),
        Some("msg") => msg_test(&args[2..]),
        Some("jt") => jt_files(&args[2..]),
        Some("modes") => modes_test(),
        _ => bench(args.iter().any(|a| a == "-v")),
    }
}

/// Which messages can be AP messages: each is packed and unpacked again.  With no arguments, a
/// fixed list with the expected outcome of each.
fn msg_test(msgs: &[String]) {
    let show = |m: &str| match q65bench::pack_msg(m) {
        Some(bits) => {
            let back = q65bench::unpack_msg(&bits).unwrap_or_else(|| String::from("?"));
            println!("ok      {:<28} -> {}", m, back);
            true
        }
        None => {
            println!("CANNOT  {}", m);
            false
        }
    };
    if !msgs.is_empty() {
        for m in msgs {
            show(m);
        }
        return;
    }
    let cases: &[(&str, bool)] = &[
        ("CQ GB3MHZ JO02", true),
        ("CQ G4ABC", true),
        ("G4ABC GB3MHZ -12", true),
        ("GB3MHZ G4ABC R-08", true),
        ("G4ABC GB3MHZ RR73", true),
        ("G4ABC GB3MHZ 73", true),
        ("QRZ G4ABC", true),
        ("DE G4ABC IO91", true),
        ("CQ DX G4ABC IO91", true),
        ("CQ POTA G4ABC", true),
        ("CQ 123 G4ABC IO91", true),
        ("CQ DX G4ABC", true),
        ("G4ABC GB3MHZ -12 HELLO", false),
        ("CQ DX G4ABC IO91 X", false),
        ("CQ G4ABC IO91 RR73", false),
        ("CQ", false),
        ("G4ABC/P GB3MHZ", false),
        ("CQ G4ABC JO02AB", false),
        ("CQ DXXXX G4ABC", false),
        ("CQ 1234 G4ABC", false),
        ("TNX 73 GL", false),
    ];
    let mut bad = 0;
    for &(m, want) in cases {
        if show(m) != want {
            println!("   ^^ expected {}", if want { "ok" } else { "CANNOT" });
            bad += 1;
        }
    }
    println!("{}", if bad == 0 { "all ok" } else { "FAILED" });
    if bad > 0 {
        std::process::exit(1);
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

/// The receiver firmware's decode call (`q65bench::decode_rx`) on WAV files, with its heap peak.
fn rx_files(args: &[String]) {
    let mut cfg = q65bench::RxConfig { period_s: 30, submode: 1, fmin: 600.0, fmax: 1800.0, expect: Vec::new() };
    let mut files = Vec::new();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--period" => { i += 1; cfg.period_s = args[i].parse().expect("--period 15|30|60"); }
            "--sub" => { i += 1; cfg.submode = args[i].as_bytes()[0].to_ascii_uppercase() - b'A'; }
            "--fmin" => { i += 1; cfg.fmin = args[i].parse().unwrap(); }
            "--fmax" => { i += 1; cfg.fmax = args[i].parse().unwrap(); }
            "--expect" => { i += 1; cfg.expect.push(q65bench::codeword(&args[i]).expect("bad --expect message")); }
            f => files.push(f.to_string()),
        }
        i += 1;
    }
    let mut store = vec![0f32; q65bench::STORE_F32];
    let mut p = Pc(Instant::now());
    let mut decoded = 0;
    for f in &files {
        let pcm: &'static [u8] = Box::leak(read_wav_8k(f).into_boxed_slice());
        let base = CUR.load(Ordering::Relaxed);
        PEAK.store(base, Ordering::Relaxed);
        let src = q65bench::PcmI16::new(pcm);
        let mut st = q65bench::RamStore::new(&mut store);
        let r = q65bench::decode_rx(&mut p, &src, &mut st, &cfg);
        let (store_bytes, store_dropped) = (st.peak * 4, st.dropped);
        let name = f.rsplit('/').next().unwrap_or(f);
        match &r.decoded {
            Some(d) => {
                decoded += 1;
                println!("{name}: {} {:.0} Hz dt {:.2} snr {:.1}{}  heap {} B, store {} B{}", d.text, d.freq_hz, d.dt_s, d.snr_db,
                    if r.template { " (T)" } else { "" }, PEAK.load(Ordering::Relaxed) - base, store_bytes,
                    if store_dropped > 0 { " DROPPED" } else { "" });
            }
            None => println!("{name}: no decode  heap {} B, store {} B{}", PEAK.load(Ordering::Relaxed) - base, store_bytes,
                if store_dropped > 0 { " DROPPED" } else { "" }),
        }
    }
    println!("== {} of {} decoded", decoded, files.len());
}

/// The CW ID decoder on WAV files or raw 8 kHz s16 `.pcm` dumps; `--noise DB` adds white noise
/// this many dB below the capture's rms (repeatable: a fixed seed), to try weaker signals.
fn cw_files(args: &[String]) {
    let mut noise_db: Option<f32> = None;
    let mut from_s = 0f32;
    let mut files = Vec::new();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--noise" => { i += 1; noise_db = Some(args[i].parse().expect("--noise <dB>")); }
            // read from this many seconds in (a PI4 beacon's ID: --from 24.8, as the receiver does)
            "--from" => { i += 1; from_s = args[i].parse().expect("--from <s>"); }
            f => files.push(f.to_string()),
        }
        i += 1;
    }
    let mut decoded = 0;
    for f in &files {
        let mut pcm = if f.ends_with(".pcm") { std::fs::read(f).unwrap_or_else(|e| panic!("{f}: {e}")) } else { read_wav_8k(f) };
        let skip = ((from_s * 8000.0) as usize * 2).min(pcm.len());
        pcm.drain(..skip);
        if let Some(db) = noise_db {
            let n = pcm.len() / 2;
            let get = |b: &[u8], k: usize| i16::from_le_bytes([b[2 * k], b[2 * k + 1]]) as f32;
            let rms = ((0..n).map(|k| get(&pcm, k).powi(2)).sum::<f32>() / n as f32).sqrt();
            let sd = rms * 10f32.powf(-db / 20.0);
            let mut seed = 0x1234_5678u32;
            let mut unif = || { seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5; (seed as f32 + 0.5) / 4_294_967_296.0 };
            for k in 0..n {
                // Box-Muller
                let g = (-2.0 * unif().ln()).sqrt() * (2.0 * std::f32::consts::PI * unif()).cos();
                let v = (get(&pcm, k) + g * sd).round().clamp(-32768.0, 32767.0) as i16;
                pcm[2 * k..2 * k + 2].copy_from_slice(&v.to_le_bytes());
            }
        }
        let pcm: &'static [u8] = Box::leak(pcm.into_boxed_slice());
        let src = q65bench::PcmI16::new(pcm);
        let t = Instant::now();
        let r = q65bench::cw::read(&src);
        let ms = t.elapsed().as_secs_f32() * 1000.0;
        let name = f.rsplit('/').next().unwrap_or(f);
        match r {
            Some(r) => {
                let ok = q65bench::cw::accept(&r);
                decoded += ok as usize;
                println!("{name}: {} {}  mark {:.1} Hz{}  {:.1} wpm  snr {:.1} dB  ({} chars, {} unknown, fit {:.2}, presence {:.2})  [{:.0} ms]", if ok { "OK  " } else { "REJECTED" }, r.text, r.mark_hz,
                    r.space_hz.map_or(String::from("  on-off"), |s| format!("  space {:.1} Hz (shift {:+.0})", s, s - r.mark_hz)),
                    r.wpm, r.snr_db, r.chars, r.unknown, r.fit, r.presence, ms);
            }
            None => println!("{name}: no CW  [{:.0} ms]", ms),
        }
    }
    println!("== {} of {} decoded", decoded, files.len());
}

/// NMEA RMC parsing (GPS time).
fn gps_test() {
    use q65bench::gps::{checksum_ok, days_from_civil, parse_rmc, Rmc};
    let mut ok = true;
    let mut check = |what: &str, good: bool| {
        println!("   {} {}", if good { "ok  " } else { "FAIL" }, what);
        ok &= good;
    };
    // the classic example: 23 Mar 1994 12:35:19 UTC = 764426119
    let r = parse_rmc(b"$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A\r\n");
    check("GPRMC example", r == Some(Rmc { utc_s: 764_426_119, frac_ms: 0, valid: true }));
    // u-blox style, GN talker, fractional seconds, no fix
    let line = "GNRMC,182001.00,V,,,,,,,131226,,,N";
    let cs = line.bytes().fold(0u8, |a, c| a ^ c);
    let s = format!("${}*{:02X}", line, cs);
    let r = parse_rmc(s.as_bytes());
    check(&format!("{} -> {:?}", s, r), r == Some(Rmc { utc_s: 1_797_186_001, frac_ms: 0, valid: false }));
    let line = "GPRMC,235959.250,A,5130.0,N,00007.0,W,0.0,0.0,311226,,,A";
    let cs = line.bytes().fold(0u8, |a, c| a ^ c);
    let r = parse_rmc(format!("${}*{:02x}", line, cs).as_bytes());
    check("fraction .250, lower-case checksum", r.map(|r| (r.frac_ms, r.utc_s)) == Some((250, 1_798_761_599)));
    check("bad checksum refused", parse_rmc(b"$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6B").is_none());
    check("GGA ignored", parse_rmc(b"$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47").is_none());
    check("checksum_ok on GGA", checksum_ok(b"$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47"));
    check("no time refused", parse_rmc(b"$GPRMC,,V,,,,,,,,,,N*53").is_none());
    check("days_from_civil(2026,12,13)", days_from_civil(2026, 12, 13) * 86_400 == 1_797_120_000);
    println!("== {}", if ok { "all ok" } else { "FAILURES" });
}

/// `hostcheck jt --mode JT4G|JT65B|PI4 [--fmin Hz] [--fmax Hz] files...`: the receiver's JT4 /
/// JT65 / PI4 decode (`q65bench::modes::decode`) on 8 kHz WAV or raw s16 `.pcm` files that start
/// on the minute, with the heap it took.
fn jt_files(args: &[String]) {
    use q65bench::modes;
    let (mut fam, mut sub) = (modes::Family::Jt4, 6u8);
    let (mut fmin, mut fmax) = (600.0f32, 1800.0f32);
    let mut files = Vec::new();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--mode" => {
                i += 1;
                let m = modes::parse_mode(&args[i]).filter(|m| m.0 != modes::Family::Q65).expect("--mode JT4A..G, JT65A..C or PI4");
                (fam, sub) = (m.0, m.2);
            }
            "--fmin" => { i += 1; fmin = args[i].parse().unwrap(); }
            "--fmax" => { i += 1; fmax = args[i].parse().unwrap(); }
            f => files.push(f.to_string()),
        }
        i += 1;
    }
    let mut decoded = 0;
    for f in &files {
        let pcm = if f.ends_with(".pcm") { std::fs::read(f).unwrap_or_else(|e| panic!("{f}: {e}")) } else { read_wav_8k(f) };
        let src = q65bench::PcmI16::new(Box::leak(pcm.into_boxed_slice()));
        let mut p = Pc(Instant::now());
        PEAK.store(CUR.load(Ordering::Relaxed), Ordering::Relaxed);
        let base = CUR.load(Ordering::Relaxed);
        let r = modes::decode(&mut p, &src, fam, sub, fmin, fmax);
        let heap = PEAK.load(Ordering::Relaxed) - base;
        let name = f.rsplit('/').next().unwrap_or(f);
        if r.decodes.is_empty() {
            println!("{name}: {} no decode  [{} ms, heap {:.1} KB]", modes::mode_name(fam, 60, sub), r.ms, heap as f32 / 1000.0);
        }
        for d in &r.decodes {
            println!("{name}: {} {}  {:.1} Hz  dt {:+.2} s  snr {:.1} dB  q {}  [{} ms, heap {:.1} KB]", modes::mode_name(fam, 60, sub), d.text, d.freq_hz, d.dt_s, d.snr_db, d.quality, r.ms, heap as f32 / 1000.0);
        }
        decoded += !r.decodes.is_empty() as usize;
    }
    println!("== {} of {} decoded", decoded, files.len());
}

/// Self-test of the JT4 / JT65 / PI4 receive path: test signals made with the decoders' own
/// encoders, in Gaussian noise at a given S/N in 2500 Hz, quantised to s16 as the capture is, and
/// decoded by `q65bench::modes::decode` with the receiver's work area; plus noise alone and other
/// modes' signals, which must give nothing.  Prints the heap each decode took.
fn modes_test() {
    use q65bench::modes::{self, Family};
    let mut ok = true;
    let mut check = |what: String, good: bool| {
        println!("   {} {}", if good { "ok  " } else { "FAIL" }, what);
        ok &= good;
    };
    // mode names
    for (s, want) in [("30b", Some((Family::Q65, 30, 1))), ("Q65-60E", Some((Family::Q65, 60, 4))), ("jt4g", Some((Family::Jt4, 60, 6))),
        ("JT65C", Some((Family::Jt65, 60, 2))), ("PI4", Some((Family::Pi4, 60, 0))), ("JT4H", None), ("JT65D", None), ("45A", None), ("Q65-30F", None)] {
        check(format!("mode {s:?} -> {:?}", modes::parse_mode(s)), modes::parse_mode(s) == want);
    }
    let mut seed = 0x9E37_79B9_7F4A_7C15u64;
    let mut capture = |sig: Option<Vec<f32>>, snr: f64| -> &'static [u8] {
        let n = 58 * 8000;
        let amp = 0.3f64;
        let sd = (amp * amp / 2.0 / 10f64.powf(snr / 10.0) * 4000.0 / 2500.0).sqrt();
        let mut b = Vec::with_capacity(2 * n);
        for k in 0..n {
            seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17;
            let u1 = ((seed >> 11) as f64 + 0.5) / 9007199254740992.0;
            seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17;
            let u2 = ((seed >> 11) as f64 + 0.5) / 9007199254740992.0;
            let g = (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos();
            let v = sig.as_ref().map_or(0.0, |s| s[k] as f64) + sd * g;
            b.extend_from_slice(&((v * 32768.0).round().clamp(-32768.0, 32767.0) as i16).to_le_bytes());
        }
        Box::leak(b.into_boxed_slice())
    };
    let run = |fam: Family, sub: u8, pcm: &'static [u8]| -> (Vec<modes::Decode>, u32, usize) {
        let src = q65bench::PcmI16::new(pcm);
        let mut p = Pc(Instant::now());
        let base = CUR.load(Ordering::Relaxed);
        PEAK.store(base, Ordering::Relaxed);
        let r = modes::decode(&mut p, &src, fam, sub, 600.0, 1800.0);
        (r.decodes, r.ms, PEAK.load(Ordering::Relaxed) - base)
    };
    // (mode, message, tone 0 Hz, dt s, S/N dB)
    let cases: &[(&str, &str, f64, f64, f64)] = &[
        ("JT4A", "CQ G4EML IO91", 1000.0, 0.2, -15.0),
        ("JT4A", "G4EML OZ7IGY -15", 1500.0, -0.4, -21.0),
        ("JT4D", "OZ7IGY JO55", 820.0, 1.5, -18.0),
        ("JT4F", "GB3MHZ G4EML R-12", 700.0, 0.0, -20.0),
        ("JT4G", "CQ GB3MHZ JO02", 1100.0, 2.5, -12.0),
        ("JT4G", "GB3MHZ JO02", 900.0, 0.3, -22.0),
        ("JT65A", "CQ G4EML IO91", 1200.0, 0.0, -14.0),
        ("JT65A", "G4EML PA0JEM -21", 650.0, 0.6, -22.0),
        ("JT65B", "PA0JEM G4EML R-19", 1400.0, -0.5, -20.0),
        ("JT65C", "G4EML PA0JEM 73", 900.0, 3.0, -21.0),
        ("JT65C", "CQ DX G4EML", 1000.0, 0.1, -16.0),
        ("PI4", "OZ7IGY", 682.8125, 0.0, -12.0),
        ("PI4", "GB3MHZ", 1000.0, 0.4, -19.0),
        ("PI4", "OZ2M/P", 700.0, -0.3, -17.0),
    ];
    for &(m, msg, f0, dt, snr) in cases {
        let (fam, _, sub) = modes::parse_mode(m).unwrap();
        let sig = modes::synth(fam, sub, msg, f0, dt, 0.3, 58.0).unwrap_or_else(|| panic!("{msg}: cannot be sent in {m}"));
        let (d, ms, heap) = run(fam, sub, capture(Some(sig), snr));
        let got = d.first();
        let good = d.len() == 1 && got.is_some_and(|g| g.text == msg && (g.dt_s as f64 - dt).abs() < 0.1 && (g.freq_hz as f64 - f0).abs() < 2.0);
        check(format!("{m:<6} {snr:>4} dB  {msg:<20} -> {}  [{ms} ms, heap {:.1} KB]",
            got.map_or(String::from("no decode"), |g| format!("{}  {:.1} Hz  dt {:+.2}  snr {:.1}", g.text, g.freq_hz, g.dt_s, g.snr_db)), heap as f32 / 1000.0), good);
    }
    // nothing from noise, or from other modes' signals
    let others: &[(&str, Option<(&str, &str, f64)>)] = &[
        ("JT4A", None), ("JT4G", None), ("JT65A", None), ("JT65C", None), ("PI4", None),
        ("JT65A", Some(("PI4", "OZ7IGY", 682.8125))), ("JT65B", Some(("JT4G", "CQ GB3MHZ JO02", 900.0))),
        ("PI4", Some(("JT65A", "CQ G4EML IO91", 1000.0))), ("JT4G", Some(("JT65B", "CQ G4EML IO91", 1000.0))),
    ];
    for &(m, sig) in others {
        let (fam, _, sub) = modes::parse_mode(m).unwrap();
        let s = sig.map(|(sm, msg, f0)| {
            let (sf, _, ss) = modes::parse_mode(sm).unwrap();
            modes::synth(sf, ss, msg, f0, 0.0, 0.3, 58.0).unwrap()
        });
        let (d, ms, heap) = run(fam, sub, capture(s, -10.0));
        check(format!("{m:<6} on {:<22} -> {}  [{ms} ms, heap {:.1} KB]", sig.map_or(String::from("noise"), |s| format!("{} at -10 dB", s.0)),
            d.first().map_or(String::from("nothing"), |g| g.text.clone()), heap as f32 / 1000.0), d.is_empty());
    }
    println!("== {}", if ok { "all ok" } else { "FAILURES" });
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

/// The local clock: a timer 37 ppm fast, synced at 0 s, 90 s and 600 s from a true clock.
fn clock_test() {
    use q65bench::clock::{hms, next_boundary, Clock};
    let mut ok = true;
    let t0_utc: i64 = 1_797_000_000_000_000; // some UTC, us
    let timer_at = |true_us: i64| -> u64 { 5_000_000 + (true_us as f64 * (1.0 + 37e-6)) as u64 };
    let mut c = Clock::new();
    println!("== clock: timer 37 ppm fast");
    ok &= c.utc_us(123).is_none();
    let r = c.sync(t0_utc, timer_at(0));
    println!("   sync at 0 s: error {:?} us, ppm {:.1}", r.error_us, r.ppm);
    for &(t, label) in &[(90_000_000i64, "90 s"), (600_000_000, "600 s")] {
        let before = c.utc_us(timer_at(t)).unwrap() - (t0_utc + t);
        let r = c.sync(t0_utc + t, timer_at(t));
        println!("   at {label}: clock off by {:+.3} ms before the sync (report {:?} us); now {:.2} ppm (measured: {})",
            before as f64 / 1000.0, r.error_us, r.ppm, r.rate_updated);
        ok &= r.error_us == Some(before);
    }
    ok &= (c.ppm() + 37.0).abs() < 0.5 || (c.ppm() - 37.0).abs() < 0.5;
    // after the rate is measured, an hour with no sync should stay within a few ms
    let t = 600_000_000 + 3_600_000_000i64;
    let err = c.utc_us(timer_at(t)).unwrap() - (t0_utc + t);
    println!("   one hour after the last sync: off by {:+.3} ms", err as f64 / 1000.0);
    ok &= err.abs() < 5_000;
    // and the inverse: the timer reading for a UTC time
    let back = c.timer_at(c.utc_us(timer_at(t)).unwrap()).unwrap() as i64 - timer_at(t) as i64;
    println!("   timer_at(utc_us(timer)) - timer: {back} us");
    ok &= back.abs() <= 2;
    // period boundaries
    for &(u, p, want) in &[(29_999_999i64, 30u32, 30_000_000i64), (30_000_000, 30, 60_000_000), (59_000_000, 15, 60_000_000), (-1, 60, 0)] {
        let b = next_boundary(u, p);
        ok &= b == want;
        println!("   next {}s boundary after {} us: {} us {}", p, u, b, if b == want { "ok" } else { "FAIL" });
    }
    // a hand setting keeps the rate, and the next sync does not measure one across it
    let ppm = c.ppm();
    c.set(t0_utc + 5_000_000_000, timer_at(4_000_000_000));
    let r = c.sync(t0_utc + 4_100_000_000, timer_at(4_100_000_000));
    println!("   set by hand, synced 100 s later: {:.2} ppm (measured: {})", r.ppm, r.rate_updated);
    ok &= !r.rate_updated && r.ppm == ppm;
    let r = c.sync(t0_utc + 4_200_000_000, timer_at(4_200_000_000));
    println!("   and 100 s after that: {:.2} ppm (measured: {})", r.ppm, r.rate_updated);
    ok &= r.rate_updated && (r.ppm.abs() - 37.0).abs() < 0.5;
    let mut s = String::new();
    hms(t0_utc + 3_723_456_000, &mut s).unwrap();
    println!("   hms: {s}");
    println!("== {}", if ok { "all ok" } else { "FAILURES" });
}
