// SPDX-License-Identifier: GPL-3.0-or-later
//! Beacon CW ID: Morse sent by frequency shift (the carrier moves for key up, as most beacons do) or
//! by on-off keying, decoded from one captured period.  Nothing is set up per beacon: the tones,
//! shift, polarity and speed are all measured from the capture.
//!
//! 1. Average power spectrum (1024-point FFTs, 7.8 Hz bins, 200-3500 Hz): the strongest peak, and
//!    the strongest other peak within 1 kHz of it if it stands 10 dB clear of the noise (else the
//!    keying is taken as on-off).
//! 2. Every 10 ms, the level of each tone over 20 ms (Hann window).
//! 3. Key down / up: which tone is stronger (FSK), or above a threshold between the quiet and loud
//!    levels (on-off); a 3-frame majority vote removes single-frame glitches.
//! 4. The unit (dot) length from a two-cluster split of the mark lengths; marks and gaps are
//!    classed by it, and the Morse table gives the text.  For FSK both polarities are tried and
//!    the one that reads better is kept.

use crate::SampleSource;
use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;

const FS: f32 = 8000.0;
const NFFT: usize = 1024;
/// Envelope frame step and window, samples (10 ms, 20 ms).
const HOP: usize = 80;
const WIN: usize = 160;
const F_LO: f32 = 200.0;
const F_HI: f32 = 3500.0;
/// The space tone must be this far (Hz) from the mark at least, and within MAX_SHIFT.
const MIN_SHIFT: f32 = 30.0;
const MAX_SHIFT: f32 = 1000.0;
/// Acceptance (see [`accept`]), from the test captures: real CW fit 0.03 (0.24 with noise at SNR
/// -9.5 dB) / presence 1.0; Q65 periods read as FSK 0.45-0.62 / 0.63, read as on-off (the sync
/// tone) 0.20-0.44 / 42-46 dB but mostly E and T; a steady carrier 0.33 / 0.1 dB.
const MAX_FIT: f32 = 0.25;
const MIN_PRESENCE: f32 = 0.8;
const MIN_CONTRAST_DB: f32 = 6.0;
/// FSK: a tone counts as there above this share of its key-on level (-7 dB).
const FSK_ON: f32 = 0.2;

#[derive(Clone, Debug)]
pub struct CwResult {
    pub text: String,
    /// The key-down tone, Hz.
    pub mark_hz: f32,
    /// The key-up tone (FSK), Hz; None for on-off keying.
    pub space_hz: Option<f32>,
    pub wpm: f32,
    /// Key-down tone power over the noise in 2500 Hz, dB (as WSJT-X counts SNR).
    pub snr_db: f32,
    /// Characters read, and how many of them were not in the Morse table.
    pub chars: usize,
    pub unknown: usize,
    /// How well the mark and gap lengths fit 1 / 3 (/ 7) units: mean relative error, 0 = perfect.
    pub fit: f32,
    /// FSK: the share of frames in which one of the two tones is present (a keyed carrier is there
    /// all the time; a Q65 signal only now and then).  On-off: the key-down / key-up level ratio, dB.
    pub presence: f32,
}

/// Whether a reading is Morse rather than noise or another mode read as Morse.
pub fn accept(r: &CwResult) -> bool {
    let keyed = match r.space_hz {
        Some(_) => r.presence >= MIN_PRESENCE,
        None => r.presence >= MIN_CONTRAST_DB,
    };
    // random keying reads as mostly E and T (one element each); an ID has few of them
    let letters: Vec<char> = r.text.chars().filter(|c| *c != ' ').collect();
    let et = letters.iter().filter(|&&c| c == 'E' || c == 'T').count();
    let mut distinct = letters.clone();
    distinct.sort_unstable();
    distinct.dedup();
    keyed && r.fit <= MAX_FIT && r.chars >= 3 && r.unknown * 4 <= r.chars && et * 2 < letters.len() && distinct.len() >= 3
}

/// The best reading of `src` (8 kHz) as Morse, good or not (see [`accept`]); None if there is no
/// tone or no keying at all.
pub fn read<S: SampleSource>(src: &S) -> Option<CwResult> {
    let (spec, df) = spectrum(src);
    let lo = (F_LO / df) as usize;
    let hi = ((F_HI / df) as usize).min(spec.len() - 2);
    let mut band: Vec<f32> = spec[lo..=hi].to_vec();
    band.sort_unstable_by(|a, b| a.partial_cmp(b).unwrap());
    let floor = band[band.len() / 2].max(1e-20);

    let p1 = (lo..=hi).max_by(|&a, &b| spec[a].partial_cmp(&spec[b]).unwrap())?;
    if spec[p1] < floor * 10.0 {
        return None; // nothing 10 dB above the noise
    }
    let f1 = peak_hz(&spec, p1, df);
    let excl = libm::ceilf(MIN_SHIFT / df) as usize;
    let reach = (MAX_SHIFT / df) as usize;
    let p2 = (p1.saturating_sub(reach).max(lo)..=(p1 + reach).min(hi))
        .filter(|&i| i.abs_diff(p1) > excl)
        .max_by(|&a, &b| spec[a].partial_cmp(&spec[b]).unwrap())
        .filter(|&i| spec[i] > floor * 3.16);
    let f2 = p2.map(|i| peak_hz(&spec, i, df));

    let e1 = envelope(src, f1);
    let e2 = f2.map(|f| envelope(src, f));
    let snr_db = 10.0 * libm::log10f(spec[p1] / floor) - 10.0 * libm::log10f(2500.0 / df);
    let mut best: Option<CwResult> = None;
    // each tone's level scaled to its own key-on level, so a weaker second tone counts the same
    let n1 = scaled(&e1);
    let n2 = e2.as_ref().map(|e| scaled(e));
    let presence = match &e2 {
        Some(e2) => {
            let mut m: Vec<f32> = e1.iter().zip(e2).map(|(a, b)| a.max(*b)).collect();
            let present = m.clone();
            m.sort_unstable_by(|a, b| a.partial_cmp(b).unwrap());
            let top = m[m.len() * 9 / 10];
            present.iter().filter(|&&v| v > top * 0.1).count() as f32 / present.len() as f32
        }
        None => 0.0,
    };
    let contrast = {
        let (lo, hi) = two_levels(&e1);
        10.0 * libm::log10f(hi / lo)
    };
    // smoothing over 1, 3 or 5 frames (10 to 50 ms): more helps weak, slow signals
    for w in [1usize, 3, 5] {
        let a = smooth(&n1, w);
        let mut tries: Vec<(Vec<bool>, f32, Option<f32>, f32)> = Vec::new();
        if let (Some(n2), Some(f2)) = (&n2, f2) {
            let b = smooth(n2, w);
            // a tone stronger than the other and itself there (else key up: before and after the
            // keyed carrier, as around a PI4 beacon's ID)
            let k: Vec<bool> = a.iter().zip(&b).map(|(x, y)| x > y && *x > FSK_ON).collect();
            let inv: Vec<bool> = a.iter().zip(&b).map(|(x, y)| y > x && *y > FSK_ON).collect();
            tries.push((k, f1, Some(f2), presence));
            tries.push((inv, f2, Some(f1), presence));
        }
        // on-off, against the geometric mean of the quiet and loud levels
        let (lo, hi) = two_levels(&a);
        let thr = libm::sqrtf(lo * hi);
        tries.push((a.iter().map(|&x| x > thr).collect(), f1, None, contrast));
        for (key, mark, space, presence) in tries {
            if let Some((text, wpm, chars, unknown, fit)) = read_morse(&vote(&key)) {
                let r = CwResult { text, mark_hz: mark, space_hz: space, wpm, snr_db, chars, unknown, fit, presence };
                if best.as_ref().is_none_or(|b| rank(&r) > rank(b)) {
                    best = Some(r);
                }
            }
        }
    }
    best
}

/// Decode the CW in `src` (8 kHz): None if there is no readable Morse.
pub fn decode<S: SampleSource>(src: &S) -> Option<CwResult> {
    read(src).filter(accept)
}

/// Accepted readings first, then the most characters read with the fewest unknown.
fn rank(r: &CwResult) -> (bool, i32) {
    (accept(r), r.chars as i32 - 3 * r.unknown as i32)
}

/// The quiet and loud levels of an on-off keyed tone: a two-way split of the levels in dB
/// (geometric means), so it does not depend on how much of the time the key is down (a PI4
/// beacon's ID is followed by a long carrier).
fn two_levels(e: &[f32]) -> (f32, f32) {
    let mut q: Vec<f32> = e.iter().map(|&v| libm::log10f(v.max(1e-12))).collect();
    q.sort_unstable_by(|a, b| a.partial_cmp(b).unwrap());
    let (mut lo, mut hi) = (q[q.len() / 20], q[q.len() * 19 / 20]);
    for _ in 0..10 {
        let t = (lo + hi) / 2.0;
        let k = q.partition_point(|&v| v < t);
        if k == 0 || k == q.len() {
            break;
        }
        lo = q[..k].iter().sum::<f32>() / k as f32;
        hi = q[k..].iter().sum::<f32>() / (q.len() - k) as f32;
    }
    (libm::powf(10.0, lo), libm::powf(10.0, hi))
}

/// Levels divided by the key-on level (the 90th percentile).
fn scaled(e: &[f32]) -> Vec<f32> {
    let mut s = e.to_vec();
    s.sort_unstable_by(|a, b| a.partial_cmp(b).unwrap());
    let top = s[s.len() * 9 / 10].max(1e-20);
    e.iter().map(|v| v / top).collect()
}

/// Moving average over `w` frames (odd), centred.
fn smooth(e: &[f32], w: usize) -> Vec<f32> {
    if w <= 1 {
        return e.to_vec();
    }
    let h = w / 2;
    (0..e.len())
        .map(|i| {
            let (a, b) = (i.saturating_sub(h), (i + h + 1).min(e.len()));
            e[a..b].iter().sum::<f32>() / (b - a) as f32
        })
        .collect()
}

/// Average power spectrum of the whole capture, and the bin width.
fn spectrum<S: SampleSource>(src: &S) -> (Vec<f32>, f32) {
    let mut acc = vec![0f32; NFFT / 2];
    let mut re = vec![0f32; NFFT];
    let mut im = vec![0f32; NFFT];
    let win: Vec<f32> = (0..NFFT).map(|i| hann(i, NFFT)).collect();
    let mut at = 0;
    while at + NFFT <= src.len() {
        src.read_block(at, &mut re);
        for i in 0..NFFT {
            re[i] *= win[i];
            im[i] = 0.0;
        }
        fft(&mut re, &mut im);
        for i in 0..NFFT / 2 {
            acc[i] += re[i] * re[i] + im[i] * im[i];
        }
        at += NFFT;
    }
    (acc, FS / NFFT as f32)
}

/// A peak's frequency from the parabola through its bin and the two beside it (in dB).
fn peak_hz(s: &[f32], i: usize, df: f32) -> f32 {
    if i == 0 || i + 1 >= s.len() {
        return i as f32 * df;
    }
    let (a, b, c) = (libm::log10f(s[i - 1].max(1e-30)), libm::log10f(s[i].max(1e-30)), libm::log10f(s[i + 1].max(1e-30)));
    let d = a - 2.0 * b + c;
    let off = if d.abs() > 1e-9 { (0.5 * (a - c) / d).clamp(-0.5, 0.5) } else { 0.0 };
    (i as f32 + off) * df
}

/// Level of tone `f` every HOP samples, over WIN samples.
fn envelope<S: SampleSource>(src: &S, f: f32) -> Vec<f32> {
    let w = 2.0 * core::f32::consts::PI * f / FS;
    let (c, s): (Vec<f32>, Vec<f32>) = (0..WIN).map(|i| {
        let h = hann(i, WIN);
        (h * libm::cosf(w * i as f32), h * libm::sinf(w * i as f32))
    }).unzip();
    const CHUNK: usize = 4000; // a whole number of hops
    let n = src.len().saturating_sub(WIN) / HOP + 1;
    let mut out = Vec::with_capacity(n);
    let mut buf = vec![0f32; CHUNK + WIN - HOP];
    let mut at = 0;
    while out.len() < n {
        src.read_block(at, &mut buf);
        let mut j = 0;
        while j < CHUNK && out.len() < n {
            let x = &buf[j..j + WIN];
            let (mut i_, mut q_) = (0f32, 0f32);
            for k in 0..WIN {
                i_ += x[k] * c[k];
                q_ += x[k] * s[k];
            }
            out.push(i_ * i_ + q_ * q_);
            j += HOP;
        }
        at += CHUNK;
    }
    out
}

pub(crate) fn hann(i: usize, n: usize) -> f32 {
    0.5 - 0.5 * libm::cosf(2.0 * core::f32::consts::PI * i as f32 / n as f32)
}

/// Majority of three neighbouring frames.
fn vote(k: &[bool]) -> Vec<bool> {
    (0..k.len())
        .map(|i| {
            if i == 0 || i + 1 == k.len() {
                k[i]
            } else {
                (k[i - 1] as u8 + k[i] as u8 + k[i + 1] as u8) >= 2
            }
        })
        .collect()
}

/// Key states to text: (text, wpm, characters, unknown characters, timing fit).
fn read_morse(key: &[bool]) -> Option<(String, f32, usize, usize, f32)> {
    // runs of (key down, frames)
    let mut runs: Vec<(bool, usize)> = Vec::new();
    for &k in key {
        match runs.last_mut() {
            Some((v, n)) if *v == k => *n += 1,
            _ => runs.push((k, 1)),
        }
    }
    // the first and last runs are cut by the capture: their length means nothing
    if runs.len() < 4 {
        return None;
    }
    let inner = &runs[1..runs.len() - 1];
    // unit: split the marks up to 1 s into two clusters (dots and dashes)
    let marks: Vec<f32> = inner.iter().filter(|r| r.0 && r.1 <= 100).map(|r| r.1 as f32).collect();
    if marks.len() < 3 {
        return None;
    }
    let (mut a, mut b) = (marks.iter().cloned().fold(f32::MAX, f32::min), marks.iter().cloned().fold(0f32, f32::max));
    for _ in 0..10 {
        let t = (a + b) / 2.0;
        let (mut sa, mut na, mut sb, mut nb) = (0f32, 0, 0f32, 0);
        for &m in &marks {
            if m < t {
                sa += m;
                na += 1;
            } else {
                sb += m;
                nb += 1;
            }
        }
        if na > 0 {
            a = sa / na as f32;
        }
        if nb > 0 {
            b = sb / nb as f32;
        }
    }
    // one cluster only (all dots or all dashes): call it dots
    let unit = if b > 1.8 * a { (a + b / 3.0) / 2.0 } else { a };
    if !(2.0..=25.0).contains(&unit) {
        return None; // 5 to 60 wpm only
    }
    // timing fit: marks against 1 or 3 units, gaps against 1, 3 or 7 (long carriers left out)
    let (mut err, mut nerr) = (0f32, 0);
    for &(down, n) in inner {
        let u = n as f32 / unit;
        let want: &[f32] = if down { &[1.0, 3.0] } else { &[1.0, 3.0, 7.0] };
        if u < if down { 5.0 } else { 10.0 } {
            let w = want.iter().cloned().min_by(|a, b| (u - a).abs().partial_cmp(&(u - b).abs()).unwrap()).unwrap();
            err += (u - w).abs() / w;
            nerr += 1;
        }
    }
    let fit = if nerr > 0 { err / nerr as f32 } else { 1.0 };
    let mut text = String::new();
    let mut sym = String::new();
    let (mut chars, mut unknown) = (0, 0);
    let mut flush = |sym: &mut String, text: &mut String| {
        if !sym.is_empty() {
            match morse(sym) {
                Some(c) => text.push(c),
                None => {
                    text.push('?');
                    unknown += 1;
                }
            }
            chars += 1;
            sym.clear();
        }
    };
    for &(down, n) in inner {
        let u = n as f32 / unit;
        if down {
            if u < 2.0 {
                sym.push('.');
            } else if u < 5.0 {
                sym.push('-');
            } else {
                // a long carrier: the end of whatever came before
                flush(&mut sym, &mut text);
                text.push(' ');
            }
        } else if u >= 2.0 {
            flush(&mut sym, &mut text);
            // word gaps: 7 units, but 5 in a PI4 beacon's ID
            if u >= 4.5 {
                text.push(' ');
            }
        }
    }
    flush(&mut sym, &mut text);
    let words: Vec<&str> = text.split(' ').filter(|w| !w.is_empty()).collect();
    let text = words.join(" ");
    Some((text, 1200.0 / (unit * 10.0), chars, unknown, fit))
}

fn morse(s: &str) -> Option<char> {
    const T: [(&str, char); 41] = [
        (".-", 'A'), ("-...", 'B'), ("-.-.", 'C'), ("-..", 'D'), (".", 'E'), ("..-.", 'F'), ("--.", 'G'),
        ("....", 'H'), ("..", 'I'), (".---", 'J'), ("-.-", 'K'), (".-..", 'L'), ("--", 'M'), ("-.", 'N'),
        ("---", 'O'), (".--.", 'P'), ("--.-", 'Q'), (".-.", 'R'), ("...", 'S'), ("-", 'T'), ("..-", 'U'),
        ("...-", 'V'), (".--", 'W'), ("-..-", 'X'), ("-.--", 'Y'), ("--..", 'Z'), ("-----", '0'),
        (".----", '1'), ("..---", '2'), ("...--", '3'), ("....-", '4'), (".....", '5'), ("-....", '6'),
        ("--...", '7'), ("---..", '8'), ("----.", '9'), ("-..-.", '/'), (".-.-.-", '.'), ("--..--", ','),
        ("-...-", '='), ("..--..", '?'),
    ];
    T.iter().find(|t| t.0 == s).map(|t| t.1)
}

/// In-place radix-2 complex FFT (length a power of two).
pub(crate) fn fft(re: &mut [f32], im: &mut [f32]) {
    let n = re.len();
    let mut j = 0;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;
        if i < j {
            re.swap(i, j);
            im.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let ang = -2.0 * core::f32::consts::PI / len as f32;
        let (wr, wi) = (libm::cosf(ang), libm::sinf(ang));
        let mut i = 0;
        while i < n {
            let (mut cr, mut ci) = (1f32, 0f32);
            for k in 0..len / 2 {
                let (a, b) = (i + k, i + k + len / 2);
                let tr = re[b] * cr - im[b] * ci;
                let ti = re[b] * ci + im[b] * cr;
                re[b] = re[a] - tr;
                im[b] = im[a] - ti;
                re[a] += tr;
                im[a] += ti;
                let t = cr * wr - ci * wi;
                ci = cr * wi + ci * wr;
                cr = t;
            }
            i += len;
        }
        len <<= 1;
    }
}
