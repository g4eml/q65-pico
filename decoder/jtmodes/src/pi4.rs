// SPDX-License-Identifier: GPL-3.0-or-later
//! PI4 (PharusIgnis4, OZ2M / DJ5HG) beacon decoder: a port of the IC-705 / IC-9700 PI4 app's
//! `pi4dec.c` (its scalar code path, operation for operation, so the decodes are the same).
//!
//! Spec: <https://rudius.net/oz2m/ngnb/pi4.htm> (tone set K=40, standard PI4): 146 4-FSK symbols of
//! 1/6 s, the message starts at the UTC minute; tone n = tone0 + n * 234.375 Hz; tone0 = carrier -
//! 117.1875 Hz (682.8125 Hz audio for the 800 Hz CW-carrier convention).
//!
//! Method
//!  1. Coarse search: one-symbol rectangular windows (1/6 s, zero-padded to a 2048-point FFT; two
//!     real windows per complex FFT) every 1/4 symbol over start = nominal-1 .. nominal+2 s.  Per
//!     window and tone-0 bin b the sync observable D = (P1+P3)-(P0+P2) (the sync bit is the LSB of
//!     each symbol) is accumulated into a lag x bin correlation table.  Local maxima -> candidates.
//!  2. Refinement per candidate: the audio is mixed down at the 4 tone frequencies and integrated in
//!     1/8-symbol sub-blocks; per-symbol DFTs at +-2.5 Hz (0.25 Hz steps) and +-1/4 symbol (1/8
//!     steps) are formed from the sub-blocks, maximising the sync correlation.
//!  3. Soft bits: only the 2 tones allowed by the known sync bit carry data; the other 2 give the
//!     local noise level.  Exact noncoherent LLR ln I0(2 sqrt(Es p1)) - ln I0(2 sqrt(Es p0)).
//!  4. Fano sequential decoding of the K=32 r=1/2 code (42 info + 31 tail bits).
//!  5. Gate: re-encode, soft correlation z-score with the received symbols.

use crate::util::Reader;
use crate::{Decode, Poll};
use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;
use q65beacon::SampleSource;

const NSYM: usize = 146;
const NBITS: usize = 42;
const NNODE: usize = 73; // 42 + 31 tail
const POLY1: u32 = 0xF2D0_5351;
const POLY2: u32 = 0xE461_3C47;
/// Tone spacing, Hz (40 * 12000 / 2048).
pub const TONE_SPACING: f32 = 234.375;
const SYMRATE: f32 = 6.0; // 12000 / 2000

const PI4_CHARS: &[u8; 38] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ /";

#[rustfmt::skip]
static PI4_SYNC: [u8; NSYM] = [
    0,0,1,0,0,1,1,1,1,0,1,0,1,0,1,0,0,1,0,0,0,1,0,0,0,1,1,0,0,1,
    1,1,1,0,0,1,1,1,1,1,0,0,1,1,0,1,1,1,1,0,1,0,1,1,0,1,1,0,1,0,
    0,0,0,0,1,1,1,1,1,0,1,0,1,0,0,0,0,0,1,1,1,1,1,0,1,0,0,1,0,0,
    1,0,1,0,0,0,0,1,0,0,1,1,0,0,0,0,0,1,1,0,0,0,0,1,1,0,0,1,1,1,
    0,1,1,1,0,1,1,0,1,0,1,0,1,0,0,0,0,1,1,1,0,0,0,0,1,1 ];

const NFFT: usize = 2048;
const STATBINS: i32 = 166; // candidate statistics (mean, sd, local maxima) per block of this many bins
const NCMAX: usize = 12; // candidates kept
const CAND_Z: f32 = 3.0; // min coarse z to try
const NSUBSYM: usize = 8; // sub-blocks per symbol in the refinement
const NSHIFT: usize = 5; // refinement time shifts (1/8 symbol)
const NSUB: usize = NSYM * NSUBSYM + NSHIFT - 1;
const NDF: usize = 21; // refinement frequency steps of 0.25 Hz: -2.5..+2.5
const FANO_DELTA: f32 = 4.0;
const FANO_BIAS: f32 = 0.5;
const FANO_CYCLES: u32 = NNODE as u32 * 8000;
const GATE_Z: f32 = 6.0;
const LLR_MAX: f32 = 30.0;
const NOISE_W: i32 = 10; // +- symbols for the local noise estimate
/// The work area the receiver gives the decoder; less means more passes, same result.
pub const WORK_MIN: usize = 96 * 1024;

// ---- the app's freestanding math ---------------------------------------------------------------

fn sqrtf0(x: f32) -> f32 {
    if x > 0.0 {
        libm::sqrtf(x)
    } else {
        0.0
    }
}

fn logf(x: f32) -> f32 {
    if !(x > 0.0) {
        return -1e30;
    }
    let u = x.to_bits();
    let mut e = ((u >> 23) & 255) as i32 - 127;
    let mut m = f32::from_bits((u & 0x7fffff) | 0x3f80_0000);
    if m > 1.41421356 {
        m *= 0.5;
        e += 1;
    }
    let s = (m - 1.0) / (m + 1.0);
    let s2 = s * s;
    2.0 * s * (1.0 + s2 * (0.33333333 + s2 * (0.2 + s2 * (0.14285714 + s2 * 0.11111111)))) + e as f32 * 0.69314718
}

fn expf(mut x: f32) -> f32 {
    if x < -87.0 {
        return 0.0;
    }
    if x > 88.0 {
        x = 88.0;
    }
    let y = x * 1.44269504;
    let mut n = y as i32;
    if y < n as f32 {
        n -= 1;
    }
    let f = y - n as f32;
    let g = f * 0.69314718;
    let p = 1.0
        + g * (1.0 + g * (0.5 + g * (0.16666667 + g * (0.041666667 + g * (0.0083333333 + g * (0.0013888889 + g * 0.00019841270))))));
    p * f32::from_bits(((n + 127) as u32) << 23)
}

/// ln(1 + e^x)
fn softplus(x: f32) -> f32 {
    if x > 20.0 {
        return x;
    }
    if x < -20.0 {
        return expf(x);
    }
    logf(1.0 + expf(x))
}

/// sin, cos in double, range-reduced to +-pi/4
fn sincos(x: f64) -> (f32, f32) {
    const PIO2: f64 = 1.57079632679489661923;
    let q = x * (1.0 / PIO2);
    let n = (if q >= 0.0 { q + 0.5 } else { q - 0.5 }) as i32;
    let r = x - n as f64 * PIO2;
    let r2 = r * r;
    let sn = r * (1.0 - r2 / 6.0 * (1.0 - r2 / 20.0 * (1.0 - r2 / 42.0 * (1.0 - r2 / 72.0 * (1.0 - r2 / 110.0 * (1.0 - r2 / 156.0))))));
    let cs = 1.0 - r2 / 2.0 * (1.0 - r2 / 12.0 * (1.0 - r2 / 30.0 * (1.0 - r2 / 56.0 * (1.0 - r2 / 90.0 * (1.0 - r2 / 132.0)))));
    match n & 3 {
        0 => (sn as f32, cs as f32),
        1 => (cs as f32, -sn as f32),
        2 => (-sn as f32, -cs as f32),
        _ => (-cs as f32, sn as f32),
    }
}

/// ln I0(x), Abramowitz & Stegun 9.8.1 / 9.8.2
fn lni0(x: f32) -> f32 {
    if x < 3.75 {
        let mut t = x * (1.0 / 3.75);
        t *= t;
        let p = 1.0 + t * (3.5156229 + t * (3.0899424 + t * (1.2067492 + t * (0.2659732 + t * (0.0360768 + t * 0.0045813)))));
        return logf(p);
    }
    let t = 3.75 / x;
    let p = 0.39894228
        + t * (0.01328592
            + t * (0.00225319
                + t * (-0.00157565 + t * (0.00916281 + t * (-0.02057706 + t * (0.02635537 + t * (-0.01647633 + t * 0.00392377)))))));
    x - 0.5 * logf(x) + logf(p)
}

fn parity32(mut v: u32) -> u32 {
    v ^= v >> 16;
    v ^= v >> 8;
    v ^= v >> 4;
    (0x6996u32 >> (v & 15)) & 1
}

fn iround(x: f32) -> i32 {
    (if x >= 0.0 { x + 0.5 } else { x - 0.5 }) as i32
}

// ---- the spec: packing, convolutional code, interleaver -----------------------------------------

/// p-th convolutional output bit goes to channel symbol perm[p]
fn make_perm() -> [u8; NSYM] {
    let mut perm = [0u8; NSYM];
    let mut p = 0;
    for i in 0..256u32 {
        if p >= NSYM {
            break;
        }
        let r = (i as u8).reverse_bits() as usize;
        if r < NSYM {
            perm[p] = r as u8;
            p += 1;
        }
    }
    perm
}

/// message value (42 bits) -> 146 coded bits
fn conv_encode(v: u64, cb: &mut [u8; NSYM]) {
    let mut n = 0u32;
    for j in 0..NNODE {
        let bit = if j < NBITS { ((v >> (NBITS - 1 - j)) & 1) as u32 } else { 0 };
        n = (n << 1) | bit;
        cb[2 * j] = parity32(n & POLY1) as u8;
        cb[2 * j + 1] = parity32(n & POLY2) as u8;
    }
}

/// The 146 symbols (0..3) of a message: up to 8 characters of "0-9A-Z /" (lower case accepted,
/// others become spaces), padded with spaces.
pub fn encode(msg: &str) -> [u8; NSYM] {
    let mut v = 0u64;
    let b = msg.as_bytes();
    for i in 0..8 {
        let c = b.get(i).map_or(36, |&ch| PI4_CHARS.iter().position(|&x| x == ch.to_ascii_uppercase()).unwrap_or(36));
        v = v * 38 + c as u64;
    }
    let mut cb = [0u8; NSYM];
    conv_encode(v, &mut cb);
    let perm = make_perm();
    let mut sym = [0u8; NSYM];
    for i in 0..NSYM {
        sym[perm[i] as usize] = cb[i] << 1;
    }
    for i in 0..NSYM {
        sym[i] |= PI4_SYNC[i];
    }
    sym
}

/// 42 bits (MSB first) -> text; None if out of range
fn unpack(bits: &[u8]) -> Option<String> {
    let mut v = 0u64;
    for &b in &bits[..NBITS] {
        v = (v << 1) | b as u64;
    }
    if v >= 38u64.pow(8) {
        return None;
    }
    let mut out = [b' '; 8];
    for j in (0..8).rev() {
        out[j] = PI4_CHARS[(v % 38) as usize];
        v /= 38;
    }
    let mut n = 8;
    while n > 0 && out[n - 1] == b' ' {
        n -= 1;
    }
    Some(out[..n].iter().map(|&c| c as char).collect())
}

// ---- Fano sequential decoder (after Phil Karn, KA9Q) ---------------------------------------------

#[derive(Clone, Copy, Default)]
struct FNode {
    enc: u32,
    gamma: f32,
    sel: u32,
    flips: u32,
    best: [f32; 4],
    sec: [f32; 4],
}

fn encsym(s: u32) -> u32 {
    (parity32(s & POLY1) << 1) | parity32(s & POLY2)
}

/// et[n][b]: the encoder output (2 bits) of state byte b at byte position n
fn make_et() -> Vec<u8> {
    let mut et = vec![0u8; 1024];
    for i in 0..256u32 {
        et[i as usize] = encsym(i) as u8;
        et[256 + i as usize] = encsym(i << 8) as u8;
        et[512 + i as usize] = encsym(i << 16) as u8;
        et[768 + i as usize] = encsym(i << 24) as u8;
    }
    et
}

enum FanoRc {
    Ok,
    Fail,
    Abort,
}

/// m[2k + c]: metric of coded bit k (conv order) being c; nodes[0] is the sentinel.
fn fano(nodes: &mut [FNode], m: &[f32], bits: &mut [u8], et: &[u8], poll: &mut dyn FnMut() -> bool) -> FanoRc {
    let base = 1usize;
    let last_node = base + NNODE;
    let tail = base + NBITS;
    for k in 0..NNODE {
        let mut met = [0.0f32; 4];
        for (i, mt) in met.iter_mut().enumerate() {
            *mt = m[2 * (2 * k) + (i >> 1)] + m[2 * (2 * k + 1) + (i & 1)];
        }
        let nd = &mut nodes[base + k];
        nd.flips = 0;
        for i in 0..4 {
            let (m0, m1) = (met[i], met[3 ^ i]); // 0-branch sends pair i, 1-branch the complement
            if k >= NBITS || m0 > m1 {
                nd.best[i] = m0;
                nd.sec[i] = m1;
            } else {
                nd.best[i] = m1;
                nd.sec[i] = m0;
                nd.flips |= 1 << i;
            }
        }
    }
    nodes[base - 1].gamma = -1e30; // sentinel: "cannot back up"
    let mut np = base;
    let mut lsym = encsym(0);
    nodes[np].sel = lsym;
    nodes[np].enc = (nodes[np].flips >> lsym) & 1;
    nodes[np].gamma = 0.0;
    let mut t = 0.0f32;
    let mut g = 0.0f32;
    let mut cur = nodes[np].best[lsym as usize];
    let mut cyc = 0u32;
    while cyc < FANO_CYCLES {
        let last = (cyc | 16383).min(FANO_CYCLES - 1); // run up to the next abort poll
        if cyc & 16383 == 0 && poll() {
            return FanoRc::Abort;
        }
        let mut cnt = last - cyc + 1;
        while cnt > 0 {
            cnt -= 1;
            let ngamma = g + cur;
            if ngamma >= t {
                if g < t + FANO_DELTA {
                    while ngamma >= t + FANO_DELTA {
                        t += FANO_DELTA;
                    }
                }
                let e = nodes[np].enc << 1;
                np += 1;
                nodes[np].gamma = ngamma;
                g = ngamma;
                if np == last_node {
                    nodes[np].enc = e;
                    for k in 0..NBITS {
                        bits[k] = (nodes[base + k].enc & 1) as u8;
                    }
                    return FanoRc::Ok;
                }
                lsym = (et[(e & 255) as usize] ^ et[256 + ((e >> 8) & 255) as usize] ^ et[512 + ((e >> 16) & 255) as usize] ^ et[768 + (e >> 24) as usize])
                    as u32;
                cur = nodes[np].best[lsym as usize];
                nodes[np].enc = e | ((nodes[np].flips >> lsym) & 1);
                nodes[np].sel = if np >= tail { lsym | 0x200 } else { lsym };
                continue;
            }
            loop {
                let gp = nodes[np - 1].gamma;
                if gp < t {
                    t -= FANO_DELTA;
                    let mut sel = nodes[np].sel;
                    if sel & 0x100 != 0 {
                        sel &= 3;
                        nodes[np].sel = sel;
                        nodes[np].enc ^= 1;
                    }
                    cur = nodes[np].best[(sel & 3) as usize]; // np may be a tail node reached by backing up
                    break;
                }
                np -= 1;
                g = gp;
                let sel = nodes[np].sel;
                if sel < 0x100 {
                    nodes[np].sel = sel | 0x100;
                    nodes[np].enc ^= 1;
                    cur = nodes[np].sec[sel as usize];
                    break;
                }
            }
        }
        cyc = last + 1;
    }
    FanoRc::Fail
}

// ---- FFT (radix-2, complex, in place, interleaved re/im) -----------------------------------------

/// twiddles exp(-i*2*pi*k/NFFT): tc[k] = cos, ts[k] = -sin for k < NFFT/2
struct Tw {
    tc: Vec<f32>,
    ts: Vec<f32>,
}

impl Tw {
    fn new() -> Self {
        let mut tc = vec![0.0; NFFT / 2];
        let mut ts = vec![0.0; NFFT / 2];
        for i in 0..NFFT / 2 {
            let (sn, cs) = sincos(6.283185307179586 * i as f64 / NFFT as f64);
            tc[i] = cs;
            ts[i] = -sn;
        }
        Tw { tc, ts }
    }
}

/// x: NFFT complex.  In: a[0..n) and b[0..n) are the real and imaginary parts (zero padded).
fn fft2(x: &mut [f32], a: &[f32], b: &[f32], n: usize, w: &Tw) {
    x[..2 * NFFT].fill(0.0);
    let mut j = 0usize;
    for i in 0..n {
        // bit-reversed load
        let mut bit = NFFT >> 1;
        x[2 * j] = a[i];
        x[2 * j + 1] = b[i];
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
    }
    let mut i = 0;
    while i < 2 * NFFT {
        // stages 1 and 2 (twiddles 1 and -j: no products)
        let p = &mut x[i..i + 8];
        let (a0r, a0i, a1r, a1i) = (p[0] + p[2], p[1] + p[3], p[0] - p[2], p[1] - p[3]);
        let (a2r, a2i, a3r, a3i) = (p[4] + p[6], p[5] + p[7], p[4] - p[6], p[5] - p[7]);
        p[0] = a0r + a2r;
        p[1] = a0i + a2i;
        p[4] = a0r - a2r;
        p[5] = a0i - a2i;
        p[2] = a1r + a3i;
        p[3] = a1i - a3r;
        p[6] = a1r - a3i;
        p[7] = a1i + a3r;
        i += 8;
    }
    let mut h = 4;
    while h < NFFT {
        let step = NFFT / (2 * h);
        let mut i0 = 0;
        while i0 < NFFT {
            let (pa, pb) = x[2 * i0..2 * i0 + 4 * h].split_at_mut(2 * h);
            for s in 0..h {
                let (wr, wi) = (w.tc[s * step], w.ts[s * step]);
                let tr = pb[2 * s] * wr - pb[2 * s + 1] * wi;
                let ti = pb[2 * s] * wi + pb[2 * s + 1] * wr;
                pb[2 * s] = pa[2 * s] - tr;
                pb[2 * s + 1] = pa[2 * s + 1] - ti;
                pa[2 * s] += tr;
                pa[2 * s + 1] += ti;
            }
            i0 += 2 * h;
        }
        h <<= 1;
    }
}

// ---- decoder -------------------------------------------------------------------------------------

#[derive(Clone, Copy)]
struct Cand {
    z: f32,
    lag: i32,
    bin: i32,
}

fn cand_insert(c: &mut Vec<Cand>, z: f32, lag: i32, bin: i32) {
    for i in 0..c.len() {
        // near-duplicate across chunk edges
        if c[i].lag - lag <= 3 && lag - c[i].lag <= 3 && c[i].bin - bin <= 2 && bin - c[i].bin <= 2 {
            if z <= c[i].z {
                return;
            }
            c.remove(i);
            break;
        }
    }
    let mut i = c.len();
    while i > 0 && c[i - 1].z < z {
        i -= 1;
    }
    if i >= NCMAX {
        return;
    }
    c.insert(i, Cand { z, lag, bin });
    c.truncate(NCMAX);
}

/// The refinement state of one candidate: sub-block sums cc[sub][re x4 tones, im x4 tones]
struct Ref {
    wr: [f32; 4],
    wi: [f32; 4],
    pr: [f32; 4],
    pim: [f32; 4],
    sa: f32,
    s0: i32,
    j: usize,
    cc: Vec<[f32; 8]>,
}

const REF_BYTES: usize = 4 * (16 + 3) + NSUB * 32;

/// tone powers pk[0..3] of symbol j at shift sh with the rotation r (NSUBSYM complex)
fn sym_power(w: &Ref, r: &[f32], sh: usize, j: usize, pk: &mut [f32]) {
    let mut yr = [0.0f32; 4];
    let mut yi = [0.0f32; 4];
    for q in 0..NSUBSYM {
        let cc = &w.cc[sh + NSUBSYM * j + q];
        for k in 0..4 {
            yr[k] += cc[k] * r[2 * q] - cc[4 + k] * r[2 * q + 1];
            yi[k] += cc[k] * r[2 * q + 1] + cc[4 + k] * r[2 * q];
        }
    }
    for k in 0..4 {
        pk[k] = yr[k] * yr[k] + yi[k] * yi[k];
    }
}

/// Decode one period.
///  - `f_lo`, `f_hi`: search range for the audio frequency of tone 0, Hz (e.g. 682.8125 +- 300 for
///    the 800 Hz carrier convention)
///  - `nominal_start_s`: the UTC minute (expected symbol 0) in the audio, s; the start is searched
///    -1 .. +2 s around it
///  - `work_bytes`: >= [`WORK_MIN`] (240 KiB on the radio): less takes more passes, same result
///  - `poll`: called every few ms of work; returning true stops the decode (decodes kept)
pub fn decode<S: SampleSource + ?Sized>(src: &S, fs: u32, f_lo: f32, f_hi: f32, nominal_start_s: f32, maxout: usize, work_bytes: usize, poll: Poll) -> Vec<Decode> {
    let mut out: Vec<Decode> = Vec::new();
    if maxout == 0 || work_bytes < WORK_MIN || !(6000..=12000).contains(&fs) {
        return out;
    }
    let fs = fs as f32;
    let ns = fs / SYMRATE; // samples per symbol (1333.33 @ 8 kHz)
    let nw = iround(ns);
    let h = ns * 0.25; // coarse hop: 1/4 symbol
    let df = fs / NFFT as f32;
    let mut toff = [0i32; 4];
    for (k, t) in toff.iter_mut().enumerate() {
        *t = iround(k as f32 * TONE_SPACING / df);
    }
    let b_lo = ((f_lo / df + 0.999) as i32).max(1);
    let b_hi = ((f_hi / df) as i32).max(b_lo);
    if b_hi + toff[3] > NFFT as i32 / 2 - 2 {
        return out;
    }
    let lag0 = (nominal_start_s - 1.0) * fs;
    let nl = (3.0 * fs / h + 0.5) as i32 + 1; // -1 .. +2 s in 1/4-symbol steps
    let nt = nl + 4 * (NSYM as i32 - 1);
    let perm = make_perm();
    let mut cand: Vec<Cand> = Vec::new();

    let rbcap = (nw + h as i32 + 8) as usize; // two windows 1/4 symbol apart
    let mut rb = Reader::new(src, rbcap);
    let wflt = work_bytes / 4 - rbcap;

    // ---------------- coarse search ----------------
    {
        const TW_FLOATS: usize = NFFT + 2 * 252;
        let mut fx = vec![0.0f32; 2 * NFFT]; // the FFT, then powers, then the sync observable
        let tw = Tw::new();
        let avail = wflt - 2 * NFFT - TW_FLOATS;
        if avail < (nl * STATBINS) as usize {
            return out;
        }
        let mut nbmax = (avail / nl as usize) as i32;
        if nbmax < b_hi - b_lo + 1 {
            nbmax = nbmax / STATBINS * STATBINS; // several passes: whole statistics blocks
        }
        let mut s = vec![0.0f32; (nl * nbmax.min(b_hi - b_lo + 1)) as usize];
        let (band_lo, band_hi) = (b_lo, b_hi + toff[3]);
        let mut da = vec![0.0f32; nbmax as usize];
        let mut db = vec![0.0f32; nbmax as usize];
        let mut pb0 = b_lo;
        while pb0 <= b_hi {
            let nbp = (b_hi - pb0 + 1).min(nbmax);
            let nbu = nbp as usize;
            s[..nl as usize * nbu].fill(0.0);
            let mut t = 0;
            while t < nt {
                let sa = iround(lag0 + t as f32 * h);
                let sb = iround(lag0 + (t + 1) as f32 * h);
                if t & 15 == 0 && poll() {
                    return out;
                }
                {
                    let x = rb.span(sa, (sb - sa + nw) as usize);
                    fft2(&mut fx, x, &x[(sb - sa) as usize..], nw as usize, &tw);
                }
                // powers of the two windows (x4, irrelevant): fx[2k] and fx[2k+1]
                for k in band_lo as usize..=band_hi as usize {
                    let (xr, xi) = (fx[2 * k], fx[2 * k + 1]);
                    let (yr, yi) = (fx[2 * (NFFT - k)], fx[2 * (NFFT - k) + 1]);
                    let (ar, ai, br, bi) = (xr + yr, xi - yi, xi + yi, xr - yr);
                    fx[2 * k] = ar * ar + ai * ai;
                    fx[2 * k + 1] = br * br + bi * bi;
                }
                let (mut s_a, mut s_b) = (0.0f32, 0.0f32);
                for k in band_lo as usize..=band_hi as usize {
                    s_a += fx[2 * k];
                    s_b += fx[2 * k + 1];
                }
                let inv_a = if s_a > 0.0 { (band_hi - band_lo + 1) as f32 / s_a } else { 0.0 };
                let inv_b = if s_b > 0.0 { (band_hi - band_lo + 1) as f32 / s_b } else { 0.0 };
                // D = (P1+P3-P0-P2)/mean power
                for j in 0..nbu {
                    let p = &fx[2 * (pb0 as usize + j)..];
                    let (t1, t2, t3) = (2 * toff[1] as usize, 2 * toff[2] as usize, 2 * toff[3] as usize);
                    da[j] = (p[t1] + p[t3] - p[0] - p[t2]) * inv_a;
                    db[j] = (p[t1 + 1] + p[t3 + 1] - p[1] - p[t2 + 1]) * inv_b;
                }
                for tt in t..=(t + 1).min(nt - 1) {
                    let dv = if tt == t { &da } else { &db };
                    let mut kmin = tt - nl + 1;
                    kmin = if kmin < 0 { 0 } else { (kmin + 3) >> 2 };
                    let kmax = (tt >> 2).min(NSYM as i32 - 1);
                    for k in kmin..=kmax {
                        let row = &mut s[(tt - 4 * k) as usize * nbu..][..nbu];
                        if PI4_SYNC[k as usize] == 0 {
                            for j in 0..nbu {
                                row[j] -= dv[j];
                            }
                        } else {
                            for j in 0..nbu {
                                row[j] += dv[j];
                            }
                        }
                    }
                }
                t += 2;
            }
            // candidates: z-score and local maxima inside each statistics block
            let mut cb0 = 0;
            while cb0 < nbp {
                let nb = (nbp - cb0).min(STATBINS);
                let mut mean = 0.0f32;
                for l in 0..nl {
                    let r = &s[(l * nbp + cb0) as usize..];
                    for j in 0..nb as usize {
                        mean += r[j];
                    }
                }
                mean /= (nl * nb) as f32;
                let mut var = 0.0f32;
                for l in 0..nl {
                    let r = &s[(l * nbp + cb0) as usize..];
                    for j in 0..nb as usize {
                        var += (r[j] - mean) * (r[j] - mean);
                    }
                }
                let sd = sqrtf0(var / (nl * nb) as f32);
                if sd > 0.0 {
                    for l in 0..nl {
                        for j in 0..nb {
                            let v = s[(l * nbp + cb0 + j) as usize];
                            let z = (v - mean) / sd;
                            if z < CAND_Z {
                                continue;
                            }
                            let mut ismax = true;
                            'nb: for l2 in l - 3..=l + 3 {
                                if l2 < 0 || l2 >= nl {
                                    continue;
                                }
                                for j2 in j - 2..=j + 2 {
                                    if j2 < 0 || j2 >= nb || (l2 == l && j2 == j) {
                                        continue;
                                    }
                                    if s[(l2 * nbp + cb0 + j2) as usize] > v {
                                        ismax = false;
                                        break 'nb;
                                    }
                                }
                            }
                            if ismax {
                                cand_insert(&mut cand, z, l, pb0 + cb0 + j);
                            }
                        }
                    }
                }
                cb0 += STATBINS;
            }
            pb0 += nbmax;
        }
    }

    // ---------------- refine + decode the candidates ----------------
    let mut p = vec![0.0f32; NSYM * 4];
    let mut met = vec![0.0f32; NSYM * 2];
    let mut lam = vec![0.0f32; NSYM];
    let mut rot = vec![0.0f32; NDF * NSUBSYM * 2];
    let mut nodes = vec![FNode::default(); NNODE + 2];
    let et = make_et();
    let mut bits = [0u8; 64];
    let mut cbits = [0u8; NSYM];
    let fixed = 4 * (NSYM * 7 + NDF * NSUBSYM * 2) + (NNODE + 2) * 44 + 1024 + 64 + NSYM;
    let cap = ((work_bytes - 4 * rbcap).saturating_sub(fixed) / REF_BYTES).clamp(1, NCMAX);
    for i in 0..NDF {
        for j in 0..NSUBSYM {
            let dfi = -2.5 + 0.25 * i as f32;
            let (sn, cs) = sincos(-6.283185307179586 * dfi as f64 * (j as f64 + 0.5) / (SYMRATE * NSUBSYM as f32) as f64);
            rot[2 * (i * NSUBSYM + j) + 1] = sn;
            rot[2 * (i * NSUBSYM + j)] = cs;
        }
    }
    let near = |out: &[Decode], sa: f32, f0: f32| {
        out.iter().any(|o| {
            let ddt = o.dt_s - ((sa / fs) - nominal_start_s);
            let ddf = o.freq_hz - f0;
            ddt < 0.5 && ddt > -0.5 && ddf < 10.0 && ddf > -10.0
        })
    };
    let mut refs: Vec<Ref> = Vec::new();
    let mut ci = 0;
    while ci < cand.len() && out.len() < maxout {
        // next group: candidates not on top of an earlier decode (checked again at their turn)
        let mut grp: Vec<usize> = Vec::new();
        while ci < cand.len() && grp.len() < cap {
            let f0 = cand[ci].bin as f32 * df;
            let sa = lag0 + cand[ci].lag as f32 * h - 2.0 * ns / NSUBSYM as f32;
            if !near(&out, sa, f0) {
                if refs.len() <= grp.len() {
                    refs.push(Ref { wr: [0.0; 4], wi: [0.0; 4], pr: [0.0; 4], pim: [0.0; 4], sa: 0.0, s0: 0, j: 0, cc: vec![[0.0; 8]; NSUB] });
                }
                let w = &mut refs[grp.len()];
                for k in 0..4 {
                    let (sn, cs) = sincos(-6.283185307179586 * (f0 + k as f32 * TONE_SPACING) as f64 / fs as f64);
                    w.wi[k] = sn;
                    w.wr[k] = cs;
                    w.pr[k] = 1.0;
                    w.pim[k] = 0.0;
                }
                w.sa = sa;
                w.s0 = iround(sa);
                w.j = 0;
                grp.push(ci);
            }
            ci += 1;
        }
        if grp.is_empty() {
            break;
        }
        let ng = grp.len();
        // mix down at the 4 tones, integrate 1/8-symbol sub-blocks: one sequential read for the
        // group (always the candidate whose next sub-block starts first)
        let mut left = ng;
        let mut cnt = 0u32;
        while left > 0 {
            let mut wi_: Option<usize> = None;
            for g in 0..ng {
                if refs[g].j < NSUB && wi_.is_none_or(|b| refs[g].s0 < refs[b].s0) {
                    wi_ = Some(g);
                }
            }
            let w = &mut refs[wi_.unwrap()];
            if cnt & 63 == 0 && poll() {
                return out;
            }
            cnt += 1;
            let e = iround(w.sa + (w.j + 1) as f32 * ns / NSUBSYM as f32);
            let n = (e - w.s0) as usize;
            let x = rb.span(w.s0, n);
            let mut acr = [0.0f32; 4];
            let mut aci = [0.0f32; 4];
            for &v in &x[..n] {
                for k in 0..4 {
                    let tr = w.pr[k] * w.wr[k] - w.pim[k] * w.wi[k];
                    acr[k] += v * w.pr[k];
                    aci[k] += v * w.pim[k];
                    w.pim[k] = w.pr[k] * w.wi[k] + w.pim[k] * w.wr[k];
                    w.pr[k] = tr;
                }
            }
            let cc = &mut w.cc[w.j];
            for k in 0..4 {
                let g2 = 1.5 - 0.5 * (w.pr[k] * w.pr[k] + w.pim[k] * w.pim[k]);
                w.pr[k] *= g2;
                w.pim[k] *= g2;
                cc[k] = acr[k];
                cc[4 + k] = aci[k];
            }
            w.s0 = e;
            w.j += 1;
            if w.j == NSUB {
                left -= 1;
            }
        }

        for (g, &c0) in grp.iter().enumerate() {
            if out.len() >= maxout {
                break;
            }
            let w = &refs[g];
            let f0 = cand[c0].bin as f32 * df;
            let sa = w.sa;
            // skip candidates on top of an earlier decode
            if near(&out, sa, f0) {
                continue;
            }
            // grid: frequency offset x time shift, maximise the sync correlation
            let (mut best, mut bi, mut bs) = (-1e30f32, 0usize, 0usize);
            for i in 0..NDF {
                let r = &rot[2 * i * NSUBSYM..];
                if poll() {
                    return out;
                }
                for sh in 0..NSHIFT {
                    let mut msum = 0.0f32;
                    for j in 0..NSYM {
                        let mut pk = [0.0f32; 4];
                        sym_power(w, r, sh, j, &mut pk);
                        if PI4_SYNC[j] != 0 {
                            msum += pk[1] + pk[3] - pk[0] - pk[2];
                        } else {
                            msum += pk[0] + pk[2] - pk[1] - pk[3];
                        }
                    }
                    if msum > best {
                        best = msum;
                        bi = i;
                        bs = sh;
                    }
                }
            }
            // per-symbol tone powers at the best point
            for j in 0..NSYM {
                sym_power(w, &rot[2 * bi * NSUBSYM..], bs, j, &mut p[4 * j..4 * j + 4]);
            }
            // local noise from the two tones the sync bit excludes
            for j in 0..NSYM {
                let s = PI4_SYNC[j] as usize;
                lam[j] = 0.5 * (p[4 * j + (1 - s)] + p[4 * j + (3 - s)]);
            }
            for j in 0..NSYM as i32 {
                let (mut s, mut n) = (0.0f32, 0);
                for q in j - NOISE_W..=j + NOISE_W {
                    if q >= 0 && q < NSYM as i32 {
                        s += lam[q as usize];
                        n += 1;
                    }
                }
                met[j as usize] = s / n as f32; // met[] used as the noise
            }
            let mut es = 0.0f32;
            for j in 0..NSYM {
                let inv = if met[j] > 0.0 { 1.0 / met[j] } else { 0.0 };
                for k in 0..4 {
                    p[4 * j + k] *= inv;
                }
                let s = PI4_SYNC[j] as usize;
                es += p[4 * j + s] + p[4 * j + s + 2];
            }
            es = (es / NSYM as f32 - 2.0).clamp(0.3, 400.0);
            for j in 0..NSYM {
                let s = PI4_SYNC[j] as usize;
                let l = lni0(2.0 * sqrtf0(es * p[4 * j + s + 2])) - lni0(2.0 * sqrtf0(es * p[4 * j + s]));
                lam[j] = l.clamp(-LLR_MAX, LLR_MAX);
            }
            for j in 0..NSYM {
                // conv-order bit metrics
                let l = lam[perm[j] as usize];
                met[2 * j + 1] = 1.0 - softplus(-l) * 1.44269504 - FANO_BIAS;
                met[2 * j] = 1.0 - softplus(l) * 1.44269504 - FANO_BIAS;
            }
            match fano(&mut nodes, &met, &mut bits, &et, poll) {
                FanoRc::Abort => return out,
                FanoRc::Fail => continue,
                FanoRc::Ok => {}
            }
            let Some(txt) = unpack(&bits) else { continue };
            let mut v = 0u64;
            for &b in &bits[..NBITS] {
                v = (v << 1) | b as u64;
            }
            if v == 0 {
                continue; // the all-zero codeword
            }
            conv_encode(v, &mut cbits);
            // gate: soft correlation of the re-encoded data bits
            let (mut sumz, mut sumq, mut esd, mut agree) = (0.0f32, 0.0f32, 0.0f32, 0);
            for j in 0..NSYM {
                let ch = perm[j] as usize;
                let s = PI4_SYNC[ch] as usize;
                let d = cbits[j] as usize;
                let dv = p[4 * ch + s + 2] - p[4 * ch + s];
                sumz += if d != 0 { dv } else { -dv };
                sumq += dv * dv;
                if (dv > 0.0) == (d != 0) {
                    agree += 1;
                }
                esd += p[4 * ch + s + 2 * d];
            }
            let fitz = if sumq > 0.0 { sumz / sqrtf0(sumq) } else { 0.0 };
            if fitz < GATE_Z {
                continue;
            }
            esd = (esd / NSYM as f32 - 1.0).max(0.01);
            // the same text already reported (e.g. two candidates on one signal)
            if out.iter().any(|o| o.text == txt) {
                continue;
            }
            out.push(Decode {
                text: txt,
                freq_hz: f0 - 2.5 + 0.25 * bi as f32,
                dt_s: (sa + bs as f32 * ns / NSUBSYM as f32) / fs - nominal_start_s,
                // Es (per symbol, noise-per-tone units) -> S/N in 2500 Hz: Es * 6 / 2500
                snr_db: 4.3429448 * logf(esd * SYMRATE / 2500.0),
                quality: (agree as f32 * (100.0 / NSYM as f32) + 0.5) as i32,
            });
        }
    }
    out
}

pub const NSYMBOLS: usize = NSYM;
pub const SYMBOL_RATE: f32 = SYMRATE;
