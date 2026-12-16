// SPDX-License-Identifier: GPL-3.0-or-later
//! JT65 (A..C) decoder, written for the receiver in the style of the JT4 decoder: the audio
//! streamed from the capture, a fixed work area, no FFT library.
//!
//! Signal model (WSJT-X lib/gen65.f90, setup65.f90): 126 65-FSK symbols of 4096/11025 s; where
//! the pseudo-random vector nprc is 1 the sync tone (tone 0) is sent, elsewhere one of the 64 data
//! tones 2..65.  Data = the 72-bit JT message as 12 six-bit symbols, RS(63,12) over GF(64) (WSJT-X
//! layout), 7 x 9 interleave, Gray code.  Tone spacing 11025/4096 Hz x 1, 2, 4 for A, B, C.  The
//! frequency reported is that of the sync tone, as WSJT-X does.  Not decoded: the shorthand
//! messages (RO, RRR, 73) and the inverted-sync "OOO" reports.
//!
//! Receiver:
//!  1. noise spectrum from a sparse pre-pass, then a half-symbol-step spectrogram (symbol-length
//!     window, 4096-point FFT) streamed from the audio, the sync CCF against nprc accumulated on
//!     the fly for every (sync bin, lag) pair as the JT4 decoder does (frequency blocks that do not
//!     fit the work area take extra passes); local maxima above a z-score -> candidates;
//!  2. per candidate: the sync tone's power per symbol (Goertzel over each symbol window) on a
//!     7 (dt) x 7 (df) grid, the best sync correlation wins; then the 64 data tones' powers of the
//!     63 data symbols there;
//!  3. hard decisions + Reed-Solomon, then, if that fails, WSJT-X's stochastic Chase search
//!     (`ftrsdap`: random erasures weighted by symbol reliability, the candidate codeword whose tones
//!     hold the most power, the `nhard + nsoft` / runner-up gate), as ported in mfsk-core's
//!     `jt65::chase`;
//!  4. a codeword is kept only if its hard errors fit the sync tone's contrast ([`NHARD_MAX`]):
//!     WSJT-X's gate alone passed false decodes from strong signals of other kinds;
//!  5. a decode 6 dB or more weaker than another whose tones it overlaps is dropped (a strong
//!     signal's sidelobe read as a message).
//!
//! Derived from WSJT-X (C) K1JT et al. and mfsk-core (the RS code, the Chase search), GPL-3.0.

use crate::jt4::Fft;
use crate::util::{iround, log10f, sincos, Reader};
use crate::{jt72, Decode, Poll};
use alloc::vec;
use alloc::vec::Vec;
use mfsk_core::fec::Rs63_12;
use q65beacon::SampleSource;

const NSYM: usize = 126;
/// Symbol rate, baud (= the JT65A tone spacing).
pub const SYMBOL_RATE: f32 = 11025.0 / 4096.0;
const NFFT: usize = 4096; // sync FFT: 1.95 Hz bins
const MAXC: usize = 8; // sync candidates kept
const KBUF: usize = 4; // sync steps buffered before the CCF rows are updated
const MARG: i32 = 2; // bins a frequency block computes beyond its edge
const RDCAP: usize = 4608; // reader cache (samples): a symbol plus the refinement's time range
const ZMIN: f32 = 6.0; // minimum sync z-score to attempt a decode
const NDT: usize = 7; // time refinement trials
const NDF: usize = 7; // frequency refinement trials
const DTSTEP: f32 = 0.03; // s
const DFSTEP: f32 = 0.4; // Hz
/// Start-time search window around the nominal start (s); +5 s so EME echoes are still found.
pub const DT_LO: f32 = -1.0;
pub const DT_HI: f32 = 5.0;
/// The work area the receiver gives the decoder; less means more passes, same result.
pub const WORK_MIN: usize = 96 * 1024;
const NCH: [i32; 3] = [1, 2, 4];

/// WSJT-X setup65 nprc: 1 = sync symbol
#[rustfmt::skip]
static NPRC: [u8; NSYM] = [
    1, 0, 0, 1, 1, 0, 0, 0, 1, 1, 1, 1, 1, 1, 0, 1, 0, 1, 0, 0, 0, 1, 0, 1, 1, 0, 0, 1, 0, 0, 0, 1,
    1, 1, 0, 0, 1, 1, 1, 1, 0, 1, 1, 0, 1, 1, 1, 1, 0, 0, 0, 1, 1, 0, 1, 0, 1, 0, 1, 1, 0, 0, 1, 1,
    0, 1, 0, 1, 0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 1, 0, 0, 1, 0,
    1, 1, 0, 1, 0, 1, 0, 1, 0, 0, 1, 1, 0, 0, 1, 0, 0, 1, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1,
];

#[inline]
fn gray6(n: u8) -> u8 {
    (n ^ (n >> 1)) & 0x3f
}

#[inline]
fn inv_gray6(g: u8) -> u8 {
    let mut n = g & 0x3f;
    n ^= n >> 1;
    n ^= n >> 2;
    n ^= n >> 4;
    n & 0x3f
}

/// RS order -> channel order (WSJT-X interleave63, idir = 1)
fn interleave<T: Copy>(sym: &mut [T; 63]) {
    let t = *sym;
    for i in 0..7 {
        for j in 0..9 {
            sym[i * 9 + j] = t[j * 7 + i];
        }
    }
}

/// channel order -> RS order
fn deinterleave<T: Copy>(sym: &mut [T; 63]) {
    let t = *sym;
    for i in 0..7 {
        for j in 0..9 {
            sym[j * 7 + i] = t[i * 9 + j];
        }
    }
}

#[derive(Clone, Copy)]
struct Cand {
    f: f32,
    t: f32,
    z: f32,
}

struct Ctx<'p> {
    poll: Poll<'p>,
    fs: f32,
    nsps: f32,
    hs: f32,
    t0: f32,
    df: f32,
    nspsi: usize,
    nl: usize,
    ns: usize,
    cand: Vec<Cand>,
}

struct Abort;

fn cand_insert(c: &mut Ctx, f: f32, t: f32, z: f32) {
    let mut i = 0;
    while i < c.cand.len() {
        if (c.cand[i].f - f).abs() < 2.5 * c.df && (c.cand[i].t - t).abs() < 1.5 * c.hs {
            if z <= c.cand[i].z {
                return;
            }
            c.cand.remove(i);
            break;
        }
        i += 1;
    }
    let mut i = c.cand.len();
    while i > 0 && c.cand[i - 1].z < z {
        i -= 1;
    }
    if i >= MAXC {
        return;
    }
    c.cand.insert(i, Cand { f, t, z });
    c.cand.truncate(MAXC);
}

fn step_spectrum<S: SampleSource + ?Sized>(c: &Ctx, rd: &mut Reader<S>, f: &mut Fft, pw: &mut [f32], s: usize, k0: i32, k1: i32) {
    let v = c.t0 + s as f32 * c.hs;
    let a = (v + if v >= 0.0 { 0.5 } else { -0.5 }) as i32;
    let x = rd.span(a, c.nspsi);
    f.spectrum(x, c.nspsi, pw, k0, k1);
}

/// Stage 1: the sync search (the JT4 decoder's, on the one sync tone).
#[allow(clippy::too_many_arguments)]
fn sync_search<S: SampleSource + ?Sized>(
    c: &mut Ctx,
    rd: &mut Reader<S>,
    f: &mut Fft,
    pw: &mut [f32],
    inv: &mut [f32],
    blo: i32,
    bhi: i32,
    abuf: &mut [f32],
    ccf: &mut [f32],
    fper: i32,
) -> Result<(), Abort> {
    // noise spectrum: sparse pre-pass, smoothed over +-8 bins
    {
        let bn = bhi;
        let kn = bn + 8;
        let mut nst = 0;
        inv[..=kn as usize].fill(0.0);
        let mut s = 0;
        while s < c.ns {
            if (c.poll)() {
                return Err(Abort);
            }
            step_spectrum(c, rd, f, pw, s, 0, kn);
            for b in 0..=kn as usize {
                inv[b] += pw[b];
            }
            nst += 1;
            s += 6;
        }
        let mut acc = 0.0f32;
        let (mut lo, mut hi) = (0i32, -1i32);
        for b in 0..=bn {
            while hi < b + 8 {
                hi += 1;
                acc += inv[hi as usize];
            }
            while lo < b - 8 {
                acc -= inv[lo as usize];
                lo += 1;
            }
            pw[b as usize] = acc / ((hi - lo + 1) * nst) as f32;
        }
        for b in 0..=bn as usize {
            inv[b] = if pw[b] > 0.0 { 1.0 / pw[b] } else { 0.0 };
        }
    }
    // the sync CCF, one pass per frequency block; the observable is the noise-normalised power, so
    // each lag's sum of 63 sync minus 63 data symbols has a standard deviation of sqrt(126) in noise
    let zs = 1.0f32 / libm::sqrtf(NSYM as f32);
    let bstep = if bhi - blo + 1 <= fper { fper } else { fper - 2 * MARG };
    let nl = c.nl;
    let mut bi = blo;
    while bi <= bhi {
        let nbi = (bhi - bi + 1).min(bstep);
        let ml = (bi - blo).min(MARG);
        let mr = (bhi - (bi + nbi - 1)).min(MARG);
        let b0 = bi - ml;
        let nb = (nbi + ml + mr) as usize;
        ccf[..nb * nl].fill(0.0);
        for s in 0..c.ns {
            if s & 3 == 0 && (c.poll)() {
                return Err(Abort);
            }
            step_spectrum(c, rd, f, pw, s, b0, b0 + nb as i32 - 1);
            {
                let a = &mut abuf[(s & (KBUF - 1)) * nb..][..nb];
                for j in 0..nb {
                    a[j] = pw[b0 as usize + j] * inv[b0 as usize + j];
                }
            }
            if s & (KBUF - 1) == KBUF - 1 || s == c.ns - 1 {
                let sa = s & !(KBUF - 1);
                for l in 0..nl {
                    let row = &mut ccf[l * nb..(l + 1) * nb];
                    let mut q = sa + ((sa ^ l) & 1);
                    while q <= s {
                        if !(q < l || q - l > 2 * (NSYM - 1)) {
                            let a = &abuf[(q & (KBUF - 1)) * nb..][..nb];
                            if NPRC[(q - l) / 2] == 1 {
                                for j in 0..nb {
                                    row[j] += a[j];
                                }
                            } else {
                                for j in 0..nb {
                                    row[j] -= a[j];
                                }
                            }
                        }
                        q += 2;
                    }
                }
            }
        }
        // peaks: the best ccf over the lags per bin, a local maximum over +-2 bins
        let (best, bl) = abuf.split_at_mut(nb);
        for j in 0..nb {
            let (mut m, mut lb) = (f32::MIN, 0usize);
            for l in 0..nl {
                let v = ccf[l * nb + j];
                if v > m {
                    m = v;
                    lb = l;
                }
            }
            best[j] = m * zs;
            bl[j] = lb as f32;
        }
        for j in ml as usize..(ml + nbi) as usize {
            let z = best[j];
            if z < ZMIN {
                continue;
            }
            let ok = (-2i32..=2).all(|k| {
                let jk = j as i32 + k;
                k == 0 || jk < 0 || jk >= nb as i32 || !(best[jk as usize] > z || (best[jk as usize] == z && k < 0))
            });
            if !ok {
                continue;
            }
            let lb = bl[j] as usize;
            let (mut fo, mut lo) = (0.0f32, 0.0f32);
            if j > 0 && j < nb - 1 {
                let (ym, y0, yp) = (ccf[lb * nb + j - 1], ccf[lb * nb + j], ccf[lb * nb + j + 1]);
                let den = ym - 2.0 * y0 + yp;
                if den < 0.0 {
                    fo = (0.5 * (ym - yp) / den).clamp(-0.5, 0.5);
                }
            }
            if lb > 0 && lb < nl - 1 {
                let (ym, y0, yp) = (ccf[(lb - 1) * nb + j], ccf[lb * nb + j], ccf[(lb + 1) * nb + j]);
                let den = ym - 2.0 * y0 + yp;
                if den < 0.0 {
                    lo = (0.5 * (ym - yp) / den).clamp(-0.5, 0.5);
                }
            }
            let fr = ((b0 + j as i32) as f32 + fo) * c.df;
            let tr = c.t0 + (lb as f32 + lo) * c.hs;
            cand_insert(c, fr, tr, z);
        }
        bi += bstep;
    }
    Ok(())
}

/// Power of x at the frequency whose Goertzel coefficient is `coef` (= 2 cos w).
#[inline]
fn goertzel(x: &[f32], coef: f32) -> f32 {
    let (mut s1, mut s2) = (0.0f32, 0.0f32);
    for &v in x {
        let s0 = v + coef * s1 - s2;
        s2 = s1;
        s1 = s0;
    }
    s1 * s1 + s2 * s2 - coef * s1 * s2
}

fn coef(f: f32, fs: f32) -> f32 {
    2.0 * sincos(core::f64::consts::TAU * f as f64 / fs as f64).1 as f32
}

/// Window [a, e) of symbol i for the start t (samples).
#[inline]
fn window(t: f32, nsps: f32, i: usize) -> (i32, i32) {
    (iround(t + i as f32 * nsps), iround(t + (i + 1) as f32 * nsps))
}

/// Stage 2 for one candidate: the best (start, frequency) and the data symbols' tone powers
/// s3[k][g] (k = the k-th data symbol in time, g = the tone above the sync tone, less 2).
/// Returns the start (samples), the sync tone frequency and the sync contrast: the sync tone's
/// mean power in the 63 sync symbols over its mean power in the 63 data symbols.
fn extract<S: SampleSource + ?Sized>(c: &mut Ctx, rd: &mut Reader<S>, cd: &Cand, spacing: f32, s3: &mut [[f32; 64]; 63]) -> Result<(f32, f32, f32), Abort> {
    let dstep = DTSTEP * c.fs;
    let t_lo = cd.t - (NDT / 2) as f32 * dstep;
    let mut cf = [0.0f32; NDF];
    for (m, x) in cf.iter_mut().enumerate() {
        *x = coef(cd.f + (m as f32 - (NDF / 2) as f32) * DFSTEP, c.fs);
    }
    let mut acc = [[0.0f32; NDF]; NDT];
    let mut tot = [[0.0f32; NDF]; NDT];
    for i in 0..NSYM {
        if (c.poll)() {
            return Err(Abort);
        }
        let a0 = window(t_lo, c.nsps, i).0;
        let span_end = window(t_lo + (NDT - 1) as f32 * dstep, c.nsps, i).1;
        let x = rd.span(a0, (span_end - a0) as usize);
        let sg = if NPRC[i] == 1 { 1.0 } else { -1.0 };
        for (k, (row, trow)) in acc.iter_mut().zip(tot.iter_mut()).enumerate() {
            let (a, e) = window(t_lo + k as f32 * dstep, c.nsps, i);
            let w = &x[(a - a0) as usize..(e - a0) as usize];
            for (m, (v, tv)) in row.iter_mut().zip(trow.iter_mut()).enumerate() {
                let p = goertzel(w, cf[m]);
                *v += sg * p;
                *tv += p;
            }
        }
    }
    let (mut bk, mut bm, mut best) = (0, 0, f32::MIN);
    for (k, row) in acc.iter().enumerate() {
        for (m, &v) in row.iter().enumerate() {
            if v > best {
                best = v;
                bk = k;
                bm = m;
            }
        }
    }
    let tb = tot[bk][bm];
    let contrast = if tb > best { (tb + best) / (tb - best) } else { f32::MAX };
    let t = t_lo + bk as f32 * dstep;
    let f = cd.f + (bm as f32 - (NDF / 2) as f32) * DFSTEP;
    let mut cg = [0.0f32; 64];
    for (g, x) in cg.iter_mut().enumerate() {
        *x = coef(f + (g + 2) as f32 * spacing, c.fs);
    }
    let mut k = 0;
    for i in 0..NSYM {
        if NPRC[i] == 1 {
            continue;
        }
        if (c.poll)() {
            return Err(Abort);
        }
        let (a, e) = window(t, c.nsps, i);
        let x = rd.span(a, (e - a) as usize);
        for g in 0..64 {
            s3[k][g] = goertzel(&x[..(e - a) as usize], cg[g]);
        }
        k += 1;
    }
    Ok((t, f, contrast))
}

/// WSJT-X ftrsdap.c's erasure-probability table (percent, before the x1.3), as in mfsk-core.
#[rustfmt::skip]
const PERR: [[f32; 8]; 8] = [
    [ 4.0,  9.0, 11.0, 13.0, 14.0, 14.0, 15.0, 15.0],
    [ 2.0, 20.0, 20.0, 30.0, 40.0, 50.0, 50.0, 50.0],
    [ 7.0, 24.0, 27.0, 40.0, 50.0, 50.0, 50.0, 50.0],
    [13.0, 25.0, 35.0, 46.0, 52.0, 70.0, 50.0, 50.0],
    [17.0, 30.0, 42.0, 54.0, 55.0, 64.0, 71.0, 70.0],
    [25.0, 39.0, 48.0, 57.0, 64.0, 66.0, 77.0, 77.0],
    [32.0, 45.0, 54.0, 63.0, 66.0, 75.0, 78.0, 83.0],
    [51.0, 58.0, 57.0, 66.0, 72.0, 77.0, 82.0, 86.0],
];
const TRIALS: usize = 1000;
const NHARD_EXIT: u32 = 41;
const NTOTAL_EXIT: f32 = 71.0;
const ND0: f32 = 81.0;
const R0: f32 = 0.87;
/// Acceptance beyond WSJT-X's gate, which let through about one false decode a minute from strong
/// non-JT65 signals (Q65, carriers) and from the sidelobes of strong JT65 ones.  Measured with
/// `hostcheck`: true decodes at the threshold (-23 dB) have up to 44 hard errors and a sync
/// contrast of 3.5 or more, and the contrast rises with the S/N as the hard errors fall (contrast
/// 12: under 8 errors; 16: none); the false ones had 43..51 hard errors, mostly with a contrast
/// of 25..230 (a tone keyed in step with the sync pattern by chance), some at 2.4..8.
const NHARD_MAX: u32 = 42;
const CONTRAST_MIN: f32 = 3.0;
/// above this contrast the hard errors allowed fall by 2 per unit of contrast, to `NHARD_STRONG`
const CONTRAST_STRONG: f32 = 12.0;
const NHARD_STRONG: u32 = 10;

/// The receiver's acceptance test of a codeword (see [`NHARD_MAX`]).
fn plausible(nhard: u32, contrast: f32) -> bool {
    let allowed = if contrast > CONTRAST_STRONG {
        (NHARD_MAX as f32 - 2.0 * (contrast - CONTRAST_STRONG)).max(NHARD_STRONG as f32)
    } else {
        NHARD_MAX as f32
    };
    contrast >= CONTRAST_MIN && nhard as f32 <= allowed
}

fn info_bytes(info: &[u8; 12]) -> [u8; 9] {
    let mut d = [0u8; 9];
    for i in 0..72 {
        if (info[i / 6] >> (5 - i % 6)) & 1 != 0 {
            d[i >> 3] |= 0x80 >> (i & 7);
        }
    }
    d
}

/// The channel tones (temporal data order) of an RS codeword in WSJT-X layout.
fn cw_tones(rs_sent: &[u8; 63]) -> [u8; 63] {
    let mut a = *rs_sent;
    interleave(&mut a);
    for x in a.iter_mut() {
        *x = gray6(*x);
    }
    a
}

/// A constant word (the same symbol 63 times) is an RS(63,12) codeword (none of the code's roots
/// is 1), and it is what a steady carrier on one data tone gives: never a message.  Every other
/// codeword differs from a constant one in at least 52 places, so no symbol appears more than 11
/// times in it.
fn constant(info: &[u8; 12]) -> bool {
    info.iter().all(|&s| s == info[0])
}

/// Hard decisions + RS, then the stochastic Chase search; the 12 info symbols if accepted.
/// The message symbols and the number of hard errors (channel symbols whose strongest tone is not
/// the codeword's).
fn rs_decode(rs: &Rs63_12, s3: &[[f32; 64]; 63], poll: &mut dyn FnMut() -> bool) -> Result<Option<([u8; 12], u32)>, Abort> {
    let mut sym = [0u8; 63];
    let mut sym2 = [0u8; 63];
    let mut conf = [0.0f32; 63];
    let mut rel = [0.0f32; 63];
    for k in 0..63 {
        let (mut bt, mut bp, mut st, mut sp, mut tot) = (0u8, f32::NEG_INFINITY, 0u8, f32::NEG_INFINITY, 0.0f32);
        for (g, &p) in s3[k].iter().enumerate() {
            tot += p;
            if p > bp {
                (st, sp) = (bt, bp);
                (bt, bp) = (g as u8, p);
            } else if p > sp {
                (st, sp) = (g as u8, p);
            }
        }
        sym[k] = inv_gray6(bt);
        sym2[k] = inv_gray6(st);
        conf[k] = if bp > 0.0 { ((bp - sp.max(0.0)) / bp).clamp(0.0, 1.0) } else { 0.0 };
        rel[k] = if tot > 0.0 { (bp / tot).clamp(0.0, 1.0) } else { 0.0 };
    }
    deinterleave(&mut sym);
    deinterleave(&mut sym2);
    deinterleave(&mut conf);
    deinterleave(&mut rel);
    if let Some((info, _)) = rs.decode_jt65_erasures(&sym, &[]) {
        if !constant(&info) {
            let sent = rs.encode_jt65(&info);
            return Ok(Some((info, (0..63).filter(|&i| sent[i] != sym[i]).count() as u32)));
        }
    }
    let nsum: f32 = rel.iter().sum();
    if nsum <= 0.0 {
        return Ok(None);
    }
    // positions from the least to the most reliable
    let mut order: Vec<usize> = (0..63).collect();
    order.sort_by(|&a, &b| rel[a].partial_cmp(&rel[b]).unwrap_or(core::cmp::Ordering::Equal));
    let thresh: Vec<f32> = order
        .iter()
        .enumerate()
        .map(|(i, &pos)| {
            let ii = ((7.999 * (1.0 - conf[pos]).clamp(0.0, 1.0)) as usize).min(7);
            let jj = ((62 - i) / 8).min(7);
            1.3 * PERR[ii][jj]
        })
        .collect();
    // the raw powers in the order a codeword's tones are looked up (getpp)
    let mut lcg = 1u32;
    let (mut pp1, mut pp2) = (0.0f32, 0.0f32);
    let mut best: Option<([u8; 12], u32, f32)> = None;
    let mut eras: Vec<u32> = Vec::with_capacity(Rs63_12::NROOTS);
    for trial in 0..TRIALS {
        if trial & 7 == 0 && poll() {
            return Err(Abort);
        }
        eras.clear();
        for (i, &pos) in order.iter().enumerate() {
            lcg = lcg.wrapping_mul(1_103_515_245).wrapping_add(12_345);
            let ir = (lcg / 65536) % 32768;
            let draw = (100 * ir) / 32768;
            if (draw as f32) < thresh[i] && eras.len() < Rs63_12::NROOTS {
                eras.push(pos as u32);
            }
        }
        let Some((info, _)) = rs.decode_jt65_erasures(&sym, &eras) else { continue };
        if constant(&info) {
            continue;
        }
        let sent = rs.encode_jt65(&info);
        let (mut nhard, mut nsoft) = (0u32, 0.0f32);
        for i in 0..63 {
            if sent[i] != sym[i] {
                nhard += 1;
                if sent[i] != sym2[i] {
                    nsoft += rel[i];
                }
            }
        }
        let ntotal = nhard as f32 + 63.0 * nsoft / nsum;
        let tones = cw_tones(&sent);
        let pp = tones.iter().enumerate().map(|(j, &t)| s3[j][t as usize]).sum::<f32>() / 63.0;
        if pp > pp1 {
            pp2 = pp1;
            pp1 = pp;
            best = Some((info, nhard, ntotal));
        } else if pp > pp2 && pp != pp1 {
            pp2 = pp;
        }
        if let Some((_, nh, nt)) = best {
            if nh <= NHARD_EXIT && nt <= NTOTAL_EXIT {
                break;
            }
        }
    }
    let Some((info, nhard, ntotal)) = best else { return Ok(None) };
    let rtt = if pp1 > 0.0 { pp2 / pp1 } else { 0.0 };
    if ntotal > ND0 || rtt > R0 {
        return Ok(None);
    }
    Ok(Some((info, nhard)))
}

/// Decode one ~60 s JT65 period.
///  - `submode`: 0..=2 = A..C
///  - `f_lo`, `f_hi`: search range for the sync tone frequency (Hz)
///  - `nominal_start_s`: the expected TX start in the audio (1.0 s for a capture that starts on the
///    minute); searched -1..+5 s around it; the capture should reach nominal + 52 s
///  - `work_bytes`: >= [`WORK_MIN`]: less takes more passes over the audio, same result
///  - `poll`: called every few ms of work; returning true stops the decode (decodes kept)
#[allow(clippy::too_many_arguments)]
pub fn decode<S: SampleSource + ?Sized>(
    src: &S,
    fs: u32,
    submode: u8,
    f_lo: f32,
    f_hi: f32,
    nominal_start_s: f32,
    maxout: usize,
    work_bytes: usize,
    poll: Poll,
) -> Vec<Decode> {
    let mut out: Vec<Decode> = Vec::new();
    if submode > 2 || !(6000..=8960).contains(&fs) || work_bytes < WORK_MIN || maxout == 0 {
        return out;
    }
    let spacing = tone_spacing(submode);
    let mut c = Ctx { poll, fs: fs as f32, nsps: 0.0, hs: 0.0, t0: 0.0, df: 0.0, nspsi: 0, nl: 0, ns: 0, cand: Vec::new() };
    c.nsps = c.fs / SYMBOL_RATE;
    c.nspsi = (c.nsps + 0.5) as usize;
    c.hs = 0.5 * c.nsps;
    c.t0 = (nominal_start_s + DT_LO) * c.fs;
    c.nl = ((DT_HI - DT_LO) * c.fs / c.hs) as usize + 1;
    c.ns = c.nl + 2 * (NSYM - 1);
    let nh = NFFT / 2;
    c.df = c.fs / NFFT as f32;
    let blo = ((f_lo / c.df + 0.999) as i32).max(10);
    // the top data tone must stay below fs/2 too
    let bhi = ((f_hi / c.df) as i32).min(nh as i32 - 10).min(((c.fs * 0.5 - 65.0 * spacing - 20.0) / c.df) as i32);
    if bhi < blo || c.nspsi > NFFT {
        return out;
    }
    let nflt = work_bytes / 4;
    let used = RDCAP + NFFT + 2 * (nh - 1) + 2 * (NFFT / 4 + 1) + nh / 2 + 2 * (nh + 2);
    if used + (16 + 2 * MARG as usize) * (c.nl + KBUF) > nflt {
        return out;
    }
    let fper = ((nflt - used) / (c.nl + KBUF)).min(nh - 2);
    let mut rd = Reader::new(src, RDCAP);
    {
        let mut f = Fft::new(NFFT);
        let mut pw = vec![0.0f32; nh + 2];
        let mut inv = vec![0.0f32; nh + 2];
        let mut abuf = vec![0.0f32; KBUF * fper];
        let mut ccf = vec![0.0f32; c.nl * fper];
        if sync_search(&mut c, &mut rd, &mut f, &mut pw, &mut inv, blo, bhi, &mut abuf, &mut ccf, fper as i32).is_err() {
            return out;
        }
    }

    let rs = Rs63_12::new();
    let mut s3 = vec![[0.0f32; 64]; 63];
    let s3: &mut [[f32; 64]; 63] = (&mut s3[..]).try_into().unwrap();
    let mut decoded: Vec<(f32, f32)> = Vec::new();
    let cands = c.cand.clone();
    for cd in cands.iter() {
        if out.len() >= maxout {
            break;
        }
        // a sidelobe of a signal decoded already
        if decoded.iter().any(|&(f, t)| (cd.f - f).abs() <= 2.0 * spacing + 3.0 * c.df && (cd.t - t).abs() < c.nsps) {
            continue;
        }
        let Ok((t, f, contrast)) = extract(&mut c, &mut rd, cd, spacing, s3) else { return out };
        let info = match rs_decode(&rs, s3, &mut *c.poll) {
            Err(_) => return out,
            Ok(None) => continue,
            Ok(Some((i, nhard))) if plausible(nhard, contrast) => i,
            Ok(Some(_)) => continue,
        };
        let Some(text) = jt72::unpack(&info_bytes(&info)) else { continue };
        decoded.push((cd.f, cd.t));
        if out.iter().any(|o| o.text == text) {
            continue;
        }
        // SNR in 2500 Hz from the decoded tones' power against the other tones'
        let tones = cw_tones(&rs.encode_jt65(&info));
        let (mut ps, mut pn) = (0.0f32, 0.0f32);
        for k in 0..63 {
            let tot: f32 = s3[k].iter().sum();
            let p = s3[k][tones[k] as usize];
            ps += p;
            pn += (tot - p) / 63.0;
        }
        let sig = (ps - pn).max(1e-3 * pn);
        let snr = if pn > 0.0 { 10.0 * log10f(sig / pn * SYMBOL_RATE / 2500.0) } else { 0.0 };
        out.push(Decode { text, freq_hz: f, dt_s: t / c.fs - nominal_start_s, snr_db: snr, quality: iround(cd.z * 10.0) });
    }
    // a decode whose tones overlap a much stronger one's (sync tones within 66 tone spacings) is
    // that signal's sidelobe read as a message, not a second station
    let keep: Vec<bool> = out
        .iter()
        .map(|d| !out.iter().any(|o| o.snr_db >= d.snr_db + OVERLAP_WEAKER_DB && (o.freq_hz - d.freq_hz).abs() <= 66.0 * spacing))
        .collect();
    let mut k = keep.iter();
    out.retain(|_| *k.next().unwrap());
    out
}

/// A decode this much weaker (dB) than another whose tones it overlaps is dropped.
const OVERLAP_WEAKER_DB: f32 = 6.0;

/// The 126 channel tones (0 = sync, 2..=65 data) of a message: a standard message if it is one,
/// else free text.
pub fn encode(msg: &str) -> Option<[u8; NSYM]> {
    let d = jt72::pack(msg)?;
    let mut info = [0u8; 12];
    for i in 0..72 {
        if (d[i >> 3] >> (7 - (i & 7))) & 1 != 0 {
            info[i / 6] |= 1 << (5 - i % 6);
        }
    }
    let tones = cw_tones(&Rs63_12::new().encode_jt65(&info));
    let mut out = [0u8; NSYM];
    let mut k = 0;
    for i in 0..NSYM {
        if NPRC[i] == 0 {
            out[i] = tones[k] + 2;
            k += 1;
        }
    }
    Some(out)
}

/// Tone spacing of a submode (0..=2 = A..C), Hz.
pub fn tone_spacing(submode: u8) -> f32 {
    NCH[submode as usize] as f32 * SYMBOL_RATE
}

pub const NSYMBOLS: usize = NSYM;
