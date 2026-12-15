// SPDX-License-Identifier: GPL-3.0-or-later
//! JT4 (A..G) decoder: a port of the IC-705 / IC-9700 JT4 app's `jt4dec.c` (its scalar code path,
//! operation for operation, so the decodes are the same), Fano path, no deep search.
//!
//! Signal model (WSJT-X lib/gen4.f90, jt4.f90): 206 4-FSK symbols at 11025/2520 baud,
//! tone = 2*data + sync, sync = npr(2:207) (inverted for some report messages), tone spacing
//! 4.375 Hz * (1,2,4,9,18,36,72) for A..G.  Data = the 72-bit JT message, K=32 r=1/2
//! convolutional code (103 bits with the tail), bit-reversal interleave, Fano decoding with the
//! getmet4 metric table.
//!
//! Receiver (the app's streaming design, WSJT-X structure):
//!  1. noise spectrum from a sparse pre-pass;
//!  2. half-symbol-step spectrogram (symbol-length window, zero-padded FFT) streamed from the
//!     audio, sync CCF against npr accumulated on the fly for every (tone-0 bin, lag) pair (xcor4
//!     metric, noise-normalised); frequency blocks that do not fit the work area take extra passes;
//!  3. per sync candidate: coherent per-symbol tone correlation (decode4 style) on a 3 (dt) x 5 (df)
//!     refinement grid, from block prefix sums of 20 continuous-phase mixers; all candidates that
//!     fit are extracted in one sequential read; soft symbols -> extract4 normalisation ->
//!     deinterleave -> Fano (10000 cycles / bit) -> unpack.
//!
//! Derived from WSJT-X (C) K1JT et al., GPL-3.0.

use crate::fano::{conv_encode, Fano, FanoResult};
use crate::util::{iround, log10f, sincos, sqrtf, Reader};
use crate::{jt72, Decode, Poll};
use alloc::vec;
use alloc::vec::Vec;
use q65beacon::SampleSource;

const NSYM: usize = 206;
const NFFT_A: usize = 4096; // sync FFT for JT4A: 1.95 Hz bins (tones 4.375 Hz apart)
const NFFT_WIDE: usize = 2048; // B..G: 3.9 Hz bins
const BAUD: f32 = 11025.0 / 2520.0;
const MAXC: usize = 10; // sync candidates kept
const MAXFAIL: i32 = 40; // failed Fano runs per call
const NDT: usize = 3; // time refinement trials (+-DTSTEP)
const NDF: usize = 5; // frequency refinement trials (+-2*DFSTEP)
const NTR: usize = NDT * NDF;
const NTRY: usize = 3; // Fano attempts per candidate (best in-parity energy first)
const RING: usize = 48; // block prefix-sum ring: a symbol is 46 blocks (+1 for the start)
const NMIX: usize = NDF * 4; // mixers per candidate
const KBUF: usize = 4; // sync steps buffered before the CCF rows are updated
const MARG: i32 = 2; // bins a frequency block computes beyond its edge
const RDCAP: usize = 2048; // reader cache (samples)
const ZMIN: f32 = 5.0; // minimum sync z-score to attempt a decode
const DFSTEP: f32 = 0.6; // Hz
const DT0: i32 = (NDT / 2) as i32;
const DF0: i32 = (NDF / 2) as i32;
const DTSTEP: f32 = 0.03; // s
const FANO_LIMIT: u32 = 10000;
/// Start-time search window around the nominal start (s); +5 s so EME echoes are still found.
pub const DT_LO: f32 = -1.0;
pub const DT_HI: f32 = 5.0;
/// The work area the receiver gives the decoder; less means more passes, same result.
pub const WORK_MIN: usize = 96 * 1024;

/// WSJT-X jt4.f90 npr(1:207); TX symbol i (0-based) uses npr[i+1]
#[rustfmt::skip]
static NPR: [u8; 207] = [
  0,0,0,0,1,1,0,0,0,1,1,0,1,1,0,0,1,0,1,0,0,0,0,0,0,0,1,1,0,0,
  0,0,0,0,0,0,0,0,0,0,1,0,1,1,0,1,1,0,1,0,1,1,1,1,1,0,1,0,0,0,
  1,0,0,1,0,0,1,1,1,1,1,0,0,0,1,0,1,0,0,0,1,1,1,1,0,1,1,0,0,1,
  0,0,0,1,1,0,1,0,1,0,1,0,1,0,1,1,1,1,1,0,1,0,1,0,1,1,0,1,0,1,
  0,1,1,1,0,0,1,0,1,1,0,1,1,1,1,0,0,0,0,1,1,0,1,1,0,0,0,1,1,1,
  0,1,1,1,0,1,1,1,0,0,1,0,0,0,1,1,0,1,1,0,0,1,0,0,0,1,1,1,1,1,
  1,0,0,1,1,0,0,0,0,1,1,0,0,0,1,0,1,1,0,1,1,1,1,0,1,0,1,
];
const NCH: [i32; 7] = [1, 2, 4, 9, 18, 36, 72];

#[derive(Clone, Copy, Default)]
struct Cand {
    f: f32,
    t: f32,
    z: f32,
    flip: u8,
}

/// Real FFT of size n as a complex FFT of size m = n/2 (`fftc_t`).
pub(crate) struct Fft {
    n: usize,
    m: usize,
    z: Vec<f32>,
    twr: Vec<f32>,
    twi: Vec<f32>,
    ur: Vec<f32>,
    ui: Vec<f32>,
    rev: Vec<u16>,
}

/// exp(-i*2*pi*k/n) for 0 <= k < n/2 from the quarter-wave sine table
#[inline]
fn tw(q: &[f32], n: usize, k: usize) -> (f32, f32) {
    let n4 = n >> 2;
    if k <= n4 {
        (q[n4 - k], -q[k])
    } else {
        (-q[k - n4], -q[(n >> 1) - k])
    }
}

impl Fft {
    pub(crate) fn new(n: usize) -> Self {
        let m = n / 2;
        let q = crate::util::fft_table(n);
        let mut twr = vec![0.0; m - 1];
        let mut twi = vec![0.0; m - 1];
        let mut h = 1;
        while h < m {
            for s0 in 0..h {
                let (c, s) = tw(&q, n, s0 * (n / (2 * h)));
                twr[h - 1 + s0] = c;
                twi[h - 1 + s0] = s;
            }
            h <<= 1;
        }
        let mut ur = vec![0.0; n / 4 + 1];
        let mut ui = vec![0.0; n / 4 + 1];
        for k in 0..=n / 4 {
            let (c, s) = tw(&q, n, k);
            ur[k] = c;
            ui[k] = s;
        }
        let mut rev = vec![0u16; m];
        for (i, r) in rev.iter_mut().enumerate() {
            let mut v = 0;
            let (mut b, mut k) = (1, m >> 1);
            while b < m {
                if i & b != 0 {
                    v |= k;
                }
                b <<= 1;
                k >>= 1;
            }
            *r = v as u16;
        }
        Fft { n, m, z: vec![0.0; n], twr, twi, ur, ui, rev }
    }

    /// Power spectrum of x[0..cnt) zero-padded to n points: pw[k] = |X[k]|^2 for k0 <= k <= k1
    /// (other entries of pw[0..=m] are undefined).
    pub(crate) fn spectrum(&mut self, x: &[f32], cnt: usize, pw: &mut [f32], k0: i32, k1: i32) {
        let m = self.m;
        let z = &mut self.z;
        z.fill(0.0);
        let mut i = 0;
        while i + 1 < cnt {
            let d = 2 * self.rev[i >> 1] as usize;
            z[d] = x[i];
            z[d + 1] = x[i + 1];
            i += 2;
        }
        if i < cnt {
            z[2 * self.rev[i >> 1] as usize] = x[i];
        }
        // stages 1 and 2 (twiddles 1 and -j: no products)
        let mut i = 0;
        while i < 2 * m {
            let p = &mut z[i..i + 8];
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
        // stages with half-length h >= 4
        let mut h = 4;
        while h < m {
            let wr = &self.twr[h - 1..];
            let wi = &self.twi[h - 1..];
            let mut i0 = 0;
            while i0 < m {
                let (a, b) = z[2 * i0..2 * i0 + 4 * h].split_at_mut(2 * h);
                for s in 0..h {
                    let tr = b[2 * s] * wr[s] - b[2 * s + 1] * wi[s];
                    let ti = b[2 * s] * wi[s] + b[2 * s + 1] * wr[s];
                    b[2 * s] = a[2 * s] - tr;
                    b[2 * s + 1] = a[2 * s + 1] - ti;
                    a[2 * s] += tr;
                    a[2 * s + 1] += ti;
                }
                i0 += 2 * h;
            }
            h <<= 1;
        }
        // untangle the pairs (k, m-k) that hold a wanted bin
        let mi = m as i32;
        let (mut lo, mut hi) = (mi, 0);
        if k0 <= mi / 2 {
            lo = k0.max(1);
            hi = k1.min(mi / 2);
        }
        if k1 >= mi / 2 {
            let l2 = mi - k1.min(mi - 1);
            let h2 = mi - k0.max(mi / 2);
            lo = lo.min(l2);
            hi = hi.max(h2);
        }
        let mut k = lo;
        while k <= hi {
            let ku = k as usize;
            let k2 = m - ku;
            let (wr, wi) = (self.ur[ku], self.ui[ku]);
            let (ar, ai, br, bi) = (z[2 * ku], z[2 * ku + 1], z[2 * k2], z[2 * k2 + 1]);
            let er = 0.5 * (ar + br);
            let ei = 0.5 * (ai - bi);
            let dr = 0.5 * (ar - br);
            let di = 0.5 * (ai + bi);
            let tr = wr * dr - wi * di;
            let ti = wr * di + wi * dr;
            let (xr, xi, yr, yi) = (er + ti, ei - tr, er - ti, ei + tr);
            pw[ku] = xr * xr + xi * xi;
            pw[k2] = yr * yr + yi * yi; // after pw[k]: at k = m/2 this one stays
            k += 1;
        }
        if k0 == 0 {
            pw[0] = (z[0] + z[1]) * (z[0] + z[1]);
        }
        if k1 == mi {
            pw[m] = (z[0] - z[1]) * (z[0] - z[1]);
        }
    }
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
    mode4: i32,
    toff: [i32; 4],
    cand: Vec<Cand>,
}

#[derive(Debug)]
enum Stop {
    Abort,
}

fn cand_insert(c: &mut Ctx, f: f32, t: f32, z: f32, flip: u8) {
    let mut i = 0;
    while i < c.cand.len() {
        // the same signal found twice (block edge / sidelobe)
        let dfr = (c.cand[i].f - f).abs();
        let dtt = (c.cand[i].t - t).abs();
        if c.cand[i].flip == flip && dfr < 2.5 * c.df && dtt < 1.5 * c.hs {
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
    c.cand.insert(i, Cand { f, t, z, flip });
    c.cand.truncate(MAXC);
}

/// Power spectrum of the symbol-length window starting at step s: pw[k0..=k1]
fn step_spectrum<S: SampleSource + ?Sized>(c: &Ctx, rd: &mut Reader<S>, f: &mut Fft, pw: &mut [f32], s: usize, k0: i32, k1: i32) {
    let v = c.t0 + s as f32 * c.hs;
    let a = (v + if v >= 0.0 { 0.5 } else { -0.5 }) as i32;
    let x = rd.span(a, c.nspsi);
    f.spectrum(x, c.nspsi, pw, k0, k1);
}

/// row[j] += (neg ? -a[j] : a[j]) for one or two buffered steps, in step order
fn row_add(row: &mut [f32], a1: &[f32], neg1: bool, a2: Option<(&[f32], bool)>) {
    for j in 0..row.len() {
        let mut r = row[j];
        if neg1 {
            r -= a1[j];
        } else {
            r += a1[j];
        }
        if let Some((a2, neg2)) = a2 {
            if neg2 {
                r -= a2[j];
            } else {
                r += a2[j];
            }
        }
        row[j] = r;
    }
}

/// 1 + 2: the sync search.  abuf: KBUF*fper floats, ccf: nl*fper floats.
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
) -> Result<(), Stop> {
    // --- noise spectrum (sparse pre-pass, smoothed over +-8 bins) ---
    {
        let bn = bhi + c.toff[3]; // last bin whose noise level is used
        let kn = bn + 8;
        let mut nst = 0;
        inv[..=kn as usize].fill(0.0);
        let mut s = 0;
        while s < c.ns {
            if (c.poll)() {
                return Err(Stop::Abort);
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
            // moving average -> pw[]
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
    // --- streamed sync CCF, one pass per frequency block ---
    let zs = 1.0f32 / (1.58 * 14.3527); // 1/(std(a)*sqrt(206))
    let (t1, t2, t3) = (c.toff[1], c.toff[2], c.toff[3]);
    // A block that does not reach the band edge also computes MARG bins beyond it, so the peak test
    // and the frequency interpolation at a block edge see the same neighbours as inside a block.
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
                return Err(Stop::Abort);
            }
            step_spectrum(c, rd, f, pw, s, b0, b0 + nb as i32 - 1 + t3);
            for j in b0 as usize..b0 as usize + nb + t3 as usize {
                pw[j] *= inv[j];
            }
            {
                let a = &mut abuf[(s & (KBUF - 1)) * nb..][..nb];
                let p = &pw[b0 as usize..];
                for j in 0..nb {
                    let (v0, v1, v2, v3) = (p[j], p[j + t1 as usize], p[j + t2 as usize], p[j + t3 as usize]);
                    a[j] = (if v1 > v3 { v1 } else { v3 }) - (if v0 > v2 { v0 } else { v2 });
                }
            }
            // every KBUF steps: add the buffered steps to their lag rows (step s feeds the lags L
            // with s-L even, 0 <= s-L <= 2*(NSYM-1); sign from the sync vector)
            if s & (KBUF - 1) == KBUF - 1 || s == c.ns - 1 {
                let sa = s & !(KBUF - 1);
                for l in 0..nl {
                    let mut a1: Option<(usize, bool)> = None;
                    let mut a2: Option<(usize, bool)> = None;
                    let mut q = sa + ((sa ^ l) & 1);
                    while q <= s {
                        if !(q < l || q - l > 2 * (NSYM - 1)) {
                            let e = ((q & (KBUF - 1)) * nb, NPR[(q - l) / 2 + 1] == 0);
                            if a1.is_none() {
                                a1 = Some(e);
                            } else {
                                a2 = Some(e);
                            }
                        }
                        q += 2;
                    }
                    if let Some((o1, n1)) = a1 {
                        row_add(&mut ccf[l * nb..(l + 1) * nb], &abuf[o1..o1 + nb], n1, a2.map(|(o2, n2)| (&abuf[o2..o2 + nb], n2)));
                    }
                }
            }
        }
        // peaks: best |ccf| over lag per bin, local max over +-2 bins
        let (best, bl) = abuf.split_at_mut(nb);
        for j in 0..nb {
            // best[j] = signed z at the best lag
            let (mut m, mut sv, mut lb) = (0.0f32, 0.0f32, 0usize);
            for l in 0..nl {
                let v = ccf[l * nb + j];
                let av = if v < 0.0 { -v } else { v };
                if av > m {
                    m = av;
                    sv = v;
                    lb = l;
                }
            }
            best[j] = sv * zs;
            bl[j] = lb as f32;
        }
        for j in ml as usize..(ml + nbi) as usize {
            // local max among same-polarity neighbours only: a signal's tone-shifted alias
            // (opposite sync polarity, ~75% CCF) must not suppress it
            let lb = bl[j] as usize;
            let z = if best[j] < 0.0 { -best[j] } else { best[j] };
            if z < ZMIN {
                continue;
            }
            let sg = if best[j] < 0.0 { -1.0f32 } else { 1.0 };
            let mut ok = true;
            for k in -2i32..=2 {
                if !ok {
                    break;
                }
                let jk = j as i32 + k;
                if k != 0 && jk >= 0 && jk < nb as i32 {
                    let zn = sg * best[jk as usize];
                    if zn > z || (zn == z && k < 0) {
                        ok = false;
                    }
                }
            }
            if !ok {
                continue;
            }
            let flip = (sg < 0.0) as u8;
            let (mut fo, mut lo) = (0.0f32, 0.0f32);
            if j > 0 && j < nb - 1 {
                let ym = sg * ccf[lb * nb + j - 1];
                let y0 = sg * ccf[lb * nb + j];
                let yp = sg * ccf[lb * nb + j + 1];
                let den = ym - 2.0 * y0 + yp;
                if den < 0.0 {
                    fo = (0.5 * (ym - yp) / den).clamp(-0.5, 0.5);
                }
            }
            if lb > 0 && lb < nl - 1 {
                let ym = sg * ccf[(lb - 1) * nb + j];
                let y0 = sg * ccf[lb * nb + j];
                let yp = sg * ccf[(lb + 1) * nb + j];
                let den = ym - 2.0 * y0 + yp;
                if den < 0.0 {
                    lo = (0.5 * (ym - yp) / den).clamp(-0.5, 0.5);
                }
            }
            let fr = ((b0 + j as i32) as f32 + fo) * c.df;
            let tr = c.t0 + (lb as f32 + lo) * c.hs;
            cand_insert(c, fr, tr, z, flip);
        }
        bi += bstep;
    }
    Ok(())
}

/// Per candidate extraction state (`cst_t`).
struct Cst {
    wr: [f32; NMIX],
    wi: [f32; NMIX],
    pr: [f32; NMIX],
    pi: [f32; NMIX],
    ar: [f32; NMIX],
    ai: [f32; NMIX],
    /// prefix sums at block ends: re x NMIX, im x NMIX, per ring slot
    cum: Vec<f32>,
    soft: Vec<f32>,
    nacc: [f32; NTR],
    eacc: [f32; NTR],
    psacc: [f32; NTR],
    s0: i32,
    nblk: i32,
    i0: i32,
    off: i32,
    nexti: [usize; NDT],
}

/// Bytes of one candidate's extraction state (for the work budget).
const CST_BYTES: usize = 4 * (6 * NMIX + RING * 2 * NMIX + NTR * NSYM + 3 * NTR + 7);

impl Cst {
    fn new() -> Self {
        Cst {
            wr: [0.0; NMIX],
            wi: [0.0; NMIX],
            pr: [0.0; NMIX],
            pi: [0.0; NMIX],
            ar: [0.0; NMIX],
            ai: [0.0; NMIX],
            cum: vec![0.0; RING * 2 * NMIX],
            soft: vec![0.0; NTR * NSYM],
            nacc: [0.0; NTR],
            eacc: [0.0; NTR],
            psacc: [0.0; NTR],
            s0: 0,
            nblk: 0,
            i0: 0,
            off: 0,
            nexti: [0; NDT],
        }
    }
}

fn make_j0() -> [u8; NSYM] {
    let mut j0 = [0u8; NSYM];
    let mut k = 0;
    for i in 0..256u32 {
        let n = (i as u8).reverse_bits() as usize;
        if n <= 205 {
            j0[k] = n as u8;
            k += 1;
        }
    }
    j0
}

/// One block of B samples through the NMIX continuous-phase mixers; prefix sums -> cum[slot]
fn mix_block(w: &mut Cst, x: &[f32], bl: usize, slot: usize) {
    let cum = &mut w.cum[slot * 2 * NMIX..(slot + 1) * 2 * NMIX];
    for k in 0..NMIX {
        let (mut ar, mut ai, mut r, mut im) = (w.ar[k], w.ai[k], w.pr[k], w.pi[k]);
        let (cr, ci) = (w.wr[k], w.wi[k]);
        for &xv in &x[..bl] {
            ar += xv * r;
            ai += xv * im;
            let nr = r * cr - im * ci;
            im = r * ci + im * cr;
            r = nr;
        }
        // keep |p| = 1
        let g = 1.5 - 0.5 * (r * r + im * im);
        w.pr[k] = r * g;
        w.pi[k] = im * g;
        w.ar[k] = ar;
        w.ai[k] = ai;
        cum[k] = ar;
        cum[NMIX + k] = ai;
    }
}

/// 3a: coherent extraction on the dt x df grid for the candidates in one sequential read
fn extract<S: SampleSource + ?Sized>(c: &mut Ctx, rd: &mut Reader<S>, cds: &[Cand], ws: &mut [Cst]) -> Result<(), Stop> {
    let bl = (c.fs / 200.0 + 0.5) as i32; // 5 ms blocks
    let dstep = (DTSTEP * c.fs / bl as f32 + 0.5) as i32 * bl;
    let mut gmin = 0i32;
    for (q, (cd, w)) in cds.iter().zip(ws.iter_mut()).enumerate() {
        w.s0 = (cd.t - (DT0 * dstep) as f32) as i32 - bl;
        w.nblk = ((NSYM as f32 * c.nsps + (2 * DT0 * dstep) as f32 + 3.0 * bl as f32) / bl as f32) as i32 + 1;
        for k in 0..NMIX {
            let f = cd.f + ((k / 4) as i32 - DF0) as f32 * DFSTEP + (k & 3) as f32 * c.mode4 as f32 * BAUD;
            let (sn, cs) = sincos(-6.283185307179586 * f as f64 / c.fs as f64);
            w.wr[k] = cs as f32;
            w.wi[k] = sn as f32;
            w.pr[k] = 1.0;
            w.pi[k] = 0.0;
            w.ar[k] = 0.0;
            w.ai[k] = 0.0;
            w.cum[k] = 0.0;
            w.cum[NMIX + k] = 0.0;
        }
        w.nacc = [0.0; NTR];
        w.eacc = [0.0; NTR];
        w.psacc = [0.0; NTR];
        w.nexti = [0; NDT];
        if q == 0 || w.s0 < gmin {
            gmin = w.s0;
        }
    }
    let mut nsteps = 0;
    for w in ws.iter_mut().take(cds.len()) {
        w.i0 = (w.s0 - gmin) / bl;
        w.off = (w.s0 - gmin) % bl;
        nsteps = nsteps.max(w.i0 + w.nblk);
    }
    for i in 0..nsteps {
        if i & 31 == 0 && (c.poll)() {
            return Err(Stop::Abort);
        }
        let x = rd.span(gmin + i * bl, 2 * bl as usize);
        for (cd, w) in cds.iter().zip(ws.iter_mut()) {
            let blk = i - w.i0;
            if blk < 0 || blk >= w.nblk {
                continue;
            }
            mix_block(w, &x[w.off as usize..], bl as usize, ((blk + 1) as usize) % RING);
            // windows completed by this block
            for k in 0..NDT {
                while w.nexti[k] < NSYM {
                    let si = w.nexti[k];
                    let st = cd.t + ((k as i32 - DT0) * dstep) as f32 + si as f32 * c.nsps - w.s0 as f32;
                    let wb = (st / bl as f32 + 0.5) as i32;
                    let we = ((st + c.nsps) / bl as f32 + 0.5) as i32;
                    let sb = (NPR[si + 1] ^ cd.flip) as usize;
                    if we > blk + 1 {
                        break;
                    }
                    let eo = (we as usize % RING) * 2 * NMIX;
                    let so = (wb as usize % RING) * 2 * NMIX;
                    for m in 0..NDF {
                        let mut p = [0.0f32; 4];
                        for (t, pt) in p.iter_mut().enumerate() {
                            let dr = w.cum[eo + m * 4 + t] - w.cum[so + m * 4 + t];
                            let di = w.cum[eo + NMIX + m * 4 + t] - w.cum[so + NMIX + m * 4 + t];
                            *pt = dr * dr + di * di;
                        }
                        let tr = k * NDF + m;
                        w.soft[tr * NSYM + si] = p[2 + sb] - p[sb];
                        w.psacc[tr] += p[2 + sb] + p[sb];
                        w.nacc[tr] += p[1 - sb] + p[3 - sb];
                        w.eacc[tr] += p[2 + sb] + p[sb] - p[1 - sb] - p[3 - sb];
                    }
                    w.nexti[k] += 1;
                }
            }
        }
    }
    Ok(())
}

/// 3b: Fano on the best trials of one extracted candidate.
#[allow(clippy::too_many_arguments)]
fn try_candidate(c: &mut Ctx, cd: &Cand, w: &Cst, fano: &mut Fano, j0: &[u8; NSYM], nominal: f32, nfail: &mut i32) -> Result<Option<Decode>, Stop> {
    let bl = (c.fs / 200.0 + 0.5) as i32;
    let dstep = (DTSTEP * c.fs / bl as f32 + 0.5) as i32 * bl;
    // order the trials by in-parity energy
    let mut order = [0usize; NTR];
    for (k, o) in order.iter_mut().enumerate() {
        *o = k;
    }
    for k in 1..NTR {
        let v = order[k];
        let mut j = k;
        while j > 0 && w.eacc[order[j - 1]] < w.eacc[v] {
            order[j] = order[j - 1];
            j -= 1;
        }
        order[j] = v;
    }
    let mut sym = [0i8; NSYM];
    let mut data = [0u8; 13];
    for &tr in order.iter().take(NTRY.min(NTR)) {
        let soft = &w.soft[tr * NSYM..(tr + 1) * NSYM];
        let mut mean = 0.0f32;
        for &v in soft {
            mean += v;
        }
        mean /= NSYM as f32;
        let mut sq = 0.0f32;
        for &v in soft {
            let dd = v - mean;
            sq += dd * dd;
        }
        let rms = sqrtf(sq / NSYM as f32);
        if !(rms > 0.0) {
            continue;
        }
        let sc = 30.0 / rms;
        for i in 0..NSYM {
            // deinterleave while quantising
            let v = iround((soft[j0[i] as usize] - mean) * sc).clamp(-127, 127);
            sym[i] = v as i8;
        }
        if *nfail >= MAXFAIL {
            return Ok(None);
        }
        let rc = fano.decode(&sym, 72 + 31, FANO_LIMIT, &mut data, &mut *c.poll);
        match rc {
            FanoResult::Aborted => return Err(Stop::Abort),
            FanoResult::CycleLimit => {
                *nfail += 1;
                continue;
            }
            FanoResult::Ok => {}
        }
        let Some(msg) = jt72::unpack(&data) else { continue };
        data[9..13].fill(0);
        let mut cbits = [0u8; NSYM];
        conv_encode(&data, 72 + 31, &mut cbits);
        let mut cb = [0u8; NSYM];
        for i in 0..NSYM {
            cb[j0[i] as usize] = cbits[i]; // interleave
        }
        // mean power of the decoded tones: sum of 0.5*(psum +- soft)
        let mut ps = 0.0f32;
        for i in 0..NSYM {
            ps += (if cb[i] != 0 { 0.5 } else { -0.5 }) * soft[i];
        }
        ps = (ps + 0.5 * w.psacc[tr]) / NSYM as f32;
        let nn = w.nacc[tr] / (2 * NSYM) as f32;
        let mut sig = ps - nn;
        if sig < 1e-3 * nn {
            sig = 1e-3 * nn;
        }
        let snr = if nn > 0.0 { 10.0 * log10f(sig / nn * BAUD / 2500.0) } else { 0.0 };
        return Ok(Some(Decode {
            text: msg,
            freq_hz: cd.f + ((tr % NDF) as i32 - DF0) as f32 * DFSTEP,
            dt_s: (cd.t + ((((tr / NDF) as i32) - DT0) * dstep) as f32) / c.fs - nominal,
            snr_db: snr,
            quality: iround(cd.z * 10.0),
        }));
    }
    Ok(None)
}

/// Decode one ~60 s JT4 period.
///  - `src`: audio at 6000..8960 Hz (8000 expected)
///  - `submode`: 0..=6 = A..G
///  - `f_lo`, `f_hi`: search range for the tone 0 frequency (Hz)
///  - `nominal_start_s`: the expected TX start in the audio (1.0 s for a capture that starts on the
///    minute); searched -1..+5 s around it; the capture should reach nominal + 52 s
///  - `work_bytes`: the work area, >= [`WORK_MIN`] (240 KiB on the radio): less takes more passes
///  - `poll`: called every few ms of work; returning true stops the decode (what was decoded is kept)
///
/// The decodes come in try order (strongest sync first), one per distinct message.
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
    if submode > 6 || !(6000..=8960).contains(&fs) || work_bytes < WORK_MIN || maxout == 0 {
        return out;
    }
    let mut c = Ctx {
        poll,
        fs: fs as f32,
        nsps: 0.0,
        hs: 0.0,
        t0: 0.0,
        df: 0.0,
        nspsi: 0,
        nl: 0,
        ns: 0,
        mode4: NCH[submode as usize],
        toff: [0; 4],
        cand: Vec::new(),
    };
    c.nsps = c.fs / BAUD;
    c.nspsi = (c.nsps + 0.5) as usize;
    c.hs = 0.5 * c.nsps;
    c.t0 = (nominal_start_s + DT_LO) * c.fs;
    c.nl = ((DT_HI - DT_LO) * c.fs / c.hs) as usize + 1;
    c.ns = c.nl + 2 * (NSYM - 1);
    let nfft = if c.mode4 == 1 { NFFT_A } else { NFFT_WIDE };
    let nh = nfft / 2;
    if c.nspsi > nfft {
        return out;
    }
    c.df = c.fs / nfft as f32;
    for i in 0..4 {
        c.toff[i] = iround(i as f32 * c.mode4 as f32 * BAUD / c.df);
    }
    let blo = ((f_lo / c.df + 0.999) as i32).max(10);
    let bhi = ((f_hi / c.df) as i32).min(nh as i32 - 10 - c.toff[3]);
    if bhi < blo {
        return out;
    }

    // the work area as the app lays it out (floats): reader, FFT set, two spectra, then the CCF
    let nflt = work_bytes / 4;
    let used = RDCAP + nfft + 2 * (nh - 1) + 2 * (nfft / 4 + 1) + nh / 2 + 2 * (nh + 2);
    if used + (16 + 2 * MARG as usize) * (c.nl + KBUF) > nflt {
        return out;
    }
    let fper = ((nflt - used) / (c.nl + KBUF)).min(nh - 2);
    let mut rd = Reader::new(src, RDCAP);
    {
        let mut f = Fft::new(nfft);
        debug_assert!(f.n == nfft);
        let mut pw = vec![0.0f32; nh + 2];
        let mut inv = vec![0.0f32; nh + 2];
        let mut abuf = vec![0.0f32; KBUF * fper];
        let mut ccf = vec![0.0f32; c.nl * fper];
        if sync_search(&mut c, &mut rd, &mut f, &mut pw, &mut inv, blo, bhi, &mut abuf, &mut ccf, fper as i32).is_err() {
            return out;
        }
    }

    // stage 2 reuses everything after the reader buffer
    let cap = ((work_bytes - 4 * RDCAP - 10 * 1024) / CST_BYTES).clamp(1, MAXC);
    let j0 = make_j0();
    let mut fano = Fano::new();
    let mut dec_ft: Vec<(f32, f32)> = Vec::new();
    let mut nfail = 0;
    // A JT4 signal also syncs with opposite polarity (~75% CCF) one tone spacing below and above,
    // and those aliases again one further out: a chain f+n*sp with alternating polarity.  Try first
    // the candidates deepest inside such a chain (z order otherwise).
    {
        let sp = c.mode4 as f32 * BAUD;
        let nc = c.cand.len();
        let mut dep = [0usize; MAXC];
        for k in 0..nc {
            let mut dd = [0usize; 2];
            for (side, d) in dd.iter_mut().enumerate() {
                let (mut cur, mut n) = (k, 0);
                loop {
                    let mut nx = None;
                    for j in 0..nc {
                        let df = c.cand[j].f - c.cand[cur].f - if side == 1 { sp } else { -sp };
                        let dt = c.cand[j].t - c.cand[cur].t;
                        if c.cand[j].flip != c.cand[cur].flip && df < 1.5 * c.df && df > -1.5 * c.df && dt < c.hs && dt > -c.hs {
                            nx = Some(j);
                            break;
                        }
                    }
                    match nx {
                        Some(j) if n < MAXC => {
                            cur = j;
                            n += 1;
                        }
                        _ => break,
                    }
                }
                *d = n;
            }
            dep[k] = dd[0].min(dd[1]);
        }
        for k in 1..nc {
            // stable sort by depth, z order kept
            let v = c.cand[k];
            let dv = dep[k];
            let mut j = k;
            while j > 0 && dep[j - 1] < dv {
                c.cand[j] = c.cand[j - 1];
                dep[j] = dep[j - 1];
                j -= 1;
            }
            c.cand[j] = v;
            dep[j] = dv;
        }
    }
    // candidates in try order, as many per pass as fit; a candidate is skipped when it is a
    // sidelobe / tone-shifted alias of a signal already decoded (checked again at its turn)
    let mut ws: Vec<Cst> = Vec::new();
    let near = |c: &Ctx, cd: &Cand, dec: &[(f32, f32)]| {
        dec.iter().any(|&(f, t)| (cd.f - f).abs() <= 3.0 * c.mode4 as f32 * BAUD + 3.0 * c.df && (cd.t - t).abs() < 2.0 * c.nsps)
    };
    let mut i = 0;
    let cands = c.cand.clone();
    while i < cands.len() && out.len() < maxout {
        let mut grp: Vec<Cand> = Vec::new();
        while i < cands.len() && grp.len() < cap {
            if !near(&c, &cands[i], &dec_ft) {
                grp.push(cands[i]);
            }
            i += 1;
        }
        if grp.is_empty() || nfail >= MAXFAIL {
            break;
        }
        while ws.len() < grp.len() {
            ws.push(Cst::new());
        }
        if extract(&mut c, &mut rd, &grp, &mut ws).is_err() {
            return out;
        }
        for (g, cd) in grp.iter().enumerate() {
            if out.len() >= maxout {
                break;
            }
            if near(&c, cd, &dec_ft) {
                continue;
            }
            if nfail >= MAXFAIL {
                return out;
            }
            match try_candidate(&mut c, cd, &ws[g], &mut fano, &j0, nominal_start_s, &mut nfail) {
                Err(_) => return out,
                Ok(None) => continue,
                Ok(Some(r)) => {
                    if dec_ft.len() < MAXC {
                        dec_ft.push((cd.f, cd.t));
                    }
                    if !out.iter().any(|o| o.text == r.text) {
                        out.push(r);
                    }
                }
            }
        }
    }
    out
}

/// The 206 tones (0..3) of a message: a standard message if it is one, else free text (WSJT-X
/// gen4: the sync is inverted when a '-' at character 9 or later is followed by 0..3).
pub fn encode(msg: &str) -> Option<[u8; NSYM]> {
    let m = msg.to_ascii_uppercase();
    let m: alloc::string::String = m.split_whitespace().collect::<Vec<_>>().join(" ");
    let d = jt72::pack(&m)?;
    let inv = m.find('-').is_some_and(|i| i + 1 >= 9 && m.as_bytes().get(i + 1).is_some_and(|c| (b'0'..=b'3').contains(c)));
    let mut data = [0u8; 13];
    data[..9].copy_from_slice(&d);
    let mut sym = [0u8; NSYM];
    conv_encode(&data, 103, &mut sym);
    let mut tones = [0u8; NSYM];
    let j0 = make_j0();
    for (k, &r) in j0.iter().enumerate() {
        let s = NPR[r as usize + 1];
        tones[r as usize] = 2 * sym[k] + if inv { 1 - s } else { s };
    }
    Some(tones)
}

/// Tone spacing of a submode (0..=6 = A..G), Hz.
pub fn tone_spacing(submode: u8) -> f32 {
    NCH[submode as usize] as f32 * BAUD
}

/// Symbol rate, baud.
pub const SYMBOL_RATE: f32 = BAUD;
pub const NSYMBOLS: usize = NSYM;
