// SPDX-License-Identifier: GPL-3.0-or-later
//! Identify an unknown beacon's mode from one capture of a minute (8 kHz, from the minute): Q65
//! (15 / 30 / 60 s, A..E), JT4 (A..G), JT65 (A..C) or PI4.
//!
//! 1. Measure (a few seconds): the noise floor at each frequency from the quietest 2 s blocks of
//!    the minute (the receiver's passband is not flat, and a wide signal would lift a median), and
//!    block by block the steady carriers (power well over the floor that hardly changes from frame
//!    to frame), which are left out.  The average spectrum gives the signal (bins 1 dB over the
//!    floor, lines up to 700 Hz apart taken as one signal) and its lowest tone: averaged over the
//!    blocks holding a spread of tones if there are any (a strong data signal, so that a beacon's
//!    carrier and CW ID beside it do not move them), else over the minute.  Then, every 128 ms,
//!    the level in each mode's band above that tone, in noise standard deviations.
//! 2. Score every mode, period, submode and period start with a matched filter in time and
//!    frequency: the band's mean level over the frames of its transmission (Q65-15 12.75 s, PI4
//!    24.3 s, Q65-30 25.5 s, JT65 46.8 s, JT4 47.1 s, Q65-60 51 s from its TX start, DT -1.5 to
//!    +3.5 s) against its mean over the rest of the minute, as a two-sample statistic.  A window
//!    too long or a band too wide gathers noise, one too short or too narrow misses signal (and
//!    leaves some outside): the right mode scores highest.
//! 3. Confirm with the receiver's own decoders, best score first, each searching 40 Hz either side
//!    of the burst's lowest tone; the first decode is the answer (each mode's code checks make a
//!    decode in the wrong mode most unlikely).  `thorough` then tries every combination left over
//!    the whole search range (several minutes on the Pico).
//! 4. Nothing decoded: the capture is read as CW (a beacon's ID minute).

use crate::cw::{fft, hann};
use crate::modes::{self, mode_name, Family};
use crate::{decode_rx, Platform, RxConfig, SampleSource, SpectraStore};
use alloc::format;
use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;

const FS: f32 = 8000.0;
/// The capture identify wants: the whole minute, so that a Q65-15 signal in the :45 period (it
/// ends at 58.25 s) is all there.
pub const CAPTURE_S: usize = 60;
const NFFT: usize = 2048;
const HOP: usize = 1024;
const DF: f32 = FS / NFFT as f32;
const F_LO: f32 = 200.0;
const F_HI: f32 = 3500.0;
/// A bin is the signal's if 1 dB over the noise (3-bin average).
const ACTIVE: f32 = 1.26;
/// Lines this close (Hz) are one signal: JT4G's tones are 315 Hz apart and a weak one may not
/// show (PI4's are 234 Hz apart).
const GAP_HZ: f32 = 700.0;
/// Frequency span against the mode's: no cost within a factor 2^SPAN_SLACK, then this much per
/// octave wider (the signal reaches past the mode's tones) or narrower (it may be weak).
const SPAN_SLACK: f32 = 0.3;
const SPAN_OVER: f32 = 4.0;
const SPAN_UNDER: f32 = 0.2;
/// The first round searches this far (Hz) either side of the measured lowest tone.
const NEAR_HZ: f32 = 40.0;
/// Noise floor: from the mean of the `QUIET` quietest blocks of `BLOCK` frames (2 s) in each pair
/// of bins, divided by `QUIET_BIAS` (what that mean comes to in plain noise).
const BLOCK: usize = 16;
const QUIET: usize = 3;
const QUIET_BIAS: f32 = 0.675;
/// the floor is smoothed over +-SMOOTH pairs of bins (+-62 Hz) ...
const SMOOTH: usize = 8;
/// ... except where it is LINE times the smoothed value: a steady line, kept in the floor
const LINE: f32 = 2.0;
/// A steady carrier: a pair of bins this many times its floor over a 2 s block, whose frames'
/// power has a mean square under CARRIER_STEADY times its squared mean (1 for a constant, 1.5 for
/// noise in a pair of bins, about 1 / duty for keyed tones) ...
const CARRIER_OVER: f32 = 10.0;
const CARRIER_STEADY: f32 = 1.25;
/// ... masked with this many pairs either side (+-27 Hz: a strong line's window spill)
const CARRIER_SPILL: usize = 3;
/// A block with a spread of tones: at least WIDE_PAIRS pairs WIDE_OVER times their floor, the
/// WIDE_TOP strongest holding under WIDE_SHARE of their excess; the signal is measured from such
/// blocks alone if there are at least WIDE_MIN.
const WIDE_OVER: f32 = 3.0;
const WIDE_PAIRS: usize = 8;
const WIDE_TOP: usize = 4;
const WIDE_SHARE: f32 = 0.75;
const WIDE_MIN: usize = 2;
/// A steady line is the transmitter's if its loudest 2 s block is this many times its quietest
/// (4.8 dB; a spur's blocks differ by the noise on it alone).
const TX_LINE_CHANGE: f32 = 3.0;
/// JT4 / JT65: the neighbouring submodes are checked this far (Hz) either side of the decode.
const SUB_CHECK_HZ: f32 = 10.0;
/// DT tried, from the mode's TX start, s.
const DT_LO: f32 = -1.5;
const DT_HI: f32 = 3.5;
/// Score the best fit needs for a signal to count as there (a signal must also stand 1 dB over
/// the floor in the average spectrum, which plain noise does not).
const MIN_SCORE: f32 = 0.0;

/// Print the ranked candidates (hostcheck -v).
pub static IDDEBUG: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// Part of a capture: `len` samples from `from`.
pub struct Window<'a, S: SampleSource + ?Sized> {
    pub src: &'a S,
    pub from: usize,
    pub len: usize,
}

impl<S: SampleSource + ?Sized> SampleSource for Window<'_, S> {
    fn len(&self) -> usize {
        self.len.min(self.src.len().saturating_sub(self.from))
    }
    fn read_block(&self, start: usize, out: &mut [f32]) -> usize {
        let len = SampleSource::len(self);
        let n = out.len().min(len.saturating_sub(start));
        let got = if n > 0 { self.src.read_block(self.from + start, &mut out[..n]) } else { 0 };
        out[n..].fill(0.0);
        got.min(n)
    }
}

/// The signal: its lowest tone and, frame by frame, the level in each mode's band above it.
pub struct Signal {
    /// Lowest and highest signal bins, Hz.
    pub f_lo: f32,
    pub f_hi: f32,
    /// Signal power over the noise in 2500 Hz averaged over the capture, dB (rough).
    pub snr_avg_db: f32,
    /// The bands (bins from the lowest tone's bin: first, end) and for each, its level frame by
    /// frame in noise standard deviations over the noise.
    bands: Vec<(usize, usize)>,
    z: Vec<Vec<f32>>,
}

/// A mode's band, in bins from the lowest tone's bin: its tones above the lowest (that one is
/// left out: Q65's and JT65's sync tone stands out of a weak signal on its own, and would make
/// every narrow mode look right), at least 2 bins clear of it (the window's first null).
fn band(spec: &Spec) -> (usize, usize) {
    let spacing = match spec.fam {
        Family::Q65 => modes::q65_baud(spec.period) * (1u32 << spec.sub) as f32,
        Family::Jt4 => jtmodes::jt4::tone_spacing(spec.sub),
        Family::Jt65 => jtmodes::jt65::tone_spacing(spec.sub),
        Family::Pi4 => jtmodes::pi4::TONE_SPACING,
    };
    // JT65's data tones start at tone 2; the others' at tone 1
    let first = if spec.fam == Family::Jt65 { 1.5 } else { 0.5 };
    let a = libm::roundf((first * spacing / DF).max(2.0)) as usize;
    let b = (libm::roundf(spec.bw / DF) as usize + 1).max(a + 1);
    (a, b)
}

/// Where a mode's transmission fits best.
#[derive(Clone, Copy, Debug)]
pub struct Fit {
    /// TX start and end, from the minute, s.
    pub start_s: f32,
    pub end_s: f32,
    /// The band's level inside the transmission against the rest of the minute (noise standard
    /// deviations; see [`fit`]).
    pub contrast: f32,
}

/// The mode found.
#[derive(Clone, Debug)]
pub struct Found {
    pub fam: Family,
    pub period_s: u32,
    pub submode: u8,
    /// The period's start in the minute, s (Q65-15 / 30 can be in any of the minute's periods).
    pub window_s: u32,
    /// `Q65-30B`, `JT4G`, ...
    pub mode: String,
    pub text: String,
    pub freq_hz: f32,
    /// From the TX start, as the receiver shows it.
    pub dt_s: f32,
    pub snr_db: f32,
    /// Where the measurement put the transmission (from the minute, s).
    pub fit: Fit,
    /// JT4 / JT65: the decoder's sync score (10 x z); 0 for the others.
    pub quality: i32,
}

pub struct IdResult {
    /// The signal, if one stands out: lowest and highest bins (Hz), rough SNR (dB).
    pub signal: Option<(f32, f32, f32)>,
    pub found: Option<Found>,
    /// Nothing decoded: the capture read as CW, if it reads.
    pub cw: Option<crate::cw::CwResult>,
    /// Decodes tried.
    pub tries: usize,
    /// Stopped by [`Platform::stop`].
    pub stopped: bool,
    pub ms: u32,
}

/// One mode, period and submode: TX length (s) and frequency span, lowest to highest tone (Hz).
#[derive(Clone, Copy)]
struct Spec {
    fam: Family,
    period: u32,
    sub: u8,
    dur: f32,
    bw: f32,
}

fn specs() -> Vec<Spec> {
    let mut v = Vec::new();
    for period in [15u32, 30, 60] {
        let baud = modes::q65_baud(period);
        for sub in 0..5u8 {
            let bw = 64.0 * baud * (1u32 << sub) as f32 + baud;
            if bw <= F_HI - F_LO {
                v.push(Spec { fam: Family::Q65, period, sub, dur: 85.0 / baud, bw });
            }
        }
    }
    for sub in 0..7u8 {
        let bw = 3.0 * jtmodes::jt4::tone_spacing(sub) + 11025.0 / 2520.0;
        v.push(Spec { fam: Family::Jt4, period: 60, sub, dur: 206.0 * 2520.0 / 11025.0, bw });
    }
    for sub in 0..3u8 {
        let bw = 65.0 * jtmodes::jt65::tone_spacing(sub) + 11025.0 / 4096.0;
        v.push(Spec { fam: Family::Jt65, period: 60, sub, dur: 126.0 * 4096.0 / 11025.0, bw });
    }
    v.push(Spec { fam: Family::Pi4, period: 60, sub: 0, dur: 146.0 / 6.0, bw: 3.0 * jtmodes::pi4::TONE_SPACING + 6.0 });
    v
}

/// A mode to try: the spec, the period start in the minute, where it fits and its cost.
#[derive(Clone, Copy)]
struct Cand {
    spec: Spec,
    window: u32,
    fit: Fit,
    score: f32,
}

/// The best place for a transmission of `spec` due at `ts` (s from the minute), give or take the
/// DT range: the band's mean level over its frames (those in the capture) less its mean over the
/// rest of the minute, times sqrt(n_in n_out / (n_in + n_out)) (a two-sample statistic, in noise
/// standard deviations).
fn fit(sig: &Signal, spec: &Spec, ts: f32) -> Fit {
    let dur = spec.dur;
    let bi = sig.bands.iter().position(|b| *b == band(spec)).unwrap();
    let z = &sig.z[bi];
    let n = z.len();
    let mut cum = vec![0f32; n + 1];
    for k in 0..n {
        cum[k + 1] = cum[k] + z[k];
    }
    // first frame whose centre is at or after t
    let k_at = |t: f32| -> usize { (libm::ceilf((t * FS - (NFFT / 2) as f32) / HOP as f32).max(0.0) as usize).min(n) };
    let mut best = Fit { start_s: ts, end_s: ts + dur, contrast: f32::MIN };
    let hop = HOP as f32 / FS;
    let mut dt = DT_LO;
    while dt <= DT_HI + 1e-3 {
        let (a, b) = (ts + dt, ts + dt + dur);
        let (i, j) = (k_at(a), k_at(b));
        if j > i && j - i < n {
            // inside against all the rest of the minute: an error in the floor cancels
            let (nin, nout) = ((j - i) as f32, (n - (j - i)) as f32);
            let sin = cum[j] - cum[i];
            let c = (sin / nin - (cum[n] - sin) / nout) * libm::sqrtf(nin * nout / (nin + nout));
            if c > best.contrast {
                best = Fit { start_s: a, end_s: b, contrast: c };
            }
        }
        dt += hop;
    }
    best
}

/// A candidate's cost: how far its score falls short of the best one's (0 = the best, 1 = half),
/// plus how its frequency span differs from the measured one.  A message's tones are far from
/// evenly used (low symbol values are common), so a narrow band at the bottom of a wide signal
/// scores well on its own; but a signal reaching well above a mode's band cannot be that mode
/// (heavy cost), while one not reaching the top of it may just be weak (light cost).
fn cost(spec: &Spec, f: &Fit, best: f32, sig: &Signal) -> f32 {
    let span = (sig.f_hi - sig.f_lo + DF).max(DF);
    let r = libm::log2f(span / spec.bw);
    let over = (r - SPAN_SLACK).max(0.0);
    // a single line (only Q65's or JT65's sync tone showing) says nothing about the width
    let under = if span >= 4.0 * DF { (-r - SPAN_SLACK).max(0.0) } else { 0.0 };
    2.0 * (best - f.contrast) / best.max(1e-6) + SPAN_OVER * over + SPAN_UNDER * under
}

/// FFT of frame `k`, windowed by `win` (the Hann window, worked out once: `cosf` for every sample
/// of every frame took 30 of the 37 s on the Pico, whose FPU does single precision only).
fn frame<S: SampleSource + ?Sized>(src: &S, k: usize, win: &[f32], re: &mut [f32], im: &mut [f32]) {
    src.read_block(k * HOP, re);
    for i in 0..NFFT {
        re[i] *= win[i];
        im[i] = 0.0;
    }
    fft(re, im);
}

fn median(v: &[f32]) -> f32 {
    let mut s = v.to_vec();
    s.sort_unstable_by(|a, b| a.partial_cmp(b).unwrap());
    s[s.len() / 2].max(1e-20)
}

/// The signal's bins in a spectrum divided by its floor (indices into `spec`): the active bins of
/// the strongest group, or of the group nearest `near` (an index range) if given.
fn signal_bins(spec: &[f32], near: Option<(usize, usize)>) -> (Vec<usize>, f32) {
    let floor = 1.0;
    let n = spec.len();
    let sm: Vec<f32> = (0..n).map(|i| spec[i.saturating_sub(1)..(i + 2).min(n)].iter().sum::<f32>() / ((i + 2).min(n) - i.saturating_sub(1)) as f32).collect();
    let act: Vec<usize> = (0..n).filter(|&i| sm[i] > floor * ACTIVE).collect();
    let gap = (GAP_HZ / DF) as usize;
    let mut groups: Vec<Vec<usize>> = Vec::new();
    for &i in &act {
        match groups.last_mut() {
            Some(g) if i - *g.last().unwrap() <= gap => g.push(i),
            _ => groups.push(vec![i]),
        }
    }
    let energy = |g: &Vec<usize>| g.iter().map(|&i| sm[i] - floor).sum::<f32>();
    let best = match near {
        Some((a, b)) => groups.into_iter().filter(|g| *g.last().unwrap() + gap >= a && g[0] <= b + gap).max_by(|x, y| energy(x).partial_cmp(&energy(y)).unwrap()),
        None => groups.into_iter().max_by(|x, y| energy(x).partial_cmp(&energy(y)).unwrap()),
    };
    let mut best = best.unwrap_or_default();
    // a strong signal's skirts below its lowest tone (drift, phase noise) are not its: it starts
    // at the first bin over the geometric middle of the floor and its peak
    let peak = best.iter().map(|&i| sm[i]).fold(0.0f32, f32::max);
    let edge = libm::sqrtf(peak * floor);
    if let Some(k) = best.iter().position(|&i| sm[i] > edge) {
        best.drain(..k);
    }
    // and above its highest tone it ends at the last bin over the geometric middle of the floor
    // and its median level (not its peak: a wide submode's sync tone stands far above its data
    // tones); a weak signal's median is too low for this to trim anything
    if !best.is_empty() {
        let mut lv: Vec<f32> = best.iter().map(|&i| sm[i]).collect();
        lv.sort_unstable_by(|a, b| a.partial_cmp(b).unwrap());
        let edge = libm::sqrtf(lv[lv.len() / 2] * floor);
        if let Some(k) = best.iter().rposition(|&i| sm[i] > edge) {
            best.truncate(k + 1);
        }
    }
    (best, floor)
}

/// Stage 1: the noise floor, the signal's lowest tone, and every band's level frame by frame.
pub fn measure<P: Platform, S: SampleSource + ?Sized>(p: &mut P, src: &S) -> Option<Signal> {
    if src.len() < NFFT * BLOCK * 4 {
        return None;
    }
    let nf = (src.len() - NFFT) / HOP + 1;
    let (lo, hi) = ((F_LO / DF) as usize, (F_HI / DF) as usize);
    let nbin = hi - lo + 1;
    let ng = nbin.div_ceil(2);
    let nblk = nf / BLOCK;
    // frames in each block (the last one holds the rest)
    let nfr = |b: usize| if b + 1 == nblk { nf - b * BLOCK } else { BLOCK };
    // pass 1: power per bin per block; and per pair of bins and block, whether its frames' power is
    // steady (mean square under CARRIER_STEADY times the squared mean)
    let mut blkb = vec![0f32; nbin * nblk];
    let mut steady = vec![false; ng * nblk];
    let mut sq = vec![0f32; ng];
    let (mut re, mut im) = (vec![0f32; NFFT], vec![0f32; NFFT]);
    let win: Vec<f32> = (0..NFFT).map(|i| hann(i, NFFT)).collect();
    for k in 0..nf {
        frame(src, k, &win, &mut re, &mut im);
        let bk = (k / BLOCK).min(nblk - 1);
        for i in 0..nbin {
            blkb[bk * nbin + i] += re[lo + i] * re[lo + i] + im[lo + i] * im[lo + i];
        }
        for g in 0..ng {
            let (i, j) = (lo + 2 * g, (lo + 2 * g + 1).min(lo + nbin - 1));
            let pp = re[i] * re[i] + im[i] * im[i] + if j > i { re[j] * re[j] + im[j] * im[j] } else { 0.0 };
            sq[g] += pp * pp;
        }
        if k + 1 == nf || ((k + 1) / BLOCK).min(nblk - 1) != bk {
            for g in 0..ng {
                let s1 = blkb[bk * nbin + 2 * g] + if 2 * g + 1 < nbin { blkb[bk * nbin + 2 * g + 1] } else { 0.0 };
                steady[bk * ng + g] = sq[g] * (nfr(bk) as f32) < CARRIER_STEADY * s1 * s1;
                sq[g] = 0.0;
            }
        }
        p.idle();
        if p.stop() {
            return None;
        }
    }
    drop(sq);
    // power per pair of bins per block
    let blk = |b: usize, g: usize| blkb[b * nbin + 2 * g] + if 2 * g + 1 < nbin { blkb[b * nbin + 2 * g + 1] } else { 0.0 };
    // floor per bin: the quietest blocks of its pair
    let mut floor = vec![0f32; nbin];
    let mut col = vec![0f32; nblk];
    for g in 0..ng {
        for b in 0..nblk {
            col[b] = blk(b, g);
        }
        col.sort_unstable_by(|a, b| a.partial_cmp(b).unwrap());
        let frames: usize = BLOCK; // the last block holds a few more frames; close enough
        let q = col[..QUIET.min(nblk)].iter().sum::<f32>() / QUIET.min(nblk) as f32;
        let per_bin = (q / (frames * 2) as f32 / QUIET_BIAS).max(1e-20);
        floor[2 * g] = per_bin;
        if 2 * g + 1 < nbin {
            floor[2 * g + 1] = per_bin;
        }
    }
    // the floor's scatter from bin to bin is too large for weak signals: smooth it (median of
    // +-SMOOTH pairs), but keep a steady line (a carrier, a spur) as part of the floor; `smooth`
    // keeps the smoothed floor alone (the noise's spread: a steady line adds little to it)
    let mut smooth = vec![0f32; nbin];
    {
        let pairs: Vec<f32> = (0..ng).map(|g| floor[2 * g]).collect();
        let mut win: Vec<f32> = Vec::with_capacity(2 * SMOOTH + 1);
        for g in 0..ng {
            win.clear();
            win.extend_from_slice(&pairs[g.saturating_sub(SMOOTH)..(g + SMOOTH + 1).min(ng)]);
            let m = median(&win);
            let v = if pairs[g] > LINE * m { pairs[g] } else { m };
            floor[2 * g] = v;
            smooth[2 * g] = m;
            if 2 * g + 1 < nbin {
                floor[2 * g + 1] = v;
                smooth[2 * g + 1] = m;
            }
        }
    }
    // steady carriers, block by block: a pair of bins well over the floor whose power hardly
    // changes from frame to frame (data tones and CW key on and off; noise varies too).  They are
    // left out of the bands' levels, with the window's spill +-CARRIER_SPILL pairs either side: a
    // beacon's carrier swamps every band near it, and its time says nothing of the mode
    let mut carrier = vec![false; ng * nblk];
    let over = |b: usize, g: usize| blk(b, g) / (floor[(2 * g).min(nbin - 1)] * 2.0 * nfr(b) as f32);
    for b in 0..nblk {
        for g in 0..ng {
            if steady[b * ng + g] && over(b, g) > CARRIER_OVER {
                for h in g.saturating_sub(CARRIER_SPILL)..(g + CARRIER_SPILL + 1).min(ng) {
                    carrier[b * ng + h] = true;
                }
            }
        }
    }
    drop(steady);
    // blocks with a spread of tones (a strong data signal, not a carrier or CW's one or two
    // lines): the signal's tones are measured from these alone if there are any, so that a
    // beacon's CW ID or carrier beside its data does not move the lowest tone or widen the span
    let wide: Vec<bool> = (0..nblk)
        .map(|b| {
            let mut ex: Vec<f32> = (0..ng).filter(|&g| !carrier[b * ng + g] && over(b, g) > WIDE_OVER).map(|g| over(b, g) - 1.0).collect();
            if ex.len() < WIDE_PAIRS {
                return false;
            }
            ex.sort_unstable_by(|a, b| b.partial_cmp(a).unwrap());
            let tot: f32 = ex.iter().sum();
            ex[..WIDE_TOP].iter().sum::<f32>() < WIDE_SHARE * tot
        })
        .collect();
    let nwide = wide.iter().filter(|&&w| w).count();
    let mut avg = vec![0f32; nbin];
    let mut nsel = 0usize;
    for b in 0..nblk {
        if nwide >= WIDE_MIN && !wide[b] {
            continue;
        }
        nsel += nfr(b);
        for i in 0..nbin {
            avg[i] += if nwide >= WIDE_MIN && carrier[b * ng + i / 2] { floor[i] * nfr(b) as f32 } else { blkb[b * nbin + i] };
        }
    }
    avg.iter_mut().for_each(|a| *a /= nsel as f32);
    // the floor the signal is measured against: a steady line kept in the floor is the
    // transmitter's if its level changes over the minute (the loudest 2 s block over
    // TX_LINE_CHANGE times the quietest): a beacon's carrier on its lowest tone, giving way to the
    // data, would otherwise hide that tone.  A receiver spur does not change: it stays in the floor
    let mut sig_floor = floor.clone();
    for i in 0..nbin {
        if floor[i] > LINE * smooth[i] {
            let lv = |b: usize| blkb[b * nbin + i] / nfr(b) as f32;
            let (lo_b, hi_b) = (0..nblk).fold((f32::MAX, 0f32), |(l, h), b| (l.min(lv(b)), h.max(lv(b))));
            if hi_b > TX_LINE_CHANGE * lo_b {
                sig_floor[i] = smooth[i];
            }
        }
    }
    if IDDEBUG.load(core::sync::atomic::Ordering::Relaxed) {
        // plain noise: what the quietest blocks' mean is of the overall mean, per pair of bins
        let mut r: Vec<f32> = (0..ng)
            .map(|g| {
                let mut c: Vec<f32> = (0..nblk).map(|b| blk(b, g)).collect();
                c.sort_unstable_by(|a, b| a.partial_cmp(b).unwrap());
                let q = c[..QUIET].iter().sum::<f32>() / QUIET as f32;
                q / (c.iter().sum::<f32>() / nblk as f32)
            })
            .collect();
        r.sort_unstable_by(|a, b| a.partial_cmp(b).unwrap());
        p.print(&format!("   quiet/mean: median {:.3}", r[r.len() / 2]));
        p.print(&format!("   blocks with a spread of tones: {} of {}; carrier blocks: {}", nwide, nblk, (0..nblk).filter(|&b| (0..ng).any(|g| carrier[b * ng + g])).count()));
    }
    drop(blkb);
    let ratio: Vec<f32> = (0..nbin).map(|i| avg[i] / sig_floor[i]).collect();
    drop(sig_floor);
    let (bins, _) = signal_bins(&ratio, None);
    if bins.is_empty() {
        return None;
    }
    let excess: f32 = bins.iter().map(|&i| (avg[i] - floor[i]).max(0.0)).sum();
    let fl_mean = bins.iter().map(|&i| floor[i]).sum::<f32>() / bins.len() as f32;
    let snr_avg_db = 10.0 * libm::log10f((excess / (fl_mean * 2500.0 / DF)).max(1e-6));
    // the lowest tone: the peak of the lowest line (its first bin is the window's spill below it)
    let mut j0 = bins[0];
    while j0 + 1 < nbin && avg[j0 + 1] > avg[j0] {
        j0 += 1;
    }
    // every mode's band above the lowest tone, and its level frame by frame
    let mut bands: Vec<(usize, usize)> = specs().iter().map(band).collect();
    bands.sort_unstable();
    bands.dedup();
    let top = bands.iter().map(|b| b.1).max().unwrap();
    // noise per band: sum of the floors, and sqrt of the sum of the smoothed floors' squares
    // (times 1.2: the Hann window makes neighbouring bins alike).  Running sums in f64: a strong
    // line is many orders over the noise, and differences of f32 sums near it lose the noise
    let fl = |j: usize| if j0 + j < nbin { floor[j0 + j] } else { floor[nbin - 1] };
    let sl = |j: usize| if j0 + j < nbin { smooth[j0 + j] } else { smooth[nbin - 1] } as f64;
    let mut cf = vec![0f64; top + 1];
    let mut cf2 = vec![0f64; top + 1];
    for j in 0..top {
        cf[j + 1] = cf[j] + fl(j) as f64;
        cf2[j + 1] = cf2[j] + sl(j) * sl(j);
    }
    let mut z = vec![vec![0f32; nf]; bands.len()];
    let mut cum = vec![0f64; top + 1];
    for k in 0..nf {
        frame(src, k, &win, &mut re, &mut im);
        let bk = (k / BLOCK).min(nblk - 1);
        for j in 0..top {
            let i = lo + j0 + j;
            let pw = if j0 + j < nbin && !carrier[bk * ng + (j0 + j) / 2] { re[i] * re[i] + im[i] * im[i] } else { fl(j) };
            cum[j + 1] = cum[j] + pw as f64;
        }
        for (bi, &(a, b)) in bands.iter().enumerate() {
            z[bi][k] = ((cum[b] - cum[a] - (cf[b] - cf[a])) / (1.2 * libm::sqrt(cf2[b] - cf2[a]))) as f32;
        }
        p.idle();
        if p.stop() {
            return None;
        }
    }
    Some(Signal { f_lo: (lo + j0) as f32 * DF, f_hi: (lo + *bins.last().unwrap()) as f32 * DF, snr_avg_db, bands, z })
}

/// Identify the mode of `src` (a minute from the minute, 8 kHz).  `fmin`..`fmax` is the search
/// range of the thorough round; `store` the Q65 decoder's spill store.  Prints a line for each
/// decode tried.
pub fn identify<P: Platform, S: SampleSource, T: SpectraStore>(p: &mut P, src: &S, store: &mut T, fmin: f32, fmax: f32, thorough: bool) -> IdResult {
    let t0 = p.now_us();
    let sig = measure(p, src);
    if p.stop() {
        return IdResult { signal: None, found: None, cw: None, tries: 0, stopped: true, ms: ((p.now_us() - t0) / 1000) as u32 };
    }
    let mut cands: Vec<Cand> = Vec::new();
    if let Some(sig) = &sig {
        for spec in specs() {
            let mut w = 0;
            while w + spec.period <= 60 {
                let f = fit(sig, &spec, w as f32 + spec.fam.tx_start_s(spec.period));
                cands.push(Cand { spec, window: w, fit: f, score: 0.0 });
                w += spec.period;
            }
        }
        let best = cands.iter().map(|c| c.fit.contrast).fold(f32::MIN, f32::max);
        let secs = (p.now_us() - t0) as f32 / 1e6;
        p.print(&format!("-- identify: measured in {:.1} s; best fit contrast {:.2}", secs, best));
        if best < MIN_SCORE {
            cands.clear();
        }
        for c in cands.iter_mut() {
            c.score = cost(&c.spec, &c.fit, best, sig);
        }
    }
    let signal = sig.as_ref().filter(|_| !cands.is_empty()).map(|s| (s.f_lo, s.f_hi, s.snr_avg_db));
    match signal {
        Some((a, b, snr)) => p.print(&format!("-- identify: signal {:.0} to {:.0} Hz, about {:.0} dB averaged over the minute", a, b, snr)),
        None => p.print(&format!(
            "-- identify: no signal stands out{}",
            sig.as_ref().map_or(String::new(), |s| format!(" (lowest bin {:.0} Hz, to {:.0} Hz, {:.0} dB)", s.f_lo, s.f_hi, s.snr_avg_db))
        )),
    }
    let f_lo = signal.map_or(0.0, |s| s.0);
    cands.sort_by(|a, b| a.score.partial_cmp(&b.score).unwrap());
    if IDDEBUG.load(core::sync::atomic::Ordering::Relaxed) {
        if let Some(sig) = &sig {
            for (bi, b) in sig.bands.iter().enumerate() {
                let z = &sig.z[bi];
                let n = z.len();
                let (i0, i1) = (16usize, 390usize.min(n));
                let inside = z[i0..i1].iter().sum::<f32>() / (i1 - i0) as f32;
                let outside = z[i1.min(n)..].iter().sum::<f32>() / (n - i1).max(1) as f32;
                p.print(&format!("   band {:>4.0}-{:>4.0} Hz: inside {:.3} outside {:.3}", b.0 as f32 * DF, b.1 as f32 * DF, inside, outside));
            }
        }
        for c in cands.iter().take(14) {
            let (ba, bb) = band(&c.spec);
            p.print(&format!("   {:<8} w{:>2} contrast {:.2} fits {:.1}-{:.1}  band {:.0}-{:.0} Hz", mode_name(c.spec.fam, c.spec.period, c.spec.sub), c.window, c.fit.contrast, c.fit.start_s, c.fit.end_s, ba as f32 * DF, bb as f32 * DF));
        }
    }
    // the decoders need the heap
    drop(sig);
    let mut tries = 0;
    let mut found = None;
    let mut stopped = false;
    // first round: every mode and period start, the best fits first, near the measured lowest
    // tone (a weak signal may show only its strongest tone, which says little of the mode)
    for c in cands.iter() {
        if p.stop() {
            stopped = true;
            break;
        }
        tries += 1;
        if let Some(f) = attempt(p, src, store, c, (f_lo - NEAR_HZ).max(100.0), f_lo + NEAR_HZ) {
            found = Some(f);
            break;
        }
    }
    // thorough: all of them again (every mode and start if no signal stood out), over the whole
    // range, in case the lowest tone was measured wrong
    if found.is_none() && thorough && !stopped {
        let all: Vec<Cand> = if cands.is_empty() {
            let mut v = Vec::new();
            for spec in specs() {
                let mut w = 0;
                while w + spec.period <= 60 {
                    v.push(Cand { spec, window: w, fit: Fit { start_s: 0.0, end_s: 0.0, contrast: 0.0 }, score: 0.0 });
                    w += spec.period;
                }
            }
            v
        } else {
            cands.clone()
        };
        for c in all.iter() {
            if p.stop() {
                stopped = true;
                break;
            }
            tries += 1;
            if let Some(f) = attempt(p, src, store, c, fmin, fmax) {
                found = Some(f);
                break;
            }
        }
    }
    // JT4 / JT65: a strong signal can decode in the next submode too (tones twice or half as far
    // apart): the neighbours are tried at the frequency found, and the best sync with the same
    // message wins
    if let Some(f) = found.as_mut().filter(|f| matches!(f.fam, Family::Jt4 | Family::Jt65)) {
        let first = f.submode;
        for sub in [first.wrapping_sub(1), first + 1] {
            if sub >= f.fam.submodes() || p.stop() {
                continue;
            }
            tries += 1;
            let t = p.now_us();
            let r = modes::decode(p, src, f.fam, sub, f.freq_hz - SUB_CHECK_HZ, f.freq_hz + SUB_CHECK_HZ);
            let d = r.decodes.into_iter().find(|d| d.text == f.text);
            let name = mode_name(f.fam, 60, sub);
            let ms = (p.now_us() - t) / 1000;
            match d {
                Some(d) => {
                    p.print(&format!("-- identify: {} as well (sync {} against {} for {})  [{:.1} s]", name, d.quality, f.quality, f.mode, ms as f32 / 1000.0));
                    if d.quality > f.quality {
                        (f.submode, f.mode, f.freq_hz, f.dt_s, f.snr_db, f.quality) = (sub, name, d.freq_hz, d.dt_s, d.snr_db, d.quality);
                    }
                }
                None => p.print(&format!("-- identify: {} not  [{:.1} s]", name, ms as f32 / 1000.0)),
            }
        }
    }
    stopped |= p.stop();
    let cw = if found.is_none() && !stopped { crate::cw::decode(src) } else { None };
    IdResult { signal, found, cw, tries, stopped, ms: ((p.now_us() - t0) / 1000) as u32 }
}

/// One decode in the candidate's mode, period start and search range.
fn attempt<P: Platform, S: SampleSource, T: SpectraStore>(p: &mut P, src: &S, store: &mut T, c: &Cand, fmin: f32, fmax: f32) -> Option<Found> {
    let s = c.spec;
    let mode = mode_name(s.fam, s.period, s.sub);
    let t = p.now_us();
    let r: Option<(String, f32, f32, f32, i32)> = match s.fam {
        Family::Q65 => {
            // the period and 2 s of the next (the decoder needs the whole frame in the capture:
            // Q65-15 sends from 0.5 to 13.25 s, later by the DT)
            let win = Window { src, from: c.window as usize * FS as usize, len: (s.period as usize + 2) * FS as usize };
            let cfg = RxConfig { period_s: s.period, submode: s.sub, fmin, fmax, expect: Vec::new() };
            let r = decode_rx(p, &win, store, &cfg);
            let tx0 = s.fam.tx_start_s(s.period);
            r.decoded.map(|d| (d.text, d.freq_hz, d.dt_s - tx0, d.snr_db, 0))
        }
        _ => {
            let r = modes::decode(p, src, s.fam, s.sub, fmin, fmax);
            r.decodes.into_iter().next().map(|d| (d.text, d.freq_hz, d.dt_s, d.snr_db, d.quality))
        }
    };
    let ms = (p.now_us() - t) / 1000;
    let at = if s.period < 60 { format!(" from {} s", c.window) } else { String::new() };
    let at = format!("{} (fits {:.1}-{:.1} s, cost {:.1})", at, c.fit.start_s, c.fit.end_s, c.score);
    match r {
        Some((text, freq_hz, dt_s, snr_db, quality)) if !text.trim().is_empty() => {
            p.print(&format!("-- identify: {}{} {:.0}-{:.0} Hz: {}  [{:.1} s]", mode, at, fmin, fmax, text, ms as f32 / 1000.0));
            Some(Found { fam: s.fam, period_s: s.period, submode: s.sub, window_s: c.window, mode, text, freq_hz, dt_s, snr_db, fit: c.fit, quality })
        }
        _ => {
            p.print(&format!("-- identify: {}{} {:.0}-{:.0} Hz: nothing  [{:.1} s]", mode, at, fmin, fmax, ms as f32 / 1000.0));
            None
        }
    }
}
