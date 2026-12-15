// SPDX-License-Identifier: GPL-3.0-or-later
//! Helpers shared by the decoders: the buffered sample reader and the math of the radio apps'
//! `digi_util.c` (same operations, so the decodes match the C decoders bit for bit on a PC).

use alloc::vec;
use alloc::vec::Vec;
use q65beacon::SampleSource;

/// Buffered reader over the audio (`dg_rdr_t`): samples outside the capture read as 0.
pub struct Reader<'a, S: SampleSource + ?Sized> {
    src: &'a S,
    buf: Vec<f32>,
    start: i32,
    n: usize,
}

impl<'a, S: SampleSource + ?Sized> Reader<'a, S> {
    pub fn new(src: &'a S, cap: usize) -> Self {
        Reader { src, buf: vec![0.0; cap], start: 0, n: 0 }
    }

    fn fill(src: &S, a: i32, out: &mut [f32]) {
        let len = src.len() as i64;
        let mut i = 0usize;
        while i < out.len() {
            let pos = a as i64 + i as i64;
            if pos < 0 || pos >= len {
                out[i] = 0.0;
                i += 1;
                continue;
            }
            let want = (out.len() - i).min((len - pos) as usize);
            let got = src.read_block(pos as usize, &mut out[i..i + want]);
            if got == 0 {
                out[i..].fill(0.0);
                return;
            }
            i += got;
        }
    }

    /// Samples `[a, a + m)` (`m` at most the capacity); the slice runs on to the buffer's end.
    pub fn span(&mut self, a: i32, m: usize) -> &[f32] {
        let cap = self.buf.len();
        debug_assert!(m <= cap);
        let end = self.start + self.n as i32;
        if self.n > 0 && a >= self.start && a + m as i32 <= end {
            return &self.buf[(a - self.start) as usize..];
        }
        if self.n > 0 && a >= self.start && a < end {
            let keep = (end - a) as usize;
            self.buf.copy_within((a - self.start) as usize..(a - self.start) as usize + keep, 0);
            Self::fill(self.src, end, &mut self.buf[keep..]);
        } else {
            Self::fill(self.src, a, &mut self.buf[..]);
        }
        self.start = a;
        self.n = cap;
        &self.buf[..]
    }
}

/// sin and cos in double precision (`dg_sincos`).
pub fn sincos(x: f64) -> (f64, f64) {
    const INV_HPI: f64 = 0.63661977236758134308;
    const HPI_HI: f64 = 1.57079632673412561417;
    const HPI_LO: f64 = 6.07710050650619224932e-11;
    let kf = x * INV_HPI;
    let k = (if kf >= 0.0 { kf + 0.5 } else { kf - 0.5 }) as i32;
    let r = (x - k as f64 * HPI_HI) - k as f64 * HPI_LO;
    let r2 = r * r;
    let sn = r
        * (1.0
            + r2 * (-1.0 / 6.0
                + r2 * (1.0 / 120.0
                    + r2 * (-1.0 / 5040.0 + r2 * (1.0 / 362880.0 + r2 * (-1.0 / 39916800.0 + r2 * (1.0 / 6227020800.0)))))));
    let cs = 1.0
        + r2 * (-0.5
            + r2 * (1.0 / 24.0
                + r2 * (-1.0 / 720.0
                    + r2 * (1.0 / 40320.0
                        + r2 * (-1.0 / 3628800.0 + r2 * (1.0 / 479001600.0 + r2 * (-1.0 / 87178291200.0)))))));
    match k & 3 {
        0 => (sn, cs),
        1 => (cs, -sn),
        2 => (-sn, -cs),
        _ => (-cs, sn),
    }
}

/// log10 for x > 0 (`dg_log10f`); -38 otherwise.
pub fn log10f(x: f32) -> f32 {
    if !(x > 0.0) {
        return -38.0;
    }
    let u = x.to_bits();
    let mut e = ((u >> 23) & 0xff) as i32 - 127;
    let mut m = f32::from_bits((u & 0x007f_ffff) | 0x3f80_0000);
    if m > 1.41421356 {
        m *= 0.5;
        e += 1;
    }
    let t = (m - 1.0) / (m + 1.0);
    let t2 = t * t;
    let ln = 2.0 * t * (1.0 + t2 * (1.0 / 3.0 + t2 * (1.0 / 5.0 + t2 * (1.0 / 7.0 + t2 * (1.0 / 9.0)))));
    (ln + e as f32 * 0.69314718056) * 0.43429448190
}

/// Round half away from zero, as the C decoders (`dg_iround`).
#[inline]
pub fn iround(x: f32) -> i32 {
    (if x >= 0.0 { x + 0.5 } else { x - 0.5 }) as i32
}

#[inline]
pub fn sqrtf(x: f32) -> f32 {
    libm::sqrtf(x)
}

/// Quarter-wave sine table for a size-n real FFT: q[k] = sin(2 pi k / n), k = 0..=n/4.
pub fn fft_table(n: usize) -> Vec<f32> {
    (0..=n / 4).map(|k| sincos(core::f64::consts::TAU * k as f64 / n as f64).0 as f32).collect()
}
