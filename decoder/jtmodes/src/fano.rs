// SPDX-License-Identifier: GPL-3.0-or-later
//! K=32 r=1/2 convolutional code (Layland-Lushbaugh polynomials) and the Fano sequential decoder
//! with the integer metric of JT4: a port of the radio app's `fano232.c`, itself a port of WSJT-X
//! `lib/fano232.f90` and `lib/encode232.f90` (after Phil Karn KA9Q), metric table from
//! `lib/getmet4.f90` (bias 0.5, scale 50, ndelta 170).  Derived from WSJT-X, GPL-3.0.

use alloc::vec;
use alloc::vec::Vec;

pub const POLY1: u32 = 0xf2d0_5351;
pub const POLY2: u32 = 0xe461_3c47;
pub const MAXBITS: usize = 103;

/// getmet4 mettab(x,0) for x = -128..127; mettab(x,1) = mettab(-x,0) (x = -128 -> -127)
#[rustfmt::skip]
static MET0: [i16; 256] = [
  25,25,25,25,25,25,25,25,25,25,25,25,25,25,25,25,
  25,25,25,25,25,25,25,25,25,25,25,25,25,25,25,25,
  25,25,25,25,25,25,25,25,25,25,25,25,25,25,25,25,
  24,25,25,25,25,25,25,25,25,25,25,25,25,25,25,25,
  25,25,25,25,25,24,25,24,24,24,24,24,24,24,24,24,
  24,24,24,24,23,23,23,23,23,23,22,22,22,22,21,21,
  21,21,20,20,19,19,18,18,17,17,16,15,15,14,13,12,
  11,10,8,7,6,4,2,1,-1,-4,-6,-9,-11,-14,-18,-21,
  -25,-29,-33,-37,-42,-46,-51,-55,-60,-65,-70,-74,-79,-84,-89,-94,
  -99,-104,-109,-115,-119,-125,-130,-135,-140,-146,-152,-155,-160,-166,-172,-178,
  -183,-188,-194,-199,-204,-209,-215,-220,-225,-230,-235,-241,-246,-251,-256,-262,
  -267,-272,-277,-282,-288,-293,-298,-303,-309,-314,-319,-324,-329,-335,-340,-345,
  -350,-356,-361,-366,-371,-376,-382,-387,-392,-397,-403,-408,-413,-418,-423,-429,
  -434,-439,-444,-450,-455,-460,-465,-470,-476,-481,-486,-491,-497,-502,-507,-512,
  -518,-523,-528,-533,-538,-544,-549,-554,-559,-565,-570,-575,-580,-585,-591,-596,
  -601,-606,-612,-617,-622,-627,-632,-638,-643,-648,-653,-659,-664,-669,-674,-679,
];

#[inline]
pub fn parity32(mut x: u32) -> u32 {
    x ^= x >> 16;
    x ^= x >> 8;
    x ^= x >> 4;
    (0x6996u32 >> (x & 15)) & 1
}

/// The two code bits of encoder state `st`: (POLY1 parity << 1) | POLY2 parity.
#[inline]
pub fn encsym(st: u32) -> u32 {
    (parity32(st & POLY1) << 1) | parity32(st & POLY2)
}

/// `data`: nbits bits, MSB first -> `sym[0..2 nbits]` (0 / 1).
pub fn conv_encode(data: &[u8], nbits: usize, sym: &mut [u8]) {
    let mut st = 0u32;
    for i in 0..nbits {
        st = (st << 1) | ((data[i >> 3] >> (7 - (i & 7))) & 1) as u32;
        let s = encsym(st);
        sym[2 * i] = (s >> 1) as u8;
        sym[2 * i + 1] = (s & 1) as u8;
    }
}

#[derive(Clone, Copy, Default)]
struct Node {
    gamma: i32,
    st: u32,
    /// symbol pair of the 0-branch | 0x100 second branch in use | 0x200 tail node
    sel: u32,
    /// per symbol pair: 2 * metric of the better branch + (1 if that is the 1-branch)
    bf: [i32; 4],
    /// per symbol pair: metric of the other branch
    sec: [i32; 4],
}

/// The decoder's work area (nodes and encoder tables), made once per decode call.
pub struct Fano {
    n: Vec<Node>,
    e0: Vec<u8>,
    e1: Vec<u8>,
    e2: Vec<u8>,
}

pub enum FanoResult {
    Ok,
    CycleLimit,
    Aborted,
}

impl Fano {
    pub fn new() -> Self {
        let mut e0 = vec![0u8; 2048];
        let mut e1 = vec![0u8; 2048];
        let mut e2 = vec![0u8; 1024];
        // the encoder is linear: table[i] = table[i - lowest bit] ^ table[lowest bit]
        for i in 1..2048usize {
            let low = i & i.wrapping_neg();
            if low == i {
                e0[i] = encsym(i as u32) as u8;
                e1[i] = encsym((i as u32) << 11) as u8;
            } else {
                e0[i] = e0[i - low] ^ e0[low];
                e1[i] = e1[i - low] ^ e1[low];
            }
            if i < 1024 {
                e2[i] = if low == i { encsym((i as u32) << 22) as u8 } else { e2[i - low] ^ e2[low] };
            }
        }
        Fano { n: vec![Node::default(); MAXBITS + 2], e0, e1, e2 }
    }

    /// `symbol`: 2 nbits soft symbols, +127 = a confident '1'. `dat` gets (nbits + 7) / 8 bytes.
    /// The same search as WSJT-X fano232.f90 (identical decisions and cycle count).
    pub fn decode(&mut self, symbol: &[i8], nbits: usize, maxcycles: u32, dat: &mut [u8], abort: &mut dyn FnMut() -> bool) -> FanoResult {
        const NDELTA: i32 = 170;
        let met = |x: i32| MET0[(x + 128) as usize] as i32;
        // node index 0 is the sentinel; base = 1
        let (base, end, tail) = (1usize, 1 + nbits, 1 + nbits - 31);
        for i in 0..nbits {
            let a = symbol[2 * i] as i32;
            let b = symbol[2 * i + 1] as i32;
            let a0 = met(a);
            let b0 = met(b);
            let a1 = met(if a > -128 { -a } else { 127 });
            let b1 = met(if b > -128 { -b } else { 127 });
            let mt = [a0 + b0, a0 + b1, a1 + b0, a1 + b1];
            let nd = &mut self.n[base + i];
            for l in 0..4 {
                let (m0, m1) = (mt[l], mt[3 ^ l]); // 0-branch sends pair l, 1-branch the complement
                if base + i >= tail || m0 > m1 {
                    nd.bf[l] = m0 * 2;
                    nd.sec[l] = m1;
                } else {
                    nd.bf[l] = m1 * 2 + 1;
                    nd.sec[l] = m0;
                }
            }
        }
        let n = &mut self.n;
        let (e0, e1, e2) = (&self.e0, &self.e1, &self.e2);
        n[base - 1].gamma = i32::MIN;
        let mut np = base;
        n[np].sel = encsym(0);
        n[np].st = (n[np].bf[n[np].sel as usize] & 1) as u32;
        n[np].gamma = 0;
        let mut g = 0i32;
        let mut cur = n[np].bf[n[np].sel as usize] >> 1;
        let mut nt = 0i32;
        let lim = nbits as u32 * maxcycles;
        let mut it = 1u32;
        while it <= lim {
            let last = (it | 32767).min(lim); // run up to the next abort poll
            let mut cnt = last - it + 1;
            while cnt > 0 {
                let ngamma = g + cur;
                if ngamma >= nt {
                    if ngamma >= nt + NDELTA && g < nt + NDELTA {
                        nt += NDELTA * ((ngamma - nt) / NDELTA);
                    }
                    let st = n[np].st << 1;
                    np += 1;
                    n[np].gamma = ngamma;
                    g = ngamma;
                    if np == end {
                        n[np].st = st;
                        let nbytes = nbits.div_ceil(8);
                        let mut i = 7;
                        for j in 0..nbytes - 1 {
                            dat[j] = (n[base + i].st & 0xff) as u8;
                            i += 8;
                        }
                        dat[nbytes - 1] = 0;
                        return FanoResult::Ok;
                    }
                    let lsym = (e0[(st & 2047) as usize] ^ e1[((st >> 11) & 2047) as usize] ^ e2[(st >> 22) as usize]) as u32;
                    let b = n[np].bf[lsym as usize];
                    cur = b >> 1;
                    n[np].st = st | (b & 1) as u32;
                    n[np].sel = if np >= tail { lsym | 0x200 } else { lsym };
                } else {
                    loop {
                        let gp = n[np - 1].gamma;
                        if gp < nt {
                            nt -= NDELTA;
                            let mut sel = n[np].sel;
                            if sel & 0x100 != 0 {
                                sel &= 3;
                                n[np].sel = sel;
                                n[np].st ^= 1;
                            }
                            cur = n[np].bf[(sel & 3) as usize] >> 1; // np may be a tail node reached by backing up
                            break;
                        }
                        np -= 1;
                        g = gp;
                        let sel = n[np].sel;
                        if sel < 0x100 {
                            n[np].sel = sel | 0x100;
                            n[np].st ^= 1;
                            cur = n[np].sec[sel as usize];
                            break;
                        }
                    }
                }
                cnt -= 1;
            }
            it = last + 1;
            if it <= lim && abort() {
                return FanoResult::Aborted;
            }
        }
        FanoResult::CycleLimit
    }
}

impl Default for Fano {
    fn default() -> Self {
        Self::new()
    }
}
