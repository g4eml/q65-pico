// SPDX-License-Identifier: GPL-3.0-or-later
//! XPT2046 resistive touch controller on SPI1 (CS GPIO16), read with the same checks as the board's
//! C++ `Touch_XPT2046_Filtered` (taken from TFT_eSPI's getTouch / validTouch):
//!
//! 1. wait until the pressure (Z) stops rising, so the reading is taken once the finger has settled;
//! 2. reject the touch unless Z is above a threshold (600; 175 while calibrating, as the corner
//!    targets read low);
//! 3. take two readings 2 ms apart and reject the touch unless they agree within 20 raw counts;
//! 4. once a touch is accepted, drop the threshold to 20 for 50 ms so a held press doesn't flicker.
//!
//! Each reading is the median of a burst of 7 Y / Z1 / X / Z2 conversions.

use crate::lcd::{delay_us, touch_xfer};

pub const Z_THRESHOLD: i32 = 600;
pub const Z_CALIBRATE: i32 = 175;
const Z_HELD: i32 = 20;
const HOLD_US: u64 = 50_000;
const RAW_ERR: i32 = 20;

fn median(v: &mut [i32]) -> i32 {
    v.sort_unstable();
    v[v.len() / 2]
}

/// One burst: median raw X, Y (None if too few valid) and Z (0 = not touched).
fn sample() -> (Option<(i32, i32)>, i32) {
    let mut d = [0u8; 57];
    for j in 0..7 {
        d[j * 8] = 0x91; // Y
        d[j * 8 + 2] = 0xB1; // Z1
        d[j * 8 + 4] = 0xD1; // X
        d[j * 8 + 6] = 0xC1; // Z2
    }
    d[56] = 0x80; // power down after the last conversion
    touch_xfer(&mut d);
    let (mut xs, mut ys, mut zs) = ([0i32; 7], [0i32; 7], [0i32; 7]);
    let (mut nx, mut ny) = (0, 0);
    for j in 0..7 {
        let r = |k: usize| ((d[j * 8 + k] as i32) << 8 | d[j * 8 + k + 1] as i32) >> 3;
        let (ry, rz1, rx, rz2) = (r(1), r(3), r(5), r(7));
        if rx > 128 && rx <= 3968 {
            xs[nx] = rx;
            nx += 1;
        }
        if ry > 128 && ry <= 3968 {
            ys[ny] = ry;
            ny += 1;
        }
        let z = 4095 + rz1 - rz2;
        zs[j] = if z >= 4095 { 0 } else { z.max(0) };
    }
    let z = median(&mut zs);
    if nx < 3 || ny < 3 {
        return (None, z);
    }
    (Some((median(&mut xs[..nx]), median(&mut ys[..ny]))), z)
}

fn valid_touch(threshold: i32) -> Option<(i32, i32)> {
    // wait until the pressure stops rising (at most 20 ms)
    let mut z_prev = -1;
    let mut z1 = 0;
    for _ in 0..20 {
        let (p, z) = sample();
        p?;
        z1 = z;
        if z1 <= z_prev {
            break;
        }
        z_prev = z1;
        delay_us(1000);
    }
    if z1 <= threshold {
        return None;
    }
    delay_us(1000);
    let (p1, z1) = sample();
    let (x1, y1) = p1?;
    if z1 <= threshold {
        return None;
    }
    delay_us(2000);
    let (p2, z2) = sample();
    let (x2, y2) = p2?;
    if z2 <= threshold || (x1 - x2).abs() > RAW_ERR || (y1 - y2).abs() > RAW_ERR {
        return None;
    }
    Some(((x1 + x2) / 2, (y1 + y2) / 2))
}

pub struct Touch {
    /// Timer until which a held press uses the low threshold.
    held_until: u64,
    /// Whether the last poll found a press (a tap is the start of a press).
    down: bool,
}

impl Touch {
    pub const fn new() -> Self {
        Touch { held_until: 0, down: false }
    }

    /// Whether the last poll found the screen still pressed (for a long press).
    pub fn pressed(&self) -> bool {
        self.down
    }
    /// Poll: the raw position of a new press (a tap), if one started since the last poll.
    pub fn tap(&mut self, now: u64, threshold: i32) -> Option<(i32, i32)> {
        // quick look first: nothing pressed is the usual case and costs one burst (0.2 ms)
        if !self.down && sample().1 <= threshold {
            return None;
        }
        let thr = if now < self.held_until { Z_HELD } else { threshold };
        let mut p = None;
        for _ in 0..5 {
            p = valid_touch(thr);
            if p.is_some() {
                break;
            }
        }
        match p {
            Some(xy) => {
                self.held_until = now + HOLD_US;
                let new = !self.down;
                self.down = true;
                new.then_some(xy)
            }
            None => {
                self.down = false;
                self.held_until = 0;
                None
            }
        }
    }
}

/// Raw to screen: from three taps at known screen points, for one display rotation.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Cal {
    /// Raw Y runs along the screen's x (the panel is turned against the touch sheet).
    pub swap: bool,
    /// The rotation it was made in (1 or 3); in the other the screen is turned half round.
    pub rot: u8,
    /// Raw values (after the swap) at screen x = CAL_LO_X, CAL_HI_X and y = CAL_LO_Y, CAL_HI_Y.
    pub x_lo: i32,
    pub x_hi: i32,
    pub y_lo: i32,
    pub y_hi: i32,
}

/// The calibration targets: top left, top right, bottom left (screen 480 x 320).
pub const CAL_LO_X: i32 = 30;
pub const CAL_HI_X: i32 = 449;
pub const CAL_LO_Y: i32 = 30;
pub const CAL_HI_Y: i32 = 289;
pub const CAL_POINTS: [(i32, i32); 3] = [(CAL_LO_X, CAL_LO_Y), (CAL_HI_X, CAL_LO_Y), (CAL_LO_X, CAL_HI_Y)];

impl Cal {
    /// From the raw readings at the three targets; None if they make no sense.
    pub fn from_taps(raw: &[(i32, i32); 3], rot: u8) -> Option<Cal> {
        let [tl, tr, bl] = *raw;
        // going right along the top: whichever raw axis moved more is the screen's x
        let swap = (tr.1 - tl.1).abs() > (tr.0 - tl.0).abs();
        let s = |p: (i32, i32)| if swap { (p.1, p.0) } else { p };
        let (tl, tr, bl) = (s(tl), s(tr), s(bl));
        let c = Cal { swap, rot, x_lo: tl.0, x_hi: tr.0, y_lo: (tl.1 + tr.1) / 2, y_hi: bl.1 };
        // the targets are most of the screen apart: expect well over 1000 raw counts
        ((c.x_hi - c.x_lo).abs() > 1000 && (c.y_hi - c.y_lo).abs() > 700).then_some(c)
    }

    /// Screen position of a raw reading, for the display in rotation `rot`.
    pub fn map(&self, raw: (i32, i32), rot: u8, w: i32, h: i32) -> (i32, i32) {
        let (rx, ry) = if self.swap { (raw.1, raw.0) } else { raw };
        let x = CAL_LO_X + (rx - self.x_lo) * (CAL_HI_X - CAL_LO_X) / (self.x_hi - self.x_lo);
        let y = CAL_LO_Y + (ry - self.y_lo) * (CAL_HI_Y - CAL_LO_Y) / (self.y_hi - self.y_lo);
        let (x, y) = (x.clamp(0, w - 1), y.clamp(0, h - 1));
        if rot != self.rot {
            (w - 1 - x, h - 1 - y)
        } else {
            (x, y)
        }
    }
}
