// SPDX-License-Identifier: GPL-3.0-or-later
//! The receiver's other modes: JT4 (A..G), JT65 (A..C) and PI4, decoded by the `jtmodes` crate
//! from the same 8 kHz captures as Q65, with the audio read from the capture (the SD card on the
//! Pico) and a bounded work area on the heap.
//!
//! All three are one-minute modes: JT4 and JT65 start 1 s after the minute (WSJT-X), PI4 on the
//! minute (the PI4 beacon specification).  The DT shown is from that start, as WSJT-X shows it.

use crate::Platform;
use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;
pub use jtmodes::Decode;
use q65beacon::SampleSource;

/// Mode families.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Family {
    Q65,
    Jt4,
    Jt65,
    Pi4,
}

impl Family {
    pub const ALL: [Family; 4] = [Family::Q65, Family::Jt4, Family::Jt65, Family::Pi4];

    pub fn name(self) -> &'static str {
        match self {
            Family::Q65 => "Q65",
            Family::Jt4 => "JT4",
            Family::Jt65 => "JT65",
            Family::Pi4 => "PI4",
        }
    }

    /// Number of submodes (A, B, ...); PI4 has none.
    pub fn submodes(self) -> u8 {
        match self {
            Family::Q65 => 5,
            Family::Jt4 => 7,
            Family::Jt65 => 3,
            Family::Pi4 => 0,
        }
    }

    /// The code kept in flash.
    pub fn code(self) -> u32 {
        match self {
            Family::Q65 => 0,
            Family::Jt4 => 1,
            Family::Jt65 => 2,
            Family::Pi4 => 3,
        }
    }

    pub fn from_code(c: u32) -> Option<Family> {
        Family::ALL.iter().copied().find(|f| f.code() == c)
    }

    /// Nominal TX start in the period, s (Q65 as WSJT-X: 0.5 s into 15 / 30 s periods, 1 s into 60 s).
    pub fn tx_start_s(self, period_s: u32) -> f32 {
        match self {
            Family::Q65 => {
                if period_s == 60 {
                    1.0
                } else {
                    0.5
                }
            }
            Family::Jt4 | Family::Jt65 => 1.0,
            Family::Pi4 => 0.0,
        }
    }
}

/// The mode's name as shown: `Q65-30B`, `JT4G`, `JT65B`, `PI4`.
pub fn mode_name(fam: Family, period_s: u32, submode: u8) -> String {
    let sub = (b'A' + submode) as char;
    match fam {
        Family::Q65 => alloc::format!("Q65-{}{}", period_s, sub),
        Family::Jt4 | Family::Jt65 => alloc::format!("{}{}", fam.name(), sub),
        Family::Pi4 => String::from("PI4"),
    }
}

/// Parse a mode as typed: `30B` or `Q65-30B` (Q65), `JT4G`, `JT65B`, `PI4` (any case).
/// Returns (family, period, submode).
pub fn parse_mode(s: &str) -> Option<(Family, u32, u8)> {
    let u = s.trim().to_ascii_uppercase();
    let u = u.as_str();
    let sub = |rest: &str, fam: Family| -> Option<u8> {
        let b = rest.as_bytes();
        (b.len() == 1 && b[0] >= b'A' && b[0] < b'A' + fam.submodes()).then(|| b[0] - b'A')
    };
    if u == "PI4" {
        return Some((Family::Pi4, 60, 0));
    }
    // JT65 before JT4: "JT65B" also starts with "JT"
    if let Some(r) = u.strip_prefix("JT65") {
        return Some((Family::Jt65, 60, sub(r, Family::Jt65)?));
    }
    if let Some(r) = u.strip_prefix("JT4") {
        return Some((Family::Jt4, 60, sub(r, Family::Jt4)?));
    }
    let q = u.strip_prefix("Q65-").or_else(|| u.strip_prefix("Q65")).unwrap_or(u);
    let (num, s) = q.split_at(q.len().saturating_sub(1));
    match num.parse::<u32>() {
        Ok(p @ (15 | 30 | 60)) => Some((Family::Q65, p, sub(s, Family::Q65)?)),
        _ => None,
    }
}

/// The work area the decoders get on the heap (the radio apps give 240 KiB; less takes more
/// passes over the audio with the same result).  `hostcheck modes` measures the heap it takes.
pub const WORK_BYTES: usize = 160 * 1024;

/// The outcome of one decode of a JT4 / JT65 / PI4 period.
pub struct JtResult {
    pub decodes: Vec<Decode>,
    pub ms: u32,
}

/// Decode one minute: `src` is 8 kHz audio starting at the minute.  `fmin`..`fmax` is the search
/// range for the lowest tone (JT4, PI4) or the sync tone (JT65).
pub fn decode<P: Platform, S: SampleSource + ?Sized>(p: &mut P, src: &S, fam: Family, submode: u8, fmin: f32, fmax: f32) -> JtResult {
    let t0 = p.now_us();
    let mut last = t0;
    let mut poll = || {
        let now = p.now_us();
        if now - last >= 2000 {
            last = now;
            p.idle();
        }
        p.stop()
    };
    let start = fam.tx_start_s(60);
    let decodes = match fam {
        Family::Jt4 => jtmodes::jt4::decode(src, 8000, submode, fmin, fmax, start, 4, WORK_BYTES, &mut poll),
        Family::Jt65 => jtmodes::jt65::decode(src, 8000, submode, fmin, fmax, start, 4, WORK_BYTES, &mut poll),
        Family::Pi4 => jtmodes::pi4::decode(src, 8000, fmin, fmax, start, 4, WORK_BYTES, &mut poll),
        Family::Q65 => Vec::new(),
    };
    let ms = ((p.now_us() - t0) / 1000) as u32;
    JtResult { decodes, ms }
}

/// A test signal: `msg` in the mode as 8 kHz audio of `seconds`, starting `dt` s after the mode's
/// TX start in a one-minute period, tone 0 (JT65: the sync tone) at `f0` Hz, peak amplitude `amp`.
/// None if the message cannot be sent in the mode.
pub fn synth(fam: Family, submode: u8, msg: &str, f0: f64, dt: f64, amp: f64, seconds: f64) -> Option<Vec<f32>> {
    let mut out = vec![0.0f32; (seconds * 8000.0) as usize];
    synth_into(&mut out, fam, 60, submode, msg, f0, fam.tx_start_s(60) as f64 + dt, amp).then_some(out)
}

/// Add `msg` in the mode (Q65: of `period_s`) to `out` (8 kHz), its first symbol at `start_s` s,
/// tone 0 at `f0` Hz.  Phase-continuous FSK with exact fractional symbol timing.  False if the
/// message cannot be sent in the mode.
pub fn synth_into(out: &mut [f32], fam: Family, period_s: u32, submode: u8, msg: &str, f0: f64, start_s: f64, amp: f64) -> bool {
    let (tones, rate, spacing): (Vec<u8>, f64, f64) = match fam {
        Family::Jt4 => match jtmodes::jt4::encode(msg) {
            Some(t) => (t.to_vec(), 11025.0 / 2520.0, jtmodes::jt4::tone_spacing(submode) as f64),
            None => return false,
        },
        Family::Jt65 => match jtmodes::jt65::encode(msg) {
            Some(t) => (t.to_vec(), 11025.0 / 4096.0, jtmodes::jt65::tone_spacing(submode) as f64),
            None => return false,
        },
        Family::Pi4 => (jtmodes::pi4::encode(msg).to_vec(), 6.0, jtmodes::pi4::TONE_SPACING as f64),
        Family::Q65 => match crate::pack_msg(msg) {
            Some(bits) => {
                let rate = q65_baud(period_s) as f64;
                (q65beacon::mfsk_core::q65::tx::encode_channel_symbols(&bits).to_vec(), rate, rate * (1u32 << submode) as f64)
            }
            None => return false,
        },
    };
    let fs = 8000.0;
    let nsps = fs / rate;
    let s0 = libm::round(start_s * fs) as i64;
    let mut ph = 0.0f64;
    for (k, &t) in tones.iter().enumerate() {
        let a = libm::round(k as f64 * nsps) as i64;
        let e = libm::round((k + 1) as f64 * nsps) as i64;
        let w = core::f64::consts::TAU * (f0 + t as f64 * spacing) / fs;
        for j in a..e {
            let i = s0 + j;
            if i >= 0 && (i as usize) < out.len() {
                out[i as usize] += (amp * libm::sin(ph)) as f32;
            }
            ph += w;
            if ph > core::f64::consts::TAU {
                ph -= core::f64::consts::TAU;
            }
        }
    }
    true
}

/// Q65 symbol rate, baud (WSJT-X: 1800 / 3600 / 7200 samples at 12 kHz).
pub fn q65_baud(period_s: u32) -> f32 {
    12000.0 / (period_s as f32 * 120.0)
}
