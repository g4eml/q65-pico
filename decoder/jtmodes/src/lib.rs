// SPDX-License-Identifier: GPL-3.0-or-later
//! JT4, JT65 and PI4 decoders for the Pico receiver, in the manner of its Q65 decoder: `no_std`
//! with `alloc`, the audio read in short pieces from a [`SampleSource`] (the SD card on the Pico),
//! a bounded work area (less memory = more passes over the audio, the same result).
//!
//! - [`jt4`]: port of the IC-705 / IC-9700 JT4 app's decoder (`jt4dec.c`, `fano232.c`,
//!   `jt72msg.c`, after WSJT-X);
//! - [`pi4`]: port of the PI4 app's decoder (`pi4dec.c`, after the OZ2M / DJ5HG specification);
//! - [`jt65`]: written here in the same style, with mfsk-core's RS(63,12) and its port of WSJT-X's
//!   stochastic Chase search.
//!
//! The ports keep the C code's arithmetic and order of operations, so on a PC they give the same
//! decodes as the C decoders (checked with `hostcheck`).
#![no_std]
extern crate alloc;

pub mod fano;
pub mod jt4;
pub mod jt65;
pub mod jt72;
pub mod pi4;
pub mod util;

pub use q65beacon::SampleSource;

use alloc::string::String;

/// Called every few ms of work (the receiver writes the audio queue to the card, serves the screen);
/// returning true stops the decode, keeping what was decoded so far.
pub type Poll<'a> = &'a mut dyn FnMut() -> bool;

/// One decoded message.
#[derive(Clone, Debug, PartialEq)]
pub struct Decode {
    pub text: String,
    /// Audio frequency: tone 0 for JT4 and PI4, the sync tone for JT65 (as WSJT-X shows them).
    pub freq_hz: f32,
    /// Start of the signal minus the nominal start given to the decoder, s.
    pub dt_s: f32,
    /// S/N in 2500 Hz.
    pub snr_db: f32,
    /// JT4 / JT65: 10 x the sync z-score; PI4: % of the 146 code bits whose hard decision agrees.
    pub quality: i32,
}
