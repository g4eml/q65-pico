// SPDX-License-Identifier: GPL-3.0-or-later
//! UTC kept from a free-running microsecond timer.
//!
//! A time source (the PC over USB serial, or a GPS PPS edge with its NMEA time) calls
//! [`Clock::sync`] with "UTC was `utc_us` when the timer read `timer_us`".  Between syncs the clock
//! runs on the timer, corrected by a rate (ppm) measured from two syncs at least
//! [`MIN_RATE_INTERVAL_US`] apart, so the board's crystal error does not build up.

/// Shortest interval between two syncs that is used to measure the timer's rate.
pub const MIN_RATE_INTERVAL_US: u64 = 60_000_000;
/// Largest rate correction accepted (a crystal is within about +-50 ppm; more means a bad sync).
pub const MAX_PPM: f64 = 500.0;

#[derive(Clone, Copy, Debug)]
pub struct Clock {
    synced: bool,
    /// The last sync: timer reading and UTC (microseconds since 1970).
    base_timer: u64,
    base_utc: i64,
    /// The sync the rate was last measured from.
    rate_timer: u64,
    rate_utc: i64,
    /// Timer rate error: UTC advances (1 + ppm / 1e6) us per timer us.
    ppm: f64,
    /// The rate was measured from syncs (not just given with [`Clock::set_rate`]).
    measured: bool,
    /// rate_timer / rate_utc hold a real sync (not cleared by a [`Clock::set`]).
    rate_ref: bool,
}

/// What a sync found.
#[derive(Clone, Copy, Debug)]
pub struct SyncReport {
    /// The clock's error just before the sync (clock minus the new time), us; None on the first sync.
    pub error_us: Option<i64>,
    /// The rate correction now in use, ppm, and whether this sync measured it.
    pub ppm: f64,
    pub rate_updated: bool,
}

impl Default for Clock {
    fn default() -> Self {
        Self::new()
    }
}

impl Clock {
    pub const fn new() -> Self {
        Self { synced: false, base_timer: 0, base_utc: 0, rate_timer: 0, rate_utc: 0, ppm: 0.0, measured: false, rate_ref: false }
    }

    /// Use a rate known from before (e.g. kept from an earlier run) until syncs measure one.
    pub fn set_rate(&mut self, ppm: f64) {
        if ppm.abs() <= MAX_PPM && !self.measured {
            self.ppm = ppm;
        }
    }

    /// Whether the rate in use was measured from syncs since start.
    pub fn rate_measured(&self) -> bool {
        self.measured
    }

    pub fn is_synced(&self) -> bool {
        self.synced
    }

    pub fn ppm(&self) -> f64 {
        self.ppm
    }

    /// Microseconds since the last sync, by the timer.
    pub fn age_us(&self, timer_us: u64) -> u64 {
        timer_us.saturating_sub(self.base_timer)
    }

    /// UTC in microseconds since 1970 at timer reading `timer_us` (None until the first sync).
    pub fn utc_us(&self, timer_us: u64) -> Option<i64> {
        if !self.synced {
            return None;
        }
        let dt = timer_us as i64 - self.base_timer as i64;
        Some(self.base_utc + dt + (dt as f64 * self.ppm * 1e-6) as i64)
    }

    /// The timer reading at which the clock will show `utc_us` (None until the first sync).
    pub fn timer_at(&self, utc_us: i64) -> Option<u64> {
        if !self.synced {
            return None;
        }
        let du = (utc_us - self.base_utc) as f64;
        Some((self.base_timer as i64 + (du / (1.0 + self.ppm * 1e-6)) as i64).max(0) as u64)
    }

    /// Set the clock by hand (UTC `utc_us` at timer `timer_us`): keeps the rate in use, and the
    /// next sync does not measure a rate across this rough setting.
    pub fn set(&mut self, utc_us: i64, timer_us: u64) {
        self.synced = true;
        self.base_timer = timer_us;
        self.base_utc = utc_us;
        self.rate_ref = false;
    }

    /// UTC was `utc_us` when the timer read `timer_us`.
    pub fn sync(&mut self, utc_us: i64, timer_us: u64) -> SyncReport {
        let error_us = self.utc_us(timer_us).map(|c| c - utc_us);
        let mut rate_updated = false;
        if !self.synced || !self.rate_ref {
            self.rate_timer = timer_us;
            self.rate_utc = utc_us;
            self.rate_ref = true;
        } else {
            let dt_timer = timer_us.saturating_sub(self.rate_timer);
            if dt_timer >= MIN_RATE_INTERVAL_US {
                let dt_utc = (utc_us - self.rate_utc) as f64;
                let ppm = (dt_utc / dt_timer as f64 - 1.0) * 1e6;
                if ppm.abs() <= MAX_PPM {
                    self.ppm = ppm;
                    self.measured = true;
                    rate_updated = true;
                }
                self.rate_timer = timer_us;
                self.rate_utc = utc_us;
            }
        }
        self.synced = true;
        self.base_timer = timer_us;
        self.base_utc = utc_us;
        SyncReport { error_us, ppm: self.ppm, rate_updated }
    }
}

/// The first period boundary (UTC us) strictly after `utc_us`, for a period in seconds.
pub fn next_boundary(utc_us: i64, period_s: u32) -> i64 {
    let p = period_s as i64 * 1_000_000;
    (utc_us.div_euclid(p) + 1) * p
}

/// "HH:MM:SS.mmm" of a UTC time.
pub fn hms(utc_us: i64, out: &mut impl core::fmt::Write) -> core::fmt::Result {
    let day_us = utc_us.rem_euclid(86_400_000_000);
    let s = day_us / 1_000_000;
    write!(out, "{:02}:{:02}:{:02}.{:03}", s / 3600, (s / 60) % 60, s % 60, (day_us / 1000) % 1000)
}
