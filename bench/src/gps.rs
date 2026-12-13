// SPDX-License-Identifier: GPL-3.0-or-later
//! GPS time from NMEA: the RMC sentence names the UTC second its PPS pulse started.
//!
//! A receiver sends, once a second, a PPS pulse at the start of the UTC second and then NMEA
//! sentences about that second; `$GPRMC` / `$GNRMC` carries the time, a validity flag and the date.

/// What an RMC sentence says.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rmc {
    /// Unix time (s) of the whole second named.
    pub utc_s: i64,
    /// The fraction after the second in the time field, ms (0 at the PPS edge for 1 Hz output).
    pub frac_ms: u32,
    /// Status `A`: the receiver has a fix (time from satellites); `V`: not trusted.
    pub valid: bool,
}

/// The sentence between `$` and `*` checks against its two hex digits.  `line` starts with `$`
/// (trailing CR / LF allowed).
pub fn checksum_ok(line: &[u8]) -> bool {
    let Some(star) = line.iter().position(|&c| c == b'*') else { return false };
    if line.first() != Some(&b'$') || line.len() < star + 3 {
        return false;
    }
    let x = line[1..star].iter().fold(0u8, |a, &c| a ^ c);
    let hex = |c: u8| match c {
        b'0'..=b'9' => Some(c - b'0'),
        b'A'..=b'F' => Some(c - b'A' + 10),
        b'a'..=b'f' => Some(c - b'a' + 10),
        _ => None,
    };
    match (hex(line[star + 1]), hex(line[star + 2])) {
        (Some(h), Some(l)) => (h << 4 | l) == x,
        _ => false,
    }
}

/// Days from 1970-01-01 to the given date (proleptic Gregorian).
pub fn days_from_civil(y: i64, m: u32, d: u32) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let mp = (m as i64 + 9) % 12;
    let doy = (153 * mp + 2) / 5 + d as i64 - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + doe - 719_468
}

fn num(s: &[u8]) -> Option<u32> {
    if s.is_empty() || !s.iter().all(u8::is_ascii_digit) {
        return None;
    }
    Some(s.iter().fold(0u32, |a, &c| a * 10 + (c - b'0') as u32))
}

/// Parse an RMC sentence (any talker: GP, GN, GL, ...); None for anything else, a bad checksum or
/// no time / date.
pub fn parse_rmc(line: &[u8]) -> Option<Rmc> {
    if line.len() < 7 || &line[3..6] != b"RMC" || !checksum_ok(line) {
        return None;
    }
    let star = line.iter().position(|&c| c == b'*')?;
    let mut f = line[..star].split(|&c| c == b',');
    f.next(); // $xxRMC
    let time = f.next()?;
    let status = f.next()?;
    let date = f.nth(6)?; // lat, N/S, lon, E/W, speed, course, date
    if time.len() < 6 || date.len() != 6 {
        return None;
    }
    let (hh, mm, ss) = (num(&time[0..2])?, num(&time[2..4])?, num(&time[4..6])?);
    let frac_ms = if time.len() > 7 && time[6] == b'.' {
        let d = &time[7..];
        let v = num(d)?;
        match d.len() {
            1 => v * 100,
            2 => v * 10,
            3 => v,
            n => v / 10u32.pow(n as u32 - 3),
        }
    } else {
        0
    };
    let (dd, mo, yy) = (num(&date[0..2])?, num(&date[2..4])?, num(&date[4..6])?);
    if hh > 23 || mm > 59 || ss > 60 || !(1..=12).contains(&mo) || !(1..=31).contains(&dd) {
        return None;
    }
    let year = if yy < 80 { 2000 + yy as i64 } else { 1900 + yy as i64 };
    let utc_s = days_from_civil(year, mo, dd) * 86_400 + (hh * 3600 + mm * 60 + ss) as i64;
    Some(Rmc { utc_s, frac_ms, valid: status == b"A" })
}
