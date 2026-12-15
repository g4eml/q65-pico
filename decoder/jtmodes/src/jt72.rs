// SPDX-License-Identifier: GPL-3.0-or-later
//! The 72-bit message of JT4 and JT65: unpacking is a port of the radio app's `jt72msg.c` (WSJT-X
//! `lib/packjt.f90`: unpackmsg, unpackcall, unpackgrid, unpacktext, getpfx2, grid2k); packing of
//! standard messages and free text after its `jt4enc.c` (packmsg, packcall, packgrid, packtext).
//! Derived from WSJT-X (C) Joe Taylor K1JT et al., GPL-3.0.

use alloc::string::String;

const NBASE: i32 = 262_177_560; // 37*36*10*27*27*27
const NGBASE: i32 = 32400; // 180*180

static PFX_TAB: &[&str] = &[
    "1A", "1S", "3A", "3B6", "3B8", "3B9", "3C", "3C0", "3D2", "3D2C", "3D2R", "3DA", "3V", "3W", "3X", "3Y", "3YB", "3YP", "4J",
    "4L", "4S", "4U1I", "4U1U", "4W", "4X", "5A", "5B", "5H", "5N", "5R", "5T", "5U", "5V", "5W", "5X", "5Z", "6W", "6Y", "7O", "7P",
    "7Q", "7X", "8P", "8Q", "8R", "9A", "9G", "9H", "9J", "9K", "9L", "9M2", "9M6", "9N", "9Q", "9U", "9V", "9X", "9Y", "A2", "A3",
    "A4", "A5", "A6", "A7", "A9", "AP", "BS7", "BV", "BV9", "BY", "C2", "C3", "C5", "C6", "C9", "CE", "CE0X", "CE0Y", "CE0Z", "CE9",
    "CM", "CN", "CP", "CT", "CT3", "CU", "CX", "CY0", "CY9", "D2", "D4", "D6", "DL", "DU", "E3", "E4", "EA", "EA6", "EA8", "EA9", "EI",
    "EK", "EL", "EP", "ER", "ES", "ET", "EU", "EX", "EY", "EZ", "F", "FG", "FH", "FJ", "FK", "FKC", "FM", "FO", "FOA", "FOC", "FOM",
    "FP", "FR", "FRG", "FRJ", "FRT", "FT5W", "FT5X", "FT5Z", "FW", "FY", "M", "MD", "MI", "MJ", "MM", "MU", "MW", "H4", "H40", "HA",
    "HB", "HB0", "HC", "HC8", "HH", "HI", "HK", "HK0", "HK0M", "HL", "HM", "HP", "HR", "HS", "HV", "HZ", "I", "IS", "IS0", "J2",
    "J3", "J5", "J6", "J7", "J8", "JA", "JDM", "JDO", "JT", "JW", "JX", "JY", "K", "KG4", "KH0", "KH1", "KH2", "KH3", "KH4", "KH5",
    "KH5K", "KH6", "KH7", "KH8", "KH9", "KL", "KP1", "KP2", "KP4", "KP5", "LA", "LU", "LX", "LY", "LZ", "OA", "OD", "OE", "OH", "OH0",
    "OJ0", "OK", "OM", "ON", "OX", "OY", "OZ", "P2", "P4", "PA", "PJ2", "PJ7", "PY", "PY0F", "PT0S", "PY0T", "PZ", "R1F", "R1M",
    "S0", "S2", "S5", "S7", "S9", "SM", "SP", "ST", "SU", "SV", "SVA", "SV5", "SV9", "T2", "T30", "T31", "T32", "T33", "T5", "T7",
    "T8", "T9", "TA", "TF", "TG", "TI", "TI9", "TJ", "TK", "TL", "TN", "TR", "TT", "TU", "TY", "TZ", "UA", "UA2", "UA9", "UK", "UN",
    "UR", "V2", "V3", "V4", "V5", "V6", "V7", "V8", "VE", "VK", "VK0H", "VK0M", "VK9C", "VK9L", "VK9M", "VK9N", "VK9W", "VK9X",
    "VP2E", "VP2M", "VP2V", "VP5", "VP6", "VP6D", "VP8", "VP8G", "VP8H", "VP8O", "VP8S", "VP9", "VQ9", "VR", "VU", "VU4", "VU7",
    "XE", "XF4", "XT", "XU", "XW", "XX9", "XZ", "YA", "YB", "YI", "YJ", "YK", "YL", "YN", "YO", "YS", "YU", "YV", "YV0", "Z2", "Z3",
    "ZA", "ZB", "ZC4", "ZD7", "ZD8", "ZD9", "ZF", "ZK1N", "ZK1S", "ZK2", "ZK3", "ZL", "ZL7", "ZL8", "ZL9", "ZP", "ZS", "ZS8", "KC4",
    "E5",
];
const NZ: i32 = 339;
const SFX_TAB: [u8; 12] = *b"P0123456789A";
const C37: &[u8] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ ";
const C42: &[u8] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ +-./?";

/// Fortran-style fixed-width strings: space padded.
type S12 = [u8; 12];

fn slen_trim(s: &[u8]) -> usize {
    let mut w = s.len();
    while w > 0 && s[w - 1] == b' ' {
        w -= 1;
    }
    w
}

/// d(pos:) = src, bounded by d's width
fn sapp(d: &mut [u8], pos: &mut usize, src: &[u8]) {
    for &c in src {
        if *pos >= d.len() {
            break;
        }
        d[*pos] = c;
        *pos += 1;
    }
}

fn unpackcall(mut n: i32, word: &mut S12, iv2: &mut i32, psfx: &mut [u8; 4]) {
    *word = [b' '; 12];
    *psfx = [b' '; 4];
    word[..6].fill(b'.');
    *iv2 = 0;
    if n < 262_177_560 {
        word[5] = C37[(n % 27 + 10) as usize];
        n /= 27;
        word[4] = C37[(n % 27 + 10) as usize];
        n /= 27;
        word[3] = C37[(n % 27 + 10) as usize];
        n /= 27;
        word[2] = C37[(n % 10) as usize];
        n /= 10;
        word[1] = C37[(n % 36) as usize];
        n /= 36;
        word[0] = C37[n as usize];
        let mut i = 0;
        while i < 4 && word[i] == b' ' {
            i += 1;
        }
        if i < 4 && i > 0 {
            word.copy_within(i..12, 0);
            word[12 - i..].fill(b' ');
        }
    } else if n < 267_796_946 {
        let (mut ps, mut base) = (0, 0);
        if (262_178_563..=264_002_071).contains(&n) {
            *iv2 = 1;
            base = 262_178_563;
            ps = 4;
        } else if (264_002_072..=265_825_580).contains(&n) {
            *iv2 = 2;
            base = 264_002_072;
            ps = 4;
        } else if (265_825_581..=267_649_089).contains(&n) {
            *iv2 = 3;
            base = 265_825_581;
            ps = 4;
        } else if (267_649_090..=267_698_374).contains(&n) {
            *iv2 = 4;
            base = 267_649_090;
            ps = 3;
        } else if (267_698_375..=267_747_659).contains(&n) {
            *iv2 = 5;
            base = 267_698_375;
            ps = 3;
        } else if (267_747_660..=267_796_944).contains(&n) {
            *iv2 = 6;
            base = 267_747_660;
            ps = 3;
        } else if n == 267_796_945 {
            *iv2 = 7;
        }
        if ps > 0 {
            n -= base;
            for i in (1..ps).rev() {
                psfx[i] = C37[(n % 37) as usize];
                n /= 37;
            }
            psfx[0] = C37[n as usize];
        }
    }
    if word[0] == b'3' && word[1] == b'D' && word[2] == b'0' {
        // '3DA0'//word(4:)
        for j in (4..12).rev() {
            word[j] = word[j - 1];
        }
        word[2] = b'A';
        word[3] = b'0';
    }
    if word[0] == b'Q' && word[1].is_ascii_uppercase() {
        // '3X'//word(2:)
        for j in (2..12).rev() {
            word[j] = word[j - 1];
        }
        word[0] = b'3';
        word[1] = b'X';
    }
}

/// Fortran write(..., '(i3.2)') into 3 characters
fn fmt_i32(d: &mut [u8], n: i32) {
    let a = n.abs();
    d[0] = if n < 0 { b'-' } else { b' ' };
    if a >= 100 {
        d[0] = b'0' + (a / 100 % 10) as u8;
    }
    d[1] = b'0' + ((a / 10) % 10) as u8;
    d[2] = b'0' + (a % 10) as u8;
}

fn unpackgrid(ng: i32, grid: &mut [u8; 4]) {
    *grid = [b' '; 4];
    if ng < NGBASE {
        let dlat = ng % 180 - 90;
        let mut dlong = (ng / 180) * 2 - 180 + 2;
        if dlong < -180 {
            dlong += 360;
        }
        if dlong > 180 {
            dlong -= 360;
        }
        let nlong = 12 * (180 - dlong);
        let n1 = nlong / 240;
        let n2 = (nlong - 240 * n1) / 24;
        grid[0] = b'A' + n1 as u8;
        grid[2] = b'0' + n2 as u8;
        let nlat = 24 * (dlat + 90);
        let n1 = nlat / 240;
        let n2 = (nlat - 240 * n1) / 24;
        grid[1] = b'A' + n1 as u8;
        grid[3] = b'0' + n2 as u8;
        if grid[0] == b'K' && grid[1] == b'A' {
            let n = (grid[2] - b'0') as i32 * 10 + (grid[3] - b'0') as i32 - 50;
            *grid = [b' '; 4];
            fmt_i32(&mut grid[..], n);
            if grid[0] == b' ' {
                grid[0] = b'+';
            }
        } else if grid[0] == b'L' && grid[1] == b'A' {
            let n = (grid[2] - b'0') as i32 * 10 + (grid[3] - b'0') as i32 - 50;
            *grid = [b' '; 4];
            grid[0] = b'R';
            fmt_i32(&mut grid[1..], n);
            if grid[1] == b' ' {
                grid[1] = b'+';
            }
        }
        return;
    }
    let n = ng - NGBASE - 1;
    if (1..=30).contains(&n) {
        fmt_i32(&mut grid[..], -n);
    } else if (31..=60).contains(&n) {
        grid[0] = b'R';
        fmt_i32(&mut grid[1..], -(n - 30));
    } else if n == 61 {
        grid[0] = b'R';
        grid[1] = b'O';
    } else if n == 62 {
        grid[..3].copy_from_slice(b"RRR");
    } else if n == 63 {
        grid[0] = b'7';
        grid[1] = b'3';
    }
}

fn nint_f(x: f32) -> i32 {
    if x >= 0.0 {
        (x + 0.5) as i32
    } else {
        -((-x + 0.5) as i32)
    }
}

/// grid2k(grid//'ma')
fn grid2k(grid: &[u8; 4]) -> i32 {
    let g1 = grid[0].to_ascii_uppercase() as i32;
    let g2 = grid[1].to_ascii_uppercase() as i32;
    let (g3, g4) = (grid[2] as i32, grid[3] as i32);
    let nlong = 180 - 20 * (g1 - b'A' as i32);
    let n20d = 2 * (g3 - b'0' as i32);
    let dlong = nlong as f32 - n20d as f32 - 62.5 / 60.0;
    let nlat = -90 + 10 * (g2 - b'A' as i32) + g4 - b'0' as i32;
    let dlat = nlat as f32 + 1.25 / 60.0;
    let il = nint_f(dlong);
    let ia = nint_f(dlat);
    if ia >= 85 {
        5 * (il + 179) / 2 + ia - 84
    } else {
        0
    }
}

fn getpfx2(k0: i32, cs: &mut S12) {
    let k = if k0 > 450 { k0 - 450 } else { k0 };
    if (1..=NZ).contains(&k) {
        let mut tmp = [b' '; 12];
        let mut pos = 0;
        sapp(&mut tmp, &mut pos, PFX_TAB[(k - 1) as usize].as_bytes());
        sapp(&mut tmp, &mut pos, b"/");
        let c = *cs;
        sapp(&mut tmp, &mut pos, &c);
        *cs = tmp;
    } else if (401..=412).contains(&k) {
        let iz = cs.iter().position(|&c| c == b' ').unwrap_or(12);
        let mut tmp = [b' '; 12];
        let mut pos = 0;
        let c = *cs;
        sapp(&mut tmp, &mut pos, &c[..iz]);
        sapp(&mut tmp, &mut pos, b"/");
        sapp(&mut tmp, &mut pos, &SFX_TAB[(k - 401) as usize..(k - 400) as usize]);
        *cs = tmp;
    }
    // k == 449 (the operator's own add-on prefix) is not available here: left as is
}

fn unpacktext(mut nc1: i32, mut nc2: i32, mut nc3: i32, msg: &mut [u8; 22]) {
    nc3 &= 32767;
    if nc1 & 1 != 0 {
        nc3 += 32768;
    }
    nc1 /= 2;
    if nc2 & 1 != 0 {
        nc3 += 65536;
    }
    nc2 /= 2;
    for i in (0..5).rev() {
        msg[i] = C42[(nc1 % 42) as usize];
        nc1 /= 42;
    }
    for i in (5..10).rev() {
        msg[i] = C42[(nc2 % 42) as usize];
        nc2 /= 42;
    }
    for i in (10..13).rev() {
        msg[i] = C42[(nc3 % 42) as usize];
        nc3 /= 42;
    }
    msg[13..].fill(b' ');
}

/// The message text of 72 bits (9 bytes, MSB first), or None for the "000AAA" WSJT-X rejects
/// (a signal of another mode) and for an empty message.
pub fn unpack(b: &[u8]) -> Option<String> {
    let mut dat = [0i32; 12];
    for (i, d) in dat.iter_mut().enumerate() {
        let mut v = 0;
        for q in 0..6 {
            let bit = i * 6 + q;
            v = (v << 1) | ((b[bit >> 3] >> (7 - (bit & 7))) & 1) as i32;
        }
        *d = v;
    }
    let nc1 = (dat[0] << 22) + (dat[1] << 16) + (dat[2] << 10) + (dat[3] << 4) + ((dat[4] >> 2) & 15);
    let nc2 = ((dat[4] & 3) << 26) + (dat[5] << 20) + (dat[6] << 14) + (dat[7] << 8) + (dat[8] << 2) + ((dat[9] >> 4) & 3);
    let ng = ((dat[9] & 15) << 12) + (dat[10] << 6) + dat[11];
    let mut msg = [b' '; 22];

    if ng >= 32768 {
        unpacktext(nc1, nc2, ng, &mut msg);
    } else {
        let mut c1 = [b' '; 12];
        let mut c2 = [b' '; 12];
        let mut grid = [b' '; 4];
        let mut psfx = [b' '; 4];
        let mut junk = [b' '; 4];
        let (mut iv2, mut junk1) = (0, 0);
        let mut cqnnn = false;
        unpackcall(nc1, &mut c1, &mut iv2, &mut psfx);
        if iv2 == 0 {
            if nc1 == NBASE + 1 {
                c1 = [b' '; 12];
                c1[..2].copy_from_slice(b"CQ");
            }
            if nc1 == NBASE + 2 {
                c1 = [b' '; 12];
                c1[..3].copy_from_slice(b"QRZ");
            }
            let nfreq = nc1 - NBASE - 3;
            if (0..=999).contains(&nfreq) {
                c1 = [b' '; 12];
                c1[..2].copy_from_slice(b"CQ");
                c1[3] = b'0' + (nfreq / 100) as u8;
                c1[4] = b'0' + (nfreq / 10 % 10) as u8;
                c1[5] = b'0' + (nfreq % 10) as u8;
                cqnnn = true;
            }
        }
        unpackcall(nc2, &mut c2, &mut junk1, &mut junk);
        unpackgrid(ng, &mut grid);

        if iv2 > 0 {
            let n1 = slen_trim(&psfx);
            let mut n2 = slen_trim(&c2);
            let mut pos = 0;
            if (1..=6).contains(&iv2) {
                match (iv2 - 1) % 3 {
                    0 => sapp(&mut msg, &mut pos, b"CQ "),
                    1 => sapp(&mut msg, &mut pos, b"QRZ "),
                    _ => sapp(&mut msg, &mut pos, b"DE "),
                }
                if iv2 <= 3 {
                    sapp(&mut msg, &mut pos, &psfx[..n1]);
                    sapp(&mut msg, &mut pos, b"/");
                    sapp(&mut msg, &mut pos, &c2[..n2]);
                } else {
                    sapp(&mut msg, &mut pos, &c2[..n2]);
                    sapp(&mut msg, &mut pos, b"/");
                    sapp(&mut msg, &mut pos, &psfx[..n1]);
                }
                sapp(&mut msg, &mut pos, b" ");
                sapp(&mut msg, &mut pos, &grid);
            } else if iv2 == 7 {
                let kk = grid2k(&grid);
                sapp(&mut msg, &mut pos, b"DE ");
                if (451..=900).contains(&kk) {
                    getpfx2(kk, &mut c2);
                    n2 = slen_trim(&c2);
                    sapp(&mut msg, &mut pos, &c2[..n2]);
                } else {
                    sapp(&mut msg, &mut pos, &c2[..n2]);
                    sapp(&mut msg, &mut pos, b" ");
                    sapp(&mut msg, &mut pos, &grid);
                }
            }
        } else {
            let k = grid2k(&grid);
            if (1..=450).contains(&k) {
                getpfx2(k, &mut c1);
            }
            if (451..=900).contains(&k) {
                getpfx2(k, &mut c2);
            }
            msg = [b' '; 22];
            // Fortran 1-based index of the last character written
            let mut j: usize = 0;
            let mut skip_space = false;
            if cqnnn {
                msg[..12].copy_from_slice(&c1);
                j = 7;
                skip_space = true;
            } else {
                for &c in c1.iter() {
                    j += 1;
                    msg[j - 1] = c;
                    if c == b' ' {
                        skip_space = true;
                        break;
                    }
                }
            }
            if !skip_space {
                j += 1;
                msg[j - 1] = b' ';
            }
            let mut ended = false;
            for &c in c2.iter() {
                if j <= 21 {
                    j += 1;
                }
                msg[j - 1] = c;
                if c == b' ' {
                    ended = true;
                    break;
                }
            }
            if !ended {
                if j <= 21 {
                    j += 1;
                }
                msg[j - 1] = b' ';
            }
            if k == 0 {
                for &c in grid.iter() {
                    if j <= 21 {
                        j += 1;
                    }
                    msg[j - 1] = c;
                }
                if j <= 21 {
                    j += 1;
                }
                msg[j - 1] = b' ';
            }
        }
    }
    // post-processing of WSJT-X unpackmsg
    if msg.starts_with(b"CQ9DX ") {
        msg[2] = b' ';
    }
    if msg[0] == b'E' && msg[1] == b'9' && msg[2].is_ascii_uppercase() && msg[3].is_ascii_uppercase() && msg[4] == b' ' {
        let mut t = [b' '; 22];
        let mut pos = 0;
        sapp(&mut t, &mut pos, b"CQ ");
        sapp(&mut t, &mut pos, &msg[2..22]);
        msg = t;
    }
    if msg[0] == b'C' && msg[1] == b'Q' && msg[2] == b' ' && msg[3] == b'0' && msg[4] == b'0' && msg[5].is_ascii_digit() {
        let mut t = [b' '; 22];
        let mut pos = 0;
        sapp(&mut t, &mut pos, b"CQ ");
        sapp(&mut t, &mut pos, &msg[5..22]);
        msg = t;
    }
    if msg.starts_with(b"000AAA") {
        return None; // WSJT-X extract4: '000AAA' => wrong mode, reject
    }
    let j = slen_trim(&msg);
    if j == 0 {
        return None;
    }
    Some(msg[..j].iter().map(|&c| c as char).collect())
}

// ---- packing (for test signals and checks) -------------------------------------------------

fn nchar(c: u8) -> i32 {
    match c {
        b'0'..=b'9' => (c - b'0') as i32,
        b'A'..=b'Z' => (c - b'A') as i32 + 10,
        b' ' => 36,
        _ => -1,
    }
}

fn is_lsp(c: u8) -> bool {
    c.is_ascii_uppercase() || c == b' '
}

fn pk_call(w: &[u8]) -> Option<u32> {
    let n = w.len();
    match w {
        b"CQ" => return Some(NBASE as u32 + 1),
        b"QRZ" => return Some(NBASE as u32 + 2),
        b"DE" => return Some(267_796_945),
        _ => {}
    }
    if !(3..=6).contains(&n) {
        return None;
    }
    let mut t = [b' '; 6];
    if w[2].is_ascii_digit() {
        t[..n].copy_from_slice(w);
    } else if w[1].is_ascii_digit() && n <= 5 {
        t[1..n + 1].copy_from_slice(w);
    } else {
        return None;
    }
    if nchar(t[0]) < 0 || nchar(t[1]) < 0 || t[1] == b' ' || !t[2].is_ascii_digit() || !is_lsp(t[3]) || !is_lsp(t[4]) || !is_lsp(t[5]) {
        return None;
    }
    let v = ((((nchar(t[0]) * 36 + nchar(t[1])) * 10 + nchar(t[2])) * 27 + nchar(t[3]) - 10) * 27 + nchar(t[4]) - 10) * 27 + nchar(t[5]) - 10;
    Some(v as u32)
}

fn pk_grid(g: &[u8]) -> Option<u32> {
    let n = g.len();
    let ngbase = NGBASE as u32;
    if n == 0 {
        return Some(ngbase + 1);
    }
    if g == b"RRR" {
        return Some(ngbase + 63);
    }
    if g == b"73" {
        return Some(ngbase + 64);
    }
    let mut i = 0;
    let mut r = false;
    if g[0] == b'R' && n > 1 && (g[1] == b'+' || g[1] == b'-') {
        r = true;
        i = 1;
    }
    let (a, b, c, d);
    if g[i] == b'+' || g[i] == b'-' {
        if n - i != 3 || !g[i + 1].is_ascii_digit() || !g[i + 2].is_ascii_digit() {
            return None;
        }
        let mut v = (g[i + 1] - b'0') as i32 * 10 + (g[i + 2] - b'0') as i32;
        if g[i] == b'-' {
            v = -v;
        }
        if (-30..=-1).contains(&v) {
            return Some(ngbase + 1 + if r { 30 } else { 0 } + (-v) as u32);
        }
        if !(-50..=49).contains(&v) {
            return None;
        }
        // packgrid: grid "KAnn" / "LAnn"
        a = if r { 11 } else { 10 };
        b = 0;
        c = (v + 50) / 10;
        d = (v + 50) % 10;
    } else {
        if n != 4 || !(b'A'..=b'R').contains(&g[0]) || !(b'A'..=b'R').contains(&g[1]) || !g[2].is_ascii_digit() || !g[3].is_ascii_digit() {
            return None;
        }
        a = (g[0] - b'A') as i32;
        b = (g[1] - b'A') as i32;
        c = (g[2] - b'0') as i32;
        d = (g[3] - b'0') as i32;
        if (b == 0 && (a == 10 || a == 11)) || (b == 17 && d >= 5) {
            return None; // the extended reports and the prefix / suffix codes: not sent as typed
        }
    }
    Some(((179 - 10 * a - c) * 180 + 10 * b + d) as u32)
}

fn bits72(nc1: u32, nc2: u32, ng: u32) -> [u8; 9] {
    let mut d = [0u8; 9];
    for k in 0..72 {
        let bit = if k < 28 {
            (nc1 >> (27 - k)) & 1
        } else if k < 56 {
            (nc2 >> (55 - k)) & 1
        } else {
            (ng >> (71 - k)) & 1
        };
        if bit != 0 {
            d[k >> 3] |= 0x80 >> (k & 7);
        }
    }
    d
}

/// A standard message `<CQ|QRZ|DE|call> <call> [grid|report|R report|RRR|73]` (WSJT-X packmsg
/// type 1; calls with a prefix or suffix are refused) as 72 bits, MSB first.
pub fn pack_standard(msg: &str) -> Option<[u8; 9]> {
    let m = msg.to_ascii_uppercase();
    let w: alloc::vec::Vec<&[u8]> = m.split_whitespace().map(|s| s.as_bytes()).collect();
    if w.len() < 2 || w.len() > 3 {
        return None;
    }
    let nc1 = pk_call(w[0])?;
    let nc2 = pk_call(w[1])?;
    if nc2 >= NBASE as u32 {
        return None;
    }
    let ng = pk_grid(if w.len() == 3 { w[2] } else { b"" })?;
    Some(bits72(nc1, nc2, ng))
}

/// Free text of up to 13 characters of "0-9A-Z +-./?" (WSJT-X packtext) as 72 bits.
pub fn pack_text(msg: &str) -> Option<[u8; 9]> {
    let m = msg.to_ascii_uppercase();
    let m = m.trim();
    if m.len() > 13 {
        return None;
    }
    let mut t = [b' '; 13];
    t[..m.len()].copy_from_slice(m.as_bytes());
    let code = |c: u8| C42.iter().position(|&x| x == c).map(|p| p as u32);
    let (mut nc1, mut nc2, mut nc3) = (0u32, 0u32, 0u32);
    for &c in &t[0..5] {
        nc1 = nc1 * 42 + code(c)?;
    }
    for &c in &t[5..10] {
        nc2 = nc2 * 42 + code(c)?;
    }
    for &c in &t[10..13] {
        nc3 = nc3 * 42 + code(c)?;
    }
    nc1 = nc1 * 2 + ((nc3 >> 15) & 1);
    nc2 = nc2 * 2 + ((nc3 >> 16) & 1);
    let ng = (nc3 & 32767) + 32768;
    Some(bits72(nc1, nc2, ng))
}

/// A standard message if it is one, else free text.
pub fn pack(msg: &str) -> Option<[u8; 9]> {
    pack_standard(msg).or_else(|| pack_text(msg))
}
