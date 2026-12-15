# Decoder sources (copied)

These are copies, so this repository builds on its own. Refresh them with
`tools/sync-decoder.sh <path to an icap-sdk checkout>`.

| Directory | Source |
|---|---|
| `q65beacon/src/` | `apps/q65/decoder/q65beacon/src/` of icap-sdk at commit `87a81b3` (`bin/` left out). `q65beacon/Cargo.toml` is this repository's own: it builds the decoder as a plain Rust library, because the radio's manifest also builds a C staticlib that cannot link into Pico firmware. |
| `mfsk-core/` | the crate **mfsk-core 0.10.1** by its authors, <https://github.com/jl1nie/mfsk-core>, from crates.io (sha256 `84326ff4728ae29c4af37065106dd1d6d754791560eaa2d0669aa8ff7c1a25e3`) with `mfsk-core-0.10.1-icap.patch` (from icap-sdk) applied: a `no_std` build of the Q65 parts and a per-row fast-fading metric. Only `src/`, `Cargo.toml` and `README.md` are kept; the crate's tests and examples are left out. |

`jtmodes/` is this repository's own (not refreshed by the script): the JT4 and PI4 decoders are Rust
ports of the C decoders of icap-sdk's `apps/jt4` and `apps/pi4` (icap-sdk `8c085ac`: `jt4dec.c`,
`fano232.c`, `jt72msg.c`, `jt4enc.c`, `pi4dec.c`, `pi4enc.c`, `digi_util.c`), and the JT65 decoder
is new, using `mfsk-core`'s RS(63,12) code.

All are GPL-3.0-or-later (see `../LICENSE`).
