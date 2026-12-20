#!/bin/sh
# Copies the minimum needed to build the receiver firmware into another git checkout (the public
# RP2350_Beacon_Decoder repository): no test cases, captures or hostcheck; of the PC scripts only
# q65time.ps1 (the firmware tells users to run it).
#   tools/export-public.sh <path to the RP2350_Beacon_Decoder checkout>
# Exports HEAD: commit first.  The managed folders there are replaced; README.md and .git are left
# alone.  `bench/` is renamed
# `rxlib/` (crate `rxlib`), and its test-case code and embedded captures are cut out.
set -eu
src=$(cd "$(dirname "$0")/.." && pwd)
dst=${1:?usage: $0 <destination checkout>}
mkdir -p "$dst"
dst=$(cd "$dst" && pwd)

# the committed state (HEAD), so nothing uncommitted or untracked is exported
rm -rf "$dst/firmware" "$dst/rxlib" "$dst/decoder" "$dst/tools"
git -C "$src" archive HEAD LICENSE rust-toolchain.toml .gitignore tools/elf2uf2.py tools/q65time.ps1 firmware bench \
    decoder/q65beacon decoder/jtmodes decoder/mfsk-core decoder/mfsk-core-0.10.1-icap.patch \
    | tar -x -C "$dst"
mv "$dst/bench" "$dst/rxlib"

python3 - "$dst" <<'EOF'
import re, sys, pathlib
d = pathlib.Path(sys.argv[1])

def edit(path, f):
    p = d / path
    s = p.read_text()
    t = f(s)
    p.write_text(t)

def cut(s, start, end):
    """Remove from the line starting `start` up to (not including) the line starting `end`."""
    i = s.index("\n" + start) + 1
    j = s.index("\n" + end, i) + 1
    return s[:i] + s[j:]

# crate rename: bench -> rxlib
edit("firmware/Cargo.toml", lambda s: s
     .replace('name = "q65pico-bench"', 'name = "beacon-decoder"')
     .replace('q65bench = { path = "../bench" }', 'rxlib = { path = "../rxlib" }'))
edit("firmware/Cargo.lock", lambda s: s
     .replace('name = "q65pico-bench"', 'name = "beacon-decoder"')
     .replace('"q65bench"', '"rxlib"').replace('name = "q65bench"', 'name = "rxlib"'))
edit("firmware/src/bin/q65rx.rs", lambda s: s.replace("q65bench::", "rxlib::"))
edit("rxlib/Cargo.toml", lambda s: re.sub(r'\A(#.*\n)+',
     "# The receiver's library: capture DSP, UTC clock, GPS parser, CW ID, JT modes, identify and the\n"
     "# Q65 decode call.  Built for the Pico 2 by ../firmware.\n", s)
     .replace('name = "q65bench"', 'name = "rxlib"'))

def lib(s):
    s = re.sub(r'\A// SPDX[^\n]*\n(//![^\n]*\n)+',
               "// SPDX-License-Identifier: GPL-3.0-or-later\n"
               "//! The receiver's library: the capture DSP, the UTC clock, the GPS parser, the CW ID\n"
               "//! decoder, the JT4 / JT65 / PI4 modes, the mode identify, and the Q65 decode call with the\n"
               "//! radio app's settings (a blind decode, then the tone-rank match of the AP messages).\n", s)
    s = s.replace("/// What the benchmark needs from the board (or the PC).",
                  "/// What the decoders need from the board.")
    s = cut(s, "/// One benchmark case.", "/// `DX`, `NA`")
    s = cut(s, "/// The outcome of one case.", "/// What the receiver decodes")
    s = s[:s.index("\n/// The text of a message's 77 bits")] + "\n"
    s = s.replace("use core::fmt::Write;\n", "")
    return s
edit("rxlib/src/lib.rs", lib)

# mfsk-core: drop the entries for the crate's tests, examples and benches (not copied)
def mfsk(s):
    return re.sub(r'\n\[\[(test|example|bench|bin)\]\]\n(?:[^\[\n][^\n]*\n)*', "\n", s)
edit("decoder/mfsk-core/Cargo.toml", mfsk)

# decoder notes, without the development tooling
(d / "decoder/README.md").write_text("""# Decoder sources

| Directory | What |
|---|---|
| `q65beacon/` | the Q65 decoder of the IC-705 / IC-9700 Q65 app (icap-sdk `apps/q65/decoder/q65beacon`), built as a plain Rust library |
| `mfsk-core/` | **mfsk-core 0.10.1** by its authors, <https://github.com/jl1nie/mfsk-core>, from crates.io, with `mfsk-core-0.10.1-icap.patch` applied (a `no_std` build of the Q65 parts and a per-row fast-fading metric). Only `src/`, `Cargo.toml` and `README.md` are kept. |
| `jtmodes/` | the JT4, JT65 and PI4 decoders: JT4 and PI4 are Rust ports of icap-sdk's C decoders, JT65 uses `mfsk-core`'s Reed-Solomon code |

All are GPL-3.0-or-later (see `../LICENSE`).
""")
EOF
echo "exported to $dst"
