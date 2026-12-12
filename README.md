# q65-pico: Q65 decode benchmark for the Raspberry Pi Pico 2

Measures how long the Q65 decoder from the IC-705/IC-9700 app (icap-sdk `apps/q65`) takes on an
RP2350 (Cortex-M33, 150 MHz, single-precision FPU). No ADC or SD card is involved yet: the captures
are stored in flash, and the output goes over USB serial.

## Cases

All are decoded at 8 kHz with a 600–1800 Hz search, using the radio app's method: a blind decode,
then the tone-rank match against the `expect=` message if the blind decode fails.

| Case | Capture | IC-9700 time |
|---|---|---|
| `gb3mhz_30b` | real GB3MHZ Q65-30B capture (`Q65CAPA.PCM`, IC-9700, 23 Nov 2026), decodes blind | 3504 ms |
| `noise_30b` | noise only, Q65-30B: every sync candidate fails, then the template stage runs | ~16 s for a failed decode |
| `noise_15b` | noise only, Q65-15B: the shortest period | |
| `sim_60d` | synthetic Q65-60D, −18 dB, 1000 Hz | |
| `noise_60d` | noise only, Q65-60D | |

The synthetic captures were made with icap-sdk's `apps/q65/host/q65gen`.

## Results

Pico 2 at 150 MHz, 12 Dec 2026. All five decodes give the same results as the PC and the IC-9700.

| Case | Captures read through the cache (default) | Uncached (`u`) | IC-9700 |
|---|---|---|---|
| `gb3mhz_30b` | 1920 ms, CQ GB3MHZ JO02 | 1814 ms | 3504 ms |
| `noise_30b` | 10615 ms, no decode | 10387 ms | about 16 s |
| `noise_15b` | 9169 ms, no decode | 9427 ms | |
| `sim_60d` | 3938 ms, CQ G4ABC IO91 | 4456 ms | |
| `noise_60d` | 13977 ms, no decode | 15029 ms | |

Each sync candidate that fails costs about 1.9 s of belief propagation in every mode, so the four
candidates of an empty period take about 7.5 s. The spectra take 0.7 s (15 s period), 1.4 s (30 s)
and 2.8 s (60 s); the template stage 0.1 to 0.4 s per candidate. Reading the capture from flash is
1 to 2% of the time, and reading it uncached gains nothing overall. Every case finishes well inside
its period; an empty Q65-15B period uses about 60% of its 15 s.

## Use

1. Hold BOOTSEL, plug the Pico 2 in, and copy `q65bench.uf2` to the `RP2350` drive.
2. Open the new serial port (any baud rate) in a terminal (PuTTY, Tera Term, `screen`...).
3. Press a key:
   - **Enter**: run every case, with the decoder's stage log (`+ms` since the decode started, as in `Q65DBG.TXT`)
   - **q**: results and times only
   - **u**: like Enter, but the captures are read through the RP2350's uncached flash alias, so
     streaming them does not evict the decoder's code from the 16 KB XIP cache (by default they are
     read through the cache). Comparing the two shows how much the cache matters.
   - any other key: show the menu. It is also shown when a terminal that sets DTR opens the port;
     with one that does not, press a key to see it.

Each case's stage log is printed after its decode, so the USB output does not add to the time.

The LED flashes briefly every 2 s while idle and stays on while the cases run. If the firmware
crashes it saves where (in the watchdog scratch registers), restarts, and the menu then shows a
`!! the last run crashed` line with the code address. The menu also shows a quick CPU check.

During a decode a `... N s` line appears every 5 s. Each case also prints how fast one pass through
its capture is read from flash, and how much of the decode time went on reading the capture.

## Layout

| Path | What |
|---|---|
| `decoder/` | copies of the radio app's decoder (`q65beacon`) and of the patched `mfsk-core` crate it uses; [`decoder/README.md`](decoder/README.md) says where they come from |
| `bench/` | the cases, the flash capture reader, the RAM spill store, the timing log |
| `firmware/` | Pico 2 firmware (rp235x-hal, USB serial) |
| `hostcheck/` | the same cases on the PC: checks the results and measures the decoder's heap |
| `tools/elf2uf2.py` | ELF to UF2 converter (Python standard library only) |
| `tools/sync-decoder.sh` | refreshes `decoder/` from an icap-sdk checkout |
| `data/` | the captures: raw s16 mono at 8 kHz |

Memory on the Pico 2: decoder heap 224 KiB (peak measured on the PC: 212.7 KB), spill store
224 KiB (on the radio this is an SD file, `Q65SPEC.TMP`), stack about 64 KiB. Flash: 3.2 MB of 4 MB,
most of it the captures.

## Build

Needs rustup (the pinned nightly and the `thumbv8m.main-none-eabihf` target are installed from
`rust-toolchain.toml` on first use) and Python 3. Nothing else: the decoder sources are in `decoder/`.

```sh
cd firmware && cargo build --release && cd ..
python3 tools/elf2uf2.py firmware/target/thumbv8m.main-none-eabihf/release/q65pico-bench q65bench.uf2

cd hostcheck && cargo run --release        # PC run of the same cases (-v for the stage log)
```

## License

GPL-3.0-or-later, as the decoder it links (q65beacon and mfsk-core).
`firmware/memory.x` is from the rp-hal examples (MIT/Apache-2.0).
