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

## Use

1. Hold BOOTSEL, plug the Pico 2 in, and copy `q65bench.uf2` to the `RP2350` drive.
2. Open the new serial port (any baud rate) in a terminal (PuTTY, Tera Term, `screen`...).
3. Press a key:
   - **Enter**: run every case, with the decoder's stage log (`+ms` since the decode started, as in `Q65DBG.TXT`)
   - **q**: results and times only
   - **c**: like Enter, but the captures are read through the flash cache. By default they are read
     through the RP2350's uncached flash alias, so streaming the capture does not evict the decoder's
     code from the 16 KB XIP cache. Comparing the two shows how much the cache matters.

The LED is on while the cases run. A fast blink means the firmware panicked.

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
