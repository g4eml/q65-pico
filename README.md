# q65-pico: A Beacon Decoder on the Raspberry Pi Pico 2

> [!IMPORTANT]
> **Want to build or use this decoder? Go to [RP2350_Beacon_Decoder](https://github.com/g4eml/RP2350_Beacon_Decoder).**
> That repository has just what is needed to build the firmware, a simple README and the latest
> `q65rx.uf2`. This one (q65-pico) is the development repository, with the tests, recordings and
> history.

## A comment from a human... 
This project was created using Claude.ai with a little help from Colin G4EML (currently actually writing these line of text.)  
The code, documentation, test files etc. were all AI generated, so they may not be up to my usual standards!
I would suggest if you want to build this yourself you use the Claude Extension to VS Code to do it. I used this on a Ubuntu virtual machine running under WSL.  
Alternatively you can just load the .UF2 file from the releases section directly into the Pico 2.
The hardware interface is the same as for my RP2040_OOK48 project except it needs a RP2350 instead of a RP2040. 

## Overview

The Q65 decoder from the IC-705/IC-9700 app (icap-sdk `apps/q65`) on an RP2350 (Cortex-M33,
single-precision FPU; the receiver runs it at 250 MHz, see [Clock](#clock)), as one firmware, `q65rx.uf2`: a receiver that captures every period
to an SD card and decodes it on the board ([Receiver](#receiver-q65rxuf2)). Besides Q65 it decodes
JT4, JT65 and PI4 ([JT4, JT65 and PI4](#jt4-jt65-and-pi4)), and can identify an unknown beacon's
mode ([Identify](#identify)). 

## Quick start (the receiver)

1. **Hardware**: a Pico 2 with
   - the receiver's audio into GPIO28 (pin 34): a coupling capacitor and a half-rail bias network,
     with audio ground on AGND (pin 33) ([Audio input](#audio-input));
   - an SD card on SPI1 ([Receiver](#receiver-q65rxuf2));
   - optionally: the ILI9488 LCD with XPT2046 touch on the same SPI1 ([Display](#display)), and a GPS
     with PPS on UART1 ([GPS](#gps)).
2. **Download** `q65rx.uf2` from the [latest release](https://github.com/g4eml/q65-pico/releases/latest),
   or **build** it (prerequisites under [Build](#build): rustup, a C linker for the PC, Python 3):

   ```sh
   cd firmware && cargo build --release && cd ..
   python3 tools/elf2uf2.py firmware/target/thumbv8m.main-none-eabihf/release/q65rx q65rx.uf2
   ```

3. **Flash**: hold BOOTSEL, plug the Pico in, and copy `q65rx.uf2` to the `RP2350` drive. It appears
   as a USB serial COM port.
4. **Set the time**, unless a GPS with a fix and PPS is connected (Windows, from `tools/`):
   `powershell -ExecutionPolicy Bypass -File q65time.ps1 -Port COMn -Sync`.
5. **Set it up**, from the touch screen or a serial terminal (it starts by itself once it has the
   time):
   - touch screen: the first touch starts the touch calibration (three crosses); then use Menu →
     Settings: mode (Q65, JT4, JT65, PI4), period and submode, CW ID, AP messages;
   - serial terminal: Enter shows the menu; for example `m30B` (or `mJT4G`, `mJT65B`, `mPI4`),
     `xCQ GB3MHZ JO02` (an AP message), `w1` (CW ID).
   - not sure of the beacon's mode: Menu → Settings → Identify (or `id`) finds it from a minute of
     its signal ([Identify](#identify)).

   Or run `q65rx.ps1 -Port COMn -Mode 30B -Expect "CQ GB3MHZ JO02"` to do both of the last two steps
   and log the decodes.

The settings are kept in flash. It starts by itself at each power-up, as soon as it has the time.
With no GPS or PC, tap the clock at the top left of the main page to set it to 00:00:00 by hand
(at the start of a minute by another clock).

## Cases

Stored captures that `hostcheck` (run with no arguments) decodes on the PC as a check of the
decoder; until 16 Dec 2026 a benchmark firmware (`q65bench.uf2`) also decoded them on the Pico from
flash (results below). All are decoded at 8 kHz with a 600–1800 Hz search, using the radio app's
method: a blind decode, then the tone-rank match against the `expect=` message if the blind decode
fails.

| Case | Capture | IC-9700 time |
|---|---|---|
| `gb3mhz_30b` | real GB3MHZ Q65-30B capture (`Q65CAPA.PCM`, IC-9700, 23 Nov 2026), decodes blind | 3504 ms |
| `gb3mhz_30b_t1`, `_t2` | real GB3MHZ off-air (the Pico receiver's Save audio, 19 Dec 2026), S/N +2.8 / +1.6 dB with strong aircraft multipath (several lines per tone): blind since the metric ceiling below (before it, only by the AP match) | |
| `gb3mhz_30b_weak` | real GB3MHZ off-air, the same day: decodes blind at −9.9 dB | |
| `noise_30b` | noise only, Q65-30B: every sync candidate fails, then the template stage runs | ~16 s for a failed decode |
| `noise_15b` | noise only, Q65-15B: the shortest period | |
| `sim_60d` | synthetic Q65-60D, −18 dB, 1000 Hz | |
| `noise_60d` | noise only, Q65-60D | |

The synthetic captures were made with icap-sdk's `apps/q65/host/q65gen`.

Aircraft multipath (19 Dec 2026, icap-sdk decoder change): the decoder's fast-fading metric
assumes a tone's spread is a smooth hump centred on it; aircraft paths put sharp lines one to
three tone spacings away, and on a strong signal that made the metric near-certain of the wrong
tone on many symbols, so the two `_t1`/`_t2` minutes decoded only by the AP match. Each symbol's
metric is now held to its noise level + 16 (`METRIC_CAP` in `q65beacon`), which weak signals
never reach: both minutes decode blind, and `hostcheck q65sweep 12 15A,15C,30A,30B,30D,60A,60C,60D,60E
-24,-22,-20,-18` (synthetic signals in noise, blind decodes) gives exactly the decodes it gave
before, none wrong; 120 noise-only decodes give nothing. `data/gb3uhf_jt65b.pcm`
(GB3UHF JO01EH in JT65B off-air, 1020 Hz, −2.9 dB, a 51 s capture from the same day) is decoded by
`hostcheck modes`.

## Results

(These figures are at 150 MHz; the receiver now runs at 250 MHz.)

Pico 2 at 150 MHz, 12 Dec 2026, with the benchmark firmware (since removed; it is in the git history
before 16 Dec 2026). All five decodes give the same results as the PC and the IC-9700.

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

## Audio input

The receiver samples one ADC input at 96 kHz, filters and decimates it to 8 kHz 16-bit (two FIR
stages, flat to 3.2 kHz, about 80 dB down on everything that would fold into the band;
`bench/src/dsp.rs`, coefficients from `tools/gen_fir.py`). The input is chosen with `a0` / `a1` /
`a2`: GPIO26 (pin 31), GPIO27 (pin 32) or GPIO28 (pin 34, the default). GPIO23 is driven high to put
the Pico 2's regulator in PWM mode (less ripple). Front end: an input coupling capacitor and a
half-rail bias network into the ADC pin, with the audio ground on AGND (pin 33).

Check the level, either in a terminal (`l` Enter; Enter stops it) or with the script:

```
powershell -ExecutionPolicy Bypass -File q65level.ps1 -Port COM28 -Lines 6
```

Each line: DC at the pin (about 1.65 V with a working bias), rms and peak level, raw ADC range,
50/100/150 Hz hum. Aim for band noise of about 20 to 100 mV rms (−35 to −20 dBFS) with no CLIPPING.
A strong steady signal can dominate the rms; then judge the noise from a capture (`d`).

`hostcheck dsp` tests the signal path on the PC: tone response, the level meter, and stored
captures turned into 96 kHz 12-bit ADC samples, filtered and decoded. `hostcheck clock` tests the
clock: rate measurement, holdover, period boundaries. `hostcheck decode --period 30 --sub B
--expect "CQ GB3MHZ JO02" files.wav` decodes WAV files with the radio app's decoder.

Until 16 Dec 2026 a separate capture firmware (`q65capture.uf2`, with `q65capture.ps1`) sent the
audio to the PC as WAV files; it is in the git history. Its first test (13 Dec 2026, GPIO28, a
simulated GB3MHZ Q65-30B signal through the IC-9700): 20 periods recorded with nothing dropped, no
clipping, no late reads and 96 000 Hz throughout; with the simulator's frequency drift fixed, 5 of
5 Q65 periods decoded blind (before, both the Pico chain and the IC-9700 decoded 2 of 5).

### Time

Without a GPS (see *GPS* under the receiver) the PC's clock (keep it synchronised) is the time source. The Pico keeps UTC
from its microsecond timer (`bench/src/clock.rs`): a sync says "UTC was U when the timer read T", and
two syncs a minute or more apart also measure the timer's rate error, which is then corrected. Over
USB the PC sends `s`, the Pico answers `TICK <timer_us> <utc_us>` at once, and the PC takes the timer
as read at the middle of the fastest of eight round trips, then sends `t<utc_us> <timer_us>`. `t`
alone shows the Pico's time. The receiver's GPS makes the same sync call from its PPS edge and NMEA time.

```
powershell -ExecutionPolicy Bypass -File q65time.ps1 -Port COM25           # offset from the PC
powershell -ExecutionPolicy Bypass -File q65time.ps1 -Port COM25 -Sync     # set it
powershell -ExecutionPolicy Bypass -File q65time.ps1 -Port COM25 -Every 60 # watch the drift
```

The receiver keeps the measured rate in flash (saved when a new measurement differs by more than
1 ppm) and uses it from power-up, so a single sync is enough: after one PC sync the clock was 0.017
ms off the PC's 79 s later (without the rate it gains about 4 ms a minute).

Test (13 Dec 2026, with the capture firmware): USB round trip 0.6 ms. This Pico's timer runs about
71 ppm fast against the PC. Before the rate was known it gained 4 ms in the first minute; after that
the clock stayed within 50 µs of the PC's between 30 s resyncs, and with no resync it drifted only
0.14 ms in 4.5 minutes. All 7 transmitted periods recorded under Pico timing decoded (nothing
dropped, 96 000 Hz).

## Receiver (`q65rx.uf2`)

Captures every T/R period from the ADC (input, filters and front end under [Audio input](#audio-input)),
keeps the audio on an SD card, and decodes it on the Pico with the radio app's settings: a blind
decode, then the tone-rank match of up to three AP (a priori) messages. The time comes from a GPS
(*GPS* below) or from the PC (*Time* above).

SD card on SPI1: SCK GPIO10, the card's DI (MOSI) GPIO11, the card's DO (MISO) GPIO12 (pulled up),
CS GPIO22. FAT16 or FAT32, with or without a partition table (Windows formats small cards without
one). At start the firmware picks the fastest SPI clock that reads block 0 the same as at 400 kHz
(25 MHz on the test board once the LCD and touch chip selects are held high; before that, with
them floating, 25 MHz failed and 18 MHz was used), checks a written block reads back, and makes two
files the first time: `Q65AUDIO.PCM` (3.8 MB: 4 slots of up to 60 s of 8 kHz s16 audio, readable on
a PC as raw PCM) and `Q65SPEC.TMP` (512 KB: the decoder's spill store, as on the radio). Other
files are left alone, except `EXPECT.TXT` (below).

The AP (a priori) messages are kept in `EXPECT.TXT` on the card: a text file of up to 50 messages, one
a line, with `*` before those in use (up to 3; the decoder tries only those). It can be edited on a
PC too; lines starting with `#` are notes, and lines that cannot be encoded are skipped (the Pico
reports how many). The ones in use are also kept in flash, so the receiver still has them without a
card; the first time a card has no `EXPECT.TXT`, the Pico writes one from them. On the touch screen,
Menu → AP messages shows the list (green: in use): tap a message to use it or stop using it, Up / Down
to scroll, Add to type a new one on the keyboard (it is used at once if fewer than 3 are), Delete
then a message to delete it. By serial: `e` lists them numbered, `e+MESSAGE` adds one (not in use),
`eN` uses or stops using number N, `e-N` deletes number N; `xMESSAGE` uses a message (adding it to
the list if new) and `x` alone stops using them all (they stay listed).

An AP message is a standard message of two or three words: `FIRST SECOND [THIRD]`. The first is `CQ`
(also `CQ DX`, `CQ POTA` — 1 to 4 letters — or `CQ 123`), `QRZ`, `DE` or a callsign; the second a
callsign; the third, if any, a 4-character locator (`JO02`), a report (`-15`, `+05`, `R-08`), `RRR`,
`RR73` or `73`. Callsigns are standard ones of up to 6 characters with the digit 2nd or 3rd and only
letters after it (`G4ABC`, `GB3MHZ`, `2E0ABC`); `/P` and prefixed calls, 6-character locators and
free text cannot be used. `hostcheck msg "CQ DX G4ABC IO91" …` checks messages on the PC (with no
messages it runs its own test list).

```
powershell -ExecutionPolicy Bypass -File q65rx.ps1 -Port COM28 -Mode 30B -Expect "CQ GB3MHZ JO02"
```

The script syncs the Pico's clock, sends the settings (input, mode, search range `-FMin`/`-FMax`,
AP messages; `-Ap` is the same as `-Expect`), starts it with `g`, prints each decode line and appends it to `q65rx.log`, and
resyncs the clock after each decode; it leaves the receiver running when it ends (`-Halt` stops it).
In a terminal the same commands work by hand (Enter shows the menu; `i` the status; `d` sends the
last capture as `DATA` / `END` for checking on the PC, `di` the minute identify last looked at; `h` halts; `z` sets the clock to 00:00:00
by hand, keeping the date if it had one; `w1` / `w0` CW ID on / off; `id` identifies the mode). The receiver's input is GPIO28 (ADC2) unless `a0` / `a1`
says otherwise.

DT is shown as WSJT-X shows it, from the nominal TX start (0.5 s into a 15 or 30 s period, 1 s
into a 60 s one), and the capture starts on the period boundary as in WSJT-X and the radio app, so a
signal that starts before the boundary (DT below about −0.5 s in a 30 s period) loses its first
symbols and decodes only as a `T` match, if at all. WSJT-X searches DT −1.0 to +1.0 s (+5.5 s with
its EME delay option); the decoder here searches up to +3.5 s, as far as the capture reaches. Q65-30
and Q65-60 captures end 2 s before the period does (DT up to +2 and +6 s). Q65-15's frame ends at
13.25 s, so its capture is 14.9 s (DT up to +1.7 s; `hostcheck q15cap` checks this): the next
capture is armed once its boundary is 20 ms away, so it cannot be the whole 15 s. (Before 15 Dec
2026 it was 13 s, and a Q65-15 signal decoded only with DT below about −0.25 s.)

The settings (mode, search range, AP messages, input, auto start, and the timer's measured
rate error) are kept in the
second-last 4 KiB sector of flash (not the last: the RP2350-E10 workaround block every UF2 carries,
addressed to 0x10ffff00, lands there on 4 MB of flash and erases it at each flash) and saved whenever they change (only if they differ; they apply from the next
period). The receiver starts by itself at every power-up (auto start is on by default, and `g` turns
it back on), as soon as the SD card is ready
and it has the time: there is no battery clock, so that is the GPS's first sync (a fix with PPS)
or the first sync from the PC (`q65time.ps1 -Sync` is enough). `h` stops it and turns the auto start
off.

### JT4, JT65 and PI4

The receiver also decodes three one-minute beacon and EME modes: `mJT4A` … `mJT4G`, `mJT65A` … `mJT65C`, `mPI4` (or Menu → Settings → Mode; `m30B` and
the like go back to Q65, which keeps its own period and submode). The decoders are in
`decoder/jtmodes` (see [`decoder/README.md`](decoder/README.md)) and are driven by
`bench/src/modes.rs`:

- **JT4** (A–G) and **PI4**: ports of the IC-705 / IC-9700 JT4 and PI4 apps' C decoders (icap-sdk
  `apps/jt4`, `apps/pi4`), operation for operation, so they give the same decodes: on the PC, 48
  synthetic captures (JT4A–G and PI4, −26 to −12 dB, DT and frequency offsets, noise only) decode
  identically with the C and the Rust, with work areas of 240 and 120 KiB. JT4 is decoded with the
  Fano decoder (no deep search), down to about −23 dB in 2500 Hz; PI4 to about −21 dB.
- **JT65** (A–C): written in the same style (the sync tone found by a streamed correlation, then a
  finer search in time and frequency on the candidate's band filtered out and sampled at 1/16,
  1/8 or 1/4 of the rate for A, B, C), with the Reed-Solomon decoder of `mfsk-core` and WSJT-X's
  stochastic Chase decoding of the soft symbols, down to about −23 dB. Shorthand messages (RO, RRR,
  73) and the OOO report are not decoded. A word made of one repeated symbol (a steady carrier, as
  in a PI4 beacon's minute) is a Reed-Solomon codeword and is refused. WSJT-X's acceptance test
  let through false decodes from strong Q65 signals and carriers, and second decodes from the
  sidelobes of a strong JT65 signal, so a decode must also have at most 42 hard-decision errors and
  a sync contrast (the sync tone's power on sync symbols over its power on data symbols) of at least
  3, with fewer errors allowed above contrast 12 (a strong signal has few). On the PC
  (`hostcheck jt65sweep`) every JT65A–C decode at −22 dB and stronger still comes out and none is
  wrong; the real Q65, JT4 and carrier recordings give no JT65 decodes (they gave 13 before). A
  decode 6 dB or more weaker than another whose tones it overlaps is dropped too: a strong JT65C
  at −10 dB gave a false second decode inside its own band.

JT4 and JT65 send for about 47 s from 1 s after the minute, so their captures are 51 s long (the
signal whole up to DT +2.9 s for JT4, +3.2 s for JT65; EME delay is 2.5 s) and the decode starts
7 s sooner than with the 58 s a Q65-60 capture takes. On the PC, JT4G and JT65B at −15 and −21 dB
decode from 51 s captures at every DT tried from 0 to +4 s.

PI4 captures are 58 s: after the PI4 frame (to 24.33 s) a PI4 beacon sends its CW ID from 25 s,
then a carrier to 59.5 s. With CW ID on (`w1`), every PI4 minute the receiver reads the CW from
24.8 s on, after the PI4 decode, and prints a `CW` line when it reads, as for CW ID periods (below); with it
off (`w0`) no CW is read in any mode.

The decoders read the audio from the card in short pieces and keep their work in a 160 KiB area of
the heap (about 165 KB in all, measured on the PC); a smaller area only means more passes over the
audio. The search range (`f…`) is for the lowest tone (JT65: the sync tone). DT is from the TX
start: 1 s after the minute for JT4 and JT65 (WSJT-X), on the minute for PI4. Each decode is a line
(several can come from one minute), and the screen lists them in green as for Q65; AP messages apply
to Q65 only. In JT4 and JT65, CW ID (`w1`) works as for Q65: the minute after a decode is read as Morse.

```
RX 17:49:00 JT4G  GB3MHZ JO02  986 Hz  dt 1.02 s  snr -5.7 dB  [15.1 s]
RX 17:50:00 JT4G  no decode  [12.4 s]
```

Test (15 Dec 2026, the GB3MHZ signal into GPIO28 as before): its JT4G minute decoded (above). With
nothing to decode, a minute took 12 to 28 s (JT4G), 14 to 31 s (JT65B) and 9 s (PI4), well inside
the minute; no audio gaps, no missed decodes, stack peak 38 KB.

JT65 speed-up (18 Dec 2026): each candidate's band (sync tone to top data tone) now goes through a
complex band-pass filter (60 dB Kaiser) sampled at 1/16, 1/8 or 1/4 of 8 kHz for A, B, C, and the
fine search and the 64 data tones work on those samples instead of every audio sample; a
candidate whose sync contrast is below the acceptance test's 3 skips the data tones and the Chase
search. On the PC the 40 Q65/noise captures take 25 s for JT65A–C instead of 74 s, and the
`jt65sweep` (210 synthetic decodes) gives 168 right and 0 wrong (164 before), the same frequency, DT
and S/N. On the Pico at 250 MHz, a JT65B minute of noise (strong band noise, or none) takes 3.0 s
instead of 14 to 31 s; the minute in which the noise was switched on took 23 s (the level step lets
false sync candidates through, each running the full Chase search).

`hostcheck modes` runs the PC checks (synthetic signals in each mode decoded, noise and the other
modes giving nothing, the heap each takes); `hostcheck jt --mode JT4G files.wav|.pcm` decodes
captures.

### Identify

For a beacon whose mode is not known: Menu → Settings → Identify (or `id` by serial; the button
goes straight back to the main page) captures the next whole minute, then works out the mode, period, submode and period start from it and confirms
them with the receiver's own decoders. The top row shows "ID waiting: tap to stop", "ID capturing:
tap to stop", then "Identifying: tap to stop" with the decode animation; a tap on that row,
Identify again or `id` stops it at once (within about 20 ms, also in the middle of a decode). The
receiver then carries on as before; commands given meanwhile run afterwards. A result is printed and goes on the main page in yellow, and
the receiver switches to that mode at once (and moves the search range too if the signal is outside
it), as if the commands had been typed; the settings are saved:

```
ID 17:15:00 Q65-15C (the period from 0 s)  CQ GB3MHZ JO02  933 Hz  dt -0.26 s  snr 9.7 dB  [1 decodes tried, 9 s]
-- switching to it: mQ65-15C
```

How (`bench/src/identify.rs`):

1. **Measure** (about 7 s on the Pico: two passes of 467 FFTs, the card read in each; the Hann
   window is worked out once, as `cosf` for every sample took 30 s at first): the noise floor in each pair of bins from the quietest 2 s
   blocks of the minute; steady carriers (a pair well over the floor whose power hardly changes
   from frame to frame) are found block by block and left out; the blocks holding a spread of tones
   (a data signal, not a carrier's or CW's one or two lines), if any, give the signal's lowest tone
   and span, so a beacon's carrier and CW ID beside its data do not move them. A steady line that
   never goes quiet stays in the floor (a receiver spur) unless its level changes over the minute
   (loudest 2 s block over 3 times the quietest): then it is the transmitter's, such as a beacon's
   carrier on the lowest tone giving way to the data, which would otherwise hide that tone.
2. **Rank** every mode, period, submode and period start with a matched filter in time (the band
   above the lowest tone over the transmission against the rest of the minute) and on how well its
   width fits the signal's span.
3. **Confirm**: the best first, each decoded 40 Hz either side of the lowest tone; the first decode
   is the answer (each mode's checks make a decode in the wrong mode most unlikely; for JT4 and
   JT65, where a strong signal can also decode in the next submode, the neighbouring submodes are
   decoded at that frequency and the best sync wins). Then all of them again over the whole search
   range (several minutes on the Pico), and, if nothing decodes, the minute is read as CW.

The capture is 60 s, so the receiver's slots are 60 s (`Q65AUDIO.PCM` 3.8 MB; it grows by itself
on an older card), and the minute identify last looked at is kept for `di`. Identify's heap peak
is 214.4 KB on the PC (a Q65-60E decode's is 212.7 KB), inside the Pico's 220 KiB heap.

Tests on the PC (`hostcheck idtest`: synthetic minutes in every mode and period start, random
frequency, DT −0.5 to +2 s and SNR; `--random N`, `--seed S`, `--lift dB`, `--noise N`,
`--thorough`; `--beacon` adds a carrier on the lowest tone for the rest of the minute): 24 of 24
set cases; 152 of 152 random ones; at each mode's decode limit 138 of 152 in the first round and
151 of 152 with the thorough round (with `--beacon`: 24 of 24, 152 of 152, and 151 of 152 in the
first round already); no wrong mode in any run, and nothing found in 30 noise-only minutes. The
ten real GB3MHZ Q65-30B minutes (the 28 s captures joined) and the two Pico minutes below are found
at the first try (`hostcheck identify [-v] files.wav|.pcm`).

Test on the Pico (15 Dec 2026, the GB3MHZ simulator as Q65-15A, then Q65-15C, with its carrier
and FSK CW ID at 30 s): the first version found nothing in 9 minutes (the CW's lower tone was taken
for the lowest tone, and the carrier swamped the timing); with the carrier and spread-of-tones
measurement above, the minute was found as Q65-15A at the first try on the PC, and on the Pico
Q65-15C at the first try, 35 s after the minute ended. The receiver then decoded it every minute
(Q65-15C at :00, SNR +9 to +16 dB). In a later minute the beacon kept a strong carrier on its sync
tone outside the frame: identify took it for floor and searched near the first data tone for 4
minutes (the minute fetched with `di`); with the transmitter-line test above it was found at the
first try on the Pico (16 Dec 2026, above), 35 s after the minute ended. Stopping by `id` in the
middle of a decode took effect at once. With the window worked out once (16 Dec 2026) the answer
came 9 s after the minute ended (measured in 7.0 s, was 37 s).

### CW ID

Beacons such as GB3MHZ send their callsign and locator in Morse by frequency shift in the periods
between their Q65 ones. With CW ID on (`w1`, or the Settings page's CW ID button; kept in flash),
the period after each decode is read as Morse (until the first decode, the odd periods: :30 for
30 s periods, odd minutes for 60 s). A CW period that gives no Morse is then decoded in the mode as
well (no `CW` line is printed when nothing reads as Morse), so for a beacon that sends its ID in the other
periods the first decode moves the CW periods to suit it, odd or even:

```
RX 22:53:30 CW  GB3MHZ JO01CG  1063 Hz  shift -400 Hz  20 wpm  snr 18.5 dB  [1.8 s]
```

Nothing is set per beacon (`bench/src/cw.rs`): the strongest tone in 200-3500 Hz is found from the
period's average spectrum, and the strongest other tone within 1 kHz of it (if 5 dB clear of the
noise) as the other half of the shift; either polarity, and on-off keying with no second tone, are
tried. Every 10 ms each tone's level over 20 ms, scaled to its own key-on level (the simulator's
key-up tone is 10 dB weaker), decides key down or up, with 0, 30 or 50 ms of smoothing: with FSK
the stronger tone, if it is within 7 dB of its key-on level (else key up, as before and after a
keyed carrier); with on-off keying, above the geometric mean of the quiet and loud levels found by
a two-way split of the levels (so a long carrier after the ID, as a PI4 beacon sends, does not
move it); the dot
length comes from a two-way split of the mark lengths (5 to 60 wpm), and the Morse table gives the
text (a gap of 4.5 dots or more ends a word: 7 in the standard, 5 in a PI4 ID). A reading counts only if the marks and gaps fit 1 / 3 / 7 dots (mean error at most 25%), the
tones are keyed (FSK: one of them present in 80% of frames; on-off: 6 dB between key down and up),
at most a quarter of the characters are unknown, there are three different characters and E and T
(what random keying reads as) are under half of them.

Tests (13 Dec 2026, `hostcheck cw`, with `--noise` adding white noise): two :30 captures of the
GB3MHZ simulator (1059 Hz, shift −400 Hz, 20 wpm) read right down to SNR −9.5 dB (2500 Hz), and give
no reading below that; none of 34 other captures (Q65 periods, empty periods, a steady carrier)
gives a CW reading, with or without added noise (Q65 periods read as on-off keying of the sync tone
give mostly E and T). On the Pico a CW period takes 1.8 s (the failed Q65 decode it replaces took
about 14 s). The SNR is the key-down tone's power against the noise in 2500 Hz, not the same
measure as the Q65 SNR.

PI4 beacon IDs (`hostcheck cw --from 24.8` on whole PI4 minutes made with icap-sdk's PI4 encoder,
12 wpm at tone 0 + 117 Hz, on-off and 250 Hz FSK, four noise seeds each, SNR as that encoder's test
signals count it): read from 0 dB down to about −8 dB, nothing at −10 dB; a stray `E` or `I` now and
then before the call at −5 to −8 dB. After the changes for PI4 (15 Dec 2026), the GB3MHZ captures
still read, now with 1 dB more noise, and none of the 41 other captures, nor 36 JT4 / JT65 / PI4
test captures without CW, gives a reading.

### GPS

NMEA on UART1: the GPS's TX to GPIO5 (GPIO4 is the Pico's TX, set up but unused); PPS to GPIO3.
The firmware finds the baud rate itself (9600, 38400, 115200, 4800, 57600, 3 s each until lines
pass their checksum). A rising edge on GPIO3 notes the timer in the highest-priority interrupt. An
RMC sentence (any talker) with status `A` naming second T sets the clock to "T at the last PPS
edge", provided that edge came within the last second and one second (±1 ms) after the edge of the
previous RMC; this happens every second, and the timer's rate is measured from it every minute.
The GPS line of `i` (and of the menu) shows the baud rate, lines and checksum failures, fix, PPS
edges, the last sync and its correction in µs, and the rate. While the GPS has set the clock in the
last 5 s, a sync from the PC is refused (`SYNC ignored: the GPS has the time`); without a fix the PC
can set it again. This assumes the module sends the RMC for a second after that second's PPS edge,
as most do: one that sends it before would put the clock, and DT, out by exactly 1 s.

Tested without a GPS so far (13 Dec 2026): the baud search cycles, no false PPS edges, PC sync
unaffected.

### Clock

The receiver runs the RP2350 at 250 MHz (PLL_SYS 1500 MHz / 6; the HAL's default is 150 MHz), with
the core voltage raised from 1.10 to 1.15 V for margin; 250 MHz is beyond the 200 MHz Raspberry Pi
supports, so it rests on the part. At boot, before the clock goes up, the flash interface's clock
divider and read delay are raised by 250/150 (from RAM), so the flash sees no faster a clock than
before (50 MHz on the test board). USB and the ADC stay on PLL_USB's 48 MHz and the timer on the
12 MHz crystal, so capture and timekeeping do not change; the SD card and GPS UART dividers are
worked out from the clock (the card now runs at 25 MHz exactly), the LCD runs at 31.25 MHz (250 / 8;
250 / 6 = 41.7 MHz would be faster than it was tested at) and the touch chip at 2.5 MHz. The first
line of `i` shows the CPU clock, core voltage and flash clock. Tested 18 Dec 2026: 11 minutes of
JT65B with no errors.

### Display

The board's ILI9488 320 x 480 LCD (as its LovyanGFX setup: SPI1 shared with the SD card, CS
GPIO9, DC GPIO8, RST GPIO15, backlight GPIO18; touch controller CS GPIO16, held high) runs in
landscape, 48 x 16 characters of 10 x 20 (`firmware/src/lcd.rs`, drawn with `embedded-graphics`,
18-bit colour at 31.25 MHz; 37.5 MHz before the 250 MHz clock). Each display transfer saves SPI1's clock and format, sets its own, and
puts the card's back afterwards, as the board's C++ `Bus_SPI_Shared` does. The screen runs on the
RP2350's second core (core 1): touch, the clock rows, the animation and every redraw, so taps get
an answer at once even in the middle of a decode, which runs on core 0. The two cores share SPI1
through a lock (`lcd::bus_lock`): each display transfer and each whole card operation holds it, and a
large fill lets the card in every 16 rows. The main code changes what the screen shows under a
short-lived lock and leaves the drawing to core 1; button commands come back through a queue of
their own. Before the settings are written to flash, core 1 is parked in a loop in RAM (it would
otherwise be reading its code from the flash being written). The screen shows:

- the UTC time, the mode and the state (Capturing, Decoding, Waiting — for the time — or Halted), with
  a light running to and fro beside Decoding while a decode is under way;
- a second line only when there is something to say: green while the GPS has the time, red with
  no time or no SD card (blank while the time is from the PC);
- a bar for how far through the period it is;
- the last 12 decodes, newest at the top: time, message, Hz, DT, SNR (green blind, yellow with `T`
  a match of an AP message). Periods with no decode are not listed;
- CW IDs (in cyan, `CW` in the DT column);
  pressing anywhere on the list (or its heading) for 1 s clears it;
- a Menu button at the top right.

`r` turns the picture upside down (kept in flash). The clock and bar are updated once a second,
also during a decode: about 2% of the decode time (304 ms in a 13.5 s decode).

Touch (XPT2046, `firmware/src/touch.rs`, the filtering of the board's C++ `Touch_XPT2046_Filtered`:
7 samples, medians, a pressure threshold, 50 ms hold) is read every 30 ms, about 0.2 ms each time,
at 2.5 MHz on the same SPI1. Menu opens the Settings page (dark blue on cyan; the selected buttons
green; a tap redraws only the buttons that changed, a row whose buttons change, or the AP messages
list): mode Q65 / JT4 / JT65 / PI4, period 15 / 30 / 60 s (Q65 only), submode (A to E for Q65,
A to G for JT4, A to C for JT65, none for PI4), CW ID (as `w1` / `w0`), Flip (the display), Calibrate (the touch), AP messages (the
AP messages page, above), Identify (as `id`; [Identify](#identify)), Save audio (as `ds`, below),
and Back. The buttons send
the serial commands (`m30B`, `w1`, `r`, `e…`, `x…`), so the settings are saved the same way; a change during a decode shows
at once and applies after the decode. The input is not on the screen (GPIO28 unless changed by
serial).

Save audio (or `ds` by serial) saves the last capture on the card as a WAV file (8 kHz, 16-bit,
mono) named after its UTC day of the month and start time, `DDHHMMSS.WAV` (the 22:14:00 minute on
the 18th: `18221400.WAV`), in the root folder, for decoding on the PC (`hostcheck jt --mode JT65B
18221400.WAV`) when the serial port is not to hand. It goes back to the main page, where a yellow
line says what was saved (red if it was not). Tap it after the decode wanted, before the next
period's line. The receiver carries on capturing meanwhile (the slot being copied is kept): a 51 s
minute (796 KB) takes about 17.5 s (tested 18 Dec 2026), so a save late in a minute can start the
next decode a few seconds late. The files' FAT dates are 1 Jan 2026 (no calendar for file times).

Calibration: until there is one, the main page says "Touch the screen to calibrate it" and any touch
starts it: three crosses (top left, top right, bottom left). The result is kept in flash (sent as
`cal R S X0 X1 Y0 Y1`, which can also be typed) and follows the picture when it is flipped.

While there is no GPS or PC time (none at all, or only a hand-set one), the main page's clock rows
say so in red, and tapping them sets the clock to 00:00:00 at the tap (as `z`); once the GPS or the
PC has set the time, the tap does nothing. There are no Start / Stop buttons: the receiver runs
whenever it has the time (`h` / `g` by serial halt it / let it run again).

A hand-set clock (the tap, or `z`) keeps the measured rate, and the next sync from the PC only sets
the time: a rate is measured again from the sync after that.

Each period gives one line:

```
RX 17:58:00 Q65-30B  CQ GB3MHZ JO02  1063 Hz  dt 1.26 s  snr 5.2 dB  [3.2 s]
RX 17:58:30 Q65-30B  no decode  [14.0 s]
```

`[..]` is the decode time; `(T)` marks a tone-rank match, and audio gaps or clipping are flagged. DT
is counted as WSJT-X and the radio app count it, from the TX start (0.5 s into a 15 or 30 s period,
1 s into a 60 s one).

How it fits: RAM holds the decoder's heap (220 KiB), a 160 KiB audio queue, the 16 KiB DMA ring at
the top of RAM and the stack. A 2 ms timer interrupt filters the ADC samples and, from each UTC
period boundary, puts the period's audio in the queue; only the main code touches the card. It
(core 0's) moves the queue into a slot of `Q65AUDIO.PCM` (through the FAT code) between decoder steps and
whenever the decoder calls back, and decodes each finished slot while the next period is queued and
written. The queue holds 10 s, far more than the decoder's longest stretch without a callback (a
belief-propagation run, about 1.9 s) plus the card's own write delays. The decoder reads the audio,
and reads and writes its spill rows, with multi-block transfers straight to the card: at start the
firmware maps where the two (pre-made) files lie on the card.

Test (13 Dec 2026, simulated GB3MHZ Q65-30B through the IC-9700 into GPIO28, 128 MB card at 18 MHz):
every transmitted period decoded (4 of 4, blind), the empty ones gave no decode; decode times
3.2 s with a signal and 13.7 to 14.0 s without (from flash, before the SD card: 2.2 and 11.5 s);
longest card write 68 ms, queue peak 6 KiB, no audio gaps, no SD errors, stack peak 33 KB.

## Layout

| Path | What |
|---|---|
| `decoder/` | copies of the radio app's decoder (`q65beacon`) and of the patched `mfsk-core` crate it uses, and `jtmodes` (the JT4, JT65 and PI4 decoders); [`decoder/README.md`](decoder/README.md) says where they come from |
| `bench/` | the cases (for `hostcheck`), the capture readers, the RAM spill store, the timing log; `dsp.rs` the capture filters and level meter, `clock.rs` the UTC clock, `gps.rs` the NMEA RMC parser, `cw.rs` the CW ID decoder, `modes.rs` the JT4 / JT65 / PI4 modes, `identify.rs` the mode identify |
| `firmware/` | Pico 2 firmware: `src/bin/q65rx.rs` the receiver (SD card, GPS, display), `src/lcd.rs` the ILI9488 driver, `src/touch.rs` the XPT2046 touch driver |
| `hostcheck/` | the same cases on the PC: checks the results and measures the decoder's heap; `decode` / `rx` decode WAV files; `cw` reads CW IDs (WAV or raw `.pcm`, `--noise` dB, `--from` s); `gps` tests the NMEA parser; `jt` decodes JT4 / JT65 / PI4 files, `modes` checks those decoders, `jt65sweep` JT65's sensitivity and false decodes; `identify` / `idtest` the mode identify on files / synthetic minutes (`--beacon` with a carrier); `q15cap` Q65-15's DT range |
| `tools/elf2uf2.py` | ELF to UF2 converter (Python standard library only) |
| `tools/gen_fir.py` | designs the capture filters (writes `firmware/src/capture_fir.rs`) |
| `tools/q65time.ps1` | Windows script: compares the receiver's clock with the PC's, and sets it |
| `tools/q65rx.ps1` | Windows script: sets up and starts the receiver, shows and logs its decodes |
| `tools/q65level.ps1` | Windows script: prints a few seconds of the receiver's level meter |
| `tools/sync-decoder.sh` | refreshes `decoder/` from an icap-sdk checkout |
| `data/` | the cases' captures: raw s16 mono at 8 kHz |

Memory on the Pico 2 (receiver): heap 220 KiB (peaks measured on the PC: 212.7 KB for a Q65-60E
decode, 214.4 KB for identify), the decoder's spill store on the SD card (`Q65SPEC.TMP`, as on the
radio). Flash: about 580 KiB of 4 MiB.

## Build

Needs rustup (the pinned nightly and the `thumbv8m.main-none-eabihf` target are installed from
`rust-toolchain.toml` on first use) and Python 3. Nothing else: the decoder sources are in `decoder/`,
and no Arm compiler is needed (Rust's own linker builds the Pico firmware).

Prerequisites:

- **rustup**, from <https://rustup.rs>: on Linux and macOS the one-line `curl ... | sh` installer;
  on Windows `rustup-init.exe`.
- **A C linker for the PC.** Cargo builds some small programs for the PC as part of the build (build
  scripts, and the `hostcheck` tool), even when the target is the Pico; without a linker the build
  stops with a linker error.
  - Windows: Visual Studio Build Tools with the "Desktop development with C++" workload
    (`rustup-init.exe` offers to install it).
  - Linux: `gcc` (Debian / Ubuntu: `sudo apt install build-essential`).
  - macOS: the Xcode command-line tools (`xcode-select --install`).
- **Python 3** for `tools/elf2uf2.py` (standard library only). On Windows it is usually run as
  `python` or `py` rather than `python3`.
- **Internet access on the first build**: rustup fetches the pinned toolchain and cargo fetches the
  crates (their versions are fixed by the `Cargo.lock` files).
- To use the boards from a PC: the `tools/*.ps1` scripts need Windows PowerShell 5.1 or later (run
  with `powershell -ExecutionPolicy Bypass -File ...`); the Pico appears as a USB serial COM port.
  Flashing needs no tools: hold BOOTSEL, plug the Pico in, and copy the `.uf2` file to the `RP2350`
  drive.

```sh
cd firmware && cargo build --release && cd ..
python3 tools/elf2uf2.py firmware/target/thumbv8m.main-none-eabihf/release/q65rx q65rx.uf2

cd hostcheck && cargo run --release        # PC run of the same cases (-v for the stage log)
```

Updating the decoder (only needed after a decoder change in icap-sdk): `tools/sync-decoder.sh
<icap-sdk checkout>` copies `q65beacon` and rebuilds the patched `mfsk-core` sources (it needs curl,
tar, patch, sha256sum and rsync). Review with `git diff` and run `hostcheck`. Then check that the
firmware contains no NEON instructions: the decoder has NEON code for the radio's Cortex-A9, which
the Pico's Cortex-M33 cannot run (it faults with UNDEFINSTR), and it must be kept behind
`target_feature = "neon"`. This needs the Arm GNU toolchain's `objdump`, and the count must be 0:

```sh
arm-none-eabi-objdump -d firmware/target/thumbv8m.main-none-eabihf/release/q65rx \
  | grep -cE '\s(vld1|vst1|vmla\.f32\s+q|vadd\.f32\s+q|vmul\.f32\s+q)'
```

## License

GPL-3.0-or-later, as the decoder it links (q65beacon and mfsk-core).
`firmware/memory.x` is from the rp-hal examples (MIT/Apache-2.0).
