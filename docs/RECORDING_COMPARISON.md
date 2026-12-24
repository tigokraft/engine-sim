# Comparing recordings and renders

`examples/compare_recording.rs` measures a recording and a render the same way
and prints where they differ. The recordings are listed, with their sources and
terms, in `docs/measurements/recordings.toml`. None of them is in this
repository.

## Usage

```text
# one steady stretch against a preset, from several places
cargo run --release --example compare_recording -- idle.wav --from 20 --to 40 \
    --preset "Cross-plane V8" --na --listen tailpipe --listen chase --env asphalt

# two recordings
cargo run --release --example compare_recording -- a.wav --cylinders 4 --against b.wav

# a pull, followed window by window
cargo run --release --example compare_recording -- ramp.wav --ramp --from 2 --to 29 \
    --rpm-range 1100,1800 --cylinders 5 --preset "Inline-4" --na \
    --listen above:0.15 --env asphalt --throttle 0.2 --throttle 1.0

# what can be told of a folder of unknown recordings
cargo run --release --example compare_recording -- --scan FOLDER
```

The options are listed at the top of the example. WAV only, any sample rate,
8 to 32 bits or float; channels are averaged.

## Speed

- **Estimate**: the cumulative mean normalised difference of YIN, on the audio
  averaged down to about 4 kHz, in 2 s frames; the median of the frames.
  **Confidence** is the mean depth of the frames that agree within 3 % times
  the share that agree. It needs the number of pulses per cycle: a four at
  1600 rpm and an eight at 800 sound at the same rate.
- **Cycles**: each 720-degree cycle is found by matching the mean of the eight
  before it. Measures that go cycle by cycle are dropped when the mean
  correlation is under 0.5.

Against the Volvo file's cue markers, set by gauge, the speed read in 1.5 s
windows was within 6 % at 2000 rpm, 2 % at 3000 and 1 % from 4000 to 6000.

## Measures

All are ratios, so neither recorder gain nor master gain enters. The verdict
tolerance is in brackets.

| row | definition |
|---|---|
| `octave f Hz` [3 dB] | power in the octave around f over the power of the octaves listed, read through a window of about 1.2 s. Only octaves wholly inside every file's trusted band are used. |
| `floor slope` [1 dB/octave] | slope of the median level of each octave from 200 Hz to the top of the trusted octaves, at most 12 kHz. It is the floor between the lines, not the lines. |
| `order n re f` [3 dB] | level in the band of engine order n over that of the firing order f, both following the speed; half orders up to 12, through a window of at least eight cycles. `*`: no line stands 3 dB over the bands beside it, so the number is what else is there and only bounds a line from above. |
| `firing harmonic h` [3 dB] | the same for order h times the firing order, h = 2, 3, 4. The only order rows shared by engines with different cylinder counts. |
| `repeating a-b Hz` [10 points] | share of the energy in the band that repeats from cycle to cycle: one less half the mean squared difference of successive cycles' spectra over their mean power. The rest is noise, jitter and anything not locked to the engine. |
| `cycle period variation` [factor 1.5] | RMS change from one cycle's length to the next, over root 2 and over the mean. |
| `cycle level variation` [factor 1.5] | the same for each cycle's RMS level. |
| `crest factor` [3 dB] | peak over RMS. |

Spectral flux and roughness are not reported: the repository has no code for
either.

## What can be trusted

- **Clipping**: a sample is clipped in a run of two or more at full scale, or of
  eight or more identical values at the file's peak. A window over 0.1 % is
  marked `(clipping?)`; over 1 % every measure it corrupts is refused.
- **Limiting**: eight or more separate peaks on one side reaching the file's
  peak, with fewer than half as many on the other, marks a window as suspect.
  Limiting that treats both sides alike is not seen.
- **Quietest 50 ms**: the 5th percentile of 50 ms RMS levels. The noise floor is
  no higher; a file with no silence never shows its own.
- **Trusted band**: top at a lossy codec's cliff (25 dB in 1 kHz) or 0.45 of
  the sample rate; bottom at the first third octave within 40 dB of the densest.
  It cannot see a microphone's or recorder's own response.

## Places

No recording says well enough where it was made, so each is compared with
renders from every place that fits its source, and from every throttle where
the load is unknown. A difference is laid on the engine (`HIGHER`, `LOWER`) only
if it is beyond tolerance the same way from all of them. `agrees` is within
tolerance from all, `depends on place` anything else. `(n of N)`: only n renders
had a number.

This removes what the modelled places explain, and no more. Not covered: the
microphone's and recorder's response, weather and wind, other sources, the body
of the car, and error in the models of ground and room themselves.

A render whose cycles are followed more than 5 % from the speed it was made at
is left out of the comparison, and in a ramp out of that window.

`--listen above:D` puts the listener D metres over the preset's own first
tailpipe. The two ears are 9 cm to either side.

## Scanning unknown files

`--scan` reports per file: clipped share per channel; seconds that are clipped
or limited; seconds with over 30 % of their energy below 30 Hz (the only sign of
wind or handling it looks for); the frequency the sound repeats at, each second,
with confidence; smooth rises of 1.3 times or more lasting 1.5 s; and a level
peak with 10 dB either side, with the frequency after over before (under one is
needed for a Doppler shift, though lifting off gives the same).

The repeating frequency is the firing frequency, or a fraction or multiple of
it. No cylinder count is given: a guess from the harmonics was right on
synthetic pulse trains, but on real idles taken to be fours it answered 2 and 3.

No measure here shows throttle position. A loud, rising engine is not evidence
of full throttle.

## Results against the S65 idle

`idle.wav` of the S65 recordings, 20 to 40 s, about 790 rpm, heard beside, at
the tailpipe, from the chase and trackside positions on asphalt, with `--na`
and the block at throttle 0.06. Octaves are shares of 31.5 Hz to 8 kHz [dB];
a range is over the four places.

Comparisons made before 24 December 2026 solved the block wide open whatever
`--throttle` said: at 790 rpm the cylinder reached exhaust opening at about
614 kPa instead of 140 kPa. Do not compare them with these.

Flat-plane V8, the recording's own crank:

| Hz | recording | waveguide | gas, 20 mm |
|---|---|---|---|
| 63 | -9.1 | -3.2..-2.5 | -8.8..-6.8 |
| 125 | -4.2 | -3.9..-3.1 | -1.5..-1.1 |
| 250 | -8.2 | -21.8..-17.5 | -18.4..-9.1 |
| 500 | -7.8 | -28.6..-21.7 | -27.9..-14.8 |
| 1000 | -8.5 | -41.9..-24.5 | -47.1..-23.9 |
| 2000 | -15.5 | -40.4..-30.8 | -40.3..-28.8 |
| 4000 | -20.8 | -38.0..-30.0 | -45.8..-32.3 |
| 8000 | -37.5 | -39.8..-34.2 | -50.0..-40.1 |

Cross-plane V8. The waveguide column is from beside alone: the other three
renders could not be followed at their speed.

| Hz | recording | waveguide | gas, 20 mm |
|---|---|---|---|
| 63 | -9.1 | -8.3 | -11.0..-5.9 |
| 125 | -4.2 | -3.5 | -4.1..-3.2 |
| 250 | -8.2 | -9.4 | -7.7..-3.2 |
| 500 | -7.8 | -17.2 | -17.7..-12.9 |
| 1000 | -8.5 | -23.8 | -30.6..-20.2 |
| 2000 | -15.5 | -33.9 | -31.5..-24.3 |
| 4000 | -20.8 | -39.5 | -36.6..-31.0 |
| 8000 | -37.5 | -41.4 | -45.0..-40.9 |

The gas columns include the valve and mouth jet noise, which moved no band by
more than 0.2 dB. From 500 Hz up both sources are well short of the recording,
and the valve jet as the control-valve standard sizes it does not close that.


## Results against the S65 idle with the S65's own engine file

Same window and places, `--preset engines/bmw_s65.toml --gas`. That file is a
cross-plane V8, as BMW's training document has it (90 degree crank pin offset,
firing order 1-5-4-8-7-2-6-3), with many dimensions estimated. At full load it
makes about 330 Nm and 250 kW against the published 400 Nm and 309 kW.

| Hz | recording | S65, mix levels | S65, block and intake in pascals |
|---|---|---|---|
| 63 | -9.1 | -1.2..-0.5 | -1.2..-0.5 |
| 125 | -4.2 | -13.6..-9.6 | -13.6..-9.5 |
| 250 | -8.2 | -17.3..-9.6 | -17.1..-9.5 |
| 500 | -7.8 | -30.1..-18.5 | -26.0..-18.3 |
| 1000 | -8.5 | -38.3..-26.2 | -38.1..-26.0 |
| 2000 | -15.5 | -44.5..-32.6 | -44.2..-32.4 |
| 4000 | -20.8 | -48.5..-39.0 | -46.5..-38.8 |
| 8000 | -37.5 | -57.3..-48.4 | -54.2..-47.9 |

One exhaust valve of 34 mm in place of two of 30 mm costs 2 to 4 dB at 500 and
1000 Hz and nothing above.

Block and intake, A-weighted at 1 m:

| | idle, mix | idle, pascals | 2000 rpm full load, mix | pascals |
|---|---|---|---|---|
| block | 66.8 | 80.5 | 71.4 | 85.1 |
| intake | 35.7 | 56.8 | 74.2 | 95.3 |

The block is anchored to one published level (`BLOCK_PASCALS`), the intake's
mouths radiate as the exhaust's do. The block's level rises only 4 to 5 dB from
idle to 2000 rpm where published engines rise by well over 10, so at idle it is
probably too loud now. The intake has no air box on individual throttle bodies.
At idle the two pipes give 93.5 dBA at 1 m between them, which is likely far
too loud for a silenced road car: the gas solver has no catalyst and no
packing loss.
