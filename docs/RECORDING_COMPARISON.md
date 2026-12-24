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
of the car, and error in the models of ground and room themselves. In
particular the ground reflection is currently scaled by one over the direct
distance rather than the reflected one, which overstates it close to the pipe.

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
