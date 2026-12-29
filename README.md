# engine-sim

An engine simulator written in Rust. It calculates what happens inside an
engine, and makes the sound from that: no recordings are played.

You pick an engine, press the throttle and hear it run, while the graphs show
speed, torque, power and cylinder pressure.

## What it does

- **Engines as text files.** Bore, stroke, cams, firing order, pipes, silencers
  and turbos are written in a `.toml` file. 20 engines are included, from a big
  single to a V12, a two-rotor Wankel and a turbodiesel.
- **Physics first.** Each cylinder's pressure and temperature is solved. A
  slower, more exact solver also works out the gas moving through every pipe.
- **Sound from the parts.** Exhaust, intake and engine block are separate
  sources, heard from a chosen place on asphalt or grass, in a garage, on a
  street, on a dyno or inside the car.

## Run it

You need [Rust](https://rustup.rs) 1.94 or newer. On Linux you also need the
ALSA development files (`libasound2-dev` on Debian and Ubuntu, `alsa-lib` on
Arch).

```sh
cargo run --release -p engine-bench   # desktop app
cargo run --release                   # terminal version
```

Always use `--release`: without it the sound may stutter.

| Key | Does |
|---|---|
| Up or W | throttle |
| E | starter |
| Space | cut the ignition |
| `[` and `]` | previous and next engine |
| P | dyno pull |
| H | hold the engine speed |
| M | mute |

## Make a sound file

This uses the exact gas solver, so it takes much longer than the sound lasts.

```sh
# a full-throttle pull
cargo run --release --example pull -- engines/bmw_s65.toml --out pull.wav

# the engine idling
cargo run --release --example pull -- engines/bmw_s65.toml --idle --out idle.wav
```

## Where things are

| Folder | Holds |
|---|---|
| `src/physics` | cylinders, gas flow, valves, turbos |
| `src/audio` | turns the physics into sound |
| `app` | the desktop app |
| `engines` | the engine files |
| `environments`, `surfaces` | places to listen in, and their walls |
| `examples` | command-line tools |
| `docs` | plans, measurements and the [engine file guide](docs/ENGINE_CONFIGURATION_GUIDE.md) |

## State of the project

Work in progress. Worth knowing:

- The app falls back to a simpler, faster exhaust model when the computer cannot
  keep up with the exact one. On a Ryzen 5 3600 that is nearly always.
- The app's list shows 17 of the 20 engines. The BMW S65 and the two LS7 files
  can only be used from the command line for now.
- Many engine files hold estimated values. `engines/bmw_s65.toml` marks which
  values come from a source and which are estimates.
- The app cannot edit engines yet. An editor is being built.

## Working on it

Read [AGENTS.md](AGENTS.md) first. Run the tests with `cargo test --workspace`;
the full set takes a while.
