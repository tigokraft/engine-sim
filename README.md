# engine-sim

engine-sim is an engine simulator written in Rust. Nothing in it is a recording. The sound
is calculated from the engine's own physics, so you can pick an engine, press the throttle
and hear it run, while the graphs show speed, torque, power and cylinder pressure.

An engine is a `.toml` file in `engines/` with its bore, stroke, cams, firing order and
all its pipes. From that, the simulator solves pressure and temperature in each cylinder,
and what leaves the exhaust, the intake and the block becomes sound at the spot where you
are listening, which can be asphalt, grass, a garage, a street, a dyno or inside a car.

## Running it

You need [Rust](https://rustup.rs) 1.94 or newer. On Linux you also need the ALSA
development files, `libasound2-dev` on Debian and Ubuntu or `alsa-lib` on Arch. Always use
`--release`, because without it the sound may stutter.

```sh
cargo run --release -p engine-bench   # desktop app
cargo run --release                   # terminal version
```

The keys are Up or W for the throttle, E for the starter, Space to cut the ignition, `[`
and `]` to change engine, P for a dyno pull, H to hold the engine speed and M to mute.

## Rendering to a file

This path uses the solver that works out the gas in every pipe. That solver runs far
slower than real time, so instead of playing live, this writes the sound to a WAV file.

```sh
# a full-throttle pull
cargo run --release --example pull -- engines/bmw_s65.toml --out pull.wav

# the engine idling
cargo run --release --example pull -- engines/bmw_s65.toml --idle --out idle.wav
```

## Engine files

The repo includes 20 engines, from a big single cylinder to a V12, along with a two-rotor
Wankel and a turbodiesel. Many of their values are estimates. `engines/bmw_s65.toml` marks
which numbers come from a source and which are estimated. To write your own, follow the
[engine file guide](docs/ENGINE_CONFIGURATION_GUIDE.md).

## Status

engine-sim is a work in progress. The app switches to a simpler exhaust model when the
computer cannot keep up with the exact one, which on a Ryzen 5 3600 is nearly always, so a
rendered file is the better way to judge how an engine sounds.

The Engine tab in the app shows every value of the engine you are running. You can change
them, undo, save the result as your own engine and drive it. The engines that come with
the project are never overwritten. Drawing the exhaust and the room in 3D is not there yet.

Contributors start with [AGENTS.md](AGENTS.md). Tests run with `cargo test --workspace`
and take a while.
