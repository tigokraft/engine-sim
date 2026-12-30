# engine-sim

engine-sim is an engine simulator written in Rust. Nothing in it is a recording. The sound
is calculated from the engine's own physics, so you can pick an engine, press the throttle
and hear it run, while the graphs show speed, torque, power and cylinder pressure.

![The bench tab during a dyno pull with a BMW S65 V8: rev counter at 8325 rpm, torque and power curves, cylinder pressure and the sound spectrum](docs/pictures/bench.png)

An engine is a `.toml` file in `engines/` with its bore, stroke, cams, firing order and
all its pipes. From that, the simulator solves pressure and temperature in each cylinder,
and what leaves the exhaust, the intake and the block becomes sound at the spot where you
are listening, which can be asphalt, grass, a garage, a street, a dyno or inside a car.

## Running it

You need [Rust](https://rustup.rs) 1.94 or newer. On Linux you also need the ALSA
development files, `libasound2-dev` on Debian and Ubuntu or `alsa-lib` on Arch. It also
works on a Mac. Always use `--release`, because without it the sound may stutter.

```sh
cargo run --release -p engine-bench   # desktop app
cargo run --release                   # terminal version
```

The keys are Up or W for the throttle, E for the starter, Space to cut the ignition, `[`
and `]` to change engine, P for a dyno pull, H to hold the engine speed and M to mute.

To move where you listen from, open the app's Room tab and drag the marker in the Top or Side view, or type its X, Y and Z.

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

The easy way is the app's Engine tab. Start from an engine that is close, change its values
and save it under your own name. Adding or removing parts still means editing the file.
[docs/ENGINE_KEYS.md](docs/ENGINE_KEYS.md) lists every key.

## Status

engine-sim is a work in progress. The app switches to a simpler exhaust model when the
computer cannot keep up with the exact one, which on a Ryzen 5 3600 is nearly always, so a
rendered file is the better way to judge how an engine sounds.

The Engine tab in the app shows every value of an engine file. You can change most of
them, undo, save the result as your own engine and drive it. The engines that come with
the project stay as they are. Drawing the exhaust and the room in 3D is not there yet.
[docs/ROADMAP.md](docs/ROADMAP.md) has what comes next.

![The Engine tab with the BMW S65 open at its exhaust pipes, showing lengths, diameters and bends, with one length changed and not saved](docs/pictures/engine-tab.png)

Contributors start with [AGENTS.md](AGENTS.md). Tests run with `cargo test --workspace`
and take a while.

You may use, change and share engine-sim for free for anything that is not commercial. To
sell it, or to use it in a product or a company, write to
[reach@exxo.world](mailto:reach@exxo.world) first. The full terms are in [LICENSE](LICENSE), the PolyForm Noncommercial License 1.0.0.
