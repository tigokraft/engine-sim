# Engine Configuration Guide

An engine is one `.toml` file. It gives the sizes of the block, cylinders, valves and
pipes, and where the sound leaves the car. This guide says how the parts of a file work
together. Every key, with its unit and limits, is in [ENGINE_KEYS.md](ENGINE_KEYS.md).

1. [Units and angles](#1-units-and-angles)
2. [Quickstart: Creating a New Engine](#2-quickstart-creating-a-new-engine)
3. [The parts of a file](#3-the-parts-of-a-file)
4. [Files beside the engine](#4-files-beside-the-engine)
5. [What you hear, and where](#5-what-you-hear-and-where)
6. [Measuring an engine](#6-measuring-an-engine)
7. [Compiled Engine](#7-compiled-engine)

## 1. Units and angles

The file is in SI units: metres, kilograms, kelvin, pascals, seconds. An 86 mm bore is
`0.086` and a 4 litre plenum is `0.004`. Speeds are in rev/min and angles in crank degrees.
The app's Engine tab shows sizes in millimetres and cubic centimetres, and writes metres.

A cycle is 720 degrees and starts at the TDC between exhaust and intake:

| Degrees | Stroke |
|---|---|
| 0 to 180 | Intake |
| 180 to 360 | Compression, firing TDC at 360 |
| 360 to 540 | Power |
| 540 to 720 | Exhaust |

An intake valve that opens 20 degrees before TDC has `intake_open_deg = 700.0`. An exhaust
valve that opens 40 degrees before the bottom of the power stroke has
`exhaust_open_deg = 500.0`. A spark 22 degrees before firing TDC is at `338.0`.

## 2. Quickstart: Creating a New Engine

1. Start from the shipped file closest to your engine: same layout, same kind of induction.
   Some of them mark which values come from a source and which are guesses. The BMW S65
   is the most detailed one.

   ```bash
   cp engines/inline_4.toml engines/my_engine.toml
   ```

2. Change `identity.name`, then bore, stroke, rod, compression ratio, idle and redline.
   Go on with the valves and cams, then the pipes.
3. Check the file. Open it in the app:

   ```bash
   cargo run --release -p engine-bench -- --tab engine
   ```

   The Engine tab marks what is missing, what is out of range and which keys the simulator
   never reads. Press Drive to run the engine. The app never writes to files in `engines/`,
   so use Save As there: your copy goes into the app's own folder,
   `~/.local/share/engine-sim/engines` on Linux or
   `~/Library/Application Support/engine-sim/engines` on a Mac.
4. Or read it from the command line, which takes a few seconds and says why a file is
   refused:

   ```bash
   cargo run --release --example acoustic_bench -- --engine engines/my_engine.toml
   ```

5. Render it with the pipes solved:

   ```bash
   cargo run --release --example pull -- engines/my_engine.toml --out my_engine.wav
   ```

The simulator reads less strictly than the app. In most tables it skips a key it does not
know, so a misspelt optional key does nothing, without a message. It also accepts most
values that make no sense. An unknown `exhaust.mode` counts as none, and an unknown `timing`
as `per_cylinder`. Check a file in the app before trusting a render of it.

## 3. The parts of a file

### Block and limiter

`[block]` holds what belongs to the whole engine. `inertia` decides how fast it revs, and
`load` is the drag of accessories and bearings. If `load` takes more torque than the engine
makes, it never reaches its redline. `mass` sets how long it takes to warm up.
`bore_spacing` gives the length of the block, which moves the notes the block rings at.

At `redline` the limiter cuts. `HardCut` cuts all cylinders, `SoftCut` starts a little below
the redline and cuts more and more, and `RotatingStutter` takes cylinders in turn. With
`limiter_cut = "Spark"` the fuel still flows and burns in the exhaust, which gives the bangs.
`"Fuel"` cuts without them, and `"None"` switches the limiter off.

`anti_lag` works with the pedal up above 2200 rpm: it keeps the fuel on and fires late.

### Cylinder, valves and cams

All cylinders are the same. Valve diameter and lift are for one valve, so a four-valve head
has `intake_valves = 2` and `exhaust_valves = 2`. The duration runs from opening to closing.

`[cylinder.cam_phasing]` is variable cam timing. Its maps hold the lobe centre, not the
opening angle: degrees after gas-exchange TDC for the intake and before it for the exhaust.
Each row is a load and each value in it a speed. The opening angles in `[cylinder]` are where
the cams stand before the control unit moves them, and must lie inside the ranges.

```toml
[cylinder.cam_phasing]
intake_range_deg = [72.0, 130.0]
exhaust_range_deg = [81.0, 129.0]
slew_deg_per_s = 200.0
rpm = [1000.0, 4000.0, 7000.0]
load = [0.5, 0.7]
intake_deg = [[115.0, 115.0, 115.0], [104.0, 100.0, 106.0]]
exhaust_deg = [[115.0, 115.0, 115.0], [124.0, 118.0, 110.0]]
```

`[cylinder.cam_switch]` changes to a second, higher lobe above `engage_rpm` and back below
`release_rpm`, which has to be lower. The lobes in `[cylinder]` are then the low ones.

```toml
[cylinder.cam_switch]
engage_rpm = 6000.0
release_rpm = 5600.0

[cylinder.cam_switch.intake_high]
open_deg = 684.0
duration_deg = 280.0
lift = 0.0125
```

Nothing checks that the valves clear the piston.

### Piston rings

`[piston_rings]` is the small space round the piston above the rings, and the gaps the gas
leaks through. Only the solved engine uses it. Leave it out unless you have measurements.

### Combustion

`Spark` burns the charge along one Wiebe curve from `spark_angle_deg` over `duration_deg`.
`Compression` is a diesel: injection starts at `injection_angle_deg`, a fast premixed part
burns first and a slower diffusion part follows. A shorter premixed burn clatters more.
`TwoPlug` is for a rotary, with a leading plug and a trailing one that fires
`trailing_delay_deg` later. For another fuel, set `fuel_lhv` and `air_fuel_ratio` together.

### Rotary engines

Copy `engines/2_rotor_wankel.toml`. `block.rotary = true` marks the engine as a Wankel, but
the file still describes cylinders: two rotors are four of them, and the ports are written as
valves. A render solves the pipes of a rotary, but not its chambers together with them. Its
idle and start cannot be rendered.

### Firing order

`sequence` lists the cylinder numbers in the order they fire, always evenly spaced over the
720 degrees. `banks` gives the bank of each entry of `sequence`, not of cylinder 1, 2, 3.
This V8 has cylinders 1 to 4 on bank 0 and 5 to 8 on bank 1:

```toml
[firing]
sequence = [1, 5, 4, 8, 7, 2, 6, 3]
banks = [0, 1, 0, 1, 1, 0, 1, 0]
```

The burble of a cross-plane V8 comes from here. Bank 1 fires twice in a row in the middle of
the list, so the pulses in each exhaust are uneven. A flat-plane V8 alternates its banks.

### Pipes and walls

A pipe is one straight tube with `length` and `diameter`, or a list of `sections` from the
inlet on: `Straight`, `Cone` and `Bend`. A bend is as long as its centreline and costs some
pressure. Intake pipes take only the first form.

```toml
[exhaust.tailpipe]
temperature = 600.0
wall_thickness = 0.0015
wall_material = "stainless_1.4301"
sections = [
    { type = "Straight", length = 0.60, diameter = 0.055 },
    { type = "Bend", diameter = 0.055, radius = 0.11, angle_deg = 45.0 },
    { type = "Cone", length = 0.10, diameter_in = 0.055, diameter_out = 0.070 },
]
```

`temperature` is that of the wall. `wall_material` is the name of a file in `materials/`.
Thin or light exhaust walls let more sound through, which is heard in solved sound only.

### Exhaust

Each bank has its own exhaust, built from the engine to the open end:

1. `primaries`, one pipe for each cylinder by cylinder number. With fewer entries than
   cylinders they are used in turn, so one entry does for equal headers.
2. `collector`, where the pipes of a bank join and narrow to `outlet_diameter`.
3. The crossover, if `after_silencers` is 0.
4. `turbine`, the housing of a turbo as a narrow throat.
5. `secondary`, plain pipes.
6. `silencers`, in the order of the list.
7. `tailpipe`.

`position` of a crossover is in metres from the collector, or from the last silencer ahead of
it. `XPipe` joins the two pipes at an opening, `HPipe` by a short tube, and `Balance180`
mixes them completely. `after_silencers = 2` puts the crossover behind the first two
silencers, for example behind the catalysts.

```toml
[exhaust.crossover]
type = "XPipe"
position = 0.06
window_area = 0.0031
after_silencers = 2

[[exhaust.silencers]]
type = "Catalyst"
length = 0.09
diameter = 0.105
cells_per_square_inch = 600.0
open_area_ratio = 0.8

[[exhaust.silencers]]
type = "Helmholtz"
chamber_volume = 0.0035
neck_diameter = 0.038
neck_length = 0.08
q = 8.0
resonant_mix = 0.6

[[exhaust.silencers]]
type = "Absorptive"
length = 0.35
diameter = 0.055
packing_thickness = 0.035
packing_absorption = 0.8
```

| Silencer | What it does |
|---|---|
| `Straight` | Nothing |
| `Pipe` | A plain run of pipe between two others, given by its sections |
| `ExpansionChamber` | A wide chamber, or several in a row, that reflects sound back |
| `Absorptive` | A perforated tube in wool. Thicker packing reaches lower notes |
| `Helmholtz` | A side chamber on a neck that takes out one low note |
| `QuarterWaveStub` | A closed side pipe that takes out the note with a wave four times its length |
| `Catalyst` | Narrow channels that slow the gas and dull the pulses |
| `SharedMuffler` | One box that all banks end in, with its own tailpipes. No crossover can follow it |

A `SharedMuffler` gives the perforated tube of each way in and out:

```toml
[[exhaust.silencers]]
type = "SharedMuffler"
volume = 0.025
length = 0.45
outlets = 2
inlet = { length = 0.30, diameter = 0.055, packing_thickness = 0.03 }
outlet = { length = 0.25, diameter = 0.050 }
```

`mode = "straight_pipe"` drops all silencers. `"open_headers"` drops the secondary pipes and
the crossover too and leaves 6 cm of tailpipe. `cutout = true` fits a valve that bypasses the
silencers, but nothing in the app or the examples opens it yet, so it changes nothing.

A pipe closed at one end rings at about `c / 4L`. In a primary at 880 K the speed of sound is
near 580 m/s, so 0.42 m rings near 345 Hz. The pipes behind it move that note.

### Intake

With `Single`, all runners open into a plenum of `plenum_volume` behind one throttle. With
`IndividualBodies` each runner has a throttle of its own. Without an airbox its mouth is in
the open air, which lets much more intake sound out, and `plenum_volume` is not used in solved
sound. Runners go by cylinder number, like the primaries.

From the open air, the full intake is `snorkel`, `filter_box`, `tube`, `airbox`. The filter
sits in the filter box, or in the airbox when there is no filter box. `filter_box` and `tube`
go together: give both or neither.

```toml
[intake.airbox]
length = 0.46
diameter = 0.20
temperature = 310.0

[intake.filter_box]
length = 0.30
diameter = 0.206
temperature = 300.0

[intake.tube]
length = 0.35
diameter = 0.09
temperature = 300.0

[intake.snorkel]
length = 0.40
diameter = 0.11
temperature = 300.0
```

### Induction

A turbo has two halves. `level`, `[induction.blow_off]` and `[induction.wastegate]` only say
how it sounds. `[induction.hardware]` is the turbo itself: without it there is no boost and no
turbo sound, and nothing tells you. In the same way, the blow-off sound needs
`[induction.hardware.blow_off]` and the wastegate sound `[induction.hardware.wastegate]`.

```toml
[induction]
type = "Turbocharged"
level = 0.028

[induction.blow_off]
center_hz = 2800.0
level = 0.045

[induction.wastegate]
flutter_hz = 60.0
rattle_hz = 1750.0
level = 0.03

[induction.hardware]
frame = "Small"
inertia = 0.00003
mechanical_efficiency = 0.97
bearing = "BallBearing"
charge_pipe_volume = 0.0015

[induction.hardware.wastegate]
fitment = "Internal"
max_flow_area = 0.00035
spring_preload = 50000.0
opening_span = 18000.0

[induction.hardware.wastegate.boost_controller]
target_pressure_ratio = 1.6
gain = 20000.0
authority = 35000.0
actuator_lag = 0.15

[induction.hardware.blow_off]
fitment = "Atmospheric"
max_flow_area = 0.0003
spring_preload = 8000.0
opening_span = 15000.0

[exhaust.turbine]
housing_ar = 0.63
blade_count = 11
```

`frame` picks one of three compressor and turbine maps. A lower `inertia` spools faster. The
wastegate starts to open at `spring_preload` of boost and is fully open `opening_span` later;
the boost controller holds it shut longer to reach its target. One turbo is driven by bank 0
only, so a V engine needs `second_bank = true` for one on each bank. `exhaust.turbine` is the
housing in the exhaust. Its `twin_scroll` is read but has no effect yet.

`RootsSupercharged` and `CentrifugalSupercharged` add a whine that follows the crank and the
air the engine draws. They make no boost, and the centrifugal's `blow_off` stays silent.

```toml
[induction]
type = "RootsSupercharged"
belt_ratio = 2.1
lobes = 4
level = 0.045
```

### Mechanical noise

Each table in `[mechanical]` is one noise, and a table left out is silent. With
`timing = "per_cylinder"` it comes once for each firing, with `"crank_order"` it comes `order`
times per turn of the crank. The valves have no `level`: how hard they land follows from the
cam.

```toml
[mechanical.exhaust_valve]
timing = "per_cylinder"
order = 0.0

[mechanical.timing_chain]
timing = "crank_order"
order = 18.0
level = 0.2
```

### Position and body

Positions are in metres from the middle of the car on the road: x to the right, y to the front,
z up. `[acoustics]` gives the tailpipe ends, the intake mouth and the block. `[body]` is the
outline of the car, which shades the sound on its way to the listener.

```toml
[acoustics]
tailpipes = [[-0.45, -2.3, 0.35], [0.45, -2.3, 0.35]]
intake = [0.0, 1.3, 0.75]
block = [0.0, 1.1, 0.55]

[body]
length = 4.615
width = 1.804
height = 1.418
ground_clearance = 0.12
```

`[listening]` is where a render hears the engine if no flag says otherwise. The app sets its
own listener and ignores it.

```toml
[listening]
position = "tailpipe"
environment = "garage"
```

### Sound Source Overrides

Each sound has a source with a name, listed in [SOUND_SOURCES.md](SOUND_SOURCES.md).
`[sources.NAME]` moves one, turns it or changes its area. A key left out keeps its value.

```toml
[sources.intake_0]
position = [0.0, 1.35, 0.72]
facing = [0.0, 1.0, 0.0]
area = 0.008
```

A name the engine has no source for is an error. The `wall_N` sources exist only with a solved
exhaust, so only renders check their numbers. Live play puts many sources together in one
called `engine`, and moving one of those does nothing there.

### Driveline

`[driveline]` is the gearbox, the road and the clutch. In neutral, as in every shipped file,
the engine revs free. No control changes gear yet, so `gear` is the one it stays in. Give all
three tables or leave `[driveline]` out.

```toml
[driveline.gearbox]
ratios = [4.06, 2.4, 1.58, 1.19, 1.0, 0.87]
final_drive = 3.85
gear = "Neutral"

[driveline.road_load]
vehicle_mass = 1650.0
rolling_resistance = 0.012
drag_area = 0.7
wheel_radius = 0.33
grade = 0.0

[driveline.clutch]
torque_capacity = 500.0
engagement = 1.0
```

## 4. Files beside the engine

Surfaces, environments, renders and materials are found by name: first in the folder you run
from, then among the shipped ones. A path ending in `.toml` works too. Surface, environment
and render files refuse a key they do not know. Material files skip it without a message.

### Surface Files

`surfaces/NAME.toml` holds how much sound a surface takes in, from 0 to 1, at 125, 250, 500,
1000, 2000 and 4000 Hz. Say in a comment where the numbers come from.

```toml
absorption = [0.01, 0.01, 0.015, 0.02, 0.02, 0.02]
```

### Environment Files

An environment in `environments/` is open ground or a box. Ground is `rigid`, or `porous` with
a `flow_resistivity` in Pa s/m2.

```toml
kind = "open"

[ground]
type = "porous"
flow_resistivity = 200000.0
```

A box has two opposite corners, `lo` and `hi`. Each face is a surface, a mix whose shares add
up to 1, or `"open"`. Only an open face can be at infinity. This one is a road tunnel:

```toml
kind = "box"
lo = [-4.5, -inf, 0.0]
hi = [4.5, inf, 5.0]

[faces]
neg_x = "concrete"
pos_x = [{ surface = "concrete", share = 0.7 }, { surface = "painted_block", share = 0.3 }]
neg_y = "open"
pos_y = "open"
floor = "concrete"
ceiling = "concrete"
```

The box has to hold the listener, the tailpipes, the intake and the block. The inside of a car is the exception: it
has a `[cabin]` table with a `leak` from 0 to 1, and two panels for each face as share and mass
in kg/m2. Copy `environments/cabin.toml` for that.

### Render Files

A file in `renders/` describes a render, so that it can be repeated:

```toml
engine = "../engines/bmw_s65.toml"
exhaust = "stock"
cell_mm = 20.0
listen = "beside"
environment = "asphalt"
out = "pull.wav"

[[segments]]
type = "hold"
seconds = 0.5
rpm = 2000.0
throttle = 1.0

[[segments]]
type = "ramp"
seconds = 8.0
rpm = [2000.0, 8400.0]
throttle = [1.0, 1.0]
```

```bash
cargo run --release --example pull -- --config full_throttle_pull
```

`engine` starts at the folder of the render file, `out` at the folder you run from.
`exhaust = "straight"` swaps silencers and catalysts for plain pipe. `cell_mm` is the length of
the cells the pipes are cut into, 5 to 100, and smaller is slower and finer. `stems = true`
writes each source to a file of its own. All segments together last at most 600 s. A flag wins
over the render file, and the render file over `[listening]`, but `--seconds`, `--from` and
`--to` cannot be used with it.

## 5. What you hear, and where

The same file sounds different depending on what plays it:

- **Live**, in the app and the terminal version, the cylinders follow a quick model and the
  pipes a simple echo model. The exhaust is also solved, and takes over whenever the computer
  keeps up. Few do.
- **Rendered** with `pull`, cylinders and pipes are solved together. This is the best the
  simulator can do, and it is far slower than real time. For a turbo engine only the exhaust is
  solved this way: the intake ahead of the compressor is not built.
- **Compiled**, one speed and throttle of the rendered kind is stored and played back. See
  [Compiled Engine](#7-compiled-engine).

Some keys count in one kind only. `packing_absorption`, `q` and `resonant_mix` are not used in
a solved exhaust, where the packing depth and the shape of the chamber decide. Piston rings and
pipe walls count only where the gas is solved.

## 6. Measuring an engine

`acoustic_bench` runs an engine into its limiter for 4.8 s and prints how sharp the bangs are
and how loud each octave is. It uses the simple pipe model, so it is quick, but it says nothing
about solved sound.

| Flag | What it does |
|---|---|
| `--engine NAME` or a `.toml` path | The engine, `engines/NAME.toml` for a name |
| `--exhaust open-headers`, `straight-pipe` or `muffled` | `open-headers` if not given |
| `--listener dyno` or `street` | `dyno` listens close up; `street` listens where the engine file says, through the air |
| `--direct true` or `false` | Without or with the way through the air |
| `--gain X`, `--out FILE` | Level, 0.7 if not given, and the file written |
| `--compare FILE` | Compares the octaves with a recording, WAV or MP3 |

Mind the spelling. A name that is not an engine runs the cross-plane V8, and an unknown flag is
skipped.

### Tuning the Exhaust: the Resonance Sweep

`--sweep` changes one size from half to double and prints the note the formula gives beside the
one found in the sound. It takes `primary-length`, `primary-diameter`, `collector-taper`,
`tailpipe-length`, `tailpipe-diameter` or `crossover-position`.

```bash
cargo run --release --example acoustic_bench -- --engine big_single --sweep primary-length --sweep-steps 5
```

Often it finds no peak near the formula's note. The command above finds none in any of its five
rows. The formula looks at one pipe alone, and the pipes joined to it move the note.

`--mode` compares open headers, straight pipe and muffled by the share of their energy in the octaves from
2 kHz up:

```bash
cargo run --release --example acoustic_bench -- --engine flat_plane_v8 --mode
```

## 7. Compiled Engine

A compiled file holds the solved cycles of an engine at one speed and one throttle, so that
playing them does not mean solving them. Points are not blended, so there are no sweeps, lifts
or blips, and the app does not play these files. Only the BMW S65 at 4100 rpm and full throttle
has been compared with the solver, and the presets have not been checked against measurements
or each other.

Compile one point. The preset is `draft`, `standard`, `high` or `reference`, from
`compile.toml`, and the folder of `--out` has to exist:

```bash
cargo run --release --example compile -- --preset standard \
    --engine engines/bmw_s65.toml --rpm 4100 --throttle 1.0 --out s65.engc
```

Add `--estimate-only` to see how long it would take and how big the file would be.

Before recording, the solver runs the engine for `settle_cycles` cycles or `settle_seconds`
seconds, whichever is longer. `--settle N` and `--settle-seconds S` override them. The 2 s in
the presets is a proposal: one knock takes off 2 degrees of spark, and they come back at 1
degree a second. Nobody has shown that it is enough at high speed, and the exhaust walls need
about a minute to settle.

`--threads N` is the total number of solver threads, 1 if not given. It changes the time and
never the file. Ask for no more than the spare cores: waiting threads keep theirs busy, and
too many are slower than one. For many points, run several compiles side by side with one
thread each. On a Ryzen 3600, five at once took almost as long each as one alone (S65, draft,
4100 rpm).

Hear the file beside the same point solved, at one gain:

```bash
cargo run --release --example pull -- engines/bmw_s65.toml \
    --compiled s65.engc --env garage --out s65.wav
```

This writes `s65_direct.wav`, `s65_compiled.wav` and `s65_ab.wav`, which plays one after the
other. The solved side takes far longer.

A file is refused once the engine or the solver it was made from has changed, or when it is of
format version 1. Compile it again then. Its settings are stored in it, so editing
`compile.toml` refuses nothing, and new settings need a new compile. `tests/compiled_point.rs`
measures the two against each other.
