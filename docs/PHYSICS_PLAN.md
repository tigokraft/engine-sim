# Physics plan

This is the current plan. Where an older plan in `docs/` disagrees, this one wins. Commit and code
rules stay in [AGENTS.md](../AGENTS.md).

A stage is done when every commit in its Commits list exists and every bullet in its Tests list is a
real test that runs. "(asked)" marks a requirement the project owner asked for.

## 1. Aim and rules

Aim: an engine simulator where the sound and the power come out of correct physics, for real engines
built from their real specs.

- Correct maths comes first. Sound, power and calculations must be right (asked).
- Sound comes from shape, material and gas, everywhere. A part still made with a filter or a
  synthetic voice is a gap to be replaced (asked).
- Every part that makes sound in an engine gets simulated (asked).
- Nothing is tuned to match a recording. A miss means the physics or an estimate is wrong. No fudge
  factors, added noise, distortion or pitch wobble.
- Tests take their expected values from exact answers, papers or published figures. State the source
  and tolerance before seeing the result. Never take it from the code's own output. Old tests may be
  fixed or replaced on the same terms.
- Materials and engines are data files. Every engine value is marked published (with source) or
  estimated.
- Anything may be replaced if the result is better. The main branch never gets worse.

## 2. Where it stands

Status is for the integration branch `work/integrate`, which is ahead of main.

| State | Item | Detail |
|---|---|---|
| Solved | Exhaust gas and hardware | 1D compressible; catalysts, mufflers, X-pipe; offline only |
| Solved | Intake gas | 1D with airbox; heard, but does not yet feed the cylinder model |
| Solved | Open ends, gas noise | Radiating load (cold gas); tailpipe jet, exhaust valve jet |
| Solved | Block and valves | Published attenuation curve, casting modes, seating impacts |
| Solved | Car body and listener | Body diffraction, ground, room; off for engine tests |
| Simplified | Cylinders and power | One cylinder solved and replayed; lumped plena, no wave tuning |
| Simplified | Live playback | The old linear waveguide is what is heard live |
| Simplified | Pipes and wide parts | All straight, 1D; S65 primaries are eight equal 0.50 m (estimate) |
| Simplified | Burnt gas, turbo | Residual assumed; synthetic whine, blow-off, wastegate |
| Simplified | Materials | Constants in the code |
| On `work/plenum` | Chambers, intake | Midpoint stability fix; S65 filter box and tube; mouth loss |
| On `work/hot-mouth` | Open pipe end | Hot gas load |
| On `work/engine-tests` | Exhaust heat | Cooling through port and primary |
| On `work/gas-engine` | Coupled solve | Wall heat and burn functions shared |
| On `work/intake-burnt` | Residual gas | Carried through runner and plenum; parked, see stage D |

Missing or not verified: intake valve jet noise, bend noise, piston slap from physics (today a typed
level), bearing knock, timing chain, gears, pumps, alternator, fan, injectors, pipe and muffler wall
radiation, ring blow-by, variable cam timing, burn speed from intake turbulence.

## 3. Stages

Do them in this order.

### Stage A. Finish the current fixes

Goal: the known solver faults are merged and every figure they touched is measured again. Intake and
exhaust sound measured before the chamber fix is not evidence.

Commits: `merge the midpoint chamber step`; `merge the hot gas pipe end`;
`merge the port and primary heat loss`; `merge the s65 filter box and tube`;
`record the s65 levels after the merges`.

Tests:
- A pulse in a chamber of 0.05, 1.5 and 15 L decays.
- Chamber resonator frequency and transmission loss match theory.
- The scalar reference for junctions uses the same midpoint step and agrees.
- Hot mouth resistance follows m = 10^(0.0008 dT) (Mahan, Cline and Jones 1984), and the radiated
  power equals what the resistance takes.
- The cylinder and exhaust energy balance closes; exhaust temperature keeps a gradient down its
  length.
- Re-measured and written down: S65 intake and exhaust levels per octave, order figures, and exhaust
  level at 850, 4500 and 7000 rpm.

### Stage B. Coupled engine solve

Goal: every cylinder has its own gas state, with both valves on the solved intake and exhaust, on
one crank clock. It runs offline; the simple block model stays for control and live use. Do not tune
the simple model further for power.

Each outer step takes the smaller stable step of the two pipe networks. Cylinders are predicted at
mid step, both networks advance, and each cylinder then takes exactly the mass, energy and burnt
mass its valves passed.

This also carries the intake's compression sound (asked): the pressure left in the cylinder
hitting the runner as the intake valve opens, the charge pushed back out while the piston rises
before the valve shuts, and the wave sent up the trumpet as it closes. Each cylinder makes its own.

Commits: S1 `step one cylinder from given valve flows`; S2
`couple the cylinders to both gas networks`; S3 `report torque and filling from the coupled solve`;
S4 `take the sound path from the coupled solve`; S4 `remove the one-way gas path`.

Tests:
- S1: closed cylinder compression and expansion match the exact answer; a filling and an emptying
  vessel match theory; the step is second order in time.
- S2: mass and energy over the whole engine are conserved to rounding.
- S2: pumping work is counted once.
- S3: S65 torque curve, peak power and filling compared with published figures (400 Nm, 309 kW),
  with no fitting. The result is written down whatever it is.
- S4: each cylinder's own flows reach the pipes; no replayed copy remains.
- S4: with open trumpets, the pulse at valve opening, the push-back before closing and the closing
  wave are each present at the mouth at the right crank angle, and push-back grows with later
  closing.

Why: S65 full-load filling is a flat 84 to 85 percent from 1500 to 5000 rpm. The published figures
need about 94 percent (estimate). Last measured: 330 Nm, 250 kW.

### Stage C. Pipes in sections, materials as files

Goal: every pipe is an ordered list of sections, and every material is a file.

- Sections: straight, bend, cone, flex, step. Length or bend radius and angle, diameters in and out,
  bend plane, wall thickness, material, wrap or coating or heat shield, roughness, source note
  (asked).
- Each bend is defined on its own, and each cylinder may name its own primary (asked).
- Headers and their material change the sound (asked).
- Junctions are defined the same way: type (4-1, 4-2-1, 180 degree), merge angle, volume, spike.
- Bends give pressure loss (also in reverse flow), a slightly shorter acoustic length, and a side
  force p A + rho u^2 A (asked).
- Material files (`materials/*.toml`): density, Young's modulus, Poisson ratio, loss factor,
  conductivity, specific heat, emissivity, roughness, maximum temperature; temperature-dependent
  values as points; a source for each (asked).
- No material enum, name match or fallback. A missing name or field is an error naming the file and
  field. Engine files may define or override a material.
- Wraps, coatings, gaskets and packing wool are materials, as extra wall layers.
- Old one-line primaries are replaced, not kept beside the new form.
- Sound lost at the pipe wall (boundary layer) and the right pressure loss at a sudden step
  (Borda-Carnot, 0.566 of the dynamic head at 1:4).

Commits: `load materials from data files`; `add the shipped material files`;
`move the block and pan materials into files` (`src/audio/structure.rs`);
`move the head and steel values into files` (`src/audio/impacts.rs`);
`move the pipe wall values into files` (`src/physics/thermal.rs`);
`describe pipes as a list of sections`; `solve the wall heat path from the material`;
`add bend pressure loss`; `report the side force on each bend`; `define each cylinder's primary`;
`define junction types`; `rewrite the shipped exhausts in sections`;
`lose sound at the pipe wall`; `take the published loss at an area step`.

Tests:
- A made-up material from a test file reaches the solver.
- Every shipped material file parses and is within physical limits.
- No material property literal is left in the solver code.
- Many straight sections equal one straight pipe.
- A bend of zero angle equals a straight pipe.
- Bend loss matches published tables; side force matches the momentum balance.
- Changing material changes gas temperature as the heat balance says.
- Every section kind and junction type is handled.
- The ignored wall-loss and area-step benchmarks run and pass.

### Stage D. Imperfection

Goal: the engine is rough for physical reasons. The old sound was far too clean (asked), most of all
on the big cam V8 (asked).

- Residual gas changes the next burn, up to partial burns and misfires. First find why large-overlap
  engines trap so much, then fit the dilution law to published data at 15 to 30 percent residual,
  then check idle. Do not retune the idle governor to hide it.
- Fixed build tolerances per cylinder, from published tolerances: compression, port flow, valve
  timing, injector flow.
- Burn differs cycle to cycle and cylinder to cylinder, from intake turbulence.
- Measure of "clean": engine orders above the gaps between them. A real M3 at 7000 rpm: firing 13,
  half 11, whole 9 dB. Report it beside every new clip.

Commits: `burn diluted charge by the published law`; `carry burnt gas into the next cycle`;
`give each cylinder its build tolerances`; `drive burn duration from intake turbulence`;
`scatter each cylinder's burn from its own state`; `report orders over gaps beside each render`.

Tests:
- Burnt gas is conserved through runner and plenum.
- Burn speed against residual matches the published data.
- Residual rises with overlap and vacuum, and falls with load.
- Tolerances are fixed for an engine and stay within the published ranges.
- With tolerances and scatter at zero, identical cylinders give identical cycles.
- Big cam idle spread from cycle to cycle is compared with a real one, not fitted.

### Stage E. Missing noise sources

Goal: every source in the ledger comes from physics. The loudest goes first. The levels of the
missing ones are not measured, so estimate each before ordering them. The list below is not yet
ranked.

- Intake valve and throttle jet noise. Above 1 kHz the solved intake is far quieter.
- Bend noise from flow separation.
- Piston slap, bearing knock, timing chain.
- Knock level: knock is only 1.20x the valvetrain through the block (test limit 1.2). Check against
  published knock vibration, then test in its own band.
- Gears, pumps, alternator, fan, injectors and fuel pump.
- Turbo whine, blow-off and wastegate from solved flow.

Commits: `estimate the level of each missing source`; `add intake jet noise`; `add bend flow noise`;
`drive piston slap from the side force`; `set the knock drive from published data`;
`add bearing knock`; `add timing chain noise`; `add accessory and gear noise`;
`make turbo noise from the solved flow`.

Tests:
- Jet noise follows the published power law and Strouhal pitch.
- Each new source has an analytic or published level test.
- No source level is a typed constant.
- Knock is tested in the band around the first bore mode.

### Stage F. Ringing metal

Goal: pipe and muffler walls ring from their shape and material (asked). They are driven by gas
pressure and bend forces. There is no "material tone" filter.

Commits: `find wall modes of a pipe section`; `drive the walls with gas pressure`;
`drive the walls with bend forces`; `radiate sound from the pipe walls`; `add muffler shell panels`.

Tests:
- Wall modes of a tube and a plate match the textbook frequencies.
- Loss factor and density from the file change decay and level as theory says.
- A wall with no pressure and no force is silent.
- Radiated power never exceeds the power put in.

### Stage G. Shape lab

Goal: send a pressure wave into any shape and read the wave and sound that come out (asked). Parts
pass pressure and flow both ways at their joins (asked).

This applies to every part, not only the intake (asked): combustion chamber (knock is its own
ringing), ports, trumpets, airbox, headers, collectors, catalysts, mufflers, tailpipes, engine bay,
cabin and room. Metal parts use bending modes from their shape instead (stage F).

- Long narrow pipes stay in 1D, which keeps steep fronts and flow. Wide or odd shapes use 3D waves:
  airbox with trumpets, collectors, mufflers, then cabin.
- CPU version first. Strong pulses near the valve stay in 1D.

Commits: `send a pulse into a 1d shape and read points`; `add a 3d wave solver on a voxel grid`;
`test the 3d solver on exact shapes`; `solve the s65 airbox in 3d`;
`correct the 1d parts from the 3d response`; `show the shape lab in the bench`.

Tests:
- Closed box modes, Helmholtz resonator, open pipe (Levine-Schwinger), expansion chamber and 90
  degree bend match their exact or published answers.
- 1D and 3D agree below the first cross mode.

### Stage H. Engines from real specs

Goal: each engine is built from published specs and checked against its torque and power curve and
its recording (asked). The old presets are disposable (asked).

- BMW S65 (exists), Honda K20A from the FD2 Civic Type R (asked), Toyota 4A-GE 16-valve from the
  AE86 (asked), Audi RS4 V8, Audi R8 V10 (it fires unevenly), Volvo 2.4 five-cylinder, and a big cam
  V8.
- The K20A needs cam switching and phasing. The 4A-GE needs runner switching.
- Weak data: K20A cam figures, no 4A-GE curve, no stock exhaust sizes for either.
- Before removing a preset, move the tests that use it and keep what they check.

Commits: `add variable cam timing and switching`; `add variable intake runners`; one
`add the <engine> from published specs` per new engine; `move tests off the invented presets`;
`remove the invented presets`.

Tests:
- Each file states a source or "estimated" for every value.
- Displacement, compression, firing order and redline match the published ones.
- Torque and power curves are compared with published figures and written down.

### Stage I. Compiled engines, live playback, exhaust editor

Goal: the app plays a compiled engine solved offline (asked). The file holds raw physical data by
crank angle, per cylinder and cycle, never audio (asked). The app makes the sound from it live, and
the gauges read the same data.

- Named resolution presets (draft, standard, high, reference) and custom (asked): pipe cell 20, 10,
  5, 2.5 mm, speed step, throttle steps, cycles, threads.
- About 10 minutes of compile per engine is fine; playback must be light (asked).
- Own file format, versioned, with a hash of engine file and solver version. It stores the material
  values and settings it used.
- A GPU solver comes later if the CPU is too slow (asked). It works in 32-bit floats and is checked
  against the 64-bit CPU solve.
- Playback target: a 6-core desktop processor.
- The bench gets an exhaust editor over the pipe sections of stage C.

Commits: `define the compiled engine file`; `compile one s65 operating point`;
`play a compiled point in the bench`; `compile a grid of speed and load`;
`blend between operating points`; `add resolution presets`; `add the exhaust editor`;
`run the pipe solver on the gpu`.

Tests:
- A file written and read back is identical; a stale file is refused.
- The same pull compiled and fully solved agrees per octave and per order.
- Each preset's error against reference is measured and shown.
- Presets change accuracy, not loudness or tone.
- Playback runs faster than real time on the target processor.
- The GPU result matches the CPU result within a stated tolerance.

## 4. Open questions and known gaps

- Open: how are transients compiled (lift-off, blips, limiter, gear changes)? Own runs or a light
  live correction. Not decided.
- Open: compile time. Offline solving is about 10 s per second of sound per thread on the 20 mm
  grid. Earlier estimates took that as the 10 mm cost, so they are about 4x too low.
- Grid: 20 mm is right to about 800 Hz, 10 mm to 1.6 kHz, 5 mm to 3.2 kHz. All clips used 20 mm.
- Straight pipe, four tests ignored: 20 mm open end, wall boundary layer, two on the area step (it
  loses the whole dynamic head; at 1:4 the right loss is 0.566 of it).
- End correction with flow is not modelled (at most about 13 mm on a 35 mm pipe).
- Live solved exhaust runs at 0.15x real time (S65, 7000 rpm, 4 threads).
- Light-load exhaust is up to 400 K too hot.
- S65 block at 7000 rpm is about 11 dB over the generic casing guide at 500 Hz to 1 kHz. The guide's
  octave figures need re-deriving first.
- Combustion alone at 3000 rpm is 28 dB over prediction at 8 kHz. May be knock.
- S65 exhaust was quieter at 7000 rpm than at idle. A volume-flow fix is merged; not re-measured.
- Held overrun on the plain V8 at 5000 to 6000 rpm is louder than full throttle.
- S65 noise between the tones was 7 to 11 dB short of a real one at 2 to 4 kHz. Not re-measured.
- Above about 8 kHz in hot gas (44 mm pipe), waves cross the pipe and 1D ends.
- S65 intake volumes, tube and duct sizes are estimates from geometry.
