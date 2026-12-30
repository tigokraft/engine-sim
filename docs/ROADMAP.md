# Roadmap

What is still wanted and what is known to be missing. Nothing here has a
schedule.

## The app

Planned, not started. The order here is not the build order.

- Listener and rooms as boxes: move the listener and edit a room in 3D. Today you only pick an environment.
- Short preview after an edit: one speed, solved with the real physics.
- 3D exhaust builder with a parts list: click a pipe end, add a part, type its sizes.
- Free header layouts, with exhausts in their own files that fit any engine.
- Compiling a whole engine in the app, over speed and throttle, with progress and a time estimate. The command line compiles one point at a time.
- Quick preview for rear exhaust changes: solve again only what is behind the catalysts. It comes after whole-engine compile and needs room for it in the compiled file.

## Engines

- Honda K20A from the FD2 Civic Type R and Toyota 4A-GE 16-valve from the AE86.
- Audi RS4 V8, Audi R8 road V10, Volvo 2.4 five-cylinder.
- Variable intake runners, which the 4A-GE needs.
- Replace the invented catalogue engines, keeping what their tests check.
- Turbo calibration: check that each turbo engine stays inside its compressor map at peak torque and redline, and add a boost and housing sweep to the acoustic bench.

## Physics and sound

Paused. The app comes first.

- Find a measured loss for a packed perforated silencer with flow, before touching the packing model.
- Find why gt3_cup_997 and v12 need short bursts of far more solver work than the other engines.
- Block, pan, head and pipe material values are still constants in the code; move them into material files.
- Report the side force on each bend.
- Pipe walls lose too little sound and an area step loses too much pressure. Their tests are ignored.
- A 20 mm grid is too coarse for the top of the band. The open end check passes on 10 mm and is ignored on 20 mm.
- Fixed build tolerances for each cylinder.
- Burn duration from intake turbulence.
- Report engine orders over the gaps between them beside each render, as a measure of how clean it sounds.
- The big cam V8 idles more steadily than real ones.
- Intake valve jet noise, bend noise and bearing knock are not modelled.
- Fan, alternator and water pump make no sound of their own.
- Piston slap and turbo noise should come from the solved forces and flow, not from voices with set levels.
- Drive pipe walls with the bend forces, find their ringing modes and add muffler shell panels.
- Shape lab: send a pulse into any shape and read it back, with a 3D wave solver for wide parts.
- A GPU solver, if the CPU is too slow to compile.
- Blend between compiled operating points.

## Editor: known gaps

- Fields are labelled with their place in the file, not with readable names.
- You can change values but not add or remove a part, or change its type.
- With more than four exhaust mouths the live gas exhaust does not start, and nothing says why.
- Saving does not keep the file's permissions.
- A few extreme engines take over 10 seconds to load, and a load cannot be stopped.
- The intake solver and the engine solver have no cap on work per sample. This matters once the app compiles engines.

The old plans are in git: `git show 63160b2:docs/PHYSICS_PLAN.md`, and the same for the other files in `docs/`.
