# Sound Sources

Every acoustic signal in the simulator is modelled as a named `PropagationSource` (`name`, `position`, `facing`, `area`, `directivity`, `exterior`) registered in `PropagationModel`, replacing the earlier fixed tailpipe/intake/block fields.

The migration proceeds in two steps:

- **Step 1 (source separation):** keep the existing source positions and assign linear weights summing to `1` (`sum w_i = 1`) for signals split across multiple outer surfaces, preserving existing pressure-sum levels while decoupling the graph into named sources.
- **Step 2 (outer-surface positions & power weights):** move split surfaces to derived outer-surface positions on the engine geometry and switch split weights to `sqrt(share)` so `sum w_i^2 = 1`, preserving total **incoherent** radiated power across the radiating panels.

> **Current code note:** In the current `src/audio/dsp.rs` `tick()` path, `struck`, `structure.process(drive)` (with `drive = shaking_drive + mechanical + starter`), `turbo`, `roots`, `centrifugal`, `blow_off`, and `wastegate` are still summed into a single `block_rad` slot (`self.source_inputs[self.block_source_idx]`) before `self.propagation.step_sources(...)`. The table below documents each individual signal and its named `PropagationSource` alongside what is computed today in `src/audio/dsp.rs`, `src/audio/wall_noise.rs`, `src/audio/impacts.rs`, and `src/audio/structure.rs`.

## Source Inventory

Every position offset, panel dimension, and split share not directly given by engine geometry is marked `[est]`.

| Sound | Source name(s) | Where made | How it reaches the air | Computed today | Position & derivation | Missing / notes |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| Exhaust blowdown pulses | `tailpipe_0..T` | Exhaust valve opening / cylinder blowdown | Travels through exhaust primaries, collector, muffler/pipe to each tailpipe exit | Coupled gas solver (`self.engine_path.step`), exhaust-only gas solver (`self.gas.step`), or 0D waveguide (`self.step_waveguide`), scaled by `exhaust_level` and grouped into `tailpipe_count` slots (`bank_idx % num_paths`) | Tailpipe mouth coordinates from exhaust layout / vehicle exit `[est]` | Exact flange/muffler-shell leakage not separate from `wall_0..W` |
| Exhaust port jet noise | `tailpipe_0..T` | High-velocity turbulent gas shear across the opening exhaust valve / port | Injected into `ExhaustNetwork` primaries and propagates out through the exhaust system to the tailpipe exits | Carried inside the exhaust network / gas solver path into `tailpipe_pressures` | Radiates at `tailpipe_0..T` mouth coordinates `[est]` | No separate port-exterior direct radiation path |
| Backfire & anti-lag pops | `tailpipe_0..T` | Unburned fuel igniting in the exhaust tract | Injected into `ExhaustNetwork` port, collector, or tailpipe nodes; propagates to tailpipe exits | Mixed via `live.mix(&mut self.tailpipe_pressures, exhaust_level, &self.pops)` on the waveguide/live path (and naturally included as pressure waves when the coupled gas solver is active) | Radiates at `tailpipe_0..T` mouth coordinates `[est]` | Dedicated physical combustion-in-pipe model not separate from pop injection |
| Intake runner, plenum & trumpet resonance | `intake_0..M` | Intake valve opening/closing pressure waves and air column resonance | Propagates backward through intake runners, plenum, and mouth or individual throttle body (ITB) trumpets | Coupled gas solver (`self.engine_path` when `mouths().0 > 0`), intake-only gas solver (`self.gas_intake`), or linear waveguide (`self.intake_network`), scaled by `intake_gain / REFERENCE_INTAKE_PRESSURE` | Single intake mouth or per-cylinder ITB trumpet coordinates derived from `bore_spacing` and `bank` `[est]` | Airbox casing wall radiation not modelled separately |
| Exhaust pipe wall transmission | `wall_0..W` | Pressure fluctuations inside exhaust pipe walls (IEC 60534-8-3:2011) | Transmitted through metal pipe wall and radiated from outer pipe surface as finite line-source groups | Active when `self.engine_path` or `self.gas` is present: `WallFilter` (first difference + 8 least-squares first-order shelves fitting residual TL, mass-law scaled by `(7800 / rho_s)^2` with steel `dTL` kept `[est]`); `WallVoice` scales group pressure to 1 m using `p_wall^2 / (rho c) * pi D_o L` | Distributed along exhaust pipe segments via `wall_noise::places` `[est]` | Smooth mean TL spectrum only: no single shell modes, flanges, hangers, dents, double-skinned air gaps, or hot metal stiffness |
| Valve seatings, high-band head gas pressure, low-band gas pressure & knock | `head_cover_0..B-1`, `block_left`, `block_right`, `sump` | Cam-ramped valve closing impacts on seats (`J = m v (1 + e)`, half-sine contact `pi sqrt(m / k)`, `CLOSING_RAMP = 0.025e-3` m/cam deg `[est]`); cylinder combustion gas pressure; knock chamber pressure (`KnockVoice * KNOCK_PRESSURE_AMPLITUDE` added to knocking cylinder) | Valve seatings and high-band gas pressure excite cylinder-head plate modes `(m, n)` (`cos(m pi x / L) cos(n pi y / W)`) via `CastingRadiator` (SEA balance for seatings; structure attenuation curve for gas); low-band gas pressure radiates via `LowBand`; divided by `PASCALS_PER_UNIT` and scaled by `structure_level / STRUCTURE_LEVEL` | Computed as `struck` in `tick()` (`casting.process(&head_forces, &head_pressures) + low_band.process(...)`); currently summed into `block_rad` pending split | Split across cylinder head covers (one per bank `0..B-1`), left/right block sides, and sump `[est]`; shares listed below | Each bank is its own casting with its own modes, but mode shape at listener is a seeded sign rather than solved spatially |
| Reciprocating inertia shake, piston slap & crankcase rumble | `sump`, `block_left`, `block_right`, `front_cover` | Primary/secondary reciprocating inertia (`shaking_drive`), piston skirt-to-bore impact (`MechanicalVoice.piston_slap`, dual modal bank 480 Hz Q=1.6 w=0.7 & 950 Hz Q=2.0 w=0.3, `LevelLaw::PeakPressure`, cold rise `COLD_PISTON_SLAP_RISE`), and friction-scaled crankcase rumble (dual cascaded `OnePole` at `MECHANICAL_RUMBLE_HZ` * `MECHANICAL_RUMBLE_MAKEUP`) | Summed into `drive` and filtered through `StructuralPath` (6 parallel bandpass modes: 3 global bending anchored at `block_resonance_hz`, 1 oil pan drumming, 2 bore wall ovalling in 2–8 kHz, plus unity residual plateau), scaled by `structure_level * block_gain` | Computed in `MechanicalVoice::process` (`clicks * click_gain * 0.35 + rumble * 0.65`) and `self.structure.process(drive)`; currently bundled with all `MechanicalVoice` sources and `starter` into `drive` -> `block_rad` | Split across sump, left/right block sides, and front cover `[est]`; shares listed below | In current `tick()`, `injector`, `timing_chain`, `gear_whine`, `accessory`, and `starter` still pass through `StructuralPath` rather than bypassing it directly to their own positions |
| Injector tick | `injector` | Fuel injector solenoid/pintle actuation | High-frequency click radiated from intake manifold / fuel rail area | `MechanicalVoice.injector`: single `ImpulsiveSource` modal bank (4,200 Hz, Q=3.5), `LevelLaw::Constant`, cold rise `COLD_INJECTOR_RISE` | Upper engine / fuel rail position `[est]` | Single engine-wide voice today; per-cylinder phased voices are not yet modelled |
| Timing chain | `timing_chain` | Chain link / guide / sprocket impacts | Metallic rattle radiated through front timing cover | `MechanicalVoice.timing_chain`: single `ImpulsiveSource` modal bank (1,600 Hz, Q=2.2), `LevelLaw::FrictionMep` | Front timing cover `[est]` | Belt-driven vs chain-driven spectral differences not yet separated |
| Gear whine | `gear_whine` | Straight/helical timing or drive gear tooth meshing | Narrowband harmonic whine radiated from front/side gear housing | `MechanicalVoice.gear_whine`: dual `ImpulsiveSource` modal bank (2,200 Hz Q=10.0 w=0.8, 4,400 Hz Q=12.0 w=0.2), `LevelLaw::Speed { reference_rpm: 3_000.0 }` | Front/side gear housing `[est]` | Pitch not yet derived from actual tooth counts; fixed modal centres |
| Accessory noise | `accessory` | Front-end belt-driven accessories | Broadband/tonal mechanical hash radiated from engine front | `MechanicalVoice.accessory`: single `ImpulsiveSource` modal bank (1,100 Hz, Q=2.8), `LevelLaw::Speed { reference_rpm: 1_000.0 }` | Front accessory drive region `[est]` | Lumps alternator, water/oil pumps, and pulleys together |
| Starter motor | `starter` | Pinion-to-ring-gear straight-cut tooth mesh and commutator brush arcs | Mesh whine (3 harmonics: `1.0`, `0.55`, `0.25` of crank-locked `mesh_hz`) + brush hash (bandpass noise at `2,200 Hz`, Q=1.2, level `0.45`), gated over `0.012 s` with floor `1e-4` | `StarterVoice::process` scaled by `starter_level`; currently enters `drive` -> `StructuralPath` -> `block_rad` | Bellhousing / lower block flank at starter mount `[est]` | Stops cleanly when `mesh_hz <= 1.0` Hz (pinion disengaged) |
| Turbocharger whistle & surge chuff | `turbo` | Compressor blade-pass tone (`shaft_hz * blade_count`) and compressor stall/reversal chuffing | Whistle (fundamental + `0.28` 2nd + `0.06` 0.25x sub, anti-aliased at `0.22 * sample_rate`, level `load^2` with `REFERENCE_COMPRESSOR_POWER = 12_000 W`) + surge chuff (bandpass noise at `900 + 1_400 * load` Hz, Q=0.8, cubed raised-cosine bursts at measured onset period clamped to `1/40..1/3 s`, whistle warbled ±18% and ducked `1 - 0.55 * surge`), normalised by `TURBO_UNITY_RMS = 2.475` | `TurboVoice::process` when `config.turbo` is `Some`; currently added directly to `block_rad` | Turbocharger compressor housing position `[est]` | No separate turbine-side radiation or twin-turbo left/right split |
| Roots supercharger whine | `roots` | Positive-displacement rotor lobes passing discharge port | Crank-order whine (`crank_hz * voicing.order()`, fundamental + `0.35` 2nd + `0.12` 3rd, anti-aliased at `0.15 * sample_rate`), level proportional to `intake_mass_flow / REFERENCE_INTAKE_FLOW`, normalised by `ROOTS_UNITY_RMS = 1.326` | `RootsVoice::process` when `config.roots` is `Some`; currently added directly to `block_rad` | Top/intake valley blower housing `[est]` | Absolute level awaits solver-produced boost calibration |
| Centrifugal supercharger whistle | `centrifugal` | Belt-driven high-step-up impeller blade pass | Crank-order whistle (`crank_hz * voicing.crank_order()`, fundamental + `0.22` 2nd + `0.05` 0.5x sub, anti-aliased at `0.22 * sample_rate`), level proportional to `intake_mass_flow / REFERENCE_INTAKE_FLOW`, normalised by `CENTRIFUGAL_UNITY_RMS = 1.380` | `CentrifugalVoice::process` when `config.centrifugal` is `Some`; currently added directly to `block_rad` | Front-side compressor volute `[est]` | Absolute level awaits solver-produced boost calibration |
| Blow-off valve vent hiss | `blow_off` | Charge-pipe pressure venting to atmosphere | Bandpass noise at `voicing.center_hz` (Q=1.2), level `vented_mass_flow / 0.05 kg/s` (silenced below `1e-4`), normalised by `BLOW_OFF_UNITY_RMS = 2.8` | `BlowOffVoice::process` when `config.blow_off` is `Some`; currently added directly to `block_rad` | Charge pipe / BOV vent outlet `[est]` | Envelope follows physics decompression directly rather than a synthetic decay |
| Wastegate flutter rattle | `wastegate` | Wastegate valve disk hunting against exhaust pressure pulsations | Bandpass noise at `voicing.rattle_hz` (Q=2.5), cubed raised-cosine bursts at `voicing.flutter_hz`, level `activity^2` where `activity = |d(open_fraction)/dt| / (1 / 0.04 s)`, normalised by `WASTEGATE_UNITY_RMS = 3.2` | `WastegateVoice::process` when `config.wastegate` is `Some`; currently added directly to `block_rad` | Wastegate actuator / exhaust bypass position `[est]` | Silent when held open at constant position (`d(open_fraction)/dt = 0`) |
| Room reflections, diffuse tail & porous ground bounce | `surroundings` (stem) | Acoustic environment interacting with all active direct sources | Early reflections, diffuse reverb tail, and porous ground bounce applied inside `PropagationModel` | Active whenever the selected environment is not rigid open air | Listener/environment-dependent (not a single point source on the engine) | Exported separately as `surroundings.wav` in `--stems DIR` when applicable |

## Outer-Surface Block Split

Rather than radiating all structural and casting energy from a single point, the block radiation is divided into two groups with distinct physical paths and panel shares. Every share below is an engineering estimate `[est]`:

### `struck` (`casting + low_band + knock`)

| Surface | Share | Note |
| :--- | :--- | :--- |
| `head_cover_0..B-1` | `0.50` total (`0.50 / B` per bank) `[est]` | Divided evenly across `B` cylinder banks |
| `block_left` | `0.125` `[est]` | Left crankcase / cylinder wall side |
| `block_right` | `0.125` `[est]` | Right crankcase / cylinder wall side |
| `sump` | `0.25` `[est]` | Oil pan bottom panel |

Total share: `0.50 + 0.125 + 0.125 + 0.25 = 1.00`.

### `core_structure` (`shaking_drive + piston_slap + rumble` through `StructuralPath`)

| Surface | Share | Note |
| :--- | :--- | :--- |
| `sump` | `0.35` `[est]` | Thin stamped pan is the largest radiating surface |
| `block_left` | `0.25` `[est]` | Left crankcase skirt / side wall |
| `block_right` | `0.25` `[est]` | Right crankcase skirt / side wall |
| `front_cover` | `0.15` `[est]` | Front engine cover / nose plate |

Total share: `0.35 + 0.25 + 0.25 + 0.15 = 1.00`.

### Physical basis

Valve seatings act directly on the cylinder heads, so `struck` puts half its energy across `head_cover_0..B-1` and sends the remainder through the block sides and sump. By contrast, reciprocating inertia, piston slap, and crankcase rumble travel through the piston, connecting rod, and crankshaft into the crankcase walls, oil pan, and front cover, so `core_structure` concentrates on `sump`, `block_left`, `block_right`, and `front_cover`.

### Coherence note

In Step 2, each split panel receives weight `sqrt(share)` so that `sum w_i^2 = 1.0`. This preserves total **incoherent** radiated power across the outer surfaces (matching an ensemble of uncorrelated radiating panels). However, because the panels currently share the same time-domain waveform, at low frequencies where the surfaces are much closer than an acoustic wavelength (`kd << 1`), their contributions add coherently in pressure at the listener and can raise the low-end level. Measured before/after level shifts at the `beside`, `tailpipe`, and `engine-bay` listener positions are reported in the PR.

## Future Work: Missing Sounds

| Missing sound | Physics signal needed | Radiation path | Position data needed |
| :--- | :--- | :--- | :--- |
| Water pump | Impeller speed (crank ratio), coolant flow rate, cavitation margin | Pump housing casing radiation + broadband fluid shear/cavitation noise | Front block / water pump snout coordinate |
| Oil pump | Pump speed, discharge pressure, relief-valve state | Gear/gerotor whine + cavitation hiss radiated from sump/front cover | Sump pickup / front cover pump housing coordinate |
| Fuel pump | Pump speed or solenoid pulse rate, rail pressure | High-frequency buzz/whine (in-tank) or pulse tick (HPFP cam-driven) | Tank location (LP) or cylinder head / cam lobe mount (HPFP) |
| Cooling fan | Fan RPM, blade count, blade tip speed, clutch/shroud load | Blade-pass tonal harmonics + turbulent wake broadband noise with intake/radiator directivity | Radiator shroud exit coordinate and facing |
| Alternator | Shaft speed (belt ratio), electrical load current, pole count | Slot/pole electromagnetic whine + bearing hash radiated from housing | Front accessory bracket coordinate |
| Gearbox | Input/output shaft speeds, active gear ratio, tooth counts, torque load | Tooth-mesh whine harmonics + rattle/clunk impulses through gearbox casing | Transmission housing position behind bellhousing |
| Main / rod bearings | Bearing load impulses, oil film thickness, clearance, RPM | Low-to-mid-band knock/rumble injected into lower crankcase structure | Crankshaft journal / lower block centreline |
| Intake valve jets | Intake valve open area, pressure ratio, mass flow rate | High-frequency turbulent jet noise injected into `IntakeNetwork` runners and radiated from `intake_0..M` | Intake port coordinates feeding existing `intake_0..M` mouths |
| Per-cylinder injectors | Per-cylinder injection timing pulse, duration, rail pressure | Individual phased solenoid/pintle ticks (replacing single `MechanicalVoice.injector`) | Per-cylinder fuel-rail / intake-port positions derived from `bore_spacing` and `bank` |

## Stem Capture (`--stems DIR`)

Passing `--stems DIR` renders each named `PropagationSource` to its own WAV file in `DIR`, captured **before** the master DC blocker, output gain, and soft clipper. Because capture precedes those nonlinear/post stages, the rendered stems sum cleanly back to the pre-nonlinear mix. When the selected environment is not rigid open air, environment reflections, diffuse tail, and porous ground bounce are captured in `surroundings.wav` inside the same directory.
