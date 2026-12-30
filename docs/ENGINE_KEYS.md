# Keys of an engine file

Every key a file in `engines/` may hold. How the parts work together is in the
[engine file guide](ENGINE_CONFIGURATION_GUIDE.md).

- Units are those of the file, so lengths are in metres. The app's Engine tab
  shows the same sizes in millimetres, square millimetres and cubic centimetres.
- Angles are crank degrees over the 720 of a cycle: 0 is TDC between exhaust and
  intake, 360 is firing TDC.
- "Allowed" is a safety bound that stops nonsense and endless calculations. It
  does not tell you what is typical: for that, look at a shipped engine. The app
  checks these bounds. The simulator itself checks only a few of them.
- "Required" counts only when the table holding the key is there. A table that is
  not required can be left out whole.
- `[]` stands for each entry of a list, so `exhaust.silencers[].type` is the
  `type` in each `[[exhaust.silencers]]`.
- "Only in" names the `type` of the same table that reads the key.
- A pipe takes either `length` and `diameter` or `sections`, never both. The pipes
  under `intake` take no sections, and their walls are not used.

The tables below are written from `app/src/schema.rs`. After a change there, run:

```bash
WRITE_ENGINE_KEYS=1 cargo test -p engine-bench the_document_holds_the_table_of_fields
```

<!-- Generated from app/src/schema.rs. The command above writes it; do not edit. -->

## identity

| Key | Type | Unit | Allowed | Required | What it is |
|---|---|---|---|---|---|
| `identity` | table | | | yes | Name and description |
| `identity.name` | text | | | yes | Engine name |
| `identity.note` | text | | | yes | Description |

## block

| Key | Type | Unit | Allowed | Required | What it is |
|---|---|---|---|---|---|
| `block` | table | | | yes | Block and control unit |
| `block.mass` | number | kg | above 0 | yes | Engine mass |
| `block.bore_spacing` | number | m | above 0 | yes | Between bore centres |
| `block.inertia` | number | kg m2 | above 0 | yes | Rotating inertia |
| `block.redline` | number | rpm | above 0, to 60000 | yes | Limiter speed |
| `block.idle` | number | rpm | above 0 | yes | Idle speed |
| `block.load` | list of 3: number | | 0 or more | yes | Drag torque in N m: a, b, c of a + b w + c w^2, w in rad/s |
| `block.anti_lag` | true or false | | | no | Anti-lag fitted |
| `block.limiter_mode` | text | | `HardCut`, `SoftCut`, `RotatingStutter` | no | How the limiter cuts |
| `block.limiter_cut` | text | | `None`, `Fuel`, `Spark` | no | What it cuts |
| `block.rotary` | true or false | | | no | A Wankel |
| `block.float_rpm` | number | rpm | above 0 | no | Valve float speed |
| `block.governor` | table | | | no | Idle valve |
| `block.governor.actuator_lag` | number | s | 0 or more | no | Idle valve lag |
| `block.governor.authority` | number | | 0 or more | no | Idle valve travel limit |

## cylinder

| Key | Type | Unit | Allowed | Required | What it is |
|---|---|---|---|---|---|
| `cylinder` | table | | | yes | One cylinder and its valves |
| `cylinder.bore` | number | m | 0.005 to 1.2 | yes | Bore |
| `cylinder.stroke` | number | m | 0.004 to 5 | yes | Stroke |
| `cylinder.rod_length` | number | m | above 0, to 100 | yes | Connecting rod length |
| `cylinder.compression_ratio` | number | | above 1, to 100 | yes | Compression ratio |
| `cylinder.intake_open_deg` | number | deg | any | yes | Intake opens |
| `cylinder.intake_duration_deg` | number | deg | any | yes | Intake open for |
| `cylinder.intake_lift` | number | m | above 0 | yes | Intake valve lift |
| `cylinder.intake_diameter` | number | m | 0.001 to 3 | yes | Intake valve diameter |
| `cylinder.intake_valves` | whole number | | above 0, to 100 | no | Intake valves |
| `cylinder.intake_discharge_coeff` | number | | above 0, to 1 | no | Intake discharge |
| `cylinder.exhaust_open_deg` | number | deg | any | yes | Exhaust opens |
| `cylinder.exhaust_duration_deg` | number | deg | any | yes | Exhaust open for |
| `cylinder.exhaust_lift` | number | m | above 0 | yes | Exhaust valve lift |
| `cylinder.exhaust_diameter` | number | m | 0.001 to 3 | yes | Exhaust valve diameter |
| `cylinder.exhaust_valves` | whole number | | above 0, to 100 | no | Exhaust valves |
| `cylinder.exhaust_discharge_coeff` | number | | above 0, to 1 | no | Exhaust discharge |
| `cylinder.reciprocating_mass` | number | kg | above 0 | no | Reciprocating mass |
| `cylinder.float_rpm` | number | rpm | above 0 | no | Valve float speed |
| `cylinder.cam_aggressiveness` | number | | 0 or more | no | Cam ramp, 0 gentle to 1 fastest |
| `cylinder.port_ramp_fraction` | number | | 0 or more | no | Raw ramp fraction, in place of cam_aggressiveness |
| `cylinder.cam_phasing` | table | | | no | Variable cam timing |
| `cylinder.cam_phasing.intake_range_deg` | list of 2: number | deg | any | yes | Intake lobe centre after gas-exchange TDC, least and most |
| `cylinder.cam_phasing.exhaust_range_deg` | list of 2: number | deg | any | yes | Exhaust lobe centre before gas-exchange TDC, least and most |
| `cylinder.cam_phasing.slew_deg_per_s` | number | deg/s | above 0 | yes | Phaser speed |
| `cylinder.cam_phasing.rpm` | list: number | rpm | 0 or more | yes | Speeds of the maps |
| `cylinder.cam_phasing.load` | list: number | | 0 or more | yes | Loads of the maps: charge trapped, 1 for a cylinder full at ambient |
| `cylinder.cam_switch` | table | | | no | Two-profile cam switching |
| `cylinder.cam_switch.engage_rpm` | number | rpm | above 0 | yes | High lobes above |
| `cylinder.cam_switch.release_rpm` | number | rpm | above 0 | yes | Low lobes below |
| `cylinder.cam_switch.intake_high` | table | | | no | Intake high lobe |
| `cylinder.cam_switch.intake_high.open_deg` | number | deg | any | yes | Opening angle |
| `cylinder.cam_switch.intake_high.duration_deg` | number | deg | any | yes | Opening to closing |
| `cylinder.cam_switch.intake_high.lift` | number | m | above 0 | yes | Peak lift |
| `cylinder.cam_switch.exhaust_high` | table | | | no | Exhaust high lobe |
| `cylinder.cam_switch.exhaust_high.open_deg` | number | deg | any | yes | Opening angle |
| `cylinder.cam_switch.exhaust_high.duration_deg` | number | deg | any | yes | Opening to closing |
| `cylinder.cam_switch.exhaust_high.lift` | number | m | above 0 | yes | Peak lift |

## piston_rings

| Key | Type | Unit | Allowed | Required | What it is |
|---|---|---|---|---|---|
| `piston_rings` | table | | | no | Crevices and ring pack |
| `piston_rings.top_land_height` | number | m | 0 or more | yes | Crown to top ring |
| `piston_rings.land_clearance` | number | m | 0 or more | yes | Land to liner |
| `piston_rings.top_gap` | number | m | 0 or more | yes | Top ring end gap |
| `piston_rings.second_gap` | number | m | 0 or more | yes | Second ring end gap |
| `piston_rings.second_land_height` | number | m | 0 or more | yes | Between rings |
| `piston_rings.groove_volume` | number | m3 | 0 or more | yes | Groove volume |
| `piston_rings.gap_discharge_coefficient` | number | | above 0, to 1 | yes | Gap discharge |

## combustion

| Key | Type | Unit | Allowed | Required | What it is |
|---|---|---|---|---|---|
| `combustion` | table | | | yes | How the charge burns |
| `combustion.type` | text | | `Spark`, `Compression`, `TwoPlug` | yes | Kind of combustion |
| `combustion.spark_angle_deg` | number | deg | any | yes; only in `Spark` | Spark angle |
| `combustion.duration_deg` | number | deg | any | yes; only in `Spark` | Burn duration |
| `combustion.injection_angle_deg` | number | deg | any | yes; only in `Compression` | Injection starts |
| `combustion.injection_duration_deg` | number | deg | any | yes; only in `Compression` | Injection duration |
| `combustion.premixed_duration_deg` | number | deg | any | yes; only in `Compression` | Premixed burn |
| `combustion.diffusion_duration_deg` | number | deg | any | yes; only in `Compression` | Diffusion burn |
| `combustion.premixed_form_factor` | number | | 0 or more | yes; only in `Compression` | Premixed shape |
| `combustion.diffusion_form_factor` | number | | 0 or more | yes; only in `Compression` | Diffusion shape |
| `combustion.efficiency_parameter` | number | | above 0 | yes; not in `TwoPlug` | Wiebe efficiency |
| `combustion.form_factor` | number | | 0 or more | yes; only in `Spark` | Wiebe shape |
| `combustion.combustion_efficiency` | number | | above 0, to 1 | yes; not in `TwoPlug` | Fuel burnt |
| `combustion.leading_spark_angle_deg` | number | deg | any | yes; only in `TwoPlug` | Leading spark |
| `combustion.leading_duration_deg` | number | deg | any | yes; only in `TwoPlug` | Leading burn |
| `combustion.leading_efficiency_parameter` | number | | above 0 | yes; only in `TwoPlug` | Leading Wiebe efficiency |
| `combustion.leading_form_factor` | number | | 0 or more | yes; only in `TwoPlug` | Leading Wiebe shape |
| `combustion.leading_combustion_efficiency` | number | | above 0, to 1 | yes; only in `TwoPlug` | Leading fuel burnt |
| `combustion.trailing_delay_deg` | number | deg | any | yes; only in `TwoPlug` | Trailing spark delay |
| `combustion.trailing_duration_deg` | number | deg | any | yes; only in `TwoPlug` | Trailing burn |
| `combustion.trailing_efficiency_parameter` | number | | above 0 | yes; only in `TwoPlug` | Trailing Wiebe efficiency |
| `combustion.trailing_form_factor` | number | | 0 or more | yes; only in `TwoPlug` | Trailing Wiebe shape |
| `combustion.trailing_combustion_efficiency` | number | | above 0, to 1 | yes; only in `TwoPlug` | Trailing fuel burnt |
| `combustion.trailing_share` | number | | 0 to 1 | yes; only in `TwoPlug` | Trailing plug's share, 0.5 at most |
| `combustion.fuel_lhv` | number | J/kg | above 0 | no | Heating value |
| `combustion.air_fuel_ratio` | number | | above 0 | no | Air to fuel by mass |

## firing

| Key | Type | Unit | Allowed | Required | What it is |
|---|---|---|---|---|---|
| `firing` | table | | | yes | Firing order |
| `firing.sequence` | list: whole number | | above 0, to 255 | yes | Cylinders in firing order |
| `firing.banks` | list: whole number | | 0 to 3 | yes | Bank of each entry of the firing order |

## exhaust

| Key | Type | Unit | Allowed | Required | What it is |
|---|---|---|---|---|---|
| `exhaust` | table | | | yes | Exhaust system |
| `exhaust.primaries` | list: table | | | yes | Primary pipes |
| `exhaust.collector` | table | | | yes | Collector |
| `exhaust.collector.inlets` | whole number | | above 0, to 100 | yes | Pipes collected |
| `exhaust.collector.outlet_diameter` | number | m | 0.001 to 3 | yes | Outlet diameter |
| `exhaust.collector.taper_length` | number | m | 0.001 to 50 | yes | Taper length |
| `exhaust.collector.wall_thickness` | number | m | above 0, to 0.049 | no | Wall thickness |
| `exhaust.collector.wall_material` | text | | | no | Name of the wall's metal |
| `exhaust.secondary` | list: table | | | no | Pipes after each collector |
| `exhaust.crossover` | table | | | yes | Link between the banks |
| `exhaust.crossover.type` | text | | `None`, `XPipe`, `HPipe`, `Balance180` | yes | Kind of crossover |
| `exhaust.crossover.position` | number | m | 0 to 50 | yes; only in `XPipe`, `HPipe` | Position along the pipe, from the collector or the last silencer ahead |
| `exhaust.crossover.window_area` | number | m2 | above 0, to 0.1 | no; only in `XPipe` | Opening area |
| `exhaust.crossover.diameter` | number | m | 0.001 to 3 | yes; only in `HPipe` | Link diameter |
| `exhaust.crossover.after_silencers` | whole number | | 0 or more | no; only in `XPipe`, `HPipe` | Number of silencers ahead of it |
| `exhaust.silencers` | list: table | | | yes | Silencers, from the engine |
| `exhaust.silencers[].type` | text | | `Straight`, `Pipe`, `Helmholtz`, `ExpansionChamber`, `Absorptive`, `QuarterWaveStub`, `Catalyst`, `SharedMuffler` | yes | Kind of silencer |
| `exhaust.silencers[].sections` | list: table | | | yes; only in `Pipe` | Sections, from the inlet |
| `exhaust.silencers[].chamber_volume` | number | m3 | 0.000001 to 100 | yes; only in `Helmholtz` | Cavity |
| `exhaust.silencers[].neck_diameter` | number | m | 0.001 to 3 | yes; only in `Helmholtz` | Neck diameter |
| `exhaust.silencers[].neck_length` | number | m | 0.001 to 50 | yes; only in `Helmholtz` | Neck length |
| `exhaust.silencers[].q` | number | | above 0 | yes; only in `Helmholtz` | Sharpness |
| `exhaust.silencers[].resonant_mix` | number | | 0 or more | yes; only in `Helmholtz` | Share resonated |
| `exhaust.silencers[].volume` | number | m3 | 0.000001 to 100 | yes; only in `SharedMuffler` | Shell volume |
| `exhaust.silencers[].length` | number | m | 0.001 to 50 | yes; not in `Straight`, `Pipe`, `Helmholtz` | Length |
| `exhaust.silencers[].area_ratio` | number | | above 0 | yes; only in `ExpansionChamber` | Chamber to pipe area |
| `exhaust.silencers[].stages` | whole number | | 1 to 10 | yes; only in `ExpansionChamber` | Chambers in a row |
| `exhaust.silencers[].diameter` | number | m | 0.001 to 3 | yes; only in `Absorptive`, `QuarterWaveStub`, `Catalyst` | Diameter |
| `exhaust.silencers[].packing_thickness` | number | m | 0 to 0.5 | yes; only in `Absorptive` | Packing |
| `exhaust.silencers[].packing_absorption` | number | | 0 or more | yes; only in `Absorptive` | Absorption, 0 to 1 |
| `exhaust.silencers[].cells_per_square_inch` | number | | above 0 | yes; only in `Catalyst` | Cell density |
| `exhaust.silencers[].open_area_ratio` | number | | above 0, to 1 | yes; only in `Catalyst` | Open share of face |
| `exhaust.silencers[].outlets` | whole number | | 1 to 4 | yes; only in `SharedMuffler` | Ways out |
| `exhaust.silencers[].inlet` | table | | | yes; only in `SharedMuffler` | Inlet tube |
| `exhaust.silencers[].inlet.length` | number | m | 0.001 to 50 | yes | Tube length |
| `exhaust.silencers[].inlet.diameter` | number | m | 0.001 to 3 | yes | Tube diameter |
| `exhaust.silencers[].inlet.packing_thickness` | number | m | 0 to 0.5 | no | Packing round the tube |
| `exhaust.silencers[].outlet` | table | | | yes; only in `SharedMuffler` | Outlet tube |
| `exhaust.silencers[].outlet.length` | number | m | 0.001 to 50 | yes | Tube length |
| `exhaust.silencers[].outlet.diameter` | number | m | 0.001 to 3 | yes | Tube diameter |
| `exhaust.silencers[].outlet.packing_thickness` | number | m | 0 to 0.5 | no | Packing round the tube |
| `exhaust.silencers[].wall_thickness` | number | m | above 0, to 0.049 | no; not in `Straight` | Wall thickness |
| `exhaust.silencers[].wall_material` | text | | | no; not in `Straight` | Name of the wall's metal |
| `exhaust.tailpipe` | table | | | yes | Tailpipe |
| `exhaust.tailpipe_flanged` | true or false | | | no | Flanged outlet |
| `exhaust.cutout` | true or false | | | no | Cutout fitted |
| `exhaust.mode` | text | | `muffled`, `straight_pipe`, `open_headers` | no | Exhaust mode |
| `exhaust.turbine` | table | | | no | Turbine housing |
| `exhaust.turbine.housing_ar` | number | | above 0 | yes | Housing A/R in inches, as catalogues quote it |
| `exhaust.turbine.blade_count` | whole number | | above 0, to 100 | yes | Turbine blades |
| `exhaust.turbine.twin_scroll` | true or false | | | no | Two volutes |

## intake

| Key | Type | Unit | Allowed | Required | What it is |
|---|---|---|---|---|---|
| `intake` | table | | | yes | Intake system; its pipes take no sections |
| `intake.runners` | list: table | | | yes | Runners |
| `intake.plenum_volume` | number | m3 | 0 or more | yes | Plenum volume |
| `intake.throttle` | table | | | yes | Throttle |
| `intake.throttle.type` | text | | `Single`, `IndividualBodies` | yes | Kind of throttle |
| `intake.throttle.bore` | number | m | 0.001 to 3 | yes | Throttle bore |
| `intake.airbox` | table | | | no | Airbox |
| `intake.snorkel` | table | | | no | Snorkel |
| `intake.filter_box` | table | | | no | Filter box |
| `intake.tube` | table | | | no | Tube from the filter box |
| `intake.trumpet_flanged` | true or false | | | no | Flanged trumpets |

## induction

| Key | Type | Unit | Allowed | Required | What it is |
|---|---|---|---|---|---|
| `induction` | table | | | yes | Aspiration |
| `induction.type` | text | | `NaturallyAspirated`, `Turbocharged`, `RootsSupercharged`, `CentrifugalSupercharged` | yes | Kind of induction |
| `induction.belt_ratio` | number | | above 0 | yes; only in `RootsSupercharged` | Blower to crank speed |
| `induction.lobes` | whole number | | above 0, to 100 | yes; only in `RootsSupercharged` | Rotor lobes |
| `induction.gear_ratio` | number | | above 0 | yes; only in `CentrifugalSupercharged` | Impeller to crank speed |
| `induction.order` | number | | 0 or more | yes; only in `CentrifugalSupercharged` | Whine per crank turn |
| `induction.level` | number | | 0 or more | yes; not in `NaturallyAspirated` | Loudness |
| `induction.blow_off` | table | | | no; only in `Turbocharged`, `CentrifugalSupercharged` | Blow-off sound |
| `induction.blow_off.center_hz` | number | Hz | above 0 | yes | Pitch |
| `induction.blow_off.level` | number | | 0 or more | yes | Loudness |
| `induction.wastegate` | table | | | no; only in `Turbocharged` | Wastegate sound |
| `induction.wastegate.flutter_hz` | number | Hz | 0 or more | yes | Flutter rate |
| `induction.wastegate.rattle_hz` | number | Hz | 0 or more | yes | Rattle pitch |
| `induction.wastegate.level` | number | | 0 or more | yes | Loudness |
| `induction.hardware` | table | | | no; only in `Turbocharged` | Turbocharger |
| `induction.hardware.frame` | text | | `Small`, `Medium`, `Large` | yes | Frame |
| `induction.hardware.inertia` | number | kg m2 | above 0 | yes | Shaft inertia |
| `induction.hardware.mechanical_efficiency` | number | | above 0, to 1 | yes | Shaft efficiency |
| `induction.hardware.bearing` | text | | `Journal`, `BallBearing` | yes | Bearing |
| `induction.hardware.charge_pipe_volume` | number | m3 | above 0 | yes | Charge pipe volume |
| `induction.hardware.second_bank` | true or false | | | no | One turbo per bank |
| `induction.hardware.wastegate` | table | | | no | Wastegate |
| `induction.hardware.wastegate.fitment` | text | | `Internal`, `External` | yes | Fitment |
| `induction.hardware.wastegate.max_flow_area` | number | m2 | above 0 | yes | Open area |
| `induction.hardware.wastegate.spring_preload` | number | Pa | 0 or more | yes | Cracks at this boost |
| `induction.hardware.wastegate.opening_span` | number | Pa | above 0 | yes | Opens fully over |
| `induction.hardware.wastegate.boost_controller` | table | | | no | Boost controller |
| `induction.hardware.wastegate.boost_controller.target_pressure_ratio` | number | | above 0 | yes | Target pressure ratio |
| `induction.hardware.wastegate.boost_controller.gain` | number | Pa | 0 or more | yes | Gain per unit of ratio error |
| `induction.hardware.wastegate.boost_controller.authority` | number | Pa | 0 or more | yes | Largest threshold reduction |
| `induction.hardware.wastegate.boost_controller.actuator_lag` | number | s | 0 or more | yes | Actuator lag |
| `induction.hardware.blow_off` | table | | | no | Blow-off valve |
| `induction.hardware.blow_off.fitment` | text | | `Atmospheric`, `Recirculating` | yes | Fitment |
| `induction.hardware.blow_off.max_flow_area` | number | m2 | above 0 | yes | Open area |
| `induction.hardware.blow_off.spring_preload` | number | Pa | 0 or more | yes | Cracks at this drop, charge pipe to manifold |
| `induction.hardware.blow_off.opening_span` | number | Pa | above 0 | yes | Opens fully over |

## mechanical

| Key | Type | Unit | Allowed | Required | What it is |
|---|---|---|---|---|---|
| `mechanical` | table | | | no | Mechanical noise |
| `mechanical.float_rpm` | number | rpm | above 0 | no | Valve float speed |
| `mechanical.intake_valve` | table | | | no | Intake valve seating |
| `mechanical.intake_valve.timing` | text | | `per_cylinder`, `crank_order` | yes | What it repeats with |
| `mechanical.intake_valve.order` | number | | 0 or more | yes | Times per crank turn, read with crank_order only |
| `mechanical.exhaust_valve` | table | | | no | Exhaust valve seating |
| `mechanical.exhaust_valve.timing` | text | | `per_cylinder`, `crank_order` | yes | What it repeats with |
| `mechanical.exhaust_valve.order` | number | | 0 or more | yes | Times per crank turn, read with crank_order only |
| `mechanical.piston_slap` | table | | | no | Piston slap |
| `mechanical.piston_slap.timing` | text | | `per_cylinder`, `crank_order` | yes | What it repeats with |
| `mechanical.piston_slap.order` | number | | 0 or more | yes | Times per crank turn, read with crank_order only |
| `mechanical.piston_slap.level` | number | | 0 or more | yes | Loudness |
| `mechanical.injector` | table | | | no | Injectors |
| `mechanical.injector.timing` | text | | `per_cylinder`, `crank_order` | yes | What it repeats with |
| `mechanical.injector.order` | number | | 0 or more | yes | Times per crank turn, read with crank_order only |
| `mechanical.injector.level` | number | | 0 or more | yes | Loudness |
| `mechanical.timing_chain` | table | | | no | Timing chain |
| `mechanical.timing_chain.timing` | text | | `per_cylinder`, `crank_order` | yes | What it repeats with |
| `mechanical.timing_chain.order` | number | | 0 or more | yes | Times per crank turn, read with crank_order only |
| `mechanical.timing_chain.level` | number | | 0 or more | yes | Loudness |
| `mechanical.gear_whine` | table | | | no | Gear whine |
| `mechanical.gear_whine.timing` | text | | `per_cylinder`, `crank_order` | yes | What it repeats with |
| `mechanical.gear_whine.order` | number | | 0 or more | yes | Times per crank turn, read with crank_order only |
| `mechanical.gear_whine.level` | number | | 0 or more | yes | Loudness |
| `mechanical.accessory` | table | | | no | Accessory drive |
| `mechanical.accessory.timing` | text | | `per_cylinder`, `crank_order` | yes | What it repeats with |
| `mechanical.accessory.order` | number | | 0 or more | yes | Times per crank turn, read with crank_order only |
| `mechanical.accessory.level` | number | | 0 or more | yes | Loudness |

## acoustics

| Key | Type | Unit | Allowed | Required | What it is |
|---|---|---|---|---|---|
| `acoustics` | table | | | yes | Where the sound comes out |
| `acoustics.tailpipes` | list: list of 3: number | m | -20 to 20 | yes | Tailpipe ends |
| `acoustics.intake` | list of 3: number | m | -20 to 20 | yes | Place of the intake |
| `acoustics.block` | list of 3: number | m | -20 to 20 | yes | Place of the block |

## body

| Key | Type | Unit | Allowed | Required | What it is |
|---|---|---|---|---|---|
| `body` | table | | | no | Outline of the car |
| `body.length` | number | m | above 0, to 100 | no | Length |
| `body.width` | number | m | above 0 | no | Width |
| `body.height` | number | m | above 0 | no | Height |
| `body.ground_clearance` | number | m | 0 or more | no | Underside above road |
| `body.bonnet_height` | number | m | above 0 | no | Bonnet height |
| `body.boot_height` | number | m | above 0 | no | Boot lid height |
| `body.cabin_front` | number | m | any | no | Front of the cabin |
| `body.cabin_rear` | number | m | any | no | Rear of the cabin |
| `body.cabin_width` | number | m | above 0 | no | Cabin width |

## driveline

| Key | Type | Unit | Allowed | Required | What it is |
|---|---|---|---|---|---|
| `driveline` | table | | | no | Gearbox, road load and clutch |
| `driveline.gearbox` | table | | | yes | Gearbox |
| `driveline.gearbox.ratios` | list: number | | above 0 | yes | Gear ratios |
| `driveline.gearbox.final_drive` | number | | above 0 | yes | Final drive |
| `driveline.road_load` | table | | | yes | Road load |
| `driveline.road_load.vehicle_mass` | number | kg | above 0 | yes | Car mass |
| `driveline.road_load.rolling_resistance` | number | | 0 or more | yes | Rolling resistance coefficient |
| `driveline.road_load.drag_area` | number | m2 | 0 or more | yes | Drag coefficient times frontal area |
| `driveline.road_load.wheel_radius` | number | m | above 0 | yes | Wheel radius |
| `driveline.road_load.grade` | number | | any | yes | Road grade in radians |
| `driveline.clutch` | table | | | yes | Clutch |
| `driveline.clutch.torque_capacity` | number | N m | 0 or more | yes | Capacity |
| `driveline.clutch.engagement` | number | | 0 or more | yes | Pedal, 0 to 1 |

## Pipes

In `exhaust.primaries[]`, `exhaust.secondary[]`, `exhaust.tailpipe`, `intake.runners[]`, `intake.airbox`, `intake.snorkel`, `intake.filter_box`, `intake.tube`:

| Key | Type | Unit | Allowed | Required | What it is |
|---|---|---|---|---|---|
| `length` | number | m | 0.001 to 50 | no | Length of a straight tube |
| `diameter` | number | m | 0.001 to 3 | no | Diameter of a straight tube |
| `temperature` | number | K | 200 to 2000 | yes | Wall temperature |
| `sections` | list: table | | | no | Sections, from the inlet |
| `wall_thickness` | number | m | above 0, to 0.049 | no | Wall thickness |
| `wall_material` | text | | | no | Name of the wall's metal |

## Sections

In `exhaust.primaries[].sections[]`, `exhaust.secondary[].sections[]`, `exhaust.silencers[].sections[]`, `exhaust.tailpipe.sections[]`:

| Key | Type | Unit | Allowed | Required | What it is |
|---|---|---|---|---|---|
| `type` | text | | `Straight`, `Cone`, `Bend` | yes | Shape of the section |
| `length` | number | m | 0.001 to 50 | yes; not in `Bend` | Length |
| `diameter` | number | m | 0.001 to 3 | yes; not in `Cone` | Inner diameter |
| `diameter_in` | number | m | 0.001 to 3 | yes; only in `Cone` | Inlet diameter |
| `diameter_out` | number | m | 0.001 to 3 | yes; only in `Cone` | Outlet diameter |
| `radius` | number | m | above 0, to 10 | yes; only in `Bend` | Centreline radius |
| `angle_deg` | number | deg | 0 to 180 | yes; only in `Bend` | Angle turned |
| `plane_deg` | number | deg | any | no; only in `Bend` | Plane of the bend |

<!-- End of the generated part. -->

## Keys the app does not check

The app shows these but does not check or edit them. The simulator reads them all.

| Key | What it is |
|---|---|
| `listening` | Where a render hears the engine, unless a flag says otherwise. `position` is `"beside"`, `"tailpipe"`, `"chase"`, `"trackside"`, `"engine-bay"`, `"driver"` or `[x, y, z]` in metres. `environment` is a name from `environments/` or a `.toml` file. |
| `sources` | `[sources.NAME]` moves one sound source: `position` in metres, `facing` as a direction and `area` in m2, each optional. |
| `driveline.gearbox.gear` | The gear at the start: `"Neutral"` or `{ Engaged = 2 }`. Required in `[driveline.gearbox]`. |
| `cylinder.cam_phasing.intake_deg` | Intake lobe centre in degrees after gas-exchange TDC: one row for each `load`, in it one value for each `rpm`. |
| `cylinder.cam_phasing.exhaust_deg` | The same for the exhaust lobe, in degrees before gas-exchange TDC. |

## What a key left out stands for

| Key | Value |
|---|---|
| `block.limiter_mode`, `block.limiter_cut` | `RotatingStutter`, `Spark` |
| `float_rpm` | 1.06 times the redline. The one in `cylinder` wins, then `block`, then `mechanical`. |
| `block.governor` | 0.10 s of lag, authority 1 |
| `cylinder.intake_valves`, `cylinder.exhaust_valves` | 1 |
| `cylinder.intake_discharge_coeff`, `cylinder.exhaust_discharge_coeff` | 0.65, 0.60 |
| `cylinder.reciprocating_mass` | 620 times the bore cubed, in kg |
| `piston_rings` | Typical rings, scaled from the bore |
| `combustion.fuel_lhv`, `combustion.air_fuel_ratio` | 44.0e6 and 14.7, or 42.6e6 and 22 with `Compression` |
| `exhaust.crossover.window_area` | The area of the collector's outlet |
| `wall_thickness`, `wall_material` | 1.5 mm of `stainless_1.4301` |
| `body` | A saloon, or the size of a mid or rear engined sports car, by where the block is |
| `driveline` | Six speeds, 1500 kg, a 450 N m clutch, in neutral |
| `listening` | Beside the car on asphalt |
| `after_silencers`, `cam_aggressiveness`, `packing_thickness` of a muffler tube | 0 |
| True or false keys | false |
