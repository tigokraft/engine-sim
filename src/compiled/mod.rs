//! The compiled engine: what an offline solve leaves behind for a player, so
//! that playing an engine does not mean solving it.
//!
//! [`format`] is the file: its layout, and every reason to refuse one.
//! [`key`] is what makes a file stale.
//! [`settings`] is how finely an engine is solved for one.
//! [`record`] solves an engine and makes a file's points.
//!
//! # Channel names
//!
//! The recorder names its channels as below, everything in SI. The format does
//! not enforce them: a reader keeps a channel it does not know.
//!
//! | name | type | rate |
//! |---|---|---|
//! | `exhaust{i}.volume_flow`, `intake{i}.volume_flow` | f32 | angle |
//! | `exhaust{i}.` and `intake{i}.` `density`, `sound_speed`, `excess` | f32 | fixed64 |
//! | `cylinder{i}.pressure` | i16 | angle |
//! | `wall{j}.pressure`, the weighted sum of the wall's taps | f32 | angle |
//! | `wall{j}.sound_speed`, `wall{j}.density` | f32 | fixed64 |
//! | `rpm`, `throttle`, `intake_chamber_pressure` | f32 | cycle |
//! | `cylinder{i}.` `work`, `air`, `fuel`, `residual`, `peak_pressure`, `spark` | f32 | cycle |
//!
//! `wall{j}.pressure` is f32 because i16 did not hold the error limit of each
//! wall's sound on its own. Mass flow is not stored: the player takes lip
//! density times volume flow, which in the tailpipe was measured to differ by
//! at most -88 dB in any octave.
//! `cylinder{i}.pressure` is above ambient. `intake_chamber_pressure` is
//! absolute, and left out by an engine whose intake has no chamber; it is not a
//! load axis; use `throttle`.
//!
//! # Angle
//!
//! Angles are in engine cycles (720 degrees of crank) of the solver's master
//! crank, as `EnginePath::crank_phase` gives them. A cycle of a point starts at
//! a whole angle: the gas-exchange top dead centre of a cylinder with no firing
//! offset, which fires half a cycle later. A cylinder's firing offset puts its
//! own events that much later. Sample `i` of a cycle of `n` is at `i / n` of a
//! cycle, and value `k` of a `fixed64` channel at `k / 64`.
//!
//! A sample holds what the path handed over at it: mouth flows and cylinder
//! pressures of that angle, and the gas at the lips and behind the walls as the
//! solver, a little ahead, then had it. A knock is placed where the path first
//! counted it, as the exhaust valve opened in the solve.
//!
//! A `cycle` channel's value is taken at the end of its cycle; `rpm` is from
//! the time the cycle took.
//!
//! # The run-on cycle
//!
//! A point stores one cycle more than `Settings::cycles` gives. The last is a
//! run-on, the continuation of the one before it, which the player crossfades
//! from at the loop's seam.

pub mod format;
pub mod key;
pub mod player;
pub mod record;
pub mod settings;
