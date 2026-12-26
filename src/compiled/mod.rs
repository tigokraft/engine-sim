//! The compiled engine: what an offline solve leaves behind for a player, so
//! that playing an engine does not mean solving it.
//!
//! [`format`] is the file: its layout, and every reason to refuse one.
//! [`key`] is what makes a file stale.
//! [`settings`] is how finely an engine is solved for one.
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
//! | `rpm`, `throttle`, `manifold_pressure` | f32 | cycle |
//! | `cylinder{i}.` `work`, `air`, `fuel`, `residual`, `peak_pressure`, `spark` | f32 | cycle |
//!
//! `wall{j}.pressure` is f32 because i16 did not hold the error limit of each
//! wall's sound on its own. Mass flow is not stored: the player takes lip
//! density times volume flow, which in the tailpipe was measured to differ by
//! at most -88 dB in any octave.

pub mod format;
pub mod key;
pub mod settings;
