//! The straight-pipe swap: an engine's exhaust with its silencers, and if asked
//! its catalysts, replaced by plain pipe.

use std::f64::consts::PI;

use anyhow::{bail, Result};

use crate::bench::EnginePreset;
use crate::physics::gas_exhaust::build::Grid;
use crate::physics::plumbing::Silencer;

/// How much of an exhaust is left in place.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Case {
    /// As the preset has it.
    Shipped,
    /// Catalysts kept, every other silencer replaced by plain pipe.
    CatalystsOnly,
    /// Catalysts replaced as well.
    Bare,
}

impl Case {
    /// Short slug, for a filename or a table's row.
    pub fn name(self) -> &'static str {
        match self {
            Case::Shipped => "shipped",
            Case::CatalystsOnly => "catalysts",
            Case::Bare => "bare",
        }
    }
}

/// Replaces silencers by plain pipe of the collector's outlet bore and of
/// their own length, a catalyst's being its can and both cones.
///
/// Fails on a kind of silencer no plain pipe is written for, leaving the
/// preset partly stripped.
pub fn strip(preset: &mut EnginePreset, case: Case) -> Result<()> {
    if case == Case::Shipped {
        return Ok(());
    }
    let outlet = preset.exhaust.collector.outlet_area;
    let bore = |area: f64| 2.0 * (area / PI).sqrt();
    for silencer in &mut preset.exhaust.silencers {
        let length = match silencer {
            Silencer::Absorptive { length, .. } => *length,
            Silencer::Catalyst { length, area, .. } if case == Case::Bare => {
                // As the builder cones it: 15 degrees half angle.
                let cone = ((bore(*area) - bore(outlet)).abs() / (2.0 * 0.268))
                    .max(Grid::default().cell_length);
                *length + 2.0 * cone
            }
            Silencer::Catalyst { .. } | Silencer::Straight | Silencer::Pipe(_) => continue,
            other => bail!("no plain pipe written for {other:?}"),
        };
        *silencer = Silencer::Absorptive {
            length,
            area: outlet,
            packing_thickness: 0.0,
            packing_absorption: 0.0,
        };
    }
    Ok(())
}
