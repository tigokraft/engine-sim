//! The rays of one source, read and filtered together.
//!
//! Every ray keeps its own allpass state and only looks at the delay lines, so
//! the rays of a source do not depend on each other.

use super::{Fan, Ray, RAYS};
use crate::audio::filters::DelayLine;

/// The fans of one source, `[direct, off the road][ear]`.
#[derive(Debug, Clone)]
pub(super) struct Rays {
    fans: [[Fan; 2]; 2],
}

impl Rays {
    pub(super) fn new(sample_rate: f32) -> Self {
        let fan = Fan {
            free: true,
            rays: [Ray::new(sample_rate); RAYS],
            count: 0,
        };
        Self {
            fans: [[fan; 2]; 2],
        }
    }

    /// The fans, for whoever retunes, resets or inspects them. This is the only
    /// way to them, so states kept anywhere else come back here first.
    pub(super) fn fans_mut(&mut self) -> &mut [[Fan; 2]; 2] {
        &mut self.fans
    }

    /// One sample of each fan, from `lines` that already hold it; `None` where
    /// the straight line is free. Without `off_road` the two road fans stand
    /// still: they give `None` and their rays keep their states.
    #[inline]
    pub(super) fn step(
        &mut self,
        lines: [[&DelayLine; 2]; 2],
        off_road: bool,
        directivity: bool,
    ) -> [[Option<f32>; 2]; 2] {
        let mut heard = [[None; 2]; 2];
        for (road, (fans, lines)) in self.fans.iter_mut().zip(lines).enumerate() {
            let road = road == 1;
            if road && !off_road {
                break;
            }
            for (ear, (fan, line)) in fans.iter_mut().zip(lines).enumerate() {
                if !fan.free {
                    heard[usize::from(road)][ear] = Some(fan.read(line, road, directivity));
                }
            }
        }
        heard
    }
}
