//! The rays of one source, read and filtered together.
//!
//! Every ray keeps its own allpass state and only looks at the delay lines, so
//! the rays of a source do not depend on each other and can be worked out
//! several at a time. What a listener hears must not depend on how many: every
//! kernel gives the bits of [`Fan::read`], which rules out fused multiply-adds
//! and any other order of the sums.

use super::{Fan, Ray, RAYS};
use crate::audio::filters::DelayLine;

/// How the rays are worked out.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Kernel {
    /// One at a time, on any processor.
    Scalar,
    /// Eight at a time. Only [`Kernel::detect`] may choose it, for a processor
    /// that has the instructions.
    #[cfg(target_arch = "x86_64")]
    Avx2,
}

impl Kernel {
    /// The fastest one this processor can run.
    pub(super) fn detect() -> Self {
        #[cfg(target_arch = "x86_64")]
        if std::arch::is_x86_feature_detected!("avx2") {
            return Self::Avx2;
        }
        Self::Scalar
    }
}

/// The fans of one source, `[direct, off the road][ear]`.
#[derive(Debug, Clone)]
pub(super) struct Rays {
    fans: [[Fan; 2]; 2],
    kernel: Kernel,
    /// Steps worked out in lanes, counted where the lanes are.
    #[cfg(test)]
    lane_steps: usize,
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
            kernel: Kernel::detect(),
            #[cfg(test)]
            lane_steps: 0,
        }
    }

    /// The fans, for whoever retunes, resets or inspects them. This is the only
    /// way to them, so a kernel that keeps the rays' states elsewhere brings
    /// them back here first.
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
        match self.kernel {
            Kernel::Scalar => self.step_scalar(lines, off_road, directivity),
            // The lanes are not written yet.
            #[cfg(target_arch = "x86_64")]
            Kernel::Avx2 => self.step_scalar(lines, off_road, directivity),
        }
    }

    #[inline]
    fn step_scalar(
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

#[cfg(test)]
mod tests;
