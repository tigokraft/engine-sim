//! Which instructions the cell loops run on, chosen once per duct.
//!
//! A loop declared with [`cell_loop!`] is one body compiled twice: for the
//! baseline of the target, and on x86-64 again with AVX2, four values to a
//! register in place of two. No FMA is enabled and the compiler neither fuses
//! nor reorders floating-point arithmetic, so both give the same bits.

/// Proof of which instructions this processor may be given. Only
/// [`detect`](Self::detect) says AVX2, and only after asking the processor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Isa {
    avx2: bool,
}

impl Isa {
    pub fn detect() -> Self {
        #[cfg(test)]
        if std::env::var_os("GAS_PORTABLE").is_some() {
            return Self::portable();
        }
        #[cfg(target_arch = "x86_64")]
        let avx2 = std::arch::is_x86_feature_detected!("avx2");
        #[cfg(not(target_arch = "x86_64"))]
        let avx2 = false;
        Self { avx2 }
    }

    /// The fallback, on any processor.
    #[cfg(test)]
    pub fn portable() -> Self {
        Self { avx2: false }
    }

    /// True only on a processor that has AVX2.
    #[cfg(target_arch = "x86_64")]
    #[inline(always)]
    pub fn avx2(self) -> bool {
        self.avx2
    }
}

/// Declares a method of [`Isa`] that runs its body with the widest registers
/// the processor has. Everything the body calls in its loops must be
/// `#[inline(always)]`, or it stays compiled for the baseline.
macro_rules! cell_loop {
    (
        $(#[$meta:meta])*
        fn $name:ident($($arg:ident: $ty:ty),* $(,)?) $(-> $ret:ty)? $body:block
    ) => {
        impl Isa {
            $(#[$meta])*
            #[allow(clippy::too_many_arguments)]
            pub(crate) fn $name(self, $($arg: $ty),*) $(-> $ret)? {
                #[inline(always)]
                #[allow(clippy::too_many_arguments)]
                fn body($($arg: $ty),*) $(-> $ret)? $body

                // Out of line, or the loops lose the knowledge that their
                // arrays do not overlap and stop being vectorised.
                #[inline(never)]
                #[allow(clippy::too_many_arguments)]
                fn portable($($arg: $ty),*) $(-> $ret)? {
                    body($($arg),*)
                }

                /// # Safety
                ///
                /// The processor must have AVX2.
                #[cfg(target_arch = "x86_64")]
                #[target_feature(enable = "avx2")]
                #[inline(never)]
                #[allow(clippy::too_many_arguments)]
                unsafe fn wide($($arg: $ty),*) $(-> $ret)? {
                    body($($arg),*)
                }

                #[cfg(target_arch = "x86_64")]
                if self.avx2() {
                    // SAFETY: an `Isa` says AVX2 only after the processor
                    // said so to `Isa::detect`, its one constructor that can.
                    return unsafe { wide($($arg),*) };
                }
                portable($($arg),*)
            }
        }
    };
}
pub(super) use cell_loop;
