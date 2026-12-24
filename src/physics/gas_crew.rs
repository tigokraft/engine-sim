//! A few threads that stay at hand to share out work measured in
//! microseconds.
//!
//! A gas substep is some 20 us of work and a solver takes a hundred thousand of
//! them a second, far too often to wake a sleeping thread for each. The helpers
//! here spin on a counter between jobs, which costs well under a microsecond a
//! hand-off, and go to sleep only once no job has come for [`PATIENCE`].

use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

/// How long a helper waits awake for the next job before it sleeps: longer than
/// a live solver pauses between callbacks, so that it does not sleep while
/// sound is playing.
const PATIENCE: Duration = Duration::from_millis(15);
/// Turns of a busy wait before the thread starts offering its core to others,
/// which is what lets a machine with too few cores still make progress.
const SPINS: u32 = 4_000;

/// The closure being run, with its lifetime erased.
type Job = *const (dyn Fn(usize) + Sync);

/// Keeps what one side writes off the cache line the other side is watching.
#[derive(Default)]
#[repr(align(128))]
struct Alone<T>(T);

struct Shared {
    /// Counts the jobs posted; a helper runs one each time it changes.
    epoch: Alone<AtomicU64>,
    /// Helpers done with the present job.
    done: Alone<AtomicUsize>,
    /// Helpers asleep or about to be.
    asleep: AtomicUsize,
    stop: AtomicBool,
    broken: AtomicBool,
    /// Written only by the caller of [`Crew::run`], between jobs.
    job: std::cell::UnsafeCell<Option<Job>>,
}

// SAFETY: `job` is written before `epoch` is advanced and read only after the
// advance has been seen; the closure it points at is `Sync` and outlives the
// job because `run` does not return before every helper has counted itself done.
unsafe impl Sync for Shared {}
// SAFETY: as above; the raw pointer is never used to move ownership.
unsafe impl Send for Shared {}

/// The helpers of one solver.
pub struct Crew {
    shared: Arc<Shared>,
    helpers: Vec<JoinHandle<()>>,
}

impl std::fmt::Debug for Crew {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Crew of {}", self.threads())
    }
}

impl Crew {
    /// A crew of `threads` counting the caller, so `threads - 1` are started.
    /// Fewer are used if the system will not give them.
    pub fn new(threads: usize) -> Self {
        let shared = Arc::new(Shared {
            epoch: Alone::default(),
            done: Alone::default(),
            asleep: AtomicUsize::new(0),
            stop: AtomicBool::new(false),
            broken: AtomicBool::new(false),
            job: std::cell::UnsafeCell::new(None),
        });
        let mut helpers = Vec::new();
        for part in 1..threads {
            let shared = Arc::clone(&shared);
            let spawned = thread::Builder::new()
                .name(format!("gas-{part}"))
                .spawn(move || help(&shared, part));
            match spawned {
                Ok(helper) => helpers.push(helper),
                Err(_) => break,
            }
        }
        Self { shared, helpers }
    }

    /// Threads that take part, the caller included.
    pub fn threads(&self) -> usize {
        self.helpers.len() + 1
    }

    /// Runs `job(part)` once for every part in `0..threads`, part 0 on this
    /// thread, and returns when all are done.
    ///
    /// # Panics
    ///
    /// If a helper has panicked.
    pub fn run(&mut self, job: &(dyn Fn(usize) + Sync)) {
        let shared = &*self.shared;
        // SAFETY: only the lifetime is erased; see `Shared`.
        let erased: Job = unsafe { std::mem::transmute::<&(dyn Fn(usize) + Sync), Job>(job) };
        // SAFETY: every helper finished the last job, so none is reading.
        unsafe { *shared.job.get() = Some(erased) };
        shared.done.0.store(0, Ordering::Relaxed);
        shared.epoch.0.fetch_add(1, Ordering::SeqCst);
        if shared.asleep.load(Ordering::SeqCst) > 0 {
            for helper in &self.helpers {
                helper.thread().unpark();
            }
        }
        // Waits for the helpers even if this thread's own part unwinds, since
        // they are still borrowing the job.
        let wait = Wait {
            shared,
            helpers: self.helpers.len(),
        };
        job(0);
        drop(wait);
        assert!(!shared.broken.load(Ordering::Relaxed), "a gas helper died");
    }
}

struct Wait<'a> {
    shared: &'a Shared,
    helpers: usize,
}

impl Drop for Wait<'_> {
    fn drop(&mut self) {
        let mut spins = 0u32;
        while self.shared.done.0.load(Ordering::Acquire) < self.helpers {
            relax(&mut spins);
        }
    }
}

pub(super) fn relax(spins: &mut u32) {
    if *spins < SPINS {
        *spins += 1;
        std::hint::spin_loop();
    } else {
        thread::yield_now();
    }
}

/// Counts a helper done even if its part panics, so nobody waits for ever.
struct Count<'a>(&'a Shared);

impl Drop for Count<'_> {
    fn drop(&mut self) {
        if thread::panicking() {
            self.0.broken.store(true, Ordering::Relaxed);
        }
        self.0.done.0.fetch_add(1, Ordering::Release);
    }
}

fn help(shared: &Shared, part: usize) {
    let mut seen = 0;
    loop {
        let mut spins = 0u32;
        let mut since: Option<Instant> = None;
        loop {
            if shared.stop.load(Ordering::Acquire) {
                return;
            }
            let epoch = shared.epoch.0.load(Ordering::Acquire);
            if epoch != seen {
                seen = epoch;
                break;
            }
            relax(&mut spins);
            if spins < SPINS {
                continue;
            }
            if since.get_or_insert_with(Instant::now).elapsed() < PATIENCE {
                continue;
            }
            shared.asleep.fetch_add(1, Ordering::SeqCst);
            if shared.epoch.0.load(Ordering::SeqCst) == seen && !shared.stop.load(Ordering::SeqCst)
            {
                thread::park_timeout(Duration::from_millis(100));
            }
            shared.asleep.fetch_sub(1, Ordering::SeqCst);
        }
        let count = Count(shared);
        // SAFETY: `run` wrote the job before advancing `epoch` and is waiting
        // for this helper.
        if let Some(job) = unsafe { *shared.job.get() } {
            // SAFETY: the closure lives until `run` returns.
            unsafe { (*job)(part) };
        }
        drop(count);
    }
}

impl Drop for Crew {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::SeqCst);
        for helper in self.helpers.drain(..) {
            helper.thread().unpark();
            let _ = helper.join();
        }
    }
}

/// A slice that several parts write to, each to elements of its own.
pub(super) struct Shares<T>(*mut T, usize);

// SAFETY: access to an element is exclusive or shared as `get` and `read`
// require.
unsafe impl<T: Send + Sync> Sync for Shares<T> {}

impl<T> Shares<T> {
    pub fn new(slice: &mut [T]) -> Self {
        Self(slice.as_mut_ptr(), slice.len())
    }

    /// # Safety
    ///
    /// No part may hold element `i` mutably while the reference lives.
    pub unsafe fn read(&self, i: usize) -> &T {
        assert!(i < self.1);
        // SAFETY: in bounds, and unaliased by the caller's promise.
        unsafe { &*self.0.add(i) }
    }

    /// # Safety
    ///
    /// No two parts running at once may ask for the same index, and the slice
    /// must not be touched otherwise while they run.
    #[allow(clippy::mut_from_ref)]
    pub unsafe fn get(&self, i: usize) -> &mut T {
        assert!(i < self.1);
        // SAFETY: in bounds, and exclusive by the caller's promise.
        unsafe { &mut *self.0.add(i) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_part_runs_once_per_job() {
        let mut crew = Crew::new(4);
        let parts = crew.threads();
        let mut counts = vec![0u32; parts];
        for round in 0..2_000 {
            // Long enough a gap, now and then, for the helpers to sleep.
            if round % 500 == 0 {
                thread::sleep(Duration::from_millis(10));
            }
            let shares = Shares::new(&mut counts);
            crew.run(&|part| {
                // SAFETY: each part takes its own index.
                unsafe { *shares.get(part) += 1 };
            });
        }
        assert!(counts.iter().all(|&c| c == 2_000), "{counts:?}");
    }
}
