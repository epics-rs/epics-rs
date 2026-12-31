//! Worker-thread count of a gateway binary's tokio runtime.

use std::num::NonZeroUsize;

pub use epics_base_rs::runtime::task::WORKERS_ENV;

/// Workers without flag or environment: one lets a PVA gateway's p99 delay
/// pass 10 ms from 40k events/s, two hold it to 160k at 1.5x the CPU per event.
const DEFAULT: NonZeroUsize = NonZeroUsize::new(2).unwrap();

/// The count a gateway runtime is built with: `flag` when the operator gave
/// one, else [`WORKERS_ENV`], else 2.
pub fn gateway_workers(flag: Option<NonZeroUsize>) -> Result<NonZeroUsize, String> {
    flag.map_or_else(|| epics_base_rs::runtime::task::worker_threads(DEFAULT), Ok)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn count(flag: Option<usize>) -> usize {
        gateway_workers(flag.map(|n| NonZeroUsize::new(n).unwrap()))
            .unwrap()
            .get()
    }

    #[test]
    fn the_flag_goes_over_the_environment() {
        if own_process::rerun_with_env(&[(WORKERS_ENV, "12")]) {
            return;
        }
        assert_eq!(count(Some(4)), 4);
        assert_eq!(count(None), 12);
    }

    #[test]
    fn two_workers_without_flag_or_environment() {
        if own_process::rerun_with_env(&[(WORKERS_ENV, None::<&str>)]) {
            return;
        }
        assert_eq!(count(None), 2);
    }
}
