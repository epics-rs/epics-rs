//! Worker-thread count of a gateway binary's tokio runtime.

use std::num::NonZeroUsize;

/// The variable tokio reads when a runtime's worker count is left unset.
pub const WORKERS_ENV: &str = "TOKIO_WORKER_THREADS";

/// Workers without flag or environment: one lets a PVA gateway's p99 delay
/// pass 10 ms from 40k events/s, two hold it to 160k at 1.5x the CPU per event.
const DEFAULT: NonZeroUsize = NonZeroUsize::new(2).unwrap();

/// The count a gateway runtime is built with: `flag` when the operator gave
/// one, else [`WORKERS_ENV`], else 2.
pub fn gateway_workers(flag: Option<NonZeroUsize>) -> Result<NonZeroUsize, String> {
    resolve(
        flag,
        epics_base_rs::runtime::env::get_lossy(WORKERS_ENV).as_deref(),
    )
}

fn resolve(flag: Option<NonZeroUsize>, env: Option<&str>) -> Result<NonZeroUsize, String> {
    match (flag, env) {
        (Some(n), _) => Ok(n),
        (None, None) => Ok(DEFAULT),
        (None, Some(v)) => v
            .parse()
            .map_err(|_| format!("{WORKERS_ENV} must be a positive integer, got '{v}'")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn n(v: usize) -> NonZeroUsize {
        NonZeroUsize::new(v).unwrap()
    }

    #[test]
    fn the_flag_wins_over_the_environment() {
        assert_eq!(resolve(Some(n(4)), Some("12")), Ok(n(4)));
        assert_eq!(resolve(Some(n(4)), Some("0")), Ok(n(4)));
    }

    #[test]
    fn the_environment_applies_without_the_flag() {
        assert_eq!(resolve(None, Some("12")), Ok(n(12)));
    }

    #[test]
    fn two_workers_without_flag_or_environment() {
        assert_eq!(resolve(None, None), Ok(n(2)));
    }

    #[test]
    fn a_zero_or_malformed_environment_value_is_refused() {
        for v in ["0", "", "-1", "four", " 4"] {
            assert!(resolve(None, Some(v)).is_err(), "{v:?} accepted");
        }
    }
}
