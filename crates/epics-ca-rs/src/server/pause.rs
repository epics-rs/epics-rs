//! Whether `iocPause` has suspended the CA servers of this process: C's
//! `castcp_ctl`, `casudp_ctl` and `beacon_ctl`, which `rsrv_pause` and
//! `rsrv_run` set together (`caservertask.c:766-780`).

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Once};
use std::time::Duration;

use epics_base_rs::server::ioc_app::{InitHookState, init_hook_register};

static PAUSED: AtomicBool = AtomicBool::new(false);

/// How often a suspended loop looks again, as C's do (`caservertask.c:79`,
/// `online_notify.c:128`).
pub(crate) const RECHECK: Duration = Duration::from_millis(100);

pub(crate) fn paused() -> bool {
    PAUSED.load(Ordering::Acquire)
}

/// Suspend and resume with the IOC's own `iocPause` and `iocRun`.
pub(crate) fn follow_ioc() {
    static HOOK: Once = Once::new();
    HOOK.call_once(|| {
        init_hook_register(Arc::new(|state| match state {
            InitHookState::AfterCaServerPaused => PAUSED.store(true, Ordering::Release),
            InitHookState::AfterCaServerRunning => PAUSED.store(false, Ordering::Release),
            _ => {}
        }));
    });
}
