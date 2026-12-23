//! Restart policy for the supervised child.
//!
//! The procserv-specific [`RestartMode`] (3-state cycle controlled by
//! the `toggleRestart` keystroke) lives here. The underlying
//! sliding-window NRESTARTS rate limiter is shared with the rest of
//! the workspace via [`epics_base_rs::runtime::supervise`], where it
//! also serves `ca-gateway-rs::master`.

use std::time::Duration;

use tokio::time::Instant;

pub use epics_base_rs::runtime::supervise::{RestartPolicy, RestartTracker};

/// Three-state restart mode that cycles via `toggleRestart` key.
/// Mirrors C procServ `enum RestartMode { restart, norestart, oneshot }`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RestartMode {
    /// Default: relaunch the child whenever it exits. C name: `restart`.
    #[default]
    OnExit,
    /// No auto-restart: the child is not relaunched on exit, but the
    /// supervisor stays up (only `OneShot` sets `shutdownServer`; C
    /// `norestart`, procServ.cc:369-371). Toggle back with `^T`.
    Disabled,
    /// One-shot: the child runs once and the supervisor exits after it, no
    /// sooner than the hold-off from the child's start (C `oneshot` gated on
    /// `firstRun`, procServ.cc:654-658).
    OneShot,
}

impl RestartMode {
    /// Cycle to the next mode (called by `toggleRestart` keybinding).
    /// `OnExit → Disabled → OneShot → OnExit`.
    pub fn next(self) -> Self {
        match self {
            Self::OnExit => Self::Disabled,
            Self::Disabled => Self::OneShot,
            Self::OneShot => Self::OnExit,
        }
    }

    /// Rendered string for status banners (matches C
    /// `restartModeString()` exactly).
    pub fn label(self) -> &'static str {
        match self {
            Self::OnExit => "ON",
            Self::Disabled => "OFF",
            Self::OneShot => "ONESHOT",
        }
    }
}

/// C looks for a child to launch once per 0.5 s poll (procServ.cc:624), so
/// `--holdoff 0` does not fork as fast as a broken child exits.
const SHORTEST_HOLDOFF: Duration = Duration::from_millis(500);

/// `d` after `base`, or as good as never.
fn deadline_after(base: Instant, d: Duration) -> Instant {
    epics_base_rs::runtime::time::deadline_after(base.into_std(), d).into()
}

/// What is due while no child runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Due {
    /// Launch the child. `automatic` is false for the first launch and for
    /// one the operator asked for.
    Launch { automatic: bool },
    /// The one shot is spent: the server ends.
    Shutdown,
    /// The hold-off runs until then.
    At(Instant),
    /// Nothing, until an operator's key.
    Nothing,
}

/// The one rule for launching a child, C `processFactoryNeedsRestart`
/// (processFactory.cc:48) and the oneshot test of its caller
/// (procServ.cc:654). It is asked afresh after every event, so a key pressed
/// during the hold-off counts.
#[derive(Debug)]
pub(crate) struct LaunchGate {
    mode: RestartMode,
    /// C `waitForManualStart`.
    manual_start: bool,
    /// C `_restartTime`, its 0 being `None`: nothing was launched yet, or the
    /// operator asked for a launch.
    not_before: Option<Instant>,
    /// C `firstRun`: a launch is owed that `oneshot` allows.
    run_owed: bool,
}

impl LaunchGate {
    pub(crate) fn new(mode: RestartMode, manual_start: bool) -> Self {
        Self {
            mode,
            manual_start,
            not_before: None,
            run_owed: true,
        }
    }

    pub(crate) fn mode(&self) -> RestartMode {
        self.mode
    }

    /// The toggle key. Turning to oneshot allows one more run
    /// (clientFactory.cc:226-227).
    pub(crate) fn toggle_mode(&mut self) -> RestartMode {
        self.mode = self.mode.next();
        if self.mode == RestartMode::OneShot {
            self.run_owed = true;
        }
        self.mode
    }

    /// The restart key (C `restartOnce`).
    pub(crate) fn restart_now(&mut self) {
        self.manual_start = false;
        self.not_before = None;
    }

    /// A launch was made at `now`, whether or not it succeeded: the hold-off
    /// counts from here (processFactory.cc:188).
    pub(crate) fn launched(&mut self, now: Instant, holdoff: Duration) {
        self.not_before = Some(deadline_after(now, holdoff.max(SHORTEST_HOLDOFF)));
        self.run_owed = false;
    }

    pub(crate) fn due(&self, now: Instant) -> Due {
        if self.manual_start {
            return Due::Nothing;
        }
        match (self.not_before, self.mode) {
            (Some(_), RestartMode::Disabled) => Due::Nothing,
            (Some(at), _) if now < at => Due::At(at),
            (_, RestartMode::OneShot) if !self.run_owed => Due::Shutdown,
            (not_before, _) => Due::Launch {
                automatic: not_before.is_some(),
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const HOLDOFF: Duration = Duration::from_secs(15);

    /// A gate whose child was launched at `t`.
    fn launched(mode: RestartMode, t: Instant) -> LaunchGate {
        let mut gate = LaunchGate::new(mode, false);
        gate.launched(t, HOLDOFF);
        gate
    }

    #[test]
    fn the_first_launch_waits_for_nothing_but_a_manual_start() {
        let now = Instant::now();
        for mode in [
            RestartMode::OnExit,
            RestartMode::Disabled,
            RestartMode::OneShot,
        ] {
            let first = Due::Launch { automatic: false };
            assert_eq!(LaunchGate::new(mode, false).due(now), first, "{mode:?}");
            let mut manual = LaunchGate::new(mode, true);
            assert_eq!(manual.due(now), Due::Nothing, "{mode:?}");
            manual.restart_now();
            assert_eq!(manual.due(now), first, "{mode:?}");
        }
    }

    /// The hold-off counts from the launch, so a child that outlived it is
    /// relaunched, or ends the server, at once.
    #[test]
    fn a_launch_opens_the_holdoff_for_a_restart_and_for_the_end_of_a_oneshot() {
        let t = Instant::now();
        let end = deadline_after(t, HOLDOFF);
        let before = end - Duration::from_millis(1);
        for (mode, after) in [
            (RestartMode::OnExit, Due::Launch { automatic: true }),
            (RestartMode::OneShot, Due::Shutdown),
        ] {
            let gate = launched(mode, t);
            assert_eq!(gate.due(before), Due::At(end), "{mode:?}");
            assert_eq!(gate.due(end), after, "{mode:?}");
        }
        let off = launched(RestartMode::Disabled, t);
        assert_eq!(off.due(end), Due::Nothing);
    }

    #[test]
    fn a_key_during_the_holdoff_counts() {
        let t = Instant::now();
        let end = deadline_after(t, HOLDOFF);
        let mut gate = launched(RestartMode::OnExit, t);
        assert_eq!(gate.toggle_mode(), RestartMode::Disabled);
        assert_eq!(gate.due(end), Due::Nothing, "OFF cancels the restart");
        gate.restart_now();
        assert_eq!(gate.due(t), Due::Launch { automatic: false });
        gate.launched(t, HOLDOFF);
        assert_eq!(gate.toggle_mode(), RestartMode::OneShot);
        assert_eq!(gate.due(t), Due::At(end));
        assert_eq!(gate.due(end), Due::Launch { automatic: true });
        gate.launched(end, HOLDOFF);
        assert_eq!(gate.due(deadline_after(end, HOLDOFF)), Due::Shutdown);
        gate.restart_now();
        assert_eq!(gate.due(end), Due::Shutdown, "the one shot is spent");
    }

    /// `--holdoff` takes any number of seconds, and none.
    #[test]
    fn the_holdoff_neither_overflows_nor_vanishes() {
        let t = Instant::now();
        let mut gate = LaunchGate::new(RestartMode::OnExit, false);
        gate.launched(t, Duration::MAX);
        assert!(matches!(gate.due(deadline_after(t, HOLDOFF)), Due::At(_)));
        gate.launched(t, Duration::ZERO);
        assert_eq!(gate.due(t), Due::At(deadline_after(t, SHORTEST_HOLDOFF)));
    }

    #[test]
    fn mode_cycles() {
        assert_eq!(RestartMode::OnExit.next(), RestartMode::Disabled);
        assert_eq!(RestartMode::Disabled.next(), RestartMode::OneShot);
        assert_eq!(RestartMode::OneShot.next(), RestartMode::OnExit);
    }

    #[test]
    fn mode_labels_match_c_procserv() {
        assert_eq!(RestartMode::OnExit.label(), "ON");
        assert_eq!(RestartMode::Disabled.label(), "OFF");
        assert_eq!(RestartMode::OneShot.label(), "ONESHOT");
    }
}
