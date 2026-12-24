//! The state a plugin's frames and its port's writes share.

use std::sync::Arc;

use asyn_rs::request::{AsOf, ParamWrites};
use parking_lot::{Mutex, MutexGuard};

use super::runtime::{ParamUpdate, SideParam, WriteOutcome};

/// What C guards with the port lock. C sets the params that show the state in
/// the same hold; here a frame's sets reach the port after its section, so
/// each section dates them and the port drops one a later write replaced.
///
/// A write changes the state in its `validate_*` hook, through
/// [`write`](Self::write). `on_param_change` comes too late for that: a frame
/// in between would take the old state for newer than the write.
#[derive(Debug, Default)]
pub struct PortState<S> {
    state: Mutex<S>,
    writes: Arc<ParamWrites>,
}

impl<S> PortState<S> {
    pub fn new(state: S) -> Self {
        Self {
            state: Mutex::new(state),
            writes: Arc::default(),
        }
    }

    /// Read the state, or change what no param shows.
    pub fn lock(&self) -> MutexGuard<'_, S> {
        self.state.lock()
    }

    pub fn get_mut(&mut self) -> &mut S {
        self.state.get_mut()
    }

    /// A frame's section: what it pushes to `updates` from here to its next
    /// section stands until a write sets that param. Frames on several threads
    /// may post out of their sections' order: one records with the date the
    /// params that show the state it leaves.
    pub fn frame(&self, updates: &mut Vec<ParamUpdate>) -> (MutexGuard<'_, S>, AsOf) {
        let state = self.state.lock();
        let at = self.writes.as_of();
        updates.push(ParamUpdate::AsOf(at.clone()));
        (state, at)
    }

    /// A port write's section: `change` the state and set the written param
    /// and those beside it.
    pub fn write<T>(
        &self,
        reason: usize,
        addr: i32,
        change: impl FnOnce(&mut S) -> WriteOutcome<T>,
    ) -> WriteOutcome<T> {
        let mut state = self.state.lock();
        let outcome = change(&mut state);
        self.writes.as_of().record_write(
            std::iter::once((reason, addr)).chain(outcome.side.iter().filter_map(SideParam::param)),
        );
        outcome
    }
}
