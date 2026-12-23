//! Answers in the account database's place, for the accounts a test names.

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};

use epics_base_rs::types::PvString;

type Answer = Arc<dyn Fn() -> Vec<PvString> + Send + Sync>;

static STAGED: Mutex<BTreeMap<Vec<u8>, Answer>> = Mutex::new(BTreeMap::new());

/// The answer holds until this is dropped.
pub(crate) struct Staged(Vec<u8>);

pub(crate) fn stage(
    account: &str,
    answer: impl Fn() -> Vec<PvString> + Send + Sync + 'static,
) -> Staged {
    let account = account.as_bytes().to_vec();
    let before = STAGED
        .lock()
        .unwrap()
        .insert(account.clone(), Arc::new(answer));
    assert!(before.is_none(), "staged twice");
    Staged(account)
}

impl Drop for Staged {
    fn drop(&mut self) {
        STAGED.lock().unwrap().remove(&self.0);
    }
}

pub(super) fn answer(account: &[u8]) -> Option<Vec<PvString>> {
    let answer = STAGED.lock().unwrap().get(account).cloned();
    answer.map(|answer| answer())
}
