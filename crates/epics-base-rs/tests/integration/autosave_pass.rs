//! Waits on the save task's own order. A save is awaited for
//! [`fact_budget::FACT_BUDGET`]; a claim that a list was not saved closes on
//! a probe list built after it. The task walks its lists in order, saves each
//! at most once a pass, and serves ops only between passes
//! (save_restore.c:1129-1131), so a probe value put once the ops are served is
//! saved in a later pass, after that pass handled the watched list.

use std::collections::HashMap;
use std::fmt::Debug;
use std::path::Path;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::{sleep, timeout};
use epics_base_rs::runtime::time::deadline_from_now;
use epics_base_rs::server::autosave::backup::BackupConfig;
use epics_base_rs::server::autosave::manager::AutosaveManager;
use epics_base_rs::server::autosave::save_file::read_save_file;
use epics_base_rs::server::autosave::save_set::{SaveSetConfig, SaveStrategy};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::records::ao::AoRecord;
use epics_base_rs::types::EpicsValue;

const PROBE: &str = "PROBE";

const POLL: Duration = Duration::from_millis(20);

/// Wait for `seen` to hold, failing after the fact budget.
pub async fn until_seen(what: &str, seen: impl Fn() -> bool) {
    let deadline = deadline_from_now(fact_budget::FACT_BUDGET);
    loop {
        if seen() {
            return;
        }
        assert!(
            Instant::now() < deadline,
            "{what}: not seen within {:?}",
            fact_budget::FACT_BUDGET
        );
        sleep(POLL).await;
    }
}

pub async fn add_probe_record(db: &PvDatabase) {
    db.add_record(PROBE, Box::new(AoRecord::new(0.0)))
        .await
        .unwrap();
}

/// The probe list, for the builder after the watched list.
pub fn probe_list(dir: &Path) -> (SaveSetConfig, SaveStrategy) {
    let config = SaveSetConfig {
        name: "probe".into(),
        save_path: dir.join("probe.sav"),
        request_file: None,
        request_pvs: vec![PROBE.into()],
        backup: BackupConfig { enable_savb: false },
        macros: HashMap::new(),
        macro_string: None,
        search_paths: Vec::new(),
    };
    let method = SaveStrategy::Triggered {
        trigger_pv: PROBE.into(),
    };
    (config, method)
}

#[derive(Debug, Clone, PartialEq)]
pub struct Sighting<T> {
    pub probe: Option<f64>,
    pub watched: T,
}

async fn saved_probe(path: &Path) -> Option<f64> {
    let contents = read_save_file(path).await.ok()??;
    contents.entries.first()?.value.to_string().parse().ok()
}

/// Fail if `denied` holds for what `watch` sees before a pass begun after
/// every op sent so far has saved a new probe value. The probe file is read
/// before `watch`, so the sighting that closes the claim covers that pass.
pub async fn denied_before_a_later_pass<T: Debug + Clone + PartialEq>(
    what: &str,
    mgr: &AutosaveManager,
    db: &PvDatabase,
    dir: &Path,
    denied: impl Fn(&T) -> bool,
    watch: impl Fn() -> T,
) -> Vec<Sighting<T>> {
    timeout(fact_budget::FACT_BUDGET, mgr.ops_served())
        .await
        .expect("the save task served no op");
    let EpicsValue::Double(now) = db.get_pv(PROBE).unwrap() else {
        panic!("{PROBE} is an ao");
    };
    let want = now + 1.0;
    db.put_record_field_from_ca_no_notify(PROBE, "VAL", EpicsValue::Double(want))
        .await
        .unwrap();
    let path = dir.join("probe.sav");
    let mut last: Option<Sighting<T>> = None;
    fact_budget::barrier::until_async(
        what,
        |s: &Sighting<T>| denied(&s.watched),
        |s| s.probe == Some(want),
        async |remaining| {
            let deadline = deadline_from_now(remaining);
            loop {
                let probe = saved_probe(&path).await;
                let sighting = Sighting {
                    probe,
                    watched: watch(),
                };
                if last.as_ref() != Some(&sighting) {
                    last = Some(sighting.clone());
                    return Some(sighting);
                }
                if Instant::now() >= deadline {
                    return None;
                }
                sleep(POLL).await;
            }
        },
    )
    .await
}
