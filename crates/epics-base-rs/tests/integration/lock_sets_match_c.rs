//! Defect test: this IOC must group records into C's lock sets, not one gate
//! per record.
//!
//! GROUND TRUTH — the built C `softIoc` (7.0.10.1-DEV,
//! `$EPICS_BASE/bin/linux-x86_64/softIoc`) on
//!
//! ```text
//! record(calc, "R:A") { field(INPA, "R:B") field(CALC, "A+1") field(FLNK, "R:B") }
//! record(calc, "R:B") { field(CALC, "1") }
//! record(ai,   "R:C") { }
//! ```
//!
//! before `iocInit`:
//!
//! ```text
//! epics> dbLockShowLocked(0)
//! Active lockSets: 0
//! Free lockSets: 0
//! ```
//!
//! and after it:
//!
//! ```text
//! epics> dbLockShowLocked(0)
//! Active lockSets: 2
//! Free lockSets: 1
//! epics> dblsr("*",0)
//! Lock Set 2 1 members 1 refs epicsMutexId 0x60c74b8a5ad0
//! Lock Set 3 2 members 2 refs epicsMutexId 0x60c74b8a5c10
//! ```
//!
//! Three records, two sets: the two joined by `INPA`/`FLNK` are behind one
//! mutex and the free-standing one behind another, and the third set the
//! per-record pass created is on the free list. `refs` equals the member count
//! because nothing holds a set.

use std::collections::HashMap;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

/// Three unlinked records, the starting state of the runtime-relink capture in
/// [`the runtime relink`](self) below.
const RELINK_DB: &str = r#"
record(calc, "L:A") { field(CALC, "A+1") }
record(calc, "L:B") { field(CALC, "1") }
record(calc, "L:C") { field(CALC, "1") }
"#;

/// C `dbpf` — `dbPutField`, which sends a DBF link field to `dbPutFieldLink`
/// (`dbAccess.c:1261`) and thence to `dbDbAddLink`/`dbDbRemoveLink`.
async fn dbpf(db: &PvDatabase, record: &str, field: &str, text: &str) {
    db.put_record_field_from_ca_no_notify(record, field, EpicsValue::String(text.into()))
        .await
        .unwrap();
}

/// `(grouping, free count)` — the two numbers the C capture pins.
fn partition(db: &PvDatabase) -> (Vec<Vec<String>>, usize) {
    let report = db.lock_set_report();
    (
        report
            .active
            .iter()
            .map(|s| s.members.iter().map(|m| m.to_string()).collect())
            .collect(),
        report.free,
    )
}

const ORACLE_DB: &str = r#"
record(calc, "R:A") { field(INPA, "R:B") field(CALC, "A+1") field(FLNK, "R:B") }
record(calc, "R:B") { field(CALC, "1") }
record(ai,   "R:C") { }
"#;

async fn ioc(db_text: &str) -> std::sync::Arc<PvDatabase> {
    let (db, _) = IocBuilder::new()
        .db_string(db_text, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db
}

/// Member grouping and the active/free accounting, against the capture above.
#[epics_macros_rs::epics_test]
async fn linked_records_share_one_lock_set_and_free_the_spare() {
    let db = ioc(ORACLE_DB).await;
    let report = db.lock_set_report();

    let members: Vec<Vec<String>> = report
        .active
        .iter()
        .map(|s| s.members.iter().map(|m| m.to_string()).collect())
        .collect();
    assert_eq!(
        members,
        vec![
            vec!["R:C".to_string()],
            vec!["R:A".to_string(), "R:B".to_string()]
        ],
        "C merges R:A and R:B through INPA/FLNK and leaves R:C alone, and \
         numbers the ai R:C's set first because it walks record types in order"
    );
    assert_eq!(report.active.len(), 2, "C: Active lockSets: 2");
    assert_eq!(
        report.free, 1,
        "C: Free lockSets: 1 — the merge freed one set"
    );

    for set in &report.active {
        assert_eq!(
            set.refs,
            set.members.len(),
            "an unheld set reports one ref per member, as the capture shows"
        );
        assert!(!set.locked, "nothing holds a set here");
        assert!(
            set.mutex.is_some(),
            "every lock set's mutex must be on the process mutex list, so \
             dblsr and dbLockShowLocked print the same epicsMutexId for it"
        );
    }
}

/// The other side of the same boundary: with records present but `iocInit`
/// not run, C has no lock sets at all, because `dbLockInitRecords` has not
/// run yet. Nothing may create one behind its back.
#[epics_macros_rs::epics_test]
async fn a_loaded_but_uninitialised_database_has_no_lock_sets() {
    use epics_base_rs::server::records::ai::AiRecord;

    let db = PvDatabase::new();
    for name in ["R:A", "R:B", "R:C"] {
        db.add_record(name, Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
    }

    let report = db.lock_set_report();
    assert_eq!(report.active.len(), 0, "C: Active lockSets: 0");
    assert_eq!(report.free, 0, "C: Free lockSets: 0");
    assert!(
        db.lock_set_of("R:A").is_none(),
        "dblsr returns before printing for a record with no lset (dbLock.c:900)"
    );

    // And the pass that C runs at `iocInit` is what creates them.
    db.ioc_init().await;
    assert_eq!(db.lock_set_report().active.len(), 3, "one set per record");
}

/// Every member of one set reaches the SAME set, which is the property the
/// grouping exists for — a write to R:A and a write to R:B are serialised
/// against each other in C and now here.
#[epics_macros_rs::epics_test]
async fn every_member_of_a_set_reaches_that_set() {
    let db = ioc(ORACLE_DB).await;
    let a = db
        .lock_set_of("R:A")
        .expect("R:A has a lock set after init");
    let b = db
        .lock_set_of("R:B")
        .expect("R:B has a lock set after init");
    let c = db
        .lock_set_of("R:C")
        .expect("R:C has a lock set after init");

    assert_eq!(a.id, b.id, "INPA/FLNK merged R:A and R:B into one set");
    assert_ne!(a.id, c.id, "no link reaches R:C");
    assert_eq!(a.members, vec!["R:A".to_string(), "R:B".to_string()]);
    assert_eq!(c.members, vec!["R:C".to_string()]);
}

/// A link that C does NOT merge on. `dbDbInitLink` runs only for a link that
/// resolved locally; a CA target goes to `dbCaAddLink` instead
/// (`dbLink.c:118-128`) even when the name happens to be a local record, so
/// the set must not widen.
#[epics_macros_rs::epics_test]
async fn a_ca_link_to_a_local_record_does_not_merge() {
    let db = ioc(r#"
record(calc, "C:A") { field(INPA, "C:B CA") field(CALC, "A+1") }
record(calc, "C:B") { field(CALC, "1") }
"#)
    .await;
    let report = db.lock_set_report();
    assert_eq!(
        report.active.len(),
        2,
        "a CA link merges nothing, so both records keep their own set"
    );
    assert_eq!(report.free, 0, "nothing merged, so nothing was freed");
}

/// The `+1` C's `dbScanLockMany` adds for its locked list (`dbLock.c:404`),
/// and its absence for a plain `dbScanLock`, which drops its transient
/// reference as soon as it holds the mutex (`:220-222`).
#[epics_macros_rs::epics_test]
async fn an_epoch_adds_one_ref_per_set_and_a_plain_write_adds_none() {
    let db = ioc(ORACLE_DB).await;
    let baseline = db.lock_set_of("R:A").unwrap().refs;
    assert_eq!(baseline, 2, "two members, nothing held");

    {
        let _epoch = db.lock_records(["R:A"]);
        let held = db.lock_set_of("R:A").unwrap();
        assert_eq!(held.refs, baseline + 1, "the locked list holds one ref");
        assert!(held.locked, "the set's mutex cannot be taken right now");
    }
    assert_eq!(db.lock_set_of("R:A").unwrap().refs, baseline);

    {
        let _write = db.lock_record("R:A");
        assert_eq!(
            db.lock_set_of("R:A").unwrap().refs,
            baseline,
            "dbScanLock leaves the count at one-per-member"
        );
    }
}

/// An epoch naming two records of ONE set takes that set once, not twice —
/// `dbScanLockMany` skips the duplicates its sort groups together
/// (`dbLock.c:399-402`).
#[epics_macros_rs::epics_test]
async fn an_epoch_over_two_members_of_one_set_takes_it_once() {
    let db = ioc(ORACLE_DB).await;
    let _epoch = db.lock_records(["R:A", "R:B"]);
    assert_eq!(
        db.lock_set_of("R:A").unwrap().refs,
        3,
        "two members plus ONE locked-list ref, not two"
    );
}

// ---------------------------------------------------------------------------
// The runtime relink.
//
// GROUND TRUTH — the same C `softIoc`, on `RELINK_DB` after `iocInit`, driving
// each edit with `dbpf` and reading `dblsr("*",1)` / `dbLockShowLocked(0)`
// after it. Verbatim, headers and mutex rows elided:
//
// ```text
// epics> dblsr("*",1)                    Active 3 / Free 0
// Lock Set 2 1 members 1 refs / L:A
// Lock Set 3 1 members 1 refs / L:B
// Lock Set 4 1 members 1 refs / L:C
// epics> dbpf("L:A.INPA","L:B")          Active 2 / Free 1
// Lock Set 2 2 members 2 refs / L:A / L:B
// Lock Set 4 1 members 1 refs / L:C
// epics> dbpf("L:A.FLNK","L:B")          Active 2 / Free 1   (unchanged)
// epics> dbpf("L:A.INPA","0")            Active 2 / Free 1   (unchanged)
// epics> dbpf("L:A.FLNK","0")            Active 3 / Free 0
// Lock Set 2 1 members 1 refs / L:A
// Lock Set 4 1 members 1 refs / L:C
// Lock Set 3 1 members 1 refs / L:B
// epics> dbpf("L:A.INPA","L:C")          Active 2 / Free 1
// Lock Set 2 2 members 2 refs / L:A / L:C
// Lock Set 3 1 members 1 refs / L:B
// ```
//
// Four separate facts live in that sequence, and each has a test below: the
// merge keeps `pfirst`'s set (L:A's id 2 survives, L:B's id 3 is freed); a
// second link between records already together changes nothing; removing ONE
// of two links does NOT split, which is C's `goto nosplit` (`dbLock.c:826`);
// and removing the LAST one does, handing the split-off side a set back off
// the free list — id 3 returns, and `Free lockSets` drops to 0. `makeSet`
// appends to `lockSetsActive` (`dbLock.c:95`), so that set prints last.

/// Creating a DB link at runtime merges the two records' sets, and the set the
/// merge empties goes on the free list rather than vanishing.
#[epics_macros_rs::epics_test]
async fn a_link_written_after_ioc_init_merges_the_two_sets() {
    let db = ioc(RELINK_DB).await;
    assert_eq!(
        partition(&db).1,
        0,
        "three records, three sets, nothing free"
    );
    let a_before = db.lock_set_of("L:A").unwrap().id;

    dbpf(&db, "L:A", "INPA", "L:B").await;

    let (members, free) = partition(&db);
    assert_eq!(
        members,
        vec![
            vec!["L:A".to_string(), "L:B".to_string()],
            vec!["L:C".to_string()]
        ]
    );
    assert_eq!(free, 1, "C: Free lockSets: 1");
    assert_eq!(
        db.lock_set_of("L:A").unwrap().id,
        a_before,
        "C's dbLockSetMerge keeps pfirst's set, and pfirst is the record whose \
         link moved"
    );
    assert_eq!(db.lock_set_of("L:B").unwrap().id, a_before);
}

/// A second link between records that are already one set is C's `if(A==B)
/// return;` (`dbLock.c:612`): no merge, no free-list movement, no new id.
#[epics_macros_rs::epics_test]
async fn a_second_link_between_the_same_two_records_changes_nothing() {
    let db = ioc(RELINK_DB).await;
    dbpf(&db, "L:A", "INPA", "L:B").await;
    let before = partition(&db);
    let id = db.lock_set_of("L:A").unwrap().id;

    dbpf(&db, "L:A", "FLNK", "L:B").await;

    assert_eq!(partition(&db), before, "already merged: nothing to do");
    assert_eq!(db.lock_set_of("L:A").unwrap().id, id);
}

/// C's `goto nosplit` (`dbLock.c:826`): the breadth-first walk from the former
/// target still reaches the record that held the link, so removing one of two
/// links between them creates no set.
#[epics_macros_rs::epics_test]
async fn removing_one_of_two_links_does_not_split_the_set() {
    let db = ioc(RELINK_DB).await;
    dbpf(&db, "L:A", "INPA", "L:B").await;
    dbpf(&db, "L:A", "FLNK", "L:B").await;
    let before = partition(&db);

    dbpf(&db, "L:A", "INPA", "0").await;

    assert_eq!(
        partition(&db),
        before,
        "FLNK still joins them, so the component is unchanged"
    );
}

/// Removing the LAST link does split, and the side that leaves takes a set off
/// the free list — C `dbLockSetSplit`'s `makeSet()` (`dbLock.c:797`), which is
/// why `Free lockSets` goes back to 0 rather than staying at 1.
#[epics_macros_rs::epics_test]
async fn removing_the_last_link_splits_and_reuses_a_freed_set() {
    let db = ioc(RELINK_DB).await;
    let a_id = db.lock_set_of("L:A").unwrap().id;
    let b_id = db.lock_set_of("L:B").unwrap().id;
    dbpf(&db, "L:A", "INPA", "L:B").await;
    dbpf(&db, "L:A", "FLNK", "L:B").await;
    dbpf(&db, "L:A", "INPA", "0").await;
    assert_eq!(partition(&db).1, 1, "one set is on the free list");

    dbpf(&db, "L:A", "FLNK", "0").await;

    let (members, free) = partition(&db);
    assert_eq!(
        members,
        vec![
            vec!["L:A".to_string()],
            vec!["L:C".to_string()],
            vec!["L:B".to_string()]
        ],
        "C lists the set makeSet took back off the free list last"
    );
    assert_eq!(free, 0, "C: Free lockSets: 0 — makeSet took the spare back");
    assert_eq!(db.lock_set_of("L:A").unwrap().id, a_id, "L:A keeps its set");
    assert_eq!(
        db.lock_set_of("L:B").unwrap().id,
        b_id,
        "the split-off side gets the freed set back, id and mutex intact"
    );
}

/// Retarget: one edit that is a split and a merge at once. The former target
/// leaves, the new one joins, and the record holding the link keeps its set.
#[epics_macros_rs::epics_test]
async fn retargeting_a_link_moves_the_old_target_out_and_the_new_one_in() {
    let db = ioc(RELINK_DB).await;
    dbpf(&db, "L:A", "INPA", "L:B").await;

    dbpf(&db, "L:A", "INPA", "L:C").await;

    let (members, free) = partition(&db);
    assert_eq!(
        members,
        vec![
            vec!["L:A".to_string(), "L:C".to_string()],
            vec!["L:B".to_string()]
        ]
    );
    assert_eq!(free, 1);
}

/// The relink is symmetric, because C's merge is: `dbLockSetMerge` puts both
/// endpoints behind one mutex whichever record's field was written, and
/// `dbLockSetSplit` walks `bklnk` as well as the record's own links.
#[epics_macros_rs::epics_test]
async fn a_link_written_on_the_target_side_merges_the_same_way() {
    let db = ioc(RELINK_DB).await;
    dbpf(&db, "L:B", "INPA", "L:A").await;

    let (members, free) = partition(&db);
    assert_eq!(
        members,
        vec![
            vec!["L:B".to_string(), "L:A".to_string()],
            vec!["L:C".to_string()]
        ],
        "L:B's set survives and L:A's list is appended to it"
    );
    assert_eq!(free, 1);
    assert_eq!(
        db.lock_set_of("L:B").unwrap().id,
        db.lock_set_of("L:A").unwrap().id
    );
}

/// The point of the whole facility, stated as locking rather than as a report:
/// two records joined at runtime must now serialise against each other, which
/// means ONE set is taken for the pair and not two.
#[epics_macros_rs::epics_test]
async fn records_joined_at_runtime_are_locked_as_one_set() {
    let db = ioc(RELINK_DB).await;
    {
        let _epoch = db.lock_records(["L:A", "L:B"]);
        assert_eq!(db.lock_set_of("L:A").unwrap().refs, 2, "1 member + 1 ref");
        assert_eq!(db.lock_set_of("L:B").unwrap().refs, 2, "its own set");
    }

    dbpf(&db, "L:A", "INPA", "L:B").await;

    let _epoch = db.lock_records(["L:A", "L:B"]);
    assert_eq!(
        db.lock_set_of("L:A").unwrap().refs,
        3,
        "two members plus ONE locked-list ref: dbScanLockMany saw one set, not \
         two, so a write to L:A and a write to L:B are now serialised"
    );
}

/// A link field written while the database is still loading merges nothing:
/// C reaches `dbLockSetMerge` only from `dbDbInitLink`/`dbDbAddLink`, and
/// neither can run before `dbLockInitRecords` has given the records a
/// `lockRecord` to merge. The put itself gives neither record a set.
#[epics_macros_rs::epics_test]
async fn a_link_written_before_ioc_init_merges_nothing() {
    use epics_base_rs::server::records::calc::CalcRecord;

    let db = PvDatabase::new();
    for name in ["L:A", "L:B"] {
        db.add_record(name, Box::new(CalcRecord::new("A")))
            .await
            .unwrap();
    }
    db.put_pv_no_process("L:A.INPA", EpicsValue::String("L:B".into()))
        .await
        .unwrap();

    assert_eq!(partition(&db), (vec![], 0));

    db.ioc_init().await;
    assert_eq!(
        partition(&db).0,
        vec![vec!["L:A".to_string(), "L:B".to_string()]],
        "and the init pass then merges them, link text and all"
    );
}

/// Bypass regression — record deletion. C `dbDeleteRecord` frees the record's
/// `lockRecord`, so the set loses a member and what it was holding together
/// falls apart.
#[epics_macros_rs::epics_test]
async fn deleting_a_record_removes_it_from_its_set_and_splits_what_it_joined() {
    let db = ioc(r#"
record(calc, "D:A") { field(INPA, "D:MID") field(CALC, "A") }
record(calc, "D:MID") { field(CALC, "1") }
record(calc, "D:Z") { field(INPA, "D:MID") field(CALC, "A") }
"#)
    .await;
    assert_eq!(
        partition(&db).0,
        vec![vec![
            "D:Z".to_string(),
            "D:A".to_string(),
            "D:MID".to_string()
        ]],
        "D:MID joins all three; D:Z's INPA merges D:A's set into D:Z's"
    );

    assert!(db.remove_record("D:MID").await);

    // Sorted, because which component keeps the old id and which takes one off
    // the free list decides the listing order, and C has no `dbDeleteRecord`
    // after `iocInit` to pin that against. The grouping is the claim.
    let mut members = partition(&db).0;
    members.sort();
    assert_eq!(
        members,
        vec![vec!["D:A".to_string()], vec!["D:Z".to_string()]],
        "the record that joined them is gone, and so is its membership"
    );
    assert!(
        db.lock_set_of("D:MID").is_none(),
        "a deleted record must leave the partition, not keep a set alive"
    );
}

/// The same through the alias alone: what reached the record by it no longer
/// does, by either kind of link, and the record stays.
#[epics_macros_rs::epics_test]
async fn deleting_an_alias_splits_what_linked_through_it() {
    let db = ioc(r#"
record(calc, "E:A") { field(FLNK, "E:ALT") field(CALC, "1") }
record(calc, "E:B") { field(CALC, "VAL+1") alias("E:ALT") }
record(calc, "E:C") { field(INPA, "E:ALT PP") field(CALC, "A") }
"#)
    .await;
    assert_eq!(partition(&db).0.len(), 1, "the alias joins all three");
    let runs = || db.get_pv("E:B").unwrap();
    db.process_record("E:A").await.unwrap();
    db.process_record("E:C").await.unwrap();
    assert_eq!(runs(), EpicsValue::Double(2.0));

    assert!(db.remove_record("E:ALT").await);

    assert_eq!(partition(&db).0.len(), 3, "each is alone again");
    db.process_record("E:A").await.unwrap();
    let _ = db.process_record("E:C").await;
    assert_eq!(runs(), EpicsValue::Double(2.0));
    db.process_record("E:B").await.unwrap();
    assert_eq!(runs(), EpicsValue::Double(3.0));
}

/// Bypass regression — a record created after `iocInit` gets a set of its own
/// and merges through its links, in both directions.
#[epics_macros_rs::epics_test]
async fn a_record_added_after_ioc_init_joins_the_set_its_links_reach() {
    use epics_base_rs::server::records::calc::CalcRecord;

    let db = ioc(RELINK_DB).await;
    db.add_record("L:NEW", Box::new(CalcRecord::new("A")))
        .await
        .unwrap();
    assert_eq!(
        partition(&db).0.len(),
        4,
        "its own set, as createLockRecord gives"
    );

    dbpf(&db, "L:NEW", "INPA", "L:A").await;
    assert_eq!(
        db.lock_set_of("L:NEW").unwrap().members,
        vec!["L:NEW".to_string(), "L:A".to_string()]
    );
}

/// An alias registered after iocInit merges nothing: the link naming it was
/// made a CA link at iocInit, and C decides that once (`dbLink.c:96-100`),
/// as for a record added later.
#[epics_macros_rs::epics_test]
async fn an_alias_registered_after_ioc_init_leaves_the_link_ca() {
    let db = ioc(r#"
record(calc, "A:SRC") { field(INPA, "A:NICK") field(CALC, "A") }
record(calc, "A:REAL") { field(CALC, "1") }
"#)
    .await;
    let apart = vec![vec!["A:SRC".to_string()], vec!["A:REAL".to_string()]];
    assert_eq!(partition(&db).0, apart, "A:NICK names no record yet");

    db.add_alias("A:NICK", "A:REAL").await.unwrap();

    assert_eq!(partition(&db).0, apart);
}

/// C `dbScanLock(precord)` reaches the set through `precord->lset`, so the
/// gate a caller takes with the record in hand and the set `dblsr` reports for
/// its name are one thing, not two that have to be kept in step.
///
/// The three boundaries are the three states of the cell: minted for an
/// unlinked record, moved by a merge, moved back by a split. A test that only
/// checked the first would pass with a record that kept the set it was born
/// in.
#[epics_macros_rs::epics_test]
async fn an_instance_gate_follows_the_record_through_a_relink() {
    let db = ioc(RELINK_DB).await;
    let a = db.get_record("L:A").expect("L:A");

    {
        let _gate = db.lock_instance(&a);
        assert!(db.lock_set_of("L:A").unwrap().locked, "L:A's own set");
        assert!(
            !db.lock_set_of("L:B").unwrap().locked,
            "unlinked records do not share a set"
        );
    }

    // Written on the B side ON PURPOSE. The seed of a relink keeps the set it
    // was already in, so a link written on L:A would leave L:A exactly where
    // it was and a stale cell would still take the right mutex. Seeding from
    // L:B is what forces L:A to move.
    dbpf(&db, "L:B", "INPA", "L:A").await;
    {
        let _gate = db.lock_instance(&a);
        assert!(
            db.lock_set_of("L:B").unwrap().locked,
            "the merge moved L:A behind L:B's mutex, and the record's own \
             cell is what the merge moved"
        );
    }

    dbpf(&db, "L:B", "INPA", "").await;
    {
        let _gate = db.lock_instance(&a);
        assert!(
            db.lock_set_of("L:A").unwrap().locked,
            "the split gave L:A a set of its own, through the same cell"
        );
        assert!(
            !db.lock_set_of("L:B").unwrap().locked,
            "and left it holding nothing of L:B's"
        );
    }
}

/// The other half of the same invariant: `lock_instance` finds the set in the
/// record and `lock_record` in the registry, and two different ones would let
/// two gates on ONE record run at once.
#[epics_macros_rs::epics_test]
async fn a_name_gate_and_an_instance_gate_name_one_set_in_either_order() {
    let db = ioc(RELINK_DB).await;

    let a = db.get_record("L:A").expect("L:A");
    let by_instance = db.lock_set_of("L:A").unwrap().id;
    drop(db.lock_instance(&a));
    drop(db.lock_record("L:A"));
    assert_eq!(db.lock_set_of("L:A").unwrap().id, by_instance);

    let c = db.get_record("L:C").expect("L:C");
    let by_name = db.lock_set_of("L:C").unwrap().id;
    drop(db.lock_record("L:C"));
    drop(db.lock_instance(&c));
    assert_eq!(db.lock_set_of("L:C").unwrap().id, by_name);
}

/// Member ORDER, which is C's `lockRecordList` order and what `dblsr` prints:
/// sets minted in `forEachRecord` order (record types, then load order), and
/// every merge appending the moved set's list to the survivor's
/// (`dbLock.c:619-623`).
///
/// GROUND TRUTH — the C `softIoc` on `MERGE_ORDER_DB`, `dblsr` at level 1
/// after `iocInit` and after each `dbpf`, headers and mutex rows elided:
///
/// ```text
/// epics> dblsr("*",1)
/// M:Q M:Z M:B M:Y M:A / M:SOLO / L:A / L:B / L:C / L:D L:E / S:D S:C S:A S:B
/// epics> dbpf("L:B.INPA","L:A")
/// epics> dblsr("L:A",1)          L:B L:A
/// epics> dbpf("L:C.INPA","L:D")
/// epics> dblsr("L:C",1)          L:C L:D L:E
/// epics> dbpf("L:A.INPB","L:C")
/// epics> dblsr("L:A",1)          L:B L:A L:C L:D L:E
/// epics> dbpf("S:A.INPA","0")
/// epics> dblsr("S:A",1)          S:A
/// epics> dblsr("S:B",1)          S:B S:C S:D
/// ```
const MERGE_ORDER_DB: &str = r#"
record(calc, "M:Z") { field(INPA, "M:B") field(INPB, "M:Y") field(CALC, "1") }
record(calc, "M:B") { field(CALC, "1") }
record(ao,   "M:Y") { field(DOL, "M:A") }
record(ai,   "M:A") { }
record(ai,   "M:Q") { field(FLNK, "M:Z") }
record(calc, "M:SOLO") { field(CALC, "1") }
record(calc, "L:A") { field(CALC, "A+1") }
record(calc, "L:B") { field(CALC, "1") }
record(calc, "L:C") { field(CALC, "1") }
record(calc, "L:D") { field(INPA, "L:E") field(CALC, "1") }
record(calc, "L:E") { field(CALC, "1") }
record(calc, "S:A") { field(INPA, "S:B") field(CALC, "1") }
record(calc, "S:B") { field(CALC, "1") }
record(calc, "S:C") { field(INPA, "S:B") field(CALC, "1") }
record(calc, "S:D") { field(INPA, "S:C") field(CALC, "1") }
"#;

#[epics_macros_rs::epics_test]
async fn lock_set_members_are_listed_in_c_merge_order() {
    let db = ioc(MERGE_ORDER_DB).await;
    let members = |r: &str| db.lock_set_of(r).expect("a set").members;

    assert_eq!(
        partition(&db).0,
        vec![
            names(&["M:Q", "M:Z", "M:B", "M:Y", "M:A"]),
            names(&["M:SOLO"]),
            names(&["L:A"]),
            names(&["L:B"]),
            names(&["L:C"]),
            names(&["L:D", "L:E"]),
            names(&["S:D", "S:C", "S:A", "S:B"]),
        ]
    );

    dbpf(&db, "L:B", "INPA", "L:A").await;
    assert_eq!(members("L:A"), names(&["L:B", "L:A"]));
    dbpf(&db, "L:C", "INPA", "L:D").await;
    assert_eq!(members("L:C"), names(&["L:C", "L:D", "L:E"]));
    dbpf(&db, "L:A", "INPB", "L:C").await;
    assert_eq!(members("L:A"), names(&["L:B", "L:A", "L:C", "L:D", "L:E"]));

    // The side that leaves is C's breadth-first walk from the old target,
    // each record's own links before the ones naming it (`dbLock.c:717-773`).
    dbpf(&db, "S:A", "INPA", "0").await;
    assert_eq!(members("S:A"), names(&["S:A"]));
    assert_eq!(members("S:B"), names(&["S:B", "S:C", "S:D"]));
}

fn names(list: &[&str]) -> Vec<String> {
    list.iter().map(|n| n.to_string()).collect()
}

/// `(id, members)` of every active set, in the order `dblsr` lists them.
fn listing(db: &PvDatabase) -> Vec<(u64, Vec<String>)> {
    db.lock_set_report()
        .active
        .iter()
        .map(|s| (s.id, s.members.iter().map(|m| m.to_string()).collect()))
        .collect()
}

/// A split walks each record's `bklnk` in the order the links were added
/// (`dbDbLink.c:106`, `:121`), so a link written at runtime is walked after
/// every link `iocInit` opened, whatever the two source records' load order.
///
/// GROUND TRUTH — the C `softIoc` on `BACKLINK_DB`, headers and mutex rows
/// elided:
///
/// ```text
/// epics> dblsr("*",1)                    Active 2 / Free 2
/// Lock Set 3 1 members 1 refs / B:E
/// Lock Set 5 3 members 3 refs / B:L B:K B:O
/// epics> dbpf("B:E.INPA","B:O")          Active 1 / Free 3
/// Lock Set 3 4 members 4 refs / B:E B:L B:K B:O
/// epics> dbpf("B:K.INPA","0")            Active 2 / Free 2
/// Lock Set 3 1 members 1 refs / B:K
/// Lock Set 4 3 members 3 refs / B:O B:L B:E
/// ```
const BACKLINK_DB: &str = r#"
record(calc, "B:K") { field(INPA, "B:O") field(CALC, "1") }
record(calc, "B:E") { field(CALC, "1") }
record(calc, "B:O") { field(CALC, "1") }
record(calc, "B:L") { field(INPA, "B:O") field(CALC, "1") }
"#;

#[epics_macros_rs::epics_test]
async fn a_split_walks_back_links_in_the_order_they_were_added() {
    let db = ioc(BACKLINK_DB).await;
    dbpf(&db, "B:E", "INPA", "B:O").await;
    assert_eq!(
        listing(&db),
        vec![(3, names(&["B:E", "B:L", "B:K", "B:O"]))]
    );

    dbpf(&db, "B:K", "INPA", "0").await;

    assert_eq!(
        listing(&db),
        vec![(3, names(&["B:K"])), (4, names(&["B:O", "B:L", "B:E"])),],
        "B:E's link was added after B:L's, so C walks it last"
    );
    assert_eq!(db.lock_set_report().free, 2);
}

/// A retarget is `dbPutFieldLink`'s two steps, the split from the old target
/// and then the merge with the new one (`dbAccess.c:1170`, `:1208`). When the
/// new target is on the side the split took away, the merge appends that
/// side back in its breadth-first order, and the set `makeSet` handed it goes
/// to the tail of the free list — which decides the id the next split gets.
///
/// GROUND TRUTH — the C `softIoc` on `RETARGET_DB`, headers and mutex rows
/// elided:
///
/// ```text
/// epics> dblsr("*",1)                    Active 2 / Free 2
/// Lock Set 3 3 members 3 refs / P:K P:Y P:O
/// Lock Set 5 1 members 1 refs / P:Z
/// epics> dbpf("P:K.INPA","P:Y")          Active 2 / Free 2
/// Lock Set 3 3 members 3 refs / P:K P:O P:Y
/// Lock Set 5 1 members 1 refs / P:Z
/// epics> dbpf("P:Z.INPA","P:K")          Active 1 / Free 3
/// Lock Set 5 4 members 4 refs / P:Z P:K P:O P:Y
/// epics> dbpf("P:Z.INPA","0")            Active 2 / Free 2
/// Lock Set 5 1 members 1 refs / P:Z
/// Lock Set 2 3 members 3 refs / P:K P:Y P:O
/// ```
const RETARGET_DB: &str = r#"
record(calc, "P:Y") { field(INPA, "P:O") field(CALC, "1") }
record(calc, "P:K") { field(INPA, "P:O") field(CALC, "1") }
record(calc, "P:O") { field(CALC, "1") }
record(calc, "P:Z") { field(CALC, "1") }
"#;

#[epics_macros_rs::epics_test]
async fn a_retarget_splits_from_the_old_target_before_it_merges() {
    let db = ioc(RETARGET_DB).await;
    assert_eq!(
        listing(&db),
        vec![(3, names(&["P:K", "P:Y", "P:O"])), (5, names(&["P:Z"]))]
    );

    dbpf(&db, "P:K", "INPA", "P:Y").await;
    assert_eq!(
        listing(&db),
        vec![(3, names(&["P:K", "P:O", "P:Y"])), (5, names(&["P:Z"]))],
        "the split took P:O P:Y away and the merge appended them back"
    );
    assert_eq!(db.lock_set_report().free, 2);

    dbpf(&db, "P:Z", "INPA", "P:K").await;
    assert_eq!(
        listing(&db),
        vec![(5, names(&["P:Z", "P:K", "P:O", "P:Y"]))]
    );
    assert_eq!(db.lock_set_report().free, 3);

    dbpf(&db, "P:Z", "INPA", "0").await;
    assert_eq!(
        listing(&db),
        vec![(5, names(&["P:Z"])), (2, names(&["P:K", "P:Y", "P:O"]))],
        "set 4 went back on the free list behind set 2, so the split gets 2"
    );
    assert_eq!(db.lock_set_report().free, 2);
}

/// The two other ends of a link put's pair: a rewrite to the SAME target,
/// whose split side the merge folds straight back (so it moves to the end of
/// the list, and the set `makeSet` lent it goes to the tail of the free list),
/// and a retarget onto a record the split leaves behind (so the merge is
/// `dbLockSetMerge`'s `A==B` no-op and the split side keeps its new set).
///
/// GROUND TRUTH — the C `softIoc` on `PAIR_ENDS_DB`, headers and mutex rows
/// elided:
///
/// ```text
/// epics> dblsr("*",1)                    Active 3 / Free 3
/// Lock Set 2 / Q:K Q:O Q:X    Lock Set 5 / Q:F Q:G    Lock Set 7 / Q:H
/// epics> dbpf("Q:K.INPA","Q:O")          Active 3 / Free 3
/// Lock Set 2 / Q:K Q:X Q:O    Lock Set 5 / Q:F Q:G    Lock Set 7 / Q:H
/// epics> dbpf("Q:K.INPA","Q:X")          Active 4 / Free 2
/// Lock Set 2 / Q:K Q:X    Lock Set 5 / Q:F Q:G    Lock Set 7 / Q:H
/// Lock Set 4 / Q:O
/// epics> dbpf("Q:H.INPA","Q:F")          Active 3 / Free 3
/// Lock Set 2 / Q:K Q:X    Lock Set 7 / Q:H Q:F Q:G    Lock Set 4 / Q:O
/// epics> dbpf("Q:H.INPA","0")            Active 4 / Free 2
/// Lock Set 2 / Q:K Q:X    Lock Set 7 / Q:H    Lock Set 4 / Q:O
/// Lock Set 6 / Q:F Q:G
/// ```
const PAIR_ENDS_DB: &str = r#"
record(calc, "Q:K") { field(INPA, "Q:O") field(INPB, "Q:X") field(CALC, "1") }
record(calc, "Q:O") { field(CALC, "1") }
record(calc, "Q:X") { field(CALC, "1") }
record(calc, "Q:F") { field(INPA, "Q:G") field(CALC, "1") }
record(calc, "Q:G") { field(CALC, "1") }
record(calc, "Q:H") { field(CALC, "1") }
"#;

#[epics_macros_rs::epics_test]
async fn a_rewrite_to_the_same_target_still_splits_and_merges() {
    let db = ioc(PAIR_ENDS_DB).await;

    dbpf(&db, "Q:K", "INPA", "Q:O").await;
    assert_eq!(
        listing(&db),
        vec![
            (2, names(&["Q:K", "Q:X", "Q:O"])),
            (5, names(&["Q:F", "Q:G"])),
            (7, names(&["Q:H"])),
        ]
    );
    assert_eq!(db.lock_set_report().free, 3);

    dbpf(&db, "Q:K", "INPA", "Q:X").await;
    assert_eq!(
        listing(&db),
        vec![
            (2, names(&["Q:K", "Q:X"])),
            (5, names(&["Q:F", "Q:G"])),
            (7, names(&["Q:H"])),
            (4, names(&["Q:O"])),
        ],
        "the same-target rewrite sent set 3 behind 4, so this split gets 4"
    );
    assert_eq!(db.lock_set_report().free, 2);

    dbpf(&db, "Q:H", "INPA", "Q:F").await;
    dbpf(&db, "Q:H", "INPA", "0").await;
    assert_eq!(
        listing(&db),
        vec![
            (2, names(&["Q:K", "Q:X"])),
            (7, names(&["Q:H"])),
            (4, names(&["Q:O"])),
            (6, names(&["Q:F", "Q:G"])),
        ]
    );
    assert_eq!(db.lock_set_report().free, 2);
}

/// `$` is taken on a `DBF_STRING` alone (`dbChannel.c:486-503`), and an array
/// field's type is its FTVL's: the last one stored before `iocInit` decides
/// whether the reader shares the array's set, as C `dblsr` shows for the
/// STRING ones, or reads it over CA.
#[epics_macros_rs::epics_test]
async fn a_long_string_link_joins_by_the_last_loaded_element_type() {
    let mut wrong = Vec::new();
    for (rtype, selector, field) in [
        ("waveform", "FTVL", "VAL"),
        ("aai", "FTVL", "VAL"),
        ("aao", "FTVL", "VAL"),
        ("subArray", "FTVL", "VAL"),
        ("aSub", "FTA", "A"),
        ("aSub", "FTVA", "VALA"),
    ] {
        for types in [
            &["STRING"][..],
            &["CHAR"],
            &["CHAR", "STRING"],
            &["STRING", "CHAR"],
        ] {
            let array: String = types
                .iter()
                .map(|t| format!("record({rtype}, \"arr\") {{ field({selector}, \"{t}\") }}\n"))
                .collect();
            let reader = format!("record(stringin, \"rd\") {{ field(INP, \"arr.{field}$\") }}\n");
            let db = ioc(&(array + &reader)).await;
            let sets = partition(&db).0;
            if (sets.len() == 1) != types.ends_with(&["STRING"]) {
                wrong.push(format!("{rtype}.{field} {types:?}: {sets:?}"));
            }
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// The same for a type a restore stores ahead of `init_record`, as autosave's
/// first pass does.
#[epics_macros_rs::epics_test]
async fn a_long_string_link_joins_by_the_restored_element_type() {
    use epics_base_rs::server::records::stringin::StringinRecord;
    use epics_base_rs::server::records::waveform::WaveformRecord;
    use epics_base_rs::types::DbFieldType;
    for (loaded, restored) in [(DbFieldType::Char, "STRING"), (DbFieldType::String, "CHAR")] {
        let db = PvDatabase::new();
        db.begin_load().unwrap();
        db.add_record("arr", Box::new(WaveformRecord::new(4, loaded)))
            .await
            .unwrap();
        db.add_record("rd", Box::new(StringinRecord::new("")))
            .await
            .unwrap();
        db.put_pv_static("rd.INP", "arr.VAL$").await.unwrap();
        db.put_pv_static("arr.FTVL", restored).await.unwrap();
        db.ioc_init().await;
        assert_eq!(
            partition(&db).0.len() == 1,
            restored == "STRING",
            "{restored}"
        );
    }
}
