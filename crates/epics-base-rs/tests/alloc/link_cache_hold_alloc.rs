//! A `dbCommon` link's parse is built before the record's hold and the one it
//! replaces is dropped after it, as C `dbPutFieldLink` parses ahead of
//! `dbScanLock` (`dbAccess.c:1101`, `:1123`): the hold only moves pointers.
//! Counted with the alloc binary's allocator on the calling thread.

use std::collections::HashMap;
use std::sync::Arc;

use alloc_count::thread;
use epics_base_rs::error::CaResult;
use epics_base_rs::server::database::{LinkHolder, LinkOpen, LinkRef, LinkSet, PvDatabase};
use epics_base_rs::server::device_support::{DeviceSupport, PropertyPost};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{DbLinkType, DevSup, Dset, Record, RecordCell};
use epics_base_rs::types::EpicsValue;

/// Whether this thread holds a record now.
fn holding() -> bool {
    RecordCell::live_borrows_on_this_thread() > 0
}

/// (allocations, frees, allocations under a hold, frees under a hold) made
/// by `f` on this thread; a realloc is an allocation, not a free.
fn counted<T>(f: impl FnOnce() -> T) -> (T, [u64; 4]) {
    let window = thread::open_split(holding);
    let out = f();
    (out, stop(window))
}

fn stop(window: thread::Window) -> [u64; 4] {
    let (all, held) = window.close_split();
    assert!(
        epics_base_rs::runtime::task::in_test_ioc_thread(),
        "counted off an IOC thread"
    );
    [all.allocs, all.deallocs, held.allocs, held.deallocs]
}

async fn ioc(db: &str) -> Arc<PvDatabase> {
    IocBuilder::new()
        .db_string(db, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap()
        .0
}

/// The counter tells a hold from the rest; without it the tests below would
/// pass on nothing.
#[test]
fn the_counter_sees_an_allocation_under_a_hold() {
    epics_base_rs::runtime::task::test_ioc_thread(|| {
        epics_base_rs::runtime::task::test_block_on(
            the_counter_sees_an_allocation_under_a_hold_body(),
        )
    });
}

async fn the_counter_sees_an_allocation_under_a_hold_body() {
    let db = ioc(r#"record(ao, "AO") {}"#).await;
    let rec = db.get_record("AO").unwrap();
    let (_, [allocs, _, held, _]) = counted(|| {
        let _inst = rec.write();
        drop(Vec::<u8>::with_capacity(8));
    });
    assert_eq!((allocs, held), (1, 1));
}

/// A link set that leaves a link whose name starts with `R` with none, as
/// pvxs's open of a `local:true` link it cannot fulfil does
/// (`pvalink_lset.cpp:70-75`), and serves the rest.
struct RefusesR;

#[async_trait::async_trait]
impl LinkSet for RefusesR {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        false
    }
    async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        None
    }
    fn open_link(&self, _: LinkHolder<'_>, link: LinkRef<'_>) -> LinkOpen {
        if link.name.starts_with(b"R") {
            LinkOpen::NoLset
        } else {
            LinkOpen::Lset
        }
    }
}

async fn relinked() -> Arc<PvDatabase> {
    IocBuilder::new()
        .register_link_type("pva", |db| async move {
            db.register_link_set("pva", Arc::new(RefusesR)).await;
            Vec::new()
        })
        .db_string(
            r#"
record(ao, "AO") { field(OUT, "OLD:TARGET.VAL PP") }
record(calc, "CALC") { field(INPA, "OLD:TARGET NPP") }
record(ao, "OLD:TARGET") {}
record(ao, "NEW:TARGET") {}
record(ao, "PVA") { field(OUT, {pva:"A"}) }
record(ao, "PVA2") { field(OUT, {pva:"A"}) }
record(calc, "CALCPVA") { field(INPA, {pva:"A"}) }
record(calc, "CALCPVA2") { field(INPA, {pva:"A"}) }
"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap()
        .0
}

/// `[allocs, frees, held allocs, held frees]` of one change of `rec`'s
/// link `field` to `text`, by a put or by the record's own post, with the
/// links `rec` held before it kept alive across it when `keep`.
async fn change(
    db: &PvDatabase,
    rec: &str,
    field: &str,
    text: &str,
    post: bool,
    keep: bool,
) -> [u64; 4] {
    let kept = keep.then(|| db.record_held_links(rec));
    let value = EpicsValue::String(text.into());
    let writes = vec![(field.to_string(), value.clone())];
    let window = thread::open_split(holding);
    if post {
        let post = PropertyPost {
            writes,
            post_field: "VAL".into(),
        };
        db.post_property(rec, post).unwrap();
    } else {
        db.put_pv_no_process(&format!("{rec}.{field}"), value)
            .await
            .unwrap();
    }
    let counts = stop(window);
    drop(kept);
    counts
}

/// `dbPutFieldLink` parses before `dbScanLock` (`dbAccess.c:1101`, `:1123`),
/// and a record's own post changes a link as a put does: the link a change
/// removes, and the one its open left with no lset, are freed after the
/// hold. The rest of a change frees what it frees under its holds whatever
/// the link, so the counts are compared against changes that free no link
/// there: one whose old links are kept alive, one whose open is served.
#[test]
fn a_link_change_frees_no_link_under_the_hold() {
    epics_base_rs::runtime::task::test_ioc_thread(|| {
        epics_base_rs::runtime::task::test_block_on(
            a_link_change_frees_no_link_under_the_hold_body(),
        )
    });
}

async fn a_link_change_frees_no_link_under_the_hold_body() {
    let db = relinked().await;
    for (post, rec, pva, field) in [
        (false, "AO", ["PVA", "PVA2"], "OUT"),
        (true, "CALC", ["CALCPVA", "CALCPVA2"], "INPA"),
    ] {
        let mut held = Vec::new();
        let mut frees = Vec::new();
        for keep in [true, false] {
            for text in ["NEW:TARGET NPP", "OLD:TARGET NPP"] {
                let [_, f, _, h] = change(&db, rec, field, text, post, keep).await;
                frees.push(f);
                held.push(h);
            }
        }
        assert_eq!(
            held[..2],
            held[2..],
            "{rec}: held frees, old links kept vs not"
        );
        assert!(
            frees[2] > frees[0],
            "{rec}: the old link is freed in the window"
        );

        // Off a device link a change over a link its lset left with none is
        // refused (`dbLinkIsDefined`), so both are changed from a served one.
        let mut held = Vec::new();
        for (pva, text) in pva.into_iter().zip([r#"{pva:"CB"}"#, r#"{pva:"RB"}"#]) {
            change(&db, pva, field, r#"{pva:"BB"}"#, post, false).await;
            held.push(change(&db, pva, field, text, post, false).await[3]);
        }
        assert_eq!(
            held[0], held[1],
            "{rec}: held frees, served vs left with no lset"
        );
    }
    // A processed CALC holds INPA's multi-input entry, which leaves with the
    // change too.
    let mut held = Vec::new();
    let mut frees = Vec::new();
    for processed in [false, true] {
        for text in ["NEW:TARGET NPP", "OLD:TARGET NPP"] {
            if processed {
                db.process_record("CALC").await.unwrap();
            }
            let [_, f, _, h] = change(&db, "CALC", "INPA", text, true, false).await;
            frees.push(f);
            held.push(h);
        }
    }
    assert_eq!(
        held[..2],
        held[2..],
        "CALC: held frees, entry filled vs not"
    );
    assert!(
        frees[2] > frees[0],
        "CALC: the entry is freed in the window"
    );
}

static HW: [DevSup; 1] = [DevSup {
    name: "devAcalcoutHw",
    choice: "Hw",
    link_type: DbLinkType::InstIo,
    dset: Dset::new(6, &[2, 4], true),
}];

struct Hw;

impl DeviceSupport for Hw {
    fn dtyp(&self) -> &str {
        "Hw"
    }
    fn write(&mut self, _: &mut dyn Record) -> CaResult<()> {
        Ok(())
    }
}

/// A hardware link a record type keeps in its own slot stays stored across
/// the change's removal, so the store that replaces it frees it: after the
/// hold, as any other link the change takes off.
#[test]
fn a_hardware_link_change_frees_no_link_under_the_hold() {
    epics_base_rs::runtime::task::test_ioc_thread(|| {
        epics_base_rs::runtime::task::test_block_on(
            a_hardware_link_change_frees_no_link_under_the_hold_body(),
        )
    });
}

async fn a_hardware_link_change_frees_no_link_under_the_hold_body() {
    use epics_base_rs::server::records::acalcout::AcalcoutRecord;
    let db = IocBuilder::new()
        .register_record_type("acalcout", || Box::new(AcalcoutRecord::new()))
        .register_dynamic_device_support(&[("acalcout", &HW)], |ctx| {
            (ctx.dtyp == "Hw").then(|| Box::new(Hw) as Box<dyn DeviceSupport>)
        })
        .db_string(
            r#"record(acalcout, "AC") { field(DTYP, "Hw") field(OUT, "@a") }"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap()
        .0;
    let mut held = Vec::new();
    for keep in [true, false] {
        for text in ["@b", "@a"] {
            held.push(change(&db, "AC", "OUT", text, false, keep).await[3]);
        }
    }
    assert_eq!(held[..2], held[2..], "AC: held frees, old link kept vs not");
}

/// iocInit's `dbInitLink` rewrite of a link to a record not in this IOC: the
/// write hold that installs the external parse allocates and frees nothing,
/// so the holds of a pass that rewrites one link cost what the same pass
/// costs with nothing to rewrite.
#[test]
fn iocinit_link_rewrite_allocates_and_frees_nothing_under_the_hold() {
    epics_base_rs::runtime::task::test_ioc_thread(|| {
        epics_base_rs::runtime::task::test_block_on(
            iocinit_link_rewrite_allocates_and_frees_nothing_under_the_hold_body(),
        )
    });
}

/// `AI` with `INP` `inp` and a second record `other`, loaded into a database
/// whose iocInit link pass has not run.
async fn loaded(inp: &str, other: &str) -> Arc<PvDatabase> {
    use epics_base_rs::server::records::ai::AiRecord;
    let db = Arc::new(PvDatabase::new());
    for name in ["AI", other] {
        db.add_record(name, Box::new(AiRecord::new(0.0)))
            .await
            .unwrap();
    }
    db.put_pv_static("AI.INP", inp).await.unwrap();
    db
}

async fn iocinit_link_rewrite_allocates_and_frees_nothing_under_the_hold_body() {
    let rewrites = loaded("ABSENT01", "OTHER001").await;
    let stays = loaded("LOCAL001", "LOCAL001").await;

    let mut held = Vec::new();
    for (db, converted) in [(&rewrites, 1), (&stays, 0)] {
        let window = thread::open_split(holding);
        let n = db.initialize_link_locality().await;
        let [_, _, held_allocs, held_frees] = stop(window);
        assert_eq!(n, converted, "links made external");
        held.push((held_allocs, held_frees));
    }
    assert_eq!(
        held[0], held[1],
        "(allocs, frees) under holds: rewrite vs none"
    );
    assert_eq!(held[0].1, 0, "nothing is freed under a hold");
}
