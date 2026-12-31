//! C `dbNameToAddr` addresses a field by its `dbfType` (`dbAccess.c:636-647`):
//! the declared `DBF_*` code, retyped only by a `SPC_DBADDR` field's
//! `cvt_dbaddr` — never `mapDBFToDBR`'s collapse of it. A menu stays
//! `DBF_MENU`, `DTYP` `DBF_DEVICE`, a link its link class, and a field nothing
//! retypes (`TIME`, `BKPT`, `MLOK`, `calc.RPCL`) `DBF_NOACCESS`. sseq's
//! `DTn`/`LTn` hold the DBR type `dbGetLinkDBFtype` delivers, which C's
//! `init_record` code reaches at the first `special`/`checkLinks`
//! (`sseqRecord.c:1016`, `:1069`), and its step switches have no case for
//! `DBR_NOACCESS` (`:643-705`, `:714-792`), so such a step neither reads nor
//! puts; `devsCalcoutSoft` puts `OSV` to a target
//! whose address is `DBF_STRING` (`devsCalcoutSoft.c:127-134`).

use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::pv::ProcessVariable;
use epics_base_rs::server::records::scalcout::ScalcoutRecord;
use epics_base_rs::server::records::sseq::SseqRecord;
use epics_base_rs::types::EpicsValue;

async fn ioc(db: &str) -> Arc<PvDatabase> {
    let ioc = IocBuilder::new()
        .register_record_type("sseq", || Box::new(SseqRecord::default()))
        .register_record_type("scalcout", || Box::new(ScalcoutRecord::default()))
        .db_string(db, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = ioc.database().clone();
    assert!(ioc.run().await);
    db
}

/// Runs one cycle of `rec` and waits until `done` holds.
async fn run(db: &PvDatabase, rec: &str, done: impl Fn(&PvDatabase) -> bool) {
    db.process_record(rec).await.unwrap();
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while std::time::Instant::now() < deadline {
        if done(db) {
            return;
        }
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
    panic!("{rec} never finished");
}

fn idle(sseq: &'static str) -> impl Fn(&PvDatabase) -> bool {
    move |db| db.get_pv(format!("{sseq}.BUSY")).unwrap() == EpicsValue::Short(0)
}

#[epics_macros_rs::epics_test]
async fn sseq_reports_the_dbr_type_its_links_deliver() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc("record(ai, \"X\") {}\n\
         record(waveform, \"W\") { field(FTVL, \"LONG\") field(NELM, \"8\") }\n\
         record(lso, \"L\") { field(SIZV, \"80\") }\n\
         record(calc, \"C\") {}\n\
         record(sseq, \"SQ\") {\n\
           field(DOL1, \"X.TIME\") field(LNK1, \"X.BKPT\")\n\
           field(DOL2, \"X.SCAN\") field(LNK2, \"X.DTYP\")\n\
           field(DOL3, \"X.INP\") field(LNK3, \"X.FLNK\")\n\
           field(DOL4, \"W.VAL\") field(LNK4, \"X.VAL\")\n\
           field(DOL5, \"X.RTYP\") field(LNK5, \"L.VAL\")\n\
           field(DOL6, \"X.MLOK\") field(LNK6, \"C.RPCL\")\n\
         }\n")
    .await;
    let code = |f: &str| db.get_pv(format!("SQ.{f}")).unwrap();
    // C oracleIoc after a `special` on each link: NOACCESS 17, a menu and
    // `DTYP` ENUM 11, a link field STRING 0, LONG 5, DOUBLE 10.
    let want = [
        ("DT1", 17),
        ("LT1", 17),
        ("DT2", 11),
        ("LT2", 11),
        ("DT3", 0),
        ("LT3", 0),
        ("DT4", 5),
        ("LT4", 10),
        ("DT5", 0),
        ("LT5", 0),
        ("DT6", 17),
        ("LT6", 17),
    ];
    let wrong: Vec<_> = want
        .into_iter()
        .filter(|(field, dbf)| code(field) != EpicsValue::Short(*dbf))
        .map(|(field, dbf)| format!("SQ.{field} = {:?}, C {dbf}", code(field)))
        .collect();
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// `LNK1` to `BKPT`: the destination switch's `default:` puts nothing, so
/// the target refuses nothing and no `LINK` alarm is raised.
#[epics_macros_rs::epics_test]
async fn sseq_puts_nothing_to_a_noaccess_target() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc("record(ai, \"X\") {}\n\
         record(sseq, \"SQ\") { field(DO1, \"5\") field(LNK1, \"X.BKPT\") }\n")
    .await;
    run(&db, "SQ", idle("SQ")).await;
    assert_eq!(db.get_pv("SQ.SEVR").unwrap(), EpicsValue::Short(0));
    assert_eq!(db.get_pv("SQ.STAT").unwrap(), EpicsValue::Short(0));
}

/// `DOL1` from `TIME`: the source switch's `default:` reads nothing, so
/// `DO1` keeps its value and the step's put carries it.
#[epics_macros_rs::epics_test]
async fn sseq_reads_nothing_from_a_noaccess_source() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc("record(ai, \"X\") {}\n\
         record(ao, \"T\") {}\n\
         record(sseq, \"SQ\") { field(DO1, \"5\") field(DOL1, \"X.TIME\") field(LNK1, \"T.VAL\") }\n")
    .await;
    run(&db, "SQ", idle("SQ")).await;
    assert_eq!(db.get_pv("SQ.SEVR").unwrap(), EpicsValue::Short(0));
    assert_eq!(db.get_pv("T.VAL").unwrap(), EpicsValue::Double(5.0));
}

/// C opens a DB link's channel at `iocInit` (`dbDbInitLink`) or at the put
/// that installs it (`dbAddLink`), and reads its address from then on: an
/// mbbo with no states is `DBF_USHORT` there (`mbboRecord.c` `cvt_dbaddr`),
/// so a state named later retypes neither `DT1`/`LT1` nor the step's read.
#[epics_macros_rs::epics_test]
async fn sseq_link_keeps_the_type_its_channel_opened_with() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc("record(mbbo, \"M\") {}\n\
         record(mbbo, \"MP\") {}\n\
         record(sseq, \"SQ\") { field(DO1, \"0\") field(DOL1, \"M.VAL\") field(LNK1, \"MP.VAL\") }\n")
    .await;
    for pv in ["M.ZRST", "MP.ZRST"] {
        db.put_pv(pv, EpicsValue::String("zero".into()))
            .await
            .unwrap();
    }
    let get = |f: &str| db.get_pv(format!("SQ.{f}")).unwrap();
    let opened_ushort = |when: &str| {
        let seen = (get("DT1"), get("LT1"), get("STR1"));
        let want = (
            EpicsValue::Short(4),
            EpicsValue::Short(4),
            EpicsValue::String("0".into()),
        );
        assert_eq!(seen, want, "{when}");
    };
    run(&db, "SQ", idle("SQ")).await;
    opened_ushort("first cycle");
    // A name added moves the name maps; the link still names `M`.
    db.add_pv("OTHER", EpicsValue::Double(0.0)).await.unwrap();
    run(&db, "SQ", idle("SQ")).await;
    opened_ushort("after a name map change");
    // A put of the link opens it again, `M` now `DBF_ENUM`.
    db.put_pv_no_process("SQ.DOL1", EpicsValue::String("M.VAL".into()))
        .await
        .unwrap();
    run(&db, "SQ", idle("SQ")).await;
    assert_eq!(
        (get("DT1"), get("STR1")),
        (EpicsValue::Short(11), EpicsValue::String("zero".into()))
    );
}

/// A `FTVL=STRING` waveform's `VAL` addresses as `DBF_STRING` once its
/// `cvt_dbaddr` has run, so scalcout puts `OSV` there, not `OVAL`.
#[epics_macros_rs::epics_test]
async fn scalcout_puts_its_string_to_a_string_typed_waveform() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc("record(waveform, \"W\") { field(FTVL, \"STRING\") field(NELM, \"2\") }\n\
         record(scalcout, \"S\") { field(AA, \"hello\") field(CALC, \"AA\") field(OUT, \"W.VAL\") }\n")
    .await;
    run(&db, "S", |db| {
        db.get_pv("W.NORD").unwrap() != EpicsValue::Long(0)
    })
    .await;
    assert_eq!(
        db.get_pv("W.VAL").unwrap(),
        EpicsValue::StringArray(vec!["hello".into()].into())
    );
}

#[epics_macros_rs::epics_test]
async fn name_to_dbaddr_gives_the_dbf_type_of_every_field_class() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    use epics_base_rs::types::DbfCode;
    let db = ioc("record(ai, \"X\") {}\n\
         record(waveform, \"W\") { field(FTVL, \"LONG\") field(NELM, \"8\") }\n\
         record(lso, \"L\") {}\n\
         record(calc, \"C\") {}\n\
         record(sseq, \"SQ\") {}\n")
    .await;
    let h = db.async_handle();
    let addr = |pv| {
        h.name_to_dbaddr(pv, None)
            .map(|a| (a.field_type, a.no_elements))
    };
    let want = [
        ("X.TIME", DbfCode::NoAccess, 1),
        ("X.BKPT", DbfCode::NoAccess, 1),
        ("X.MLOK", DbfCode::NoAccess, 1),
        ("C.RPCL", DbfCode::NoAccess, 1),
        ("X.SCAN", DbfCode::Menu, 1),
        ("X.DTYP", DbfCode::Device, 1),
        ("X.INP", DbfCode::Inlink, 1),
        ("SQ.LNK1", DbfCode::Outlink, 1),
        ("X.FLNK", DbfCode::Fwdlink, 1),
        ("X.RTYP", DbfCode::String, 1),
        ("L.VAL", DbfCode::String, 1),
        ("W.VAL", DbfCode::Long, 8),
        ("X.VAL", DbfCode::Double, 1),
    ];
    for (pv, dbf, n) in want {
        assert_eq!(addr(pv), Some((dbf, n)), "{pv}");
    }
    for pv in ["X.TIME$", "X.MLOK$", "C.RPCL$"] {
        assert_eq!(addr(pv), None, "{pv}");
    }
}

/// The step's switches have a case for the type the PV's clients were told,
/// whatever number it holds.
#[epics_macros_rs::epics_test]
async fn sseq_moves_a_pv_typed_by_ca_as_a_double() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc("record(sseq, \"SQ\") {}\n").await;
    for (name, value) in [("A", 5), ("B", 1)] {
        db.add_simple_pv(ProcessVariable::new(name, EpicsValue::Int64(value)).typed_by_ca())
            .expect("a new name");
    }
    for (link, pv) in [("DOL1", "A"), ("LNK1", "B")] {
        db.put_record_field_from_ca_no_notify("SQ", link, EpicsValue::String(pv.into()))
            .await
            .expect("a client's put");
    }
    assert_eq!(db.get_pv("SQ.DT1").unwrap(), EpicsValue::Short(10));
    assert_eq!(db.get_pv("SQ.LT1").unwrap(), EpicsValue::Short(10));
    run(&db, "SQ", idle("SQ")).await;
    assert_eq!(db.get_pv("B").unwrap(), EpicsValue::Double(5.0));
}
