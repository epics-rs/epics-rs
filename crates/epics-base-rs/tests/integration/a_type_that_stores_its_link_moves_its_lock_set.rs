//! A link field has one text whichever store keeps it. C's `dbPutFieldLink`
//! merges the record with the new target and splits it from the old one
//! (`dbAccess.c:1115-1208`, `dbDbLink.c:94-109`, `:141`) for every record
//! type alike, a scalcout's OUT, which the record keeps itself, as a
//! calcout's, which dbCommon keeps. The sets are `softIoc`'s and
//! `oracleSwaitIoc`'s (R7.0.10-146, calc) `dblsr` after each put.

use crate::calink_ioc;

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc;

use epics_base_rs::error::CaResult;
use epics_base_rs::server::autosave::AutosaveStartupConfig;
use epics_base_rs::server::autosave::manager::AutosaveBuilder;
use epics_base_rs::server::database::{
    LinkHolder, LinkOpen, LinkRef, LinkSet, ProcessMode, PvDatabase,
};
use epics_base_rs::server::device_support::DeviceSupport;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::iocsh::IocShell;
use epics_base_rs::server::record::{CommonFields, DbLinkType, DevSup, Dset, Record};
use epics_base_rs::server::records::acalcout::AcalcoutRecord;
use epics_base_rs::server::records::scalcout::ScalcoutRecord;
use epics_base_rs::types::EpicsValue;

/// The first two keep OUT in the record, the third leaves it to dbCommon.
const TYPES: [&str; 3] = ["scalcout", "acalcout", "calcout"];

/// base's own type and calc's two, which an IOC registers.
fn builder() -> IocBuilder {
    IocBuilder::new()
        .register_record_type("scalcout", || Box::new(ScalcoutRecord::default()))
        .register_record_type("acalcout", || Box::new(AcalcoutRecord::default()))
}

async fn ioc(db_text: &str) -> Arc<PvDatabase> {
    let (db, _) = builder()
        .db_string(db_text, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    db
}

fn text(t: &str) -> EpicsValue {
    EpicsValue::String(t.into())
}

fn members(db: &PvDatabase, record: &str) -> Vec<String> {
    let mut members: Vec<String> = db
        .lock_set_of(record)
        .unwrap()
        .members
        .iter()
        .map(|m| m.to_string())
        .collect();
    members.sort();
    members
}

fn targets(rtype: &str) -> String {
    format!(
        r#"
record({rtype}, "R") {{ field(CALC, "A") field(OUT, "X.A PP") }}
record(calc, "X") {{ field(CALC, "1") }}
record(calc, "Y") {{ field(CALC, "1") }}
"#
    )
}

/// The put families that reach `dbPutFieldLink`, and the port's own post.
#[derive(Clone, Copy, Debug)]
enum Writer {
    CaPut,
    CaPutCallback,
    Client,
    Post,
    Property,
}

async fn write(db: &PvDatabase, by: Writer, link: &str) {
    match by {
        Writer::CaPut => db
            .put_record_field_from_ca_no_notify("R", "OUT", text(link))
            .await
            .unwrap(),
        Writer::CaPutCallback => {
            db.put_record_field_from_ca("R", "OUT", text(link))
                .await
                .unwrap();
        }
        Writer::Client => db
            .put_field_from_client("R", "OUT", text(link), ProcessMode::Passive, false)
            .await
            .unwrap(),
        Writer::Post => {
            db.post_fields("R", vec![("OUT".into(), text(link))])
                .unwrap();
        }
        Writer::Property => {
            db.post_property(
                "R",
                epics_base_rs::server::device_support::PropertyPost {
                    writes: vec![("OUT".into(), text(link))],
                    post_field: "VAL".into(),
                },
            )
            .unwrap();
        }
    }
}

#[epics_macros_rs::epics_test]
async fn a_put_of_out_leaves_the_old_targets_set_and_joins_the_new_ones() {
    for rtype in TYPES {
        for by in [
            Writer::CaPut,
            Writer::CaPutCallback,
            Writer::Client,
            Writer::Post,
            Writer::Property,
        ] {
            // A post stores the record's own fields; dbCommon's OUT is none.
            if rtype == "calcout" && matches!(by, Writer::Post | Writer::Property) {
                continue;
            }
            let db = ioc(&targets(rtype)).await;
            assert_eq!(members(&db, "R"), ["R", "X"], "{rtype} as loaded");
            for (link, with_r) in [
                ("Y.A PP", ["R", "Y"].as_slice()),
                ("", &["R"]),
                ("X.A PP", &["R", "X"]),
                ("Y.A CA", &["R"]),
                ("Y.A", &["R", "Y"]),
                ("NOSUCH.A PP", &["R"]),
            ] {
                write(&db, by, link).await;
                assert_eq!(members(&db, "R"), with_r, "{rtype} {by:?} {link:?}");
                for other in ["X", "Y"] {
                    let alone = !with_r.contains(&other);
                    assert_eq!(
                        members(&db, other) == [other],
                        alone,
                        "{rtype} {by:?} {link:?}: {other}"
                    );
                }
            }
        }
    }
}

/// A post that stores several links moves the record once, whether the old
/// targets are linked to each other or not, and a field stored twice is the
/// link it holds last.
#[epics_macros_rs::epics_test]
async fn a_post_of_several_links_moves_the_record_to_the_last_of_each() {
    for a_reads in ["", "B"] {
        for (puts, with_r, left) in [
            (
                [("INPA", "C"), ("INPB", "D")].as_slice(),
                ["C", "D", "R"].as_slice(),
                ["A", "B"].as_slice(),
            ),
            (&[("INPA", "B"), ("INPB", "A")], &["A", "B", "R"], &[]),
            (&[("INPA", ""), ("INPB", "")], &["R"], &["A", "B"]),
            (
                &[("INPA", "C"), ("INPB", "B"), ("INPA", "D")],
                &["B", "D", "R"],
                &["A"],
            ),
        ] {
            let db = ioc(&format!(
                r#"
record(calcout, "R") {{ field(INPA, "A") field(INPB, "B") }}
record(ai, "A") {{ field(INP, "{a_reads}") }}
record(ai, "B") {{}}
record(ai, "C") {{}}
record(ai, "D") {{}}
"#
            ))
            .await;
            assert_eq!(members(&db, "R"), ["A", "B", "R"]);
            let posts = puts
                .iter()
                .map(|(field, link)| (field.to_string(), text(link)));
            db.post_fields("R", posts.collect()).unwrap();

            let joined = a_reads == "B";
            let mut expected: Vec<&str> = with_r.to_vec();
            if joined && with_r.contains(&"B") && !with_r.contains(&"A") {
                expected.insert(0, "A");
            }
            assert_eq!(members(&db, "R"), expected, "{puts:?}, A reads {a_reads:?}");
            for record in left.iter().filter(|r| !expected.contains(r)) {
                let own: &[&str] = if joined { &["A", "B"] } else { &[record] };
                assert_eq!(members(&db, record), own, "{puts:?}, A reads {a_reads:?}");
            }
        }
    }
}

/// A put C refuses, a JSON link no lset serves as an output, leaves the
/// record in its target's set.
#[epics_macros_rs::epics_test]
async fn a_refused_put_of_out_keeps_the_record_in_its_targets_set() {
    for rtype in TYPES {
        let db = ioc(&targets(rtype)).await;
        for link in [r#"{"const":1}"#, r#"{"db":{"pv":"Y.A"}}"#] {
            let put = db.put_record_field_from_ca_no_notify("R", "OUT", text(link));
            assert!(put.await.is_err(), "{rtype} {link}");
            assert_eq!(members(&db, "R"), ["R", "X"], "{rtype} {link}");
        }
    }
}

/// The last block of a record loaded twice gives the link its text. A CA
/// link that writes OUT relinks it as any client; a database link is refused
/// (`dbPut`, `S_db_badDbrtype`) and leaves link and set alone.
#[epics_macros_rs::epics_test]
async fn a_second_load_and_a_link_that_writes_out_move_the_sets_as_c() {
    for rtype in TYPES {
        let (db, _) = builder()
            .db_string(
                &(targets(rtype)
                    + r#"
record(stringout, "W") { field(OUT, "R.OUT NPP") }
record(stringout, "V") { field(OUT, "R.OUT CA") }
"#),
                &HashMap::new(),
            )
            .unwrap()
            .db_string(
                &format!(r#"record({rtype}, "R") {{ field(OUT, "Y.A PP") }}"#),
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        db.ioc_init().await;
        db.initialize_link_locality().await;
        calink_ioc::connect(&db).await;
        assert_eq!(members(&db, "R"), ["R", "W", "Y"], "{rtype} as loaded");

        db.put_record_field_from_ca("W", "VAL", text("X.A PP"))
            .await
            .unwrap();
        assert_eq!(
            db.get_pv("W.SEVR").unwrap().text_g(),
            "3",
            "{rtype}: the put of a link by a link is refused"
        );
        assert_eq!(members(&db, "R"), ["R", "W", "Y"], "{rtype} after W");

        db.put_record_field_from_ca("V", "VAL", text("X.A PP"))
            .await
            .unwrap();
        calink_ioc::until("V's put has moved R", || {
            members(&db, "R") == ["R", "W", "X"]
        })
        .await;
        assert_eq!(members(&db, "Y"), ["Y"], "{rtype} after V");
    }
}

static PROBE: DevSup = DevSup {
    name: "devLinkProbe",
    choice: "Link Probe",
    link_type: DbLinkType::InstIo,
    dset: Dset::new(6, &[2, 5], true),
};

/// The OUT each write read from `dbCommon`, C's `prec->out`.
struct AddressProbe(Arc<parking_lot::Mutex<Vec<String>>>);

impl DeviceSupport for AddressProbe {
    fn dtyp(&self) -> &str {
        "Link Probe"
    }
    fn write_common(&mut self, _: &mut dyn Record, common: &mut CommonFields) -> CaResult<()> {
        self.0.lock().push(common.text.out().to_string());
        Ok(())
    }
    fn write(&mut self, _: &mut dyn Record) -> CaResult<()> {
        unreachable!("the framework calls write_common")
    }
}

/// `dbPutFieldLink` moves `prec->out` itself (`dbAccess.c:1183`), so the
/// device writes to the address last put. acalcout has Soft Channel only.
#[epics_macros_rs::epics_test]
async fn a_device_reads_the_address_last_put() {
    for rtype in ["scalcout", "calcout"] {
        let read = Arc::new(parking_lot::Mutex::new(Vec::new()));
        let probe = read.clone();
        let (db, _) = builder()
            .register_device_support(rtype, &PROBE, move || Box::new(AddressProbe(probe.clone())))
            .db_string(
                &format!(
                    "record({rtype}, \"R\") {{ field(DTYP, \"Link Probe\") field(OUT, \"@old\") }}"
                ),
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        db.ioc_init().await;
        let process = db.async_handle().process_callback("R");
        process.process_now();
        write(&db, Writer::CaPut, "@new").await;
        process.process_now();
        assert_eq!(*read.lock(), ["@old", "@new"], "{rtype}");
    }
}

/// Every external link opened and removed, by name.
#[derive(Default)]
struct Remote(parking_lot::Mutex<Vec<String>>);

#[async_trait::async_trait]
impl LinkSet for Remote {
    fn open_link(&self, _: LinkHolder<'_>, link: LinkRef<'_>) -> LinkOpen {
        self.0
            .lock()
            .push(format!("open {}", String::from_utf8_lossy(link.name)));
        LinkOpen::Lset
    }
    fn remove_link(&self, _: LinkHolder<'_>, link: LinkRef<'_>) {
        self.0
            .lock()
            .push(format!("remove {}", String::from_utf8_lossy(link.name)));
    }
    async fn connect_link(
        &self,
        link: LinkRef<'_>,
        _: Option<epics_base_rs::server::database::CaLinkInit>,
    ) {
        self.0
            .lock()
            .push(format!("connect {}", String::from_utf8_lossy(link.name)));
    }
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        false
    }
    async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        None
    }
}

impl Remote {
    fn saw(&self, what: &str) -> bool {
        self.0.lock().iter().any(|l| l.starts_with(what))
    }
}

/// The record type under test, in a process of its own: an IOC runs once.
fn in_its_own_process() -> Option<String> {
    const TYPE: &str = "LINK_TYPE_UNDER_TEST";
    for rtype in TYPES {
        if !own_process::rerun_with_env(&[(TYPE, rtype)]) {
            return Some(std::env::var(TYPE).unwrap());
        }
    }
    None
}

/// `db_text` run as an IOC whose `ca` and `pva` links [`Remote`] serves.
async fn running_ioc(db_text: &str) -> (Arc<PvDatabase>, Arc<Remote>) {
    let remote = Arc::new(Remote::default());
    let mut builder = builder();
    for scheme in ["ca", "pva"] {
        let lset = remote.clone();
        builder = builder.register_link_type(scheme, move |db| async move {
            db.register_link_set(scheme, lset).await;
            Vec::new()
        });
    }
    let ioc = builder
        .db_string(db_text, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = ioc.database().clone();
    assert!(ioc.run().await);
    (db, remote)
}

/// An external link put into an empty OUT is opened, `dbCaAddLink`'s
/// `CA_CONNECT` for a CA one, and removed once the field is emptied.
#[epics_macros_rs::epics_test]
async fn an_external_link_put_into_an_empty_out_is_opened() {
    let Some(rtype) = in_its_own_process() else {
        return;
    };
    let record = format!(r#"record({rtype}, "R") {{ field(CALC, "A") }}"#);
    let (db, remote) = running_ioc(&record).await;
    let seen = |what: &str| remote.saw(what);

    write(&db, Writer::CaPut, "FAR.VAL CA").await;
    calink_ioc::until("FAR.VAL is connected", || seen("connect FAR.VAL")).await;
    write(&db, Writer::CaPut, r#"{"pva":"FARTHER"}"#).await;
    assert!(seen("remove FAR.VAL"), "{:?}", remote.0.lock());
    assert!(seen("open FARTHER"), "{:?}", remote.0.lock());
    write(&db, Writer::CaPut, "").await;
    assert!(seen("remove FARTHER"), "{:?}", remote.0.lock());
}

/// `fdbrestore` and `fdbrestoreX` put a saved OUT with `ca_put`
/// (`save_restore.c:3362-3370`), so it is relinked as by any client: the
/// sets are C's, an external link is opened, an emptied one leaves nothing.
/// The records are scanned all the while.
#[epics_macros_rs::epics_test]
async fn a_restored_out_is_the_link_the_record_drives() {
    let Some(rtype) = in_its_own_process() else {
        return;
    };
    let dir = tempfile::tempdir().unwrap();
    for (file, r, s) in [
        ("each_other", "S.B PP NMS", "R.B PP NMS"),
        ("local", "X.A PP NMS", ""),
        ("empty", "", ""),
        ("far", "FAR.VAL CA NMS", ""),
    ] {
        std::fs::write(
            dir.path().join(format!("{file}.sav")),
            format!("# h\nR.OUT {r}\nS.OUT {s}\n<END>\n"),
        )
        .unwrap();
    }
    let (db, remote) = running_ioc(&format!(
        "record({rtype}, \"R\") {{ field(CALC, \"A+1\") }}\n\
         record({rtype}, \"S\") {{ field(CALC, \"A+1\") }}\n\
         record(calc, \"X\") {{ field(CALC, \"1\") }}\n"
    ))
    .await;

    let holder = Arc::new(std::sync::Mutex::new(AutosaveStartupConfig::new()));
    let settings = holder.lock().unwrap().settings.clone();
    settings.set_save_file_path(dir.path().to_str().unwrap());
    let settings = holder.lock().unwrap().settings.clone();
    let mgr = Arc::new(AutosaveBuilder::new().settings(settings).build().await);
    holder.lock().unwrap().manager = Some(mgr.clone());
    let _task = mgr.clone().start(db.clone());
    let bridge = epics_base_rs::runtime::task::BlockingBridge::capture();
    let (lines, to_run) = mpsc::channel::<String>();
    let shell_db = db.clone();
    std::thread::spawn(move || {
        epics_base_rs::runtime::task::set_thread_ok_to_block(true);
        let shell = IocShell::new(shell_db, bridge);
        for cmd in AutosaveStartupConfig::register_startup_commands(holder) {
            shell.register(cmd);
        }
        for line in to_run {
            shell.execute_line(&line).unwrap();
        }
    });
    let stop = Arc::new(AtomicBool::new(false));
    for r in ["R", "S"] {
        let process = db.async_handle().process_callback(r);
        let stop = stop.clone();
        std::thread::spawn(move || {
            while !stop.load(Ordering::Relaxed) {
                process.process_now();
            }
        });
    }

    let out = |record: &str| db.get_pv(format!("{record}.OUT")).unwrap();
    for command in ["fdbrestore", "fdbrestoreX"] {
        for (file, r, with_r) in [
            ("each_other", "S.B PP NMS", ["R", "S"].as_slice()),
            ("local", "X.A PP NMS", &["R", "X"]),
            ("empty", "", &["R"]),
            ("far", "FAR.VAL CA NMS", &["R"]),
            ("each_other", "S.B PP NMS", &["R", "S"]),
        ] {
            let what = format!("{rtype}: {command} {file}");
            remote.0.lock().clear();
            lines.send(format!("{command}(\"{file}.sav\")")).unwrap();
            calink_ioc::until(&what, || out("R") == text(r)).await;
            calink_ioc::until(&what, || members(&db, "R") == with_r).await;
            if file == "far" {
                calink_ioc::until(&what, || remote.saw("connect FAR.VAL")).await;
            }
        }
        assert!(remote.saw("remove FAR.VAL"), "{command}");
    }
    stop.store(true, Ordering::Relaxed);
}

/// `n` calcs below `root`, twelve per level, each read `PP`.
fn input_tree(root: &str, out: &mut String) {
    let mut fields = String::new();
    for (i, input) in ('A'..='L').enumerate() {
        fields += &format!(" field(INP{input}, \"{root}{i} PP\")");
        let mut below = String::new();
        for (j, input) in ('A'..='L').enumerate() {
            below += &format!(" field(INP{input}, \"{root}{i}_{j} PP\")");
            *out += &format!("record(calc, \"{root}{i}_{j}\") {{ field(CALC, \"1\") }}\n");
        }
        *out += &format!("record(calc, \"{root}{i}\") {{ field(CALC, \"A+L\") {below} }}\n");
    }
    *out += &format!("record(calc, \"{root}\") {{ field(CALC, \"A+L\") {fields} }}\n");
}

/// Two records, each scanned by a thread of its own while the links between
/// them are put, never hold a set each and wait for the other's: the put
/// gives both one set in the step that changes the link. The input tree
/// lengthens the holds.
#[epics_macros_rs::epics_test]
async fn two_scanned_records_pointed_at_each_other_keep_running() {
    for rtype in TYPES {
        let mut text_of = String::new();
        for r in ["R1", "R2"] {
            input_tree(&format!("{r}T"), &mut text_of);
            text_of += &format!(
                "record({rtype}, \"{r}\") {{ field(CALC, \"A+1\") field(INPA, \"{r}T PP\") }}\n"
            );
        }
        text_of += "record(calc, \"Z\") { field(CALC, \"1\") }\n";
        let db = ioc(&text_of).await;
        let stop = Arc::new(AtomicBool::new(false));
        let (done, ended) = mpsc::channel();
        for r in ["R1", "R2"] {
            let process = db.async_handle().process_callback(r);
            let (stop, done) = (stop.clone(), done.clone());
            std::thread::spawn(move || {
                let mut cycles = 0;
                while !stop.load(Ordering::Relaxed) {
                    process.process_now();
                    cycles += 1;
                }
                done.send(cycles).unwrap();
            });
        }
        let puts = {
            let (db, done) = (db.clone(), done.clone());
            let bridge = epics_base_rs::runtime::task::BlockingBridge::capture();
            move || {
                let put = |record: &str, link: &str| {
                    bridge
                        .block_on(db.put_record_field_from_ca_no_notify(record, "OUT", text(link)))
                        .unwrap()
                };
                for _ in 0..10 {
                    put("R1", "R2.B PP");
                    put("R2", "R1.B PP");
                    put("R1", "Z.A PP");
                    put("R2", "Z.A PP");
                    put("R1", "");
                }
                put("R1", "R2.B PP");
                put("R2", "R1.B PP");
                done.send(0).unwrap();
            }
        };
        std::thread::spawn(puts);
        let end = |what: &str| {
            ended
                .recv_timeout(fact_budget::FACT_BUDGET)
                .unwrap_or_else(|_| panic!("{rtype}: {what} is stuck"))
        };
        assert_eq!(end("a put of OUT"), 0);
        stop.store(true, Ordering::Relaxed);
        for _ in 0..2 {
            assert!(end("a scan thread") > 0);
        }
        assert_eq!(
            db.lock_set_of("R1").unwrap().id,
            db.lock_set_of("R2").unwrap().id
        );
        assert_eq!(members(&db, "Z"), ["Z"], "{rtype}");
    }
}
