//! C reads `saveRestoreFilePath` and `status_prefix` at each use
//! (save_restore.c:1077, 2018-2039, 2157, 2233), so `set_savefile_path` and
//! `save_restoreSet_status_prefix` may stand anywhere in the startup script.
//! A set keeps `plist->save_file` alone, which `set_savefile_name` replaces
//! (:2281). The oracle IOC, both commands after its `create_*_set`, wrote
//! the files under the path and "s" to SR_0_Name.

use std::path::Path;
use std::sync::{Arc, Mutex};

use epics_base_rs::server::autosave::AutosaveStartupConfig;
use epics_base_rs::server::autosave::manager::AutosaveBuilder;
use epics_base_rs::server::autosave::save_set::{SaveSetConfig, SaveStrategy};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::iocsh::IocShell;
use epics_base_rs::server::records::ao::AoRecord;
use epics_base_rs::server::records::stringout::StringoutRecord;
use epics_base_rs::types::EpicsValue;

type Holder = Arc<Mutex<AutosaveStartupConfig>>;

/// `$CHILD/{s,sub/s}.req` of A, 1.5.
async fn ioc(dir: &Path) -> (Holder, Arc<PvDatabase>) {
    std::fs::create_dir_all(dir.join("sub")).unwrap();
    std::fs::write(dir.join("s.req"), "A\n").unwrap();
    std::fs::write(dir.join("sub/s.req"), "A\n").unwrap();
    let db = Arc::new(PvDatabase::new());
    db.add_record("A", Box::new(AoRecord::new(1.5)))
        .await
        .unwrap();
    let mut cfg = AutosaveStartupConfig::new();
    cfg.request_file_paths.push(dir.to_path_buf());
    (Arc::new(Mutex::new(cfg)), db)
}

/// Run `lines` in a shell and wait until their ops are served.
async fn run(holder: &Holder, db: &Arc<PvDatabase>, lines: &str) {
    let bridge = epics_base_rs::runtime::task::BlockingBridge::capture();
    let (h, db, lines) = (holder.clone(), db.clone(), lines.to_string());
    let shell = std::thread::spawn(move || {
        epics_base_rs::runtime::task::set_thread_ok_to_block(true);
        let shell = IocShell::new(db, bridge);
        for cmd in AutosaveStartupConfig::register_startup_commands(h) {
            shell.register(cmd);
        }
        for line in lines.lines() {
            shell.execute_line(line.trim()).unwrap();
        }
    });
    while !shell.is_finished() {
        epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(5)).await;
    }
    shell.join().unwrap();
    let mgr = holder.lock().unwrap().manager.clone().unwrap();
    mgr.ops_served().await;
}

fn shutdown(holder: &Holder) {
    let mgr = holder.lock().unwrap().manager.clone().unwrap();
    mgr.shutdown();
}

#[epics_macros_rs::epics_test]
async fn a_save_path_set_after_the_list_is_where_the_list_saves() {
    let dir = tempfile::tempdir().unwrap();
    let (holder, db) = ioc(dir.path()).await;
    for name in ["one", "two"] {
        std::fs::create_dir(dir.path().join(name)).unwrap();
    }
    let d = dir.path().display();
    run(
        &holder,
        &db,
        &format!(
            "set_savefile_path(\"{d}/one\")
             create_manual_set(\"s.req\")
             set_savefile_path(\"{d}/two\")
             manual_save(\"s.req\")"
        ),
    )
    .await;
    assert!(dir.path().join("two/s.sav").exists());
    assert!(!dir.path().join("one/s.sav").exists());

    run(
        &holder,
        &db,
        &format!("set_savefile_path(\"{d}/one\")\nmanual_save(\"s.req\")"),
    )
    .await;
    assert!(dir.path().join("one/s.sav").exists());
    shutdown(&holder);
}

#[epics_macros_rs::epics_test]
async fn a_new_save_file_name_replaces_the_subfolder_too() {
    let dir = tempfile::tempdir().unwrap();
    let (holder, db) = ioc(dir.path()).await;
    let sav = dir.path().join("sav");
    std::fs::create_dir_all(sav.join("sub")).unwrap();
    run(
        &holder,
        &db,
        &format!(
            "set_savefile_path(\"{}\")
             create_manual_set(\"sub/s.req\")
             manual_save(\"sub/s.req\")",
            sav.display()
        ),
    )
    .await;
    assert!(sav.join("sub/s.sav").exists());
    run(
        &holder,
        &db,
        "set_savefile_name(\"sub/s.req\", \"bar.sav\")\nmanual_save(\"sub/s.req\")",
    )
    .await;
    assert!(sav.join("bar.sav").exists());
    assert!(!sav.join("sub/bar.sav").exists());
    shutdown(&holder);
}

/// Wait until `done`.
async fn until(what: &str, done: impl Fn() -> bool) {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while !done() {
        assert!(std::time::Instant::now() < deadline, "{what}");
        epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(20)).await;
    }
}

fn holds(sav: &Path, value: &str) -> bool {
    std::fs::read_to_string(sav).is_ok_and(|s| s.contains(value))
}

/// The two sites, side by side: a monitor set first saves after its 4 s.
#[epics_macros_rs::epics_test]
async fn path_prefix_and_name_may_stand_before_or_after_a_monitor_set() {
    let dir = tempfile::tempdir().unwrap();
    let mut sites = Vec::new();
    for (site, set_first) in [("before", false), ("after", true)] {
        let dir = dir.path().join(site);
        for sub in ["early", "sav"] {
            std::fs::create_dir_all(dir.join(sub)).unwrap();
        }
        let (holder, db) = ioc(&dir).await;
        for name in ["P:SR_0_Name", "P:SR_statusStr"] {
            db.add_record(name, Box::new(StringoutRecord::new("")))
                .await
                .unwrap();
        }
        let create = "create_monitor_set(\"s.req\", 4)";
        let settings = format!(
            "set_savefile_path(\"{}/sav\")
             save_restoreSet_status_prefix(\"P:\")
             set_savefile_name(\"s.req\", \"n.sav\")",
            dir.display()
        );
        let script = if set_first {
            format!(
                "set_savefile_path(\"{}/early\")\n{create}\n{settings}",
                dir.display()
            )
        } else {
            format!("{settings}\n{create}")
        };
        run(&holder, &db, &script).await;
        db.put_pv("A", EpicsValue::Double(2.5)).await.unwrap();
        // A name is a set's own, so one set before the set is refused.
        let name = if set_first { "n" } else { "s" };
        sites.push((site, dir, name, holder, db));
    }
    for (site, dir, name, holder, db) in sites {
        let text = |s: &str| EpicsValue::String(s.into());
        let sav = dir.join(format!("sav/{name}.sav"));
        until(&format!("{site}: {}", sav.display()), || holds(&sav, "2.5")).await;
        until(&format!("{site}: status PVs"), || {
            db.get_pv("P:SR_0_Name").unwrap() == text(name)
                && db.get_pv("P:SR_statusStr").unwrap() != text("")
        })
        .await;
        shutdown(&holder);
    }
}

/// 0.38.2 kept each set's path as its `create_*_set` found it, so such a
/// script had `one/s.sav`; in C both sets follow the last path.
#[epics_macros_rs::epics_test]
async fn a_script_of_two_paths_saves_every_set_under_the_last() {
    let dir = tempfile::tempdir().unwrap();
    let (holder, db) = ioc(dir.path()).await;
    std::fs::write(dir.path().join("t.req"), "A\n").unwrap();
    for name in ["one", "two"] {
        std::fs::create_dir(dir.path().join(name)).unwrap();
    }
    let old = dir.path().join("one/s.sav");
    std::fs::write(&old, "of 0.38.2").unwrap();
    let d = dir.path().display();
    run(
        &holder,
        &db,
        &format!(
            "set_savefile_path(\"{d}/one\")
             create_monitor_set(\"s.req\", 4)
             set_savefile_path(\"{d}/two\")
             create_monitor_set(\"t.req\", 4)"
        ),
    )
    .await;
    db.put_pv("A", EpicsValue::Double(2.5)).await.unwrap();
    for sav in ["two/s.sav", "two/t.sav"] {
        let path = dir.path().join(sav);
        until(sav, || holds(&path, "2.5")).await;
    }
    assert!(holds(&old, "of 0.38.2"));
    shutdown(&holder);
}

/// C's channels stay where they were first connected
/// (save_restore.c:813, 1077).
#[epics_macros_rs::epics_test]
async fn the_status_pvs_stay_under_the_first_prefix() {
    let dir = tempfile::tempdir().unwrap();
    let (holder, db) = ioc(dir.path()).await;
    let names = ["SR_0_Name", "SR_statusStr"];
    for name in names {
        for prefix in ["P:", "Q:"] {
            db.add_record(
                &format!("{prefix}{name}"),
                Box::new(StringoutRecord::new("")),
            )
            .await
            .unwrap();
        }
    }
    let empty = EpicsValue::String("".into());
    let filled = || {
        names
            .iter()
            .all(|n| db.get_pv(format!("P:{n}")).unwrap() != empty)
    };
    run(
        &holder,
        &db,
        "save_restoreSet_status_prefix(\"P:\")\ncreate_monitor_set(\"s.req\", 4)",
    )
    .await;
    until("under the first prefix", filled).await;
    run(&holder, &db, "save_restoreSet_status_prefix(\"Q:\")").await;
    for name in names {
        db.put_pv(&format!("P:{name}"), empty.clone())
            .await
            .unwrap();
    }
    until("still under the first prefix", filled).await;
    for name in names {
        assert_eq!(db.get_pv(format!("Q:{name}")).unwrap(), empty, "{name}");
    }
    shutdown(&holder);
}

/// A set added by the API saves where its caller said.
#[epics_macros_rs::epics_test]
async fn a_path_given_by_the_api_stays() {
    let dir = tempfile::tempdir().unwrap();
    let (holder, db) = ioc(dir.path()).await;
    let settings = holder.lock().unwrap().settings.clone();
    std::fs::create_dir(dir.path().join("api")).unwrap();
    let mgr = AutosaveBuilder::new()
        .settings(settings)
        .add_set(
            SaveSetConfig {
                name: "s".into(),
                save_path: dir.path().join("api/s.sav"),
                request_file: Some("s.req".into()),
                request_pvs: Vec::new(),
                backup: Default::default(),
                macros: Default::default(),
                macro_string: None,
                search_paths: vec![dir.path().to_path_buf()],
            },
            SaveStrategy::Manual,
        )
        .build()
        .await;
    let mgr = Arc::new(mgr);
    holder.lock().unwrap().manager = Some(mgr.clone());
    let _task = mgr.start(db.clone());
    run(
        &holder,
        &db,
        &format!(
            "set_savefile_path(\"{}/sub\")
             manual_save(\"s.req\")",
            dir.path().display()
        ),
    )
    .await;
    assert!(dir.path().join("api/s.sav").exists());
    shutdown(&holder);
}
