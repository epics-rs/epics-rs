//! `dbgf`, `dbpf`, `dbtr`, `dbtgf` and `dbtpf` refuse a record without a lock
//! set (`dbTest.c:366`, `:408`, `:478`, `:522`, `:623`), and `iocBuild_2`
//! gives every record one before the first `init_record`
//! (`iocInit.c:178-179`): a line a device runs from its init, as a
//! StreamDevice protocol's `@init { exec "dbpf t 5"; }` does, works.
//!
//! GROUND TRUTH: a C StreamDevice IOC (EPICS 7.0.10.1-DEV) loading [`DB`],
//! `s` with a protocol whose `@init` runs [`LINES`] by `exec`.

use std::collections::HashMap;
use std::sync::{Arc, Mutex, mpsc};

use epics_base_rs::error::CaResult;
use epics_base_rs::runtime::task::BlockingBridge;
use epics_base_rs::server::database::{InitHold, PvDatabase};
use epics_base_rs::server::device_support::{DeviceInitOutcome, DeviceReadOutcome, DeviceSupport};
use epics_base_rs::server::ioc_app::{InitHookState, init_hook_register};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::iocsh::IocShell;
use epics_base_rs::server::iocsh::registry::CommandOutcome;
use epics_base_rs::server::record::{DbLinkType, DevSup, Dset, Record, ScanType};

/// `a` before the device's record and `z` after it.
const DB: &str = r#"
record(longout, "a") { field(DOL, "3") field(FLNK, "a2") }
record(longout, "a2") { field(DOL, "4") }
record(longout, "s") { field(DTYP, "Exec") field(OUT, "@x") }
record(longout, "ln") { field(OUT, "a") }
record(longout, "z") { field(DOL, "9") }
"#;

/// Each line `s` runs, with the starts of lines C prints for it; `dbtgf a`'s
/// `time` is left out, which C reads off its buffer 48 bytes early.
const LINES: &[(&str, &[&str])] = &[
    ("dbgf a", &["DBF_LONG:           3 = 0x3   "]),
    ("dbpf a 5", &["DBF_LONG:           5 = 0x5   "]),
    (
        "dbtgf a",
        &[
            "status = 0, severity = 0",
            "DBF_STRING:         \"5\"       ",
            "DBF_ENUM:           5",
        ],
    ),
    (
        "dbtpf a 6",
        &[
            "Put as DBR_STRING Ok, result as DBF_LONG:           6 = 0x6   ",
            "Put as DBR_ENUM   Ok, result as DBF_LONG:           6 = 0x6   ",
        ],
    ),
    (
        "dbtr a",
        &[
            "DOL : CONSTANT 3    DRVH: 0             DRVL: 0             DTYP: Soft Channel  ",
            "EGU :               EVNT:               FLNK: DB_LINK a2    HHSV: NO_ALARM      ",
            "OUT : CONSTANT      PACT: 0             PHAS: 0             PINI: NO            ",
            "PRIO: LOW           PROC: 0             PUTF: 0             PVAL: 6             ",
            "TSEL: CONSTANT      UDF : 0             UDFS: INVALID       UTAG: 0             ",
            "VAL : 6             ",
        ],
    ),
    ("dbpf s.DESC own", &["DBF_STRING:         \"own\"     "]),
    ("dbgf s.DESC", &["DBF_STRING:         \"own\"     "]),
    ("dbgf s", &["DBF_LONG:           0 = 0x0   "]),
    (
        "dbtgf s",
        &["status = 17, severity = 3", "time = <undefined>"],
    ),
    ("dbpf z 7", &["DBF_LONG:           7 = 0x7   "]),
    (
        "dbtr z",
        &[
            "DOL : CONSTANT 9    DRVH: 0             DRVL: 0             DTYP: Soft Channel  ",
            "TSEL: CONSTANT      UDF : 0             UDFS: INVALID       UTAG: 0             ",
            "VAL : 7             ",
        ],
    ),
    ("dbgf z.PROC", &["DBF_UCHAR:          0 = 0x0   "]),
    ("dbpf z.SCAN 1", &["DBF_STRING:         \"Event\"   "]),
    ("dblsr s 2", &["Lock Set 4 1 members 1 refs epicsMutexId "]),
    (
        "dbpf ln.OUT z",
        &["DBF_STRING:         \"z NPP NMS\"         "],
    ),
    ("dblsr z 2", &["Lock Set 5 2 members 2 refs epicsMutexId "]),
];

static EXEC: DevSup = DevSup {
    name: "devLoExec",
    choice: "Exec",
    link_type: DbLinkType::InstIo,
    dset: Dset::new(5, &[2, 3], true),
};

/// What a line printed, and whether it went well.
type Said = (String, bool);

struct Shell {
    db: Arc<PvDatabase>,
    bridge: BlockingBridge,
    out: std::path::PathBuf,
}

impl Shell {
    fn run(&self, line: &str) -> Said {
        // An unquoted iocsh word, where a backslash escapes.
        let out = self.out.display().to_string().replace('\\', "/");
        let went = IocShell::new(self.db.clone(), self.bridge.clone())
            .iocsh_cmd(format!("{line} > {out}"));
        let ok = matches!(went, Ok(CommandOutcome::Continue));
        (std::fs::read_to_string(&self.out).unwrap(), ok)
    }
}

struct Exec {
    shell: Arc<Shell>,
    said: Arc<Mutex<Vec<Said>>>,
}

impl DeviceSupport for Exec {
    fn lends_held(&self) -> bool {
        true
    }
    /// The lines run on a thread of their own, as `exec`'s do on a callback
    /// thread, and the init waits for them.
    fn init_held(&mut self, _: &mut InitHold<'_>) -> CaResult<DeviceInitOutcome> {
        let (tx, rx) = mpsc::channel();
        let shell = self.shell.clone();
        std::thread::spawn(move || {
            for (line, _) in LINES {
                tx.send(shell.run(line)).unwrap();
            }
        });
        for (line, _) in LINES {
            let said = rx
                .recv_timeout(fact_budget::FACT_BUDGET)
                .unwrap_or_else(|_| panic!("`{line}` waits for the init"));
            self.said.lock().unwrap().push(said);
        }
        Ok(DeviceInitOutcome::ok())
    }
    fn read(&mut self, _: &mut dyn Record) -> CaResult<DeviceReadOutcome> {
        Ok(DeviceReadOutcome::ok())
    }
    fn write(&mut self, _: &mut dyn Record) -> CaResult<()> {
        Ok(())
    }
    fn set_record_info(&mut self, _: &str, _: ScanType) {}
    fn dtyp(&self) -> &str {
        "Exec"
    }
}

#[epics_macros_rs::epics_test]
async fn the_dbt_commands_work_from_a_device_s_init() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    let shell = Arc::new(Shell {
        db: Arc::new(PvDatabase::new()),
        bridge: BlockingBridge::capture(),
        out: dir.path().join("out"),
    });
    let before = Arc::new(Mutex::new(Vec::new()));
    let (hook_shell, hook_said) = (shell.clone(), before.clone());
    init_hook_register(Arc::new(move |state| {
        if state == InitHookState::AfterInitDevSup {
            for cmd in ["dbgf a", "dbpf a 1", "dbtr a", "dbtgf a", "dbtpf a 1"] {
                hook_said.lock().unwrap().push((cmd, hook_shell.run(cmd)));
            }
        }
    }));

    let said = Arc::new(Mutex::new(Vec::new()));
    let (exec_shell, exec_said) = (shell.clone(), said.clone());
    let ioc = IocBuilder::new()
        .with_database(shell.db.clone())
        .register_device_support("longout", &EXEC, move || {
            Box::new(Exec {
                shell: exec_shell.clone(),
                said: exec_said.clone(),
            })
        })
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await;
    drop(ioc.unwrap());

    let before = std::mem::take(&mut *before.lock().unwrap());
    assert_eq!(before.len(), 5);
    for (cmd, (said, ok)) in before {
        let name = cmd.split(' ').next().unwrap();
        assert_eq!(said, format!("{name} only works after iocInit\n"));
        assert!(!ok, "`{cmd}` before the lock sets");
    }

    let said = std::mem::take(&mut *said.lock().unwrap());
    assert_eq!(said.len(), LINES.len());
    for ((line, c), (said, ok)) in LINES.iter().zip(said) {
        for c in *c {
            assert!(
                said.lines().any(|l| l.starts_with(c)),
                "`{line}`: {c:?} in\n{said}"
            );
        }
        assert!(ok, "`{line}`");
    }

    // `z`'s own init, after `s`'s, takes its DOL over the 7 put to it.
    for (line, c) in [
        ("dbgf a", "DBF_LONG:           6 = 0x6   \n"),
        ("dbgf z", "DBF_LONG:           9 = 0x9   \n"),
        ("dbgf s.DESC", "DBF_STRING:         \"own\"     \n"),
        ("dbgf z.SCAN", "DBF_STRING:         \"Event\"   \n"),
    ] {
        assert_eq!(shell.run(line), (c.to_string(), true), "`{line}`");
    }
    let sets: Vec<_> = shell
        .db
        .lock_set_report()
        .active
        .into_iter()
        .map(|set| (set.id, set.members))
        .collect();
    let members = |names: &[&str]| names.iter().map(|n| (*n).into()).collect::<Vec<_>>();
    assert_eq!(
        sets,
        [
            (4, members(&["s"])),
            (5, members(&["ln", "z"])),
            (3, members(&["a", "a2"])),
        ]
    );
}
