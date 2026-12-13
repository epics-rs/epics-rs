//! C `caPutLog.c`: starting, reconfiguring and showing the module.

use std::sync::LazyLock;
use std::sync::atomic::{AtomicBool, Ordering};

use epics_base_rs::server::database::PvDatabase;
use epics_libcom_rs::epics_println;
use epics_libcom_rs::runtime::exit::at_exit;
use epics_libcom_rs::runtime::log::{ErrlogSevEnum, errlog_sev_printf};
use epics_libcom_rs::runtime::stdio::stdout_bytes;

use crate::client::{Clients, clients};
use crate::listener::PutLogAs;
use crate::task::Task;
use crate::{
    CA_PUT_LOG_ALL, CA_PUT_LOG_ALL_NO_FILTER, CA_PUT_LOG_ERROR, CA_PUT_LOG_NONE,
    CA_PUT_LOG_ON_CHANGE, CA_PUT_LOG_SUCCESS,
};

/// The module's servers, task and listener, which C keeps in the statics of
/// its four files.
pub struct CaPutLog {
    clients: &'static Clients,
    task: Task,
    listener: PutLogAs,
    /// `_caPutLogInitialized`.
    initialized: AtomicBool,
}

static CA_PUT_LOG: LazyLock<CaPutLog> = LazyLock::new(|| CaPutLog::new(clients()));

/// The process's caPutLog, the one the iocsh commands drive.
pub fn ca_put_log() -> &'static CaPutLog {
    &CA_PUT_LOG
}

impl CaPutLog {
    pub fn new(clients: &'static Clients) -> Self {
        Self {
            clients,
            task: Task::new(clients),
            listener: PutLogAs::default(),
            initialized: AtomicBool::new(false),
        }
    }

    pub fn task(&self) -> &Task {
        &self.task
    }

    /// C `caPutLogInitialized`.
    pub fn initialized(&self) -> bool {
        self.initialized.load(Ordering::Acquire)
    }

    /// C `caPutLogShow` (`caPutLog.c:52-58`).
    pub fn show(&self, level: i32) {
        let level = level.clamp(0, 2);
        self.task.show();
        stdout_bytes(&self.clients.show(level as u32));
    }

    /// C `caPutLogReconf` (`caPutLog.c:64-72`).
    pub fn reconf(&self, db: &PvDatabase, config: i32, timeout: f64) -> i32 {
        if config < 0 {
            self.task.stop();
        } else {
            self.task.start(config, timeout, db);
        }
        self.clients.flush();
        CA_PUT_LOG_SUCCESS
    }

    /// C `caPutLogInit` (`caPutLog.c:82-124`), on the IOC `db`.
    pub fn init(
        &'static self,
        db: &PvDatabase,
        addr: Option<&[u8]>,
        config: i32,
        timeout: f64,
    ) -> i32 {
        let name = match config {
            CA_PUT_LOG_NONE => {
                epics_println!("caPutLogInit config: Disabled");
                return CA_PUT_LOG_SUCCESS;
            }
            CA_PUT_LOG_ON_CHANGE => "OnChange",
            CA_PUT_LOG_ALL => "All",
            CA_PUT_LOG_ALL_NO_FILTER => "AllNoFilter",
            _ => {
                epics_println!("caPutLogInit config: Unknown (must be -1, 0, 1, or 2)");
                return CA_PUT_LOG_ERROR;
            }
        };
        epics_println!("caPutLogInit config: {name}");
        if self.clients.init(addr) != CA_PUT_LOG_SUCCESS
            || self.task.start(config, timeout, db) != CA_PUT_LOG_SUCCESS
        {
            return CA_PUT_LOG_ERROR;
        }
        let task = &self.task;
        if self
            .listener
            .init(db, move |d| task.send(d), move || task.stop())
            != CA_PUT_LOG_SUCCESS
        {
            return CA_PUT_LOG_ERROR;
        }
        self.initialized.store(true, Ordering::Release);
        at_exit("caPutLogExitProc", move || self.listener.stop());
        errlog_sev_printf(ErrlogSevEnum::Info, "caPutLog: successfully initialized\n");
        CA_PUT_LOG_SUCCESS
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use std::io::Write;
    use std::sync::{Arc, Mutex};

    use epics_base_rs::server::access_security::parse_acf;
    use epics_libcom_rs::runtime::log::{errlog_add_listener, errlog_flush};
    use epics_libcom_rs::runtime::stdio::redirect_stdout;

    #[derive(Clone, Default)]
    pub(crate) struct Captured(pub Arc<Mutex<Vec<u8>>>);

    impl Write for Captured {
        fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
            self.0.lock().unwrap().extend_from_slice(b);
            Ok(b.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    impl Captured {
        pub(crate) fn take(&self) -> String {
            String::from_utf8(std::mem::take(&mut *self.0.lock().unwrap())).unwrap()
        }
    }

    pub(crate) fn errlog_lines() -> Arc<Mutex<String>> {
        let seen = Arc::new(Mutex::new(String::new()));
        let sink = Arc::clone(&seen);
        errlog_add_listener(move |m| sink.lock().unwrap().push_str(m));
        seen
    }

    fn leaked() -> &'static CaPutLog {
        Box::leak(Box::new(CaPutLog::new(Box::leak(Box::new(Clients::new())))))
    }

    #[test]
    fn init_names_the_config_and_stops_at_a_bad_one() {
        let pl = leaked();
        let db = PvDatabase::new();
        let out = Captured::default();
        // caPutLog.c:86-101.
        let status = redirect_stdout(out.clone(), || pl.init(&db, None, CA_PUT_LOG_NONE, 0.0));
        assert_eq!(
            (status, out.take().as_str()),
            (0, "caPutLogInit config: Disabled\n")
        );
        let status = redirect_stdout(out.clone(), || pl.init(&db, None, 3, 0.0));
        assert_eq!(
            (status, out.take().as_str()),
            (
                -1,
                "caPutLogInit config: Unknown (must be -1, 0, 1, or 2)\n"
            )
        );
        assert!(!pl.initialized());
    }

    #[epics_base_rs::epics_test]
    async fn init_logs_trapped_puts_until_the_exit_proc() {
        use epics_base_rs::server::access_security::put_with_trap;
        use epics_base_rs::server::access_security::{TrapWriteChannel, TrapWriteMeta};
        use epics_base_rs::server::database::channel_io::ChannelTarget;
        use epics_base_rs::types::EpicsValue;
        use std::io::{BufRead, BufReader};

        let server = std::net::TcpListener::bind("127.0.0.1:0").expect("bind");
        let addr = format!("127.0.0.1:{}", server.local_addr().unwrap().port());
        let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .db_string(
                r#"record(ao, "CPL:INIT") { field(VAL, "1") }"#,
                &Default::default(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        db.acf().store(Some(Arc::new(
            parse_acf("ASG(DEFAULT) { RULE(1, WRITE, TRAPWRITE) }").unwrap(),
        )));
        let errlog = errlog_lines();
        let pl = leaked();
        let out = Captured::default();
        let db2 = Arc::clone(&db);
        let out2 = out.clone();
        // Started from a thread outside the runtime, as iocsh starts it.
        let status = std::thread::spawn(move || {
            redirect_stdout(out2, || {
                pl.init(&db2, Some(addr.as_bytes()), CA_PUT_LOG_ALL, 0.01)
            })
        })
        .join()
        .unwrap();
        assert_eq!(status, CA_PUT_LOG_SUCCESS);
        assert_eq!(out.take(), "caPutLogInit config: All\n");
        assert!(pl.initialized());
        pl.task().set_time_fmt(Some("T"));

        let channel = || {
            Some(TrapWriteChannel {
                db: (*db).clone(),
                target: ChannelTarget::RecordField {
                    record: db.get_record("CPL:INIT")?,
                    field: Arc::from("VAL"),
                },
                string_view: false,
            })
        };
        let meta = TrapWriteMeta {
            pv_name: b"CPL:INIT",
            user: b"u",
            host: "h",
            peer: "h",
            dbr_type: 0,
            channel: &channel,
        };
        put_with_trap(true, meta, EpicsValue::Double(2.0), |v| async {
            db.put_record_field_from_ca_no_notify("CPL:INIT", "VAL", v)
                .await
        })
        .await
        .unwrap();
        let (s, _) = server.accept().expect("accept");
        s.set_read_timeout(Some(fact_budget::FACT_BUDGET)).unwrap();
        let mut got = Vec::new();
        BufReader::new(s).read_until(b'\n', &mut got).unwrap();
        assert_eq!(got, b"T h u CPL:INIT new=2 old=1\n");

        // caPutLog.c:52-58: the task's mode and count, then the servers.
        redirect_stdout(out.clone(), || pl.show(9));
        let text = out.take();
        assert!(
            text.starts_with(
                "caPutLog mode: 1 = all (same value too, squash bursts)\ncaPutLog Total Count: 0\n"
            ),
            "{text}"
        );

        // caPutLogExitProc: caPutLogAsStop stops the task and the listener.
        std::thread::spawn(move || redirect_stdout(out.clone(), || pl.listener.stop()))
            .join()
            .unwrap();
        errlog_flush();
        let errlog = errlog.lock().unwrap().clone();
        assert!(
            errlog.contains("caPutLog: successfully initialized\n"),
            "{errlog}"
        );
        assert!(errlog.contains("caPutLog: disabled\n"), "{errlog}");
    }
}
