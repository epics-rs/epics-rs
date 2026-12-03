//! The `pva` link set (pvalink) must install at the base
//! `AfterCaLinkInit` seam via
//! [`IocApplication::register_link_type`], so a pva link
//! loaded before iocInit has its link set registered and its CP link
//! opened (background connect started) while iocInit is still running —
//! matching pvxs opening pvalink channels at `initHookAfterIocBuilt`
//! (`linkGlobal_t::init`).
//!
//! Pre-fix, pvalink installed inside the Phase-3 protocol runner
//! (`run_ca_pva_qsrv_ioc_app`'s), AFTER iocInit. This test drives the
//! PRODUCTION `IocApplication::run` path with a CUSTOM runner that
//! installs nothing itself: the registered seam installer is therefore
//! the ONLY thing that can make the `pva` scheme appear, so a pre-fix
//! tree (no seam installer) fails the assertion below.
//!
//! Needs both `qsrv` (the runner + the `pvalink_link_set_install` shim
//! live there) and `pvalink` (the resolver); the shim is an empty no-op
//! installer without the latter.
#![cfg(all(feature = "qsrv", feature = "pvalink"))]

// RTEMS-EXEC-MODEL-ALLOW(1): checked - these run and pass in the exec-backend
// suite.

use epics_base_rs::server::ioc_app::{IocApplication, RunOutcome};

/// In a process of its own: its `iocInit` is the process's one, and the
/// `iocShutdown` the run ends in stops the callback bands and the `scanOnce`
/// worker every other test of the process uses.
#[tokio::test(flavor = "multi_thread")]
async fn pvalink_installs_at_iocinit_seam() {
    // QSRV2 on and no ignore list, whatever the ambient environment; the
    // pvalink monitor's search stays on localhost.
    if own_process::rerun_with_env(&[
        ("PVXS_QSRV_ENABLE", Some("YES")),
        ("EPICS_IOC_IGNORE_SERVERS", None),
        ("EPICS_PVA_AUTO_ADDR_LIST", Some("NO")),
        ("EPICS_PVA_ADDR_LIST", Some("127.0.0.1")),
    ]) {
        return;
    }

    // A Passive `calc` holder whose INPA is a CP pvalink in the canonical
    // pvxs JSON longhand. The install scan walks `record_link_fields`,
    // which surfaces every link-bearing field — the record-specific
    // INPA–INPU used here as well as a device-support `ai`'s/`ao`'s
    // `common.text.inp`/`common.text.out`. `proc: 'CP'` keeps it a `PvaJson` link,
    // which the install scan always pre-opens (no bare-PV early-out) — so
    // its monitor identity is in the registry when iocInit returns. PINI=NO / SCAN=Passive so the record never self-processes.
    let dir = tempfile::tempdir().expect("temp dir");
    let db_path = dir.path().join("seam.db");
    std::fs::write(
        &db_path,
        "record(calc, \"PVALINK:SEAM:HOLDER\") {\n\
         \tfield(INPA, \"{pva: { pv: 'PVALINK:SEAM:SRC', proc: 'CP' }}\")\n\
         \tfield(CALC, \"A\")\n\
         \tfield(PINI, \"NO\")\n\
         \tfield(SCAN, \"Passive\")\n\
         }\n",
    )
    .expect("write seam.db");
    let stcmd_path = dir.path().join("st.cmd");
    // Without the `iocInit` the script is a custom `main`'s and the runner
    // below never runs.
    std::fs::write(
        &stcmd_path,
        format!("dbLoadRecords(\"{}\")\niocInit\n", db_path.display()),
    )
    .expect("write st.cmd");

    // The seam under test: register the pvalink installer at IOC
    // construction. The custom runner below installs no link set, so
    // this is the only path that can register the `pva` scheme.
    let outcome = IocApplication::new()
        .startup_script(stcmd_path.to_str().unwrap())
        .register_link_type("pva", epics_bridge_rs::qsrv::pvalink_link_set_install)
        .run_outcome(|config| async move {
            // By here iocInit has fired the seam installer (which
            // registered the `pva` lset and pre-opened the CP link).

            // The `pva` link set is registered — the installer fired
            //    at the `AfterCaLinkInit` seam, not in a Phase-3 runner.
            //    The custom runner installs nothing, so a pre-fix tree
            //    (no seam installer) would leave `pva` unregistered here.
            let schemes = config.db.registered_link_schemes().await;
            assert!(
                schemes.iter().any(|s| s == "pva"),
                "the `pva` link set must be registered at the iocInit \
                 AfterCaLinkInit seam (registered schemes: {schemes:?})"
            );

            Ok(())
        })
        .await
        .expect("IOC run returns Ok after the seam assertions");
    assert_eq!(outcome, RunOutcome::Served);
}
