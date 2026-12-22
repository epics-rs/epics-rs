//! Modbus IOC — demonstrates the modbus-rs driver with Channel Access.
//!
//! Usage:
//!   cargo run --release -p modbus-ioc --bin modbus_ioc --features ioc -- ioc/st.cmd
//!
//! The startup script creates an IP octet port, a Modbus driver port, and
//! loads `db/modbus.db`. A Modbus/TCP server (a real PLC or a simulator such
//! as `diagslave` / pymodbus) must be reachable at the address in `st.cmd`.
// On `exec_backend` this program's `main` refuses instead of running, so
// everything below is unreachable in that configuration by construction.
// The default build still lints the file in full.
#![cfg_attr(exec_backend, allow(dead_code, unused_imports))]

use epics_base_rs::error::CaResult;
use epics_ca_rs::server::ioc_app::IocApplication;

#[cfg(tokio_backend)]
#[epics_base_rs::epics_main]
async fn main() -> CaResult<()> {
    let _ = tracing_subscriber::fmt()
        .with_writer(epics_base_rs::runtime::log::queued_stdout)
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info")),
        )
        .try_init();

    let args: Vec<String> = std::env::args().collect();

    epics_base_rs::runtime::env::set_default_path("MODBUS_IOC", env!("CARGO_MANIFEST_DIR"));

    let script = if args.len() > 1 && !args[1].starts_with('-') {
        args[1].clone()
    } else {
        epics_base_rs::stderr_println!("Usage: modbus_ioc <st.cmd>");
        std::process::exit(1);
    };

    let handle = epics_base_rs::runtime::task::runtime_handle();

    // The server port comes from `IocApplication::new()`, which resolves
    // EPICS_CAS_SERVER_PORT / EPICS_CA_SERVER_PORT through C
    // `envGetInetPortConfigParam` (`runtime::net::cas_server_port`).
    let mut app = IocApplication::new();

    // Universal asyn record device support, and with it the asyn iocsh
    // commands — `drvAsynIPPortConfigure` creates the underlying octet port.
    app = asyn_rs::adapter::register_asyn_device_support(app);

    // Modbus iocsh commands: modbusInterposeConfig, drvModbusAsynConfigure.
    app = modbus_rs::ioc::register_modbus_commands(app, handle);

    // The runner paired with the two protocol registrars, because `casr` and
    // `pvxsr` have to answer from the script's first line and `.run(runner)`
    // reaches only the interactive shell.
    epics_bridge_rs::qsrv::run_ca_pva_qsrv_ioc_app(app.startup_script(&script)).await
}

/// The `exec_backend` arm: the dual-protocol runner this IOC hands its
/// `IocApplication` to is compiled only on the tokio backend.
#[cfg(exec_backend)]
fn main() -> CaResult<()> {
    epics_base_rs::runtime::task::refuse_backend(
        "modbus_ioc needs the tokio backend; this build selects the \
         reactor-free execution model (EPICS_RS_BUILD_EXEC_BACKEND=thread).",
    )
}
