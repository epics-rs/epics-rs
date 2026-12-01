//! Scope Simulator IOC — st.cmd-style startup using IocApplication.
//!
//! Port of EPICS testAsynPortDriver as an IOC with Channel Access.
//! Uses universal asyn device support (standard asyn DTYPs with @asyn() links).
//!
//! Usage:
//!   cargo run --release -p scope-ioc --features ioc --bin scope_ioc -- ioc/st.cmd
// On `exec_backend` this program's `main` refuses instead of running, so
// everything below is unreachable in that configuration by construction.
// The default build still lints the file in full.
#![cfg_attr(exec_backend, allow(dead_code, unused_imports))]

use std::sync::Arc;

use epics_libcom_rs::runtime::sync::EpicsEvent;

use asyn_rs::runtime::config::RuntimeConfig;
use asyn_rs::runtime::port::{PortRuntimeHandle, create_port_runtime};
use scope_ioc::driver::*;

use epics_base_rs::error::CaResult;
use epics_base_rs::server::iocsh::registry::*;
use epics_ca_rs::server::ioc_app::IocApplication;
use epics_libcom_rs::cfmt::CFloat;

// ========== DriverHolder + Command Handlers ==========

struct DriverHolder {
    runtime: std::sync::Mutex<Option<PortRuntimeHandle>>,
    notify: std::sync::Mutex<Option<Arc<EpicsEvent>>>,
    indices: std::sync::Mutex<Option<ParamIndices>>,
}

impl DriverHolder {
    fn new() -> Arc<Self> {
        Arc::new(Self {
            runtime: std::sync::Mutex::new(None),
            notify: std::sync::Mutex::new(None),
            indices: std::sync::Mutex::new(None),
        })
    }
}

struct ConfigHandler {
    holder: Arc<DriverHolder>,
}

impl CommandHandler for ConfigHandler {
    fn call(&self, args: &[ArgValue], ctx: &CommandContext) -> CommandResult {
        let port_name = match &args[0] {
            ArgValue::String(s) => s.to_str()?.to_owned(),
            _ => return Err("portName required".into()),
        };
        // An omitted C int is 0, which C's constructor makes 100; omitted
        // here keeps the 1000 this command had before it took the argument.
        let max_points = match args.get(1) {
            Some(ArgValue::Int(n)) => *n as i32,
            _ => DEFAULT_MAX_POINTS,
        };

        println!("scopeSimulatorConfig: port={port_name}");

        let claim = asyn_rs::manager::claim_port_driver(&port_name).map_err(|e| e.to_string())?;
        let notify = Arc::new(EpicsEvent::new());
        let driver = ScopeSimulator::new(&port_name, max_points, notify.clone());
        let indices = driver.param_indices();

        // Create the port runtime (actor thread + PortHandle)
        let (runtime_handle, _actor_jh) =
            create_port_runtime(&claim, driver, RuntimeConfig::default())
                .map_err(|e| e.to_string())?;

        // Register port in global registry so universal asyn device support can find it
        let port_handle = runtime_handle.port_handle().clone();
        claim
            .publish(
                port_handle.clone(),
                ctx.db().scan_control().interrupt_gate(),
            )
            .map_err(|e| e.to_string())?;

        start_sim_task(port_handle, notify.clone(), indices).map_err(|e| e.to_string())?;

        *self.holder.runtime.lock().unwrap() = Some(runtime_handle);
        *self.holder.notify.lock().unwrap() = Some(notify);
        *self.holder.indices.lock().unwrap() = Some(indices);

        Ok(CommandOutcome::Continue)
    }
}

struct ReportHandler {
    holder: Arc<DriverHolder>,
}

impl CommandHandler for ReportHandler {
    fn call(&self, _args: &[ArgValue], _ctx: &CommandContext) -> CommandResult {
        let guard = self.holder.runtime.lock().unwrap();
        let runtime = match guard.as_ref() {
            Some(r) => r,
            None => {
                println!("No ScopeSimulator configured");
                return Ok(CommandOutcome::Continue);
            }
        };

        let indices = self
            .holder
            .indices
            .lock()
            .unwrap()
            .expect("indices not set");

        let handle = runtime.port_handle();

        let run = handle.read_int32_blocking(indices.p_run, 0).unwrap_or(0);
        let max_pts = handle
            .read_int32_blocking(indices.p_max_points, 0)
            .unwrap_or(0);
        let update_t = handle
            .read_float64_blocking(indices.p_update_time, 0)
            .unwrap_or(0.0);
        let vpd = handle
            .read_float64_blocking(indices.p_volts_per_div, 0)
            .unwrap_or(0.0);
        let tpd = handle
            .read_float64_blocking(indices.p_time_per_div, 0)
            .unwrap_or(0.0);
        let noise = handle
            .read_float64_blocking(indices.p_noise_amplitude, 0)
            .unwrap_or(0.0);
        let offset = handle
            .read_float64_blocking(indices.p_volt_offset, 0)
            .unwrap_or(0.0);
        let min_v = handle
            .read_float64_blocking(indices.p_min_value, 0)
            .unwrap_or(0.0);
        let max_v = handle
            .read_float64_blocking(indices.p_max_value, 0)
            .unwrap_or(0.0);
        let mean_v = handle
            .read_float64_blocking(indices.p_mean_value, 0)
            .unwrap_or(0.0);

        println!("ScopeSimulator Report");
        println!("  Run:            {}", if run != 0 { "Yes" } else { "No" });
        println!("  MaxPoints:      {max_pts}");
        println!("  UpdateTime:     {:.3} s", CFloat(update_t));
        println!("  VoltsPerDiv:    {:.3} V", CFloat(vpd));
        println!("  TimePerDiv:     {:.4} s", CFloat(tpd));
        println!("  VoltOffset:     {:.3} V", CFloat(offset));
        println!("  NoiseAmplitude: {:.3} V", CFloat(noise));
        println!("  MinValue:       {:.4}", CFloat(min_v));
        println!("  MaxValue:       {:.4}", CFloat(max_v));
        println!("  MeanValue:      {:.4}", CFloat(mean_v));

        Ok(CommandOutcome::Continue)
    }
}

// ========== Main ==========

#[cfg(tokio_backend)]
#[epics_base_rs::epics_main]
async fn main() -> CaResult<()> {
    let args: Vec<String> = std::env::args().collect();

    epics_base_rs::runtime::env::set_default_path("SCOPE_IOC", env!("CARGO_MANIFEST_DIR"));

    let script = if args.len() > 1 && !args[1].starts_with('-') {
        args[1].clone()
    } else {
        epics_base_rs::stderr_println!("Usage: scope_ioc <st.cmd>");
        std::process::exit(1);
    };

    let holder = DriverHolder::new();
    let holder_for_config = holder.clone();
    let holder_for_report = holder.clone();

    // The server port comes from `IocApplication::new()`, which resolves
    // EPICS_CAS_SERVER_PORT / EPICS_CA_SERVER_PORT through C
    // `envGetInetPortConfigParam` (`runtime::net::cas_server_port`).
    let mut app = IocApplication::new();
    let (asyn_name, asyn_factory) = asyn_rs::asyn_record::asyn_record_factory();
    app = app.register_record_type(asyn_name, move || asyn_factory());

    // Register universal asyn device support (lowest priority — registered first)
    app = asyn_rs::adapter::register_asyn_device_support(app);

    app = app.register_startup_command(CommandDef::new(
        "scopeSimulatorConfig",
        vec![
            ArgDesc {
                name: "portName",
                arg_type: ArgType::String,
            },
            ArgDesc {
                name: "max points",
                arg_type: ArgType::Int,
            },
        ],
        "scopeSimulatorConfig portName [maxPoints] - Configure scope simulator driver",
        ConfigHandler {
            holder: holder_for_config,
        },
    ));

    app = app.register_shell_command(CommandDef::new(
        "scopeSimulatorReport",
        vec![ArgDesc {
            name: "level",
            arg_type: ArgType::Int,
        }],
        "scopeSimulatorReport [level] - Report scope simulator status",
        ReportHandler {
            holder: holder_for_report,
        },
    ));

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
        "scope_ioc needs the tokio backend; this build selects the \
         reactor-free execution model (EPICS_RS_BUILD_EXEC_BACKEND=thread).",
    )
}
