//! `procserv-rs` — Rust port of the EPICS procServ daemon.
//!
//! Drop-in for `epics-modules/procServ` deployments: same flag set,
//! same `PROCSERV_INFO` env contract, same per-line PTY behaviour.
//! See [`epics_tools_rs::procserv`] for architectural notes.

// Reached on Windows alone: a unix target that is not a host platform never
// gets here, because `build.rs` refuses the build outright. So the message
// names the port that is missing rather than a platform class.
#[cfg(not(procserv_host_platform))]
fn main() {
    epics_base_rs::stderr_println!(
        "procserv-rs needs forkpty(3); no Windows (ConPTY) backend exists yet"
    );
    std::process::exit(2);
}

#[cfg(procserv_host_platform)]
#[path = "procserv_rs/command_line.rs"]
mod command_line;

#[cfg(procserv_host_platform)]
mod app {
    use std::io::Write as _;
    use std::path::PathBuf;
    use std::process::ExitCode;
    use std::time::Duration;

    use epics_base_rs::runtime::crt_errno;
    use epics_tools_rs::procserv::{
        ProcServ, ProcServConfig, ProcServError,
        config::{ChildConfig, KeyBindings, ListenConfig, LoggingConfig},
        console,
        daemon::{DaemonParent, HeldSignals, fork_and_go, install_signal_handlers},
        endpoint::{Endpoint, UnixEndpoint, parse_endpoint},
        listener::bind_endpoints,
        outlet::DetachedStderr,
        restart::RestartPolicy,
        sidecar::LogFile,
    };

    use crate::command_line::{self, Args, CommandLine};

    fn build_config(args: Args) -> Result<ProcServConfig, String> {
        let mut command = args.command.into_iter();
        let program = PathBuf::from(command.next().ok_or("missing argument")?);

        // C `ctlPortLocal`, `logPortLocal`: a control port is on localhost
        // unless --allow, a log port on every interface unless --restrict.
        let mut control = args
            .control
            .iter()
            .map(|spec| parse_endpoint(spec, !args.allow))
            .collect::<Result<Vec<_>, _>>()?;
        control.extend(
            args.unix_path
                .map(|path| Endpoint::Unix(UnixEndpoint::filesystem(path))),
        );
        let log = args
            .log_port
            .map(|spec| parse_endpoint(spec, args.restrict))
            .transpose()?;

        let time_format = args.time_format.unwrap_or_else(|| "%c".into());
        let key = |c: u8| (c != 0).then_some(c);
        Ok(ProcServConfig {
            foreground: args.foreground || args.debug,
            listen: ListenConfig { control, log },
            keys: KeyBindings {
                kill: key(args.kill_key),
                toggle_restart: key(args.toggle_key),
                // ^R and ^Q are fixed in C.
                restart: Some(0x12),
                quit: Some(0x11),
                logout: key(args.logout_key),
            },
            child: ChildConfig {
                // C's `childName` is the command as given, not its basename:
                // the messages tell the two apart (`procServ.cc:455-457`).
                name: args.name.unwrap_or_else(|| program.display().to_string()),
                program,
                args: command.collect(),
                cwd: args.chdir,
                kill_signal: args.kill_signal,
                core_size: args.core_size,
                child_exec: args.exec,
                ignore_chars: args.ignore,
            },
            logging: LoggingConfig {
                log_path: args.log_file,
                pid_path: args.pid_file.filter(|path| !path.as_os_str().is_empty()),
                info_path: args.info_file,
                stamp_log: args.stamp_log,
                stamp_format: args
                    .stamp_format
                    .unwrap_or_else(|| format!("[{time_format}] ")),
                time_format,
            },
            restart: RestartPolicy {
                max_restarts: args.max_restarts.unwrap_or(u32::MAX),
                window: args.restart_window,
                delay: Duration::from_secs(1),
            },
            restart_mode: args.restart_mode,
            holdoff: args.holdoff,
            wait_for_manual_start: args.wait,
        })
    }

    pub fn entry() -> ExitCode {
        let argv: Vec<_> = std::env::args_os().collect();
        let program = argv
            .first()
            .map_or("procserv-rs".into(), |name| name.to_string_lossy());

        let mut said = String::new();
        let command_line = command_line::read(&argv, &mut said);
        epics_base_rs::stderr_print!("{said}");
        let print = |text: String, code| {
            // As C's printf: a reader that has gone is not an error.
            let _ = std::io::stdout().write_all(text.as_bytes());
            code
        };
        let mut args = match command_line {
            CommandLine::Run(args) => *args,
            CommandLine::Help => {
                let help = command_line::usage(&program) + command_line::HELP;
                return print(help, ExitCode::SUCCESS);
            }
            CommandLine::Version => {
                let version = concat!("procserv-rs ", env!("CARGO_PKG_VERSION"), "\n");
                return print(version.into(), ExitCode::SUCCESS);
            }
            CommandLine::Refused => {
                return print(command_line::usage(&program), ExitCode::FAILURE);
            }
        };
        if args.pid_file.is_none() {
            args.pid_file = std::env::var_os("PROCSERV_PID").map(PathBuf::from);
        }

        args.debug |= std::env::var_os("PROCSERV_DEBUG").is_some();
        let quiet = args.quiet;
        // `--debug` alone stays in the foreground, but without a console.
        let has_console = args.foreground;

        // On stderr: stdout carries the child's output under `--logfile -`.
        let _ = tracing_subscriber::fmt()
            .with_env_filter(
                tracing_subscriber::EnvFilter::try_from_default_env().unwrap_or_else(|_| {
                    tracing_subscriber::EnvFilter::new(if args.debug { "debug" } else { "warn" })
                }),
            )
            .with_writer(|| epics_base_rs::runtime::log::StagedStderr)
            .with_ansi(epics_base_rs::runtime::log::stderr_is_terminal())
            .try_init();

        let cfg = match build_config(args) {
            Ok(c) => c,
            Err(e) => {
                epics_base_rs::stderr_println!("{program}: {e}");
                return ExitCode::FAILURE;
            }
        };
        let foreground = cfg.foreground;

        // Reject a config that cannot run (no control endpoint, empty
        // program) HERE in the foreground process, before binding or
        // forking. `ProcServ::new`'s own `validate()` runs post-fork in the
        // daemon child (procserv_rs.rs build below), where the parent has
        // already written the pidfile and `exit(0)`'d — a failure there is a
        // headless-daemon false-success (PS-51, sibling of PS-49's pre-fork
        // bind). C makes the control port a required positional, rejected
        // during getopt before `forkAndGo` (procServ.cc:551). Same
        // validation owner (`ProcServConfig::validate`) as the library path,
        // run at the foreground gate here for both modes.
        if let Err(e) = cfg.validate() {
            epics_base_rs::stderr_println!("{program}: {e}");
            return ExitCode::FAILURE;
        }

        let held_signals = HeldSignals::hold(has_console);
        // Its threads are to hold the signals too. Dropped last, after all that
        // may still say something.
        let _stderr = foreground.then(|| {
            DetachedStderr::detach().inspect_err(|e| {
                tracing::warn!(error = %e, "procserv-rs: a terminal that does not read can stop the server")
            })
        });

        // Bind every control + log listener in THIS (foreground) process,
        // before daemonizing, so a bind failure (EADDRINUSE, abstract socket
        // on a non-Linux host, bad UNIX path) aborts startup with a real
        // non-zero exit instead of leaving a daemonized-but-headless IOC
        // (PS-49). C binds every acceptItem before `forkAndGo` and
        // `exit(error)`s on failure (procServ.cc:513-543,551). A short-lived
        // current-thread runtime supplies the reactor the bind helpers need;
        // it is fully dropped (no tokio worker thread) before the fork, and
        // the bound fds are inherited by the daemon child across it.
        let prebound = {
            let bind_rt = match tokio::runtime::Builder::new_current_thread()
                .enable_all()
                .build()
            {
                Ok(r) => r,
                Err(e) => {
                    epics_base_rs::stderr_println!("procserv-rs: bind runtime build failed: {e}");
                    return ExitCode::FAILURE;
                }
            };
            let result = bind_rt.block_on(async { bind_endpoints(&cfg.listen) });
            // `bind_rt` drops here, before `fork_and_go`.
            match result {
                Ok(listeners) => listeners,
                Err(ProcServError::ListenerBind {
                    role,
                    endpoint,
                    source,
                }) => {
                    epics_base_rs::stderr_println!(
                        "Caught an exception creating the initial {role} telnet port ({endpoint}): {}",
                        crt_errno::strerror(&source)
                    );
                    let errno = crt_errno::errno(&source).unwrap_or(1);
                    epics_base_rs::stderr_println!("{program}: Exiting with error code: {errno}");
                    return ExitCode::from(errno as u8);
                }
                Err(e) => {
                    epics_base_rs::stderr_println!("{program}: {e}");
                    return ExitCode::FAILURE;
                }
            }
        };

        // Here, for its message and for a manager that looks for the file as
        // soon as this process ends (procServ.cc:553).
        let log = LogFile::new(&cfg.logging);

        // Daemonize BEFORE starting the tokio runtime — the runtime's
        // worker threads don't survive fork(). After fork_and_go returns
        // we're in the daemon child (or directly in foreground mode) and
        // safe to start tokio. The foreground parent prints the spawn
        // notice + no-log-file warning (unless `quiet`) and waits for the pid
        // file of the daemon before exiting (procServ.cc:887-899).
        // The listeners bound above are inherited by the daemon child here.
        let mut launcher = None;
        if !foreground {
            let parent = DaemonParent {
                name: &program,
                pid_path: cfg.logging.pid_path.as_deref(),
                quiet,
                has_logfile: log.as_ref().is_some_and(LogFile::is_open),
                has_logport: cfg.listen.log.is_some(),
            };
            launcher = match fork_and_go(parent) {
                Ok(launcher) => Some(launcher),
                Err(e) => {
                    epics_base_rs::stderr_println!("procserv-rs: daemonize failed: {e}");
                    return ExitCode::FAILURE;
                }
            };
        }

        // C `procServ.cc:566-569`: in foreground mode the launching
        // terminal becomes a client — UNLESS the log goes to stdout
        // (`--logfile -`), where the child's output already lands on the
        // terminal and a console client would double it.
        let logs_to_stdout = cfg
            .logging
            .log_path
            .as_deref()
            .is_some_and(|p| p.as_os_str() == "-");
        let attach_console = has_console && !logs_to_stdout;
        let debug_output = if foreground && !has_console && !logs_to_stdout {
            LogFile::new(&LoggingConfig {
                log_path: Some("-".into()),
                ..LoggingConfig::default()
            })
        } else {
            None
        };

        // Before anything else can fail: `server` owns the listeners from here.
        let server = match ProcServ::new(cfg) {
            Ok(s) => s
                .with_prebound(prebound)
                .with_log(log)
                .with_held_signals(held_signals),
            Err(e) => {
                tracing::error!(error = %e, "procserv-rs: build failed");
                return ExitCode::FAILURE;
            }
        };

        let runtime = match tokio::runtime::Builder::new_multi_thread()
            .enable_all()
            .build()
        {
            Ok(r) => r,
            Err(e) => {
                tracing::error!(error = %e, "procserv-rs: tokio runtime build failed");
                return ExitCode::FAILURE;
            }
        };

        let ended = runtime.block_on(async move {
            // The `TtyGuard` must outlive the session: dropping it restores
            // the terminal's echo/canonical mode (C `ttySetCharNoEcho(false)`
            // after the select loop, procServ.cc:684).
            let (console, _tty_guard) = if attach_console {
                match console::attach_console() {
                    Ok((client, guard)) => (Some(client), Some(guard)),
                    Err(e) => {
                        // C never checks; a terminal we cannot attach is not
                        // a reason to refuse to supervise the child — the
                        // control port still works.
                        tracing::error!(error = %e, "procserv-rs: unable to attach the console; continuing without it");
                        (None, None)
                    }
                }
            } else {
                (None, None)
            };

            // Registration is non-fatal (PS-50): a failed handler is logged
            // and dropped inside `install_signal_handlers`, never aborting
            // the already-daemonized child. Matches C's unchecked sigaction
            // (procServ.cc:496-509).
            let shutdown = install_signal_handlers(has_console).await;

            let server = server.with_shutdown(async {
                let reason = shutdown.wait().await.ok();
                tracing::info!(?reason, "procserv-rs: shutdown signal");
            });
            let server = match launcher {
                Some(launcher) => server.with_launcher(launcher),
                None => server,
            };
            let server = match debug_output {
                Some(output) => server.with_debug_output(output),
                None => server,
            };
            let server = match console {
                Some(c) => server.with_console(c),
                None => server,
            };

            match server.run().await {
                // Return the child's last exit code as our own, like
                // C procServ (childExitCode, procServ.cc:701). Exit
                // codes are 0-255; clamp the byte cast accordingly.
                Ok(code) => ExitCode::from(code as u8),
                Err(e) => {
                    tracing::error!(error = %e, "procserv-rs: runtime error");
                    ExitCode::FAILURE
                }
            }
        });
        // A log that takes nothing more has been given up by now; its write
        // would hold up the drop of the runtime for ever.
        runtime.shutdown_background();
        ended
    }

    #[cfg(test)]
    mod tests {
        use super::*;
        use std::ffi::OsString;
        use std::net::SocketAddr;

        fn config(argv: &[&str]) -> Result<ProcServConfig, String> {
            let argv: Vec<OsString> = ["procServ"].iter().chain(argv).map(Into::into).collect();
            match command_line::read(&argv, &mut String::new()) {
                CommandLine::Run(args) => build_config(*args),
                _ => panic!("{argv:?} is refused"),
            }
        }

        fn tcp(endpoint: &Endpoint) -> SocketAddr {
            match endpoint {
                Endpoint::Tcp(addr) => *addr,
                other => panic!("not a TCP endpoint: {other:?}"),
            }
        }

        #[test]
        fn allow_and_restrict_choose_the_interface() {
            for (argv, control, log) in [
                (&[][..], "127.0.0.1:4051", "0.0.0.0:7000"),
                (&["--allow"], "0.0.0.0:4051", "0.0.0.0:7000"),
                (&["--restrict"], "127.0.0.1:4051", "127.0.0.1:7000"),
            ] {
                let argv = [argv, &["-l", "7000", "-P", "4051", "ioc"]].concat();
                let listen = config(&argv).unwrap().listen;
                assert_eq!(tcp(&listen.control[0]), control.parse().unwrap());
                assert_eq!(tcp(&listen.log.unwrap()), log.parse().unwrap());
            }
            for (argv, control) in [
                (&[][..], "127.0.0.1:4051"),
                (&["--allow"], "192.168.1.5:4051"),
            ] {
                let argv = [argv, &["192.168.1.5:4051", "ioc"]].concat();
                let listen = config(&argv).unwrap().listen;
                assert_eq!(tcp(&listen.control[0]), control.parse().unwrap());
            }
        }

        #[test]
        fn control_endpoints_keep_their_order_with_unixpath_last() {
            let argv = [
                "--unixpath",
                "/run/a",
                "-P",
                "4051",
                "-P",
                "unix:::0660:/run/b",
            ];
            let control = config(&[&argv[..], &["ioc"]].concat())
                .unwrap()
                .listen
                .control;
            assert_eq!(control.len(), 3);
            assert_eq!(tcp(&control[0]), "127.0.0.1:4051".parse().unwrap());
            let unix = |endpoint: &Endpoint| match endpoint {
                Endpoint::Unix(unix) => (unix.name.clone(), unix.perms),
                other => panic!("not a UNIX endpoint: {other:?}"),
            };
            assert_eq!(unix(&control[1]), ("/run/b".into(), 0o660));
            assert_eq!(unix(&control[2]), ("/run/a".into(), 0o666));
        }

        #[test]
        fn a_bad_endpoint_is_refused_in_c_s_words() {
            for spec in ["", "not-a-port", "4051x"] {
                for argv in [&["-P", spec, "ioc"][..], &["-l", spec, "0", "ioc"]] {
                    assert_eq!(
                        config(argv).unwrap_err(),
                        format!("Invalid socket spec '{spec}'")
                    );
                }
            }
        }

        #[test]
        fn defaults_are_those_of_c() {
            let config = config(&["0", "/opt/ioc/st.cmd", "a"]).unwrap();
            assert_eq!(config.child.name, "/opt/ioc/st.cmd");
            assert_eq!(config.child.program, PathBuf::from("/opt/ioc/st.cmd"));
            assert_eq!(config.child.args, ["a"]);
            assert_eq!(config.child.child_exec, None);
            assert_eq!(config.keys.kill, Some(0x18));
            assert_eq!(config.keys.toggle_restart, Some(0x14));
            assert_eq!(config.keys.restart, Some(0x12));
            assert_eq!(config.keys.quit, Some(0x11));
            assert_eq!(config.keys.logout, None);
            assert_eq!(config.logging.time_format, "%c");
            assert_eq!(config.logging.stamp_format, "[%c] ");
            assert_eq!(config.logging.pid_path, None);
            assert_eq!(config.restart.max_restarts, u32::MAX);
            assert!(!config.foreground);
        }

        #[test]
        fn an_empty_value_switches_a_key_or_the_pid_file_off() {
            let config = config(&["--killcmd=", "-p", "", "0", "ioc"]).unwrap();
            assert_eq!(config.keys.kill, None);
            assert_eq!(config.logging.pid_path, None);
        }

        #[test]
        fn the_log_stamp_is_built_from_the_time_format_unless_given() {
            let stamp = |argv: &[&str]| {
                let config = config(&[argv, &["0", "ioc"]].concat()).unwrap();
                config.logging.stamp_format
            };
            assert_eq!(stamp(&["--logstamp", "--timefmt", "%H:%M"]), "[%H:%M] ");
            assert_eq!(stamp(&["--logstamp=RAW ", "--timefmt", "%H:%M"]), "RAW ");
        }
    }
}

#[cfg(procserv_host_platform)]
fn main() -> std::process::ExitCode {
    app::entry()
}

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
