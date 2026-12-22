//! Central supervisor task — the heart of the procserv daemon.
//!
//! ## Hub-and-spoke architecture
//!
//! C procServ uses a single `poll(2)` loop that iterates a linked
//! list of `connectionItem*`s and dispatches `readFromFd()` /
//! `Send()` virtuals. Output fan-out goes through `SendToAll(buf,
//! count, sender)` which excludes the originator from the
//! party-line.
//!
//! The Rust port keeps the same party-line semantics but maps it
//! onto tokio with a hub-and-spoke shape:
//!
//! ```text
//!                       ┌──────────────────┐
//!                       │   Supervisor     │
//!                       │   (single task)  │
//!                       └────┬────┬────┬───┘
//!     inbound_rx (mpsc)      │    │    │      outbound_tx (mpsc, one per peer)
//!     ┌──────────────────────┘    │    └──────────────────┐
//!     │                           │                       │
//! ┌───▼──────┐               ┌────▼─────┐           ┌─────▼─────┐
//! │ Client A │               │ Client B │           │ ChildPTY  │
//! └──────────┘               └──────────┘           └───────────┘
//! ```
//!
//! When client A types: A's read task → `inbound_tx` → supervisor
//! receives, scans for menu keys, then forwards the bytes to the PTY
//! child ONLY — never to the other clients. Every client (A included)
//! then sees the keystroke once when the PTY echoes it back. This
//! matches C `SendToAll(buf, len, this)`, where a client sender's bytes
//! reach only the process recipient (`procServ.cc:754-756`).
//!
//! When the PTY emits output: child task → `child_rx` → supervisor
//! → all clients' `outbound_tx`s + log file (never back to the child).

use std::collections::{HashMap, VecDeque};
use std::convert::Infallible;
use std::future::{Future, poll_fn};
use std::pin::Pin;
use std::sync::Arc;
use std::task::Poll;
use std::time::{Duration, SystemTime};

use epics_base_rs::runtime::task::{Instant, Sleep};
use tokio::sync::mpsc;
use tokio::task::JoinSet;

use crate::procserv::child::{ChildEvent, ChildExit, ChildHandle, ChildSpec};
use crate::procserv::client::{
    CLIENT_SEND_TIMEOUT, ClientHandle, ClientId, ClientMeta, InboundEvent, IncomingClient,
    OutboundFrame, spawn_client,
};
use crate::procserv::config::{KeyBindings, ProcServConfig};
use crate::procserv::daemon::{HeldSignals, Launcher, recv_optional_signal};
use crate::procserv::error::{ProcServError, ProcServResult};
use crate::procserv::listener::{PreboundListener, bind_endpoints};
use crate::procserv::menu::{Action, scan as menu_scan};
use crate::procserv::messages;
use crate::procserv::outlet::LAST_WORDS;
use crate::procserv::restart::{Due, LaunchGate, RestartTracker};
use crate::procserv::sidecar::{
    InfoSnapshot, LogFile, SideFile, render_procserv_info_env, stamp_lines,
};

/// Top-level handle. Construct via [`Self::new`], drive with [`Self::run`].
pub struct ProcServ {
    config: Arc<ProcServConfig>,
    /// Listeners bound before this handle was built. The daemon binary
    /// binds them in the foreground parent *before* `fork_and_go` so a bind
    /// failure fail-fasts there (PS-49) and the bound fds are inherited by
    /// the daemon child; `None` (foreground/library use) makes `bootstrap`
    /// bind them itself, where a `?` failure already reaches the launching
    /// process directly.
    prebound: Option<Vec<PreboundListener>>,
    launcher: Option<Launcher>,
    /// The launching terminal, attached as a client in foreground mode
    /// (C `AddConnection(clientFactory(0))`, `procServ.cc:568`). Built by
    /// the binary, which owns the `inFgMode && logFile != "-"` gate.
    console: Option<IncomingClient>,
    log: Option<LogFile>,
    debug_output: Option<LogFile>,
    shutdown: Shutdown,
    held_signals: Option<HeldSignals>,
}

/// The request to end the server.
type Shutdown = Pin<Box<dyn Future<Output = ()> + Send + Sync>>;

impl ProcServ {
    /// Construct from validated config. Does not yet open listeners
    /// or spawn the child — call [`Self::run`]. Listeners are bound by
    /// `run`/`bootstrap` unless supplied via [`Self::with_prebound`].
    pub fn new(config: ProcServConfig) -> ProcServResult<Self> {
        config.validate().map_err(ProcServError::Config)?;
        Ok(Self {
            config: Arc::new(config),
            prebound: None,
            launcher: None,
            console: None,
            log: None,
            debug_output: None,
            shutdown: Box::pin(std::future::pending()),
            held_signals: None,
        })
    }

    /// Let these signals through once [`Self::run`] handles SIGHUP and before
    /// it launches a child. The other handlers have to be there by then.
    pub fn with_held_signals(mut self, signals: HeldSignals) -> Self {
        self.held_signals = Some(signals);
        self
    }

    /// Let the foreground command end once signals are handled and the pid file,
    /// if there is one, is written.
    pub fn with_launcher(mut self, launcher: Launcher) -> Self {
        self.launcher = Some(launcher);
        self
    }

    /// Take over the log that the launching process opened before it went to
    /// the background, where it could still say that it did not open.
    pub fn with_log(mut self, log: Option<LogFile>) -> Self {
        self.log = log;
        self
    }

    /// Write everything that goes to the clients to `output` as well, as
    /// `--debug` does on stdout (C `debugFD`, `procServ.cc:750`).
    pub fn with_debug_output(mut self, output: LogFile) -> Self {
        self.debug_output = Some(output);
        self
    }

    /// End the server when `shutdown` resolves, as C procServ does on
    /// SIGTERM: the clients are told, the child is killed and [`Self::run`]
    /// returns the last child exit code.
    pub fn with_shutdown(
        mut self,
        shutdown: impl Future<Output = ()> + Send + Sync + 'static,
    ) -> Self {
        self.shutdown = Box::pin(shutdown);
        self
    }

    /// Attach the launching terminal as a client, so the operator types
    /// into the child and sees its output inline (C `procServ.cc:566-569`).
    /// Build it with [`crate::procserv::console::attach_console`]; it joins
    /// the roster through the same path as an accepted socket, greeting and
    /// all.
    pub fn with_console(mut self, console: IncomingClient) -> Self {
        self.console = Some(console);
        self
    }

    /// Adopt listeners already bound in the foreground process (see
    /// [`crate::procserv::listener::bind_endpoints`]). The daemon binary
    /// uses this so the fail-fast bind happens before `fork_and_go` and the
    /// bound fds cross the fork into the daemon child (PS-49).
    pub fn with_prebound(mut self, listeners: Vec<PreboundListener>) -> Self {
        self.prebound = Some(listeners);
        self
    }

    /// Run until shutdown. Returns the last child exit code (procserv's
    /// own process exit status, C `childExitCode` — `procServ.cc:701`).
    /// Returns when:
    /// - the configured restart policy refuses a respawn (limit hit)
    /// - the user issues the `quit` keystroke
    /// - one-shot mode ends the supervisor
    /// - the future of [`Self::with_shutdown`] resolves
    pub async fn run(self) -> ProcServResult<i32> {
        let mut state =
            SupervisorState::bootstrap(self.config, self.prebound, self.launcher, self.log).await?;
        state.debug_output = self.debug_output;
        if let Some(signals) = self.held_signals {
            signals.release();
        }
        // C adds the console connection to the same list the accept items
        // feed (`AddConnection`, `procServ.cc:568`), before the loop that
        // launches the first child — so the greeting and the launch are on
        // screen before the child's first output.
        if let Some(console) = self.console {
            state.handle_new_client(console);
        }
        state.run_until(self.shutdown).await
    }
}

/// Internal supervisor state. Owns the roster of clients, the child
/// handle (or `None` when between restarts), the restart tracker,
/// and the inbound mpsc that all peers feed.
struct SupervisorState {
    config: Arc<ProcServConfig>,
    inbound_tx: mpsc::Sender<(ClientId, InboundEvent)>,
    inbound_rx: mpsc::Receiver<(ClientId, InboundEvent)>,
    incoming_rx: mpsc::Receiver<IncomingClient>,
    held: Held,
    clients: HashMap<ClientId, ClientEntry>,
    child: Option<ChildSlot>,
    gate: LaunchGate,
    /// The gate's hold-off as a timer, held across the passes of the event
    /// loop that keep its deadline. `None` unless the gate says [`Due::At`].
    holdoff: Option<Sleep>,
    restart_tracker: RestartTracker,
    log: Option<LogFile>,
    debug_output: Option<LogFile>,
    /// SIGHUP stream. A hangup means "reopen the log file" (logrotate),
    /// NOT shutdown — C `OnSigHup` → `openLogFile()`
    /// (`procServ.cc:641-645`). The supervisor owns this rather than the
    /// daemon's shutdown-signal layer so a `kill -HUP` rotates the log
    /// instead of killing the IOC.
    /// `None` if SIGHUP failed to register (PS-50): the daemon runs
    /// without log-reopen-on-HUP rather than aborting startup.
    sighup: Option<tokio::signal::unix::Signal>,
    /// Last child exit code, returned as procserv's own process exit
    /// status on shutdown. Mirrors C `childExitCode`: updated only on a
    /// normal exit (`WIFEXITED`), so a signal death leaves the prior
    /// value, and `main` returns it (`procServ.cc:798,701`). Defaults 0.
    child_exit_code: i32,
    /// The last launch brought no child, so it has no exit code either.
    launch_failed: bool,
    /// Wall-clock time the supervisor started, for the welcome banner's
    /// "@@@ procServ server started at:" line (C `procServStart`,
    /// `clientFactory.cc:126-128`). Distinct from any monotonic
    /// `Instant`: this is for human display, not elapsed-time math.
    proc_started: SystemTime,
    /// Directory the server was launched from, for infoMessage1's
    /// "@@@ Server startup directory:" line (C `myDir = getcwd(...)`,
    /// `procServ.cc:220`). Captured once at bootstrap.
    startup_dir: String,
}

/// What the next server on the same endpoints needs. Dropping it gives all of
/// it up, in the order of C (`procServ.cc:681-699`), which the fields have too:
/// a script that sees the pid file go finds the endpoints free.
#[derive(Default)]
struct Held {
    /// The accept loops, each the owner of its socket and its node.
    accepting: Vec<Pin<Box<dyn Future<Output = ()> + Send>>>,
    info: Option<SideFile>,
    pid: Option<SideFile>,
}

impl Held {
    async fn accept(&mut self) -> Infallible {
        poll_fn(|cx| {
            self.accepting
                .retain_mut(|accepting| accepting.as_mut().poll(cx).is_pending());
            Poll::Pending
        })
        .await
    }
}

struct ClientEntry {
    /// The client's socket and both of its tasks. Removing a `ClientEntry`
    /// from [`SupervisorState::clients`] drops this, which is C's
    /// `~clientItem` — see [`ClientHandle`].
    handle: ClientHandle,
    /// Per-client metadata. `meta.readonly` is read when building the
    /// welcome banner's connected-peer counts (user vs logger), so this
    /// field is live rather than purely future-facing.
    meta: ClientMeta,
    /// Mid-line state for `--logstamp` on this client's network stream:
    /// `true` ⟹ the last byte sent was not a newline, so the next chunk
    /// continues the line without a fresh timestamp. Per-client, mirroring
    /// C's `_log_stamp_sent` member (`procServ.h:138`). Only logger
    /// (readonly) clients are stamped, so it stays `false` for control
    /// clients.
    stamp_in_line: bool,
    /// What the client is still to be told ([`SupervisorState::deliver`]).
    owed: VecDeque<OutboundFrame>,
}

struct ChildSlot {
    handle: ChildHandle,
    rx: mpsc::Receiver<ChildEvent>,
    /// What the clients typed and the child has not taken yet.
    input: Vec<u8>,
    /// Wall-clock spawn time for the welcome banner's "@@@ Child started
    /// at:" line (C `IOCStart`, `clientFactory.cc:130-132`).
    started_wall: SystemTime,
}

/// How long a child has to end on the kill signal before the server that ends
/// sends it `SIGKILL`. In C it has as long as the last messages take to write.
const KILL_GRACE: Duration = Duration::from_millis(500);

/// A client that does not read delays the end of the process by
/// [`CLIENT_SEND_TIMEOUT`], the last messages on stderr included.
const STOP_LIMIT: Duration = CLIENT_SEND_TIMEOUT.saturating_sub(LAST_WORDS);

impl ChildSlot {
    /// Wait until the child that has the kill signal is reaped, and send it
    /// `SIGKILL` if it is still there after `grace`.
    async fn end(&mut self, grace: Duration) {
        if tokio::time::timeout(grace, self.reaped()).await.is_err() {
            let _ = self.handle.signal(libc::SIGKILL);
            self.reaped().await;
        }
    }

    /// The events of a child end once it is reaped.
    async fn reaped(&mut self) {
        while self.rx.recv().await.is_some() {}
    }
}

impl SupervisorState {
    async fn bootstrap(
        config: Arc<ProcServConfig>,
        prebound: Option<Vec<PreboundListener>>,
        launcher: Option<Launcher>,
        log: Option<LogFile>,
    ) -> ProcServResult<Self> {
        // SIGHUP → reopen the log (logrotate). Registered here, before anyone
        // can know of this server, and not in the daemon shutdown layer, so a
        // hangup never tears down the IOC.
        // This runs post-fork in the daemon child; C installs its SIGHUP
        // handler pre-fork and unchecked (procServ.cc:501). A failure must
        // not abort the already-daemonized child (PS-50, sibling of the
        // PS-48 pidfile/log warn-continue policy) — log it and run without
        // log-reopen-on-HUP.
        let sighup = match tokio::signal::unix::signal(tokio::signal::unix::SignalKind::hangup()) {
            Ok(s) => Some(s),
            Err(e) => {
                tracing::error!(error = %e, "procserv-rs: unable to register SIGHUP handler; log reopen on HUP disabled");
                None
            }
        };

        let (inbound_tx, inbound_rx) = mpsc::channel::<(ClientId, InboundEvent)>(256);
        let (incoming_tx, incoming_rx) = mpsc::channel::<IncomingClient>(8);

        let log = log.or_else(|| LogFile::new(&config.logging));

        // Listeners. In daemon mode the foreground parent already bound
        // them (pre-fork, fail-fast — PS-49) and the fds were inherited
        // across the fork; here we just adopt them. In foreground/library
        // mode `prebound` is `None`, so bind them now — a bind failure `?`s
        // out of `bootstrap` to the launching process directly, which is
        // the correct fail-fast (there is no daemon parent that already
        // reported success). C binds every acceptItem before `forkAndGo`
        // (`procServ.cc:513-543`); control specs first, then the log spec.
        let listeners = match prebound {
            Some(listeners) => listeners,
            None => bind_endpoints(&config.listen)?,
        };

        // Not before the signals are handled: who reads the pid stops the
        // server with it, and starts the next one at once.
        let mut held = Held {
            pid: config.logging.pid_path.as_deref().map(SideFile::pid),
            ..Held::default()
        };
        let written = held.pid.as_ref().is_none_or(SideFile::publish);
        if let Some(launcher) = launcher {
            launcher.pid_file_is(written);
        }
        if let Some(file) = held.pid.as_ref().filter(|_| !written) {
            file.say_not_open();
        }

        // Publish the supervisor's identity + control endpoints ONCE, here at
        // startup, before the main loop and before any child exists — C calls
        // `setEnvVar()` then `writeInfoFile(infofile)` at `procServ.cc:557-563`,
        // after every acceptItem is created (513-543) and before the poll
        // loop, with no dependency on the child ever being spawned. Both
        // values (supervisor pid, listening addresses) are fixed for the
        // supervisor's lifetime, so startup is the only moment they need to
        // be published.
        //
        // The addresses come from the *bound* listeners, not `config.listen`:
        // C's acceptItems refresh their address from the kernel right after
        // binding (`getsockname`, acceptFactory.cc:222), so a `--port 0`
        // deployment publishes the real assigned port. A config-derived
        // render published the unusable `tcp:...:0` placeholder here.
        //
        // Publishing this on the child-spawn path instead left the info file
        // absent for the whole `--wait` window: under manual start there is no
        // initial spawn, so a manager had no file to read the control endpoint
        // from — and reading that endpoint is how it would issue the manual
        // start. Chicken-and-egg.
        let info = InfoSnapshot {
            // C `writeInfoFile` / `setEnvVar` emit `getpid()` — the supervisor
            // pid, which manage-procs probes for liveness (procServ.cc:938,946),
            // NOT the child's.
            procserv_pid: std::process::id() as i32,
            addresses: super::sidecar::bound_addresses(&listeners),
        };
        // SAFETY: PROCSERV_INFO is process-wide. Setting env in a running
        // multi-threaded program is racy on POSIX; we accept that risk because
        // (a) this is the single writer, and it runs once at startup before any
        // child is spawned, (b) the child gets a fresh copy via execvp at fork
        // time, so a torn read in another supervisor thread is harmless.
        unsafe { std::env::set_var("PROCSERV_INFO", render_procserv_info_env(&info)) };
        if let Some(path) = &config.logging.info_path {
            let file = held.info.insert(SideFile::info(path, &info));
            if !file.publish() {
                file.say_not_open();
            }
        }

        // One accept loop per listener. The readonly flag (set for the
        // log endpoint in `bind_endpoints`, C `acceptFactory(..., true)`
        // procServ.cc:533) flows to each accepted client and gates its input
        // (client.rs read task).
        for pl in listeners {
            held.accepting
                .push(Box::pin(pl.accept(incoming_tx.clone())));
        }
        // Drop our copy so listeners' txs are the only owners.
        drop(incoming_tx);

        Ok(Self {
            gate: LaunchGate::new(config.restart_mode, config.wait_for_manual_start),
            holdoff: None,
            config,
            inbound_tx,
            inbound_rx,
            incoming_rx,
            held,
            clients: HashMap::new(),
            child: None,
            restart_tracker: RestartTracker::new(),
            log,
            debug_output: None,
            sighup,
            child_exit_code: 0,
            launch_failed: false,
            proc_started: SystemTime::now(),
            // C `myDir = getcwd(NULL, 512)` (procServ.cc:220). A failure
            // to read the cwd is non-fatal display data, so fall back to
            // "." rather than aborting startup.
            startup_dir: std::env::current_dir()
                .map(|p| p.display().to_string())
                .unwrap_or_else(|_| ".".to_string()),
        })
    }

    /// The event loop, and the end of the server after it. As in C
    /// (`procServ.cc:681-699`) the child has the kill signal before the next
    /// server can start, and what that one needs is given up before anything is
    /// waited for.
    ///
    /// The log and each client have [`STOP_LIMIT`] to take what they are still
    /// to be told, whatever the others do, and so has the child to die.
    async fn run_until(&mut self, shutdown: Shutdown) -> ProcServResult<i32> {
        let ended = self.event_loop(shutdown).await;
        if let Some(slot) = &self.child {
            let _ = slot.handle.signal(self.config.child.kill_signal);
            self.say_child_is_shutting_down();
        }
        drop(std::mem::take(&mut self.held));
        let child = &mut self.child;
        let gone = async {
            if let Some(slot) = child {
                slot.end(KILL_GRACE).await;
            }
        };
        let logs = self.log.iter_mut().chain(&mut self.debug_output);
        let mut closing = JoinSet::new();
        for (_, mut client) in self.clients.drain() {
            closing.spawn(async move {
                client.handle.deliver(&mut client.owed).await;
                client.handle.close().await;
            });
        }
        if tokio::time::timeout(STOP_LIMIT, async {
            tokio::join!(gone, deliver_to_logs(logs), closing.join_all())
        })
        .await
        .is_err()
        {
            tracing::warn!(
                "procserv-rs: ending with a client that does not read or a child that does not die"
            );
        }
        self.child = None;
        ended
    }

    /// One event at a time. A handler waits for nothing: it leaves what is to be
    /// written with the one it is for, and [`Self::deliver`] is where the loop
    /// waits for the log and the clients. The shutdown ends that wait too, and
    /// comes before any launch.
    async fn event_loop(&mut self, mut shutdown: Shutdown) -> ProcServResult<i32> {
        loop {
            tokio::select! {
                biased;
                () = &mut shutdown => return Ok(self.child_exit_code),
                () = self.deliver() => {}
            }

            let due = match &self.child {
                None => self.gate.due(Instant::now()),
                Some(_) => Due::Nothing,
            };
            match due {
                Due::Launch { automatic } => {
                    self.launch_child(automatic)?;
                    continue;
                }
                Due::Shutdown if self.launch_failed => return Ok(1),
                Due::Shutdown => return Ok(self.child_exit_code),
                Due::At(at) => {
                    if self.holdoff.as_ref().map(Sleep::deadline) != Some(at) {
                        self.holdoff = Some(Sleep::until(at));
                    }
                }
                Due::Nothing => self.holdoff = None,
            }

            // The arms of the child wait for ever while there is none.
            let (rx, input) = match &mut self.child {
                Some(ChildSlot {
                    handle, rx, input, ..
                }) => (Some(rx), (!input.is_empty()).then_some((&*handle, input))),
                None => (None, None),
            };
            let typed_ahead = input.is_some();
            let child_event = async {
                match rx {
                    Some(rx) => rx.recv().await,
                    None => std::future::pending().await,
                }
            };
            let child_reads = async {
                match input {
                    Some((handle, input)) => handle.feed(input).await,
                    None => std::future::pending().await,
                }
            };

            tokio::select! {
                // Unordered: a child that prints without pause always has an
                // event ready, and must not shut the others out.

                // SIGTERM.
                () = &mut shutdown => return Ok(self.child_exit_code),

                // What was typed before goes to the child first. That one may
                // take it only when its output is taken, so no other arm waits.
                fed = child_reads => {
                    if let Err(e) = fed {
                        tracing::debug!(error = %e, "procserv-rs: child stdin write failed");
                    }
                }

                // Inbound event from a client.
                Some((peer_id, event)) = self.inbound_rx.recv(), if !typed_ahead => {
                    if self.handle_inbound(peer_id, event) {
                        return Ok(self.child_exit_code); // quit key
                    }
                }

                // PTY child output.
                ev = child_event => {
                    if let Some(ev) = ev {
                        self.handle_child_event(ev);
                    } else {
                        // child rx closed but slot still there — drop it
                        self.child = None;
                    }
                }

                never = self.held.accept() => match never {},

                // New client accepted.
                Some(incoming) = self.incoming_rx.recv() => {
                    self.handle_new_client(incoming);
                }

                // SIGHUP → reopen the log file (logrotate). Never a
                // shutdown — the loop continues. C OnSigHup →
                // openLogFile() (procServ.cc:641-645).
                _ = recv_optional_signal(&mut self.sighup) => {
                    self.reopen_log();
                }

                // The hold-off is over: ask the gate again.
                _ = elapsed(&mut self.holdoff) => {}
            }
        }
    }

    /// Reopen the log file in response to SIGHUP. No-op when no log is
    /// configured (matches C `openLogFile()` short-circuiting on a NULL
    /// `logFile`). A reopen failure is logged but never shuts the
    /// supervisor down.
    fn reopen_log(&mut self) {
        if let Some(log) = &mut self.log {
            log.reopen();
        }
    }

    /// Handle one inbound event from a client. Returns `true`
    /// if the user pressed the quit key (caller should exit the loop).
    fn handle_inbound(&mut self, client_id: ClientId, event: InboundEvent) -> bool {
        match event {
            InboundEvent::TelnetReply { bytes } => {
                if let Some(entry) = self.clients.get_mut(&client_id) {
                    entry.owed.push_back(OutboundFrame::RawIac(bytes));
                }
            }
            InboundEvent::Disconnected => {
                // C `readFromFd` marks the item on EOF and the sweep runs
                // `~clientItem`; dropping the entry runs the same teardown.
                self.clients.remove(&client_id);
            }
            InboundEvent::Data { bytes } => {
                let child_alive = self.child.is_some();
                let actions = menu_scan(&bytes, &self.config.keys, child_alive);

                let mut quit = false;
                for action in &actions {
                    match action {
                        Action::KillChild => {
                            // C's kill block (clientFactory.cc:236-240) is
                            // unconditional: the notice goes to every client
                            // and the log whether or not a child is running.
                            // Only the signal is conditional —
                            // `processFactorySendSignal` no-ops without a
                            // running item (processFactory.cc:279-287) — so a
                            // kill key on a dead child still marks the console.
                            self.send_to_all(b"\r\n@@@ Got a kill command\r\n", Origin::Server);
                            if let Some(slot) = self.child.as_ref() {
                                let _ = slot.handle.signal(self.config.child.kill_signal);
                            }
                        }
                        Action::RestartChild => {
                            // C `restartOnce()` (processFactory.cc:289-291)
                            // launches nothing itself; the next pass of the
                            // loop does. So the kill block of the same
                            // keystroke, after this one in C's scan order,
                            // finds no child to signal.
                            self.gate.restart_now();
                        }
                        Action::ToggleRestartMode => {
                            let mode = self.gate.toggle_mode();
                            let msg = format!(
                                "\r\n@@@ Toggled auto restart mode to {}\r\n",
                                mode.label()
                            );
                            self.send_to_all(msg.as_bytes(), Origin::Server);
                        }
                        Action::LogoutClient => {
                            // C sets `_markedForDeletion` (clientFactory.cc:220)
                            // and the next `OnPollTimeout` sweep deletes the
                            // item — no goodbye, no drain of pending output,
                            // since `Send` stops writing to a marked client.
                            // Dropping the entry is exactly that destructor.
                            // What this same input has caused was before it.
                            if let Some(mut entry) = self.clients.remove(&client_id) {
                                entry.handle.queue(&mut entry.owed);
                            }
                        }
                        Action::QuitServer => {
                            quit = true;
                        }
                    }
                }

                // C `SendToAll(buf, len, this)` (clientFactory.cc:243):
                // a client sender's bytes reach ONLY the child, not the
                // other clients — every client (including this one) sees
                // the keystroke once when the PTY echoes it back. C keys
                // recipients on sender class, not identity, so there is
                // no per-client exclusion.
                self.send_to_all(&bytes, Origin::Client);
                return quit;
            }
        }
        false
    }

    /// Handle one event from the PTY child.
    fn handle_child_event(&mut self, event: ChildEvent) {
        match event {
            ChildEvent::Output(bytes) => {
                // PTY output is a process sender: it reaches every
                // client and the log, never the child itself (C SendToAll
                // with the process as sender, procServ.cc:725 → :759-763).
                // The log write is folded into `send_to_all`, the single
                // owner of the process/server fan-out.
                self.send_to_all(&bytes, Origin::Child);
            }
            ChildEvent::Exited { exit } => {
                // An exit event implies a child existed; the default is there
                // only to keep the expression total.
                let pid = self.child.take().map_or(0, |slot| slot.handle.pid());
                // C updates childExitCode only under WIFEXITED
                // (procServ.cc:798); a signal death leaves the prior value.
                if let ChildExit::Exited(code) = exit {
                    self.child_exit_code = code;
                }

                // C SIGCHLD reaper block (procServ.cc:788-807): blank line +
                // ruler + the `Received a sigChild` line. Distinguishes a
                // normal exit from a signal death; never 128+sig.
                self.send_to_all(messages::child_reaped(pid, exit).as_bytes(), Origin::Server);
                self.say_child_is_shutting_down();
            }
        }
    }

    /// C ~processClass shutdown block (processFactory.cc:111-114): current
    /// time + mode-dependent reason + the command menu redisplayed unless
    /// oneshot.
    fn say_child_is_shutting_down(&mut self) {
        let info3 = messages::info_message3(&self.config.keys);
        let now = messages::format_time(SystemTime::now(), &self.config.logging.time_format);
        self.send_to_all(
            &messages::child_shutting_down(&now, self.gate.mode(), &info3),
            Origin::Server,
        );
    }

    /// Launch the child the gate asked for.
    ///
    /// The info file and `PROCSERV_INFO` are NOT written here: both carry
    /// supervisor identity (pid) + listening addresses, which are fixed for the
    /// supervisor's lifetime, and C publishes them once at startup
    /// (`procServ.cc:559-563`) independently of any child. `bootstrap` is that
    /// single publish site — it runs before the first spawn, so the child still
    /// inherits `PROCSERV_INFO` via `execvp`.
    fn launch_child(&mut self, automatic: bool) -> ProcServResult<()> {
        if automatic {
            self.restart_tracker
                .try_record(&self.config.restart)
                .map_err(
                    |(attempts, window_secs)| ProcServError::RestartLimitExceeded {
                        attempts,
                        window_secs,
                    },
                )?;
        }
        self.gate.launched(Instant::now(), self.config.holdoff);

        // The child's stdin ignore set
        // is the operator's explicit `--ignore` list PLUS the always-active
        // command keys, so a kill/toggle/logout keystroke triggers its
        // action but never reaches the child (C auto-appends these to
        // `ignChars`, procServ.cc:431-438). Computed here — the single
        // ChildSpec construction site — so it holds for every config source.
        let spec = ChildSpec {
            program: self.config.child.program.clone(),
            args: self.config.child.args.clone(),
            cwd: self.config.child.cwd.clone(),
            ignore_chars: effective_ignore_chars(
                &self.config.child.ignore_chars,
                &self.config.keys,
            ),
            core_size: self.config.child.core_size,
            child_exec: self.config.child.child_exec.clone(),
        };

        // C `processFactory` announces the (re)launch BEFORE forking
        // (processFactory.cc:66-72), naming the argv[0] when that differs
        // from the display name. C prints this on the first launch too,
        // where it reaches only the log (no clients yet) — a server-origin
        // `send_to_all` does the same here. This is the single
        // restart-announce site, matching C where every relaunch routes
        // through processFactory.
        self.send_to_all(
            messages::restarting_child(
                &self.config.child.name,
                &spec.argv0().display().to_string(),
            )
            .as_bytes(),
            Origin::Server,
        );

        let spawned = ChildHandle::spawn(&spec);
        self.launch_failed = spawned.is_err();
        let (handle, rx) = match spawned {
            Ok(spawned) => spawned,
            Err(e) => {
                tracing::error!(error = %e, "procserv-rs: child spawn failed");
                let name = &self.config.child.name;
                self.send_to_all(messages::not_started(name, &e).as_bytes(), Origin::Server);
                // As of a child that is dead at once (processFactory.cc:158).
                self.say_child_is_shutting_down();
                return Ok(());
            }
        };
        let pid = handle.pid();
        self.child = Some(ChildSlot {
            handle,
            rx,
            input: Vec::new(),
            started_wall: SystemTime::now(),
        });
        // C `processClass` ctor, parent branch (processFactory.cc:193-196):
        // the new child PID line followed by the ruler.
        self.send_to_all(
            messages::new_child_pid(&self.config.child.name, pid).as_bytes(),
            Origin::Server,
        );
        Ok(())
    }

    /// Roster: register a freshly-accepted client + send the welcome
    /// banner.
    fn handle_new_client(&mut self, incoming: IncomingClient) {
        let (meta, handle) = spawn_client(incoming, self.inbound_tx.clone());
        let banner = self.welcome_banner(meta.readonly);
        // C order (clientFactory.cc:153-174): write the greeting/info
        // banner first, THEN telnet_negotiate. Enqueue the two frames in
        // that order so the peer sees `[banner][IAC WILL ECHO][IAC DO
        // LINEMODE]`, not the IAC bytes ahead of the greeting (PS-26). C
        // negotiates with every client, readonly included, so this is
        // unconditional.
        let owed = VecDeque::from([
            OutboundFrame::Bytes(banner),
            OutboundFrame::RawIac(crate::procserv::telnet::initial_negotiation()),
        ]);
        self.clients.insert(
            meta.id,
            ClientEntry {
                handle,
                meta: meta.clone(),
                stamp_in_line: false,
                owed,
            },
        );
        tracing::debug!(client = meta.id.raw(), peer = ?meta.peer, readonly = meta.readonly, "procserv-rs: client connected");
    }

    /// Build the welcome banner per C `clientItem::clientItem`
    /// (`clientFactory.cc:95-165`). The C-exact text lives in
    /// [`messages::welcome`]; this method only assembles the live state
    /// (key bindings, child PID/start time, peer counts) the banner
    /// reports. A read-only (log/viewer) client gets a trimmed banner — C
    /// gates the greeting + key hints and the connected-peer count on
    /// `!_readonly` (`clientFactory.cc:151-163`), handled inside
    /// `messages::welcome`.
    fn welcome_banner(&self, readonly: bool) -> Vec<u8> {
        let tf = &self.config.logging.time_format;
        // C `command` is argv[optind] (procServ.cc:455) — the program path.
        let command = self.config.child.program.display().to_string();
        // C `chDir` defaults to `myDir` when `--chdir` is absent
        // (procServ.cc:221).
        let child_dir = self
            .config
            .child
            .cwd
            .as_ref()
            .map(|p| p.display().to_string())
            .unwrap_or_else(|| self.startup_dir.clone());
        let log_path = self
            .config
            .logging
            .log_path
            .as_ref()
            .map(|p| p.display().to_string());
        let log = log_path.as_deref().map(|p| {
            if self.log.as_ref().is_some_and(LogFile::is_open) {
                messages::LogLine::Open(p)
            } else {
                messages::LogLine::NotOpen(p)
            }
        });
        let proc_started = messages::format_time(self.proc_started, tf);
        // `Some` ⟹ child alive (its PID + start time); `None` ⟹ shut down.
        let child_started = self
            .child
            .as_ref()
            .map(|slot| messages::format_time(slot.started_wall, tf));
        let child = self.child.as_ref().and_then(|slot| {
            child_started.as_deref().map(|started| messages::ChildLine {
                pid: slot.handle.pid(),
                started,
            })
        });

        let ctx = messages::WelcomeCtx {
            readonly,
            version: env!("CARGO_PKG_VERSION"),
            keys: &self.config.keys,
            restart_mode: self.gate.mode(),
            pid: std::process::id() as i32,
            startup_dir: &self.startup_dir,
            child_dir: &child_dir,
            name: &self.config.child.name,
            command: &command,
            log,
            proc_started: &proc_started,
            child,
            // Counted before the new client is registered, so they exclude
            // it → C's "(plus you)" (clientFactory.cc:143-144).
            users: self.clients.values().filter(|e| !e.meta.readonly).count(),
            loggers: self.clients.values().filter(|e| e.meta.readonly).count(),
        };
        messages::welcome(&ctx)
    }

    /// Fan `bytes` out across the party-line per C `SendToAll`
    /// (`procServ.cc:707-768`). The recipient set is a function of the
    /// message [`Origin`] alone — C keys it on `sender==NULL` /
    /// `sender->isProcess()`, never the sender's identity:
    ///
    /// - [`Origin::Client`] — a network client's keystrokes reach ONLY
    ///   the PTY child (`procServ.cc:754-756`); the other clients (and
    ///   the sender) see the input once when the PTY echoes it back.
    ///   Nothing is written to the log/debug stream — C's log guard
    ///   `sender==NULL || isProcess()` is false for a client sender
    ///   (`procServ.cc:725`).
    /// - [`Origin::Server`] / [`Origin::Child`] — a NULL (server `@@@`
    ///   annotation) or process (child output) sender reaches every
    ///   connected client (`procServ.cc:759-763`) and the log/debug
    ///   stream (`procServ.cc:725-749`), never the child itself. Under
    ///   `--logstamp` each logger (readonly) client's stream is prefixed
    ///   with the timestamp at every newline, exactly as C stamps only
    ///   `isLogger()` connections (`procServ.cc:760-761` →
    ///   `clientItem::Send`, `clientFactory.cc:261-279`); control clients
    ///   get the bytes verbatim.
    ///
    /// This method is the single owner of the recipient matrix, so the
    /// rule that a client's keystrokes never reach other clients holds
    /// by construction rather than per call site. Takes `&mut self`
    /// because logger stamping mutates each client's mid-line state.
    ///
    /// It waits for none of them: the event loop hands on what it leaves.
    fn send_to_all(&mut self, bytes: &[u8], origin: Origin) {
        if let Origin::Client = origin {
            // Client → child only (C's loop forwards a non-process
            // sender's bytes solely to the process recipient,
            // procServ.cc:754-756). No fan-out to clients, no log write.
            if let Some(slot) = &mut self.child {
                slot.input.extend(slot.handle.accepted(bytes));
            }
            return;
        }

        // Server or child sender → every network client + the log,
        // never the child (C procServ.cc:759-763 for clients, :725 for
        // the log; the child branch excludes a process/NULL sender).
        //
        // C computes one timestamp per `SendToAll` and shares it between
        // the log file and the logger clients (procServ.cc:715-722). We
        // compute it once here too; the log file re-stamps with its own
        // `SystemTime::now()` read inside `write_chunk`, so the file and a
        // logger socket can differ by the sub-microsecond gap between the
        // two reads (only observable across a 1-second boundary — a
        // documented residual, PS-9).
        let stamp =
            self.config.logging.stamp_log.then(|| {
                messages::format_time(SystemTime::now(), &self.config.logging.stamp_format)
            });
        for log in self.log.iter_mut().chain(&mut self.debug_output) {
            log.queue(bytes);
        }
        for entry in self.clients.values_mut() {
            entry.owed.push_back(match &stamp {
                // Logger client under --logstamp: prefix each new line.
                Some(s) if entry.meta.readonly => {
                    OutboundFrame::Bytes(stamp_lines(bytes, s.as_bytes(), &mut entry.stamp_in_line))
                }
                // Control client, or stamping off: verbatim bytes.
                _ => OutboundFrame::Bytes(bytes.to_vec()),
            });
        }
    }

    /// Wait until the log and the clients have all that the handlers left for
    /// them. Dropped and called again, it goes on where it was.
    ///
    /// The log is first, as in C, and a client with a full queue last: no
    /// other recipient waits for it.
    async fn deliver(&mut self) {
        deliver_to_logs(self.log.iter_mut().chain(&mut self.debug_output)).await;
        for entry in self.clients.values_mut() {
            entry.handle.queue(&mut entry.owed);
        }
        // C's SO_SNDTIMEO bound lives on the socket write, in the client's
        // write task (`client::CLIENT_SEND_TIMEOUT`), which is where C arms
        // it. So a peer that stops reading loses its write task within that
        // deadline, the outbound channel closes, and this `deliver` reports the
        // client dead — C's `writeToFd` returning -1 and marking the item.
        // Nothing needs a second, queue-level timeout here, and a queue-level
        // one would additionally drop a slow-but-live peer that C keeps.
        // Removal is deferred until after the loop so the iteration borrow
        // stays valid.
        let mut dead: Vec<ClientId> = Vec::new();
        for (id, entry) in &mut self.clients {
            if !entry.handle.deliver(&mut entry.owed).await {
                dead.push(*id);
            }
        }
        for id in dead {
            tracing::warn!(
                client = id.raw(),
                "procserv-rs: client send stalled or closed; dropping"
            );
            // Dropping the entry drops its `ClientHandle`, which aborts both
            // tasks and so closes the socket — C `~clientItem`. A later
            // `Disconnected` remove for the same id is a no-op.
            self.clients.remove(&id);
        }
    }

    /// State without listeners, a log or a child.
    #[cfg(test)]
    fn for_test(config: ProcServConfig) -> Self {
        let (inbound_tx, inbound_rx) = mpsc::channel(8);
        let (_incoming_tx, incoming_rx) = mpsc::channel(8);
        let sighup = Some(
            tokio::signal::unix::signal(tokio::signal::unix::SignalKind::hangup())
                .expect("register SIGHUP in test runtime"),
        );
        Self {
            gate: LaunchGate::new(config.restart_mode, config.wait_for_manual_start),
            holdoff: None,
            config: Arc::new(config),
            inbound_tx,
            inbound_rx,
            incoming_rx,
            held: Held::default(),
            clients: HashMap::new(),
            child: None,
            restart_tracker: RestartTracker::new(),
            log: None,
            debug_output: None,
            sighup,
            child_exit_code: 0,
            launch_failed: false,
            proc_started: SystemTime::now(),
            startup_dir: ".".to_string(),
        }
    }
}

async fn deliver_to_logs(logs: impl Iterator<Item = &mut LogFile>) {
    for log in logs {
        if let Err(e) = log.deliver().await {
            tracing::warn!(error = %e, "procserv-rs: log write failed");
        }
    }
}

/// Resolves when the hold-off is over; never when there is none.
async fn elapsed(holdoff: &mut Option<Sleep>) {
    match holdoff {
        Some(sleep) => sleep.await,
        None => std::future::pending().await,
    }
}

/// Originator of a party-line message — the Rust model of C
/// `SendToAll`'s `sender` argument (`procServ.cc:711`). C picks the
/// recipient set purely from the sender's class (`sender==NULL`,
/// `sender->isProcess()`) and never compares identities, so this
/// carries no `ClientId`.
#[derive(Clone, Copy)]
enum Origin {
    /// `sender == NULL`: a server-originated `@@@` annotation.
    Server,
    /// `sender->isProcess()`: the PTY child's output.
    Child,
    /// A network client's keystrokes.
    Client,
}

/// The child's effective stdin ignore set: the operator's explicit
/// `--ignore` bytes plus the always-active command keys C auto-appends
/// to `ignChars` (`procServ.cc:431-438`) — kill, toggle-restart, and
/// logout. Those three are scanned and consumed on every keystroke, so
/// they must be stripped before the byte reaches the child. The
/// child-dead-only keys (restart, quit) are deliberately excluded:
/// C omits them (`procServ.cc:433-438`), and correctly so, since they
/// fire only while `processClass::exists()` is false
/// (`clientFactory.cc:207-217`) — when there is no child stdin to leak
/// into. Disabled keys (`None`) contribute nothing; duplicates are
/// folded (the child-side filter is a membership test, so order and
/// repetition are irrelevant).
fn effective_ignore_chars(explicit: &[u8], keys: &KeyBindings) -> Vec<u8> {
    let mut set = explicit.to_vec();
    for key in [keys.kill, keys.toggle_restart, keys.logout]
        .into_iter()
        .flatten()
    {
        if !set.contains(&key) {
            set.push(key);
        }
    }
    set
}

impl Drop for SupervisorState {
    fn drop(&mut self) {
        if let Some(slot) = &self.child {
            // `run` was dropped: nothing can wait for the child here.
            let _ = slot.handle.signal(self.config.child.kill_signal);
            let _ = slot.handle.signal(libc::SIGKILL);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{ChildEvent, Instant, Origin, ProcServ, SupervisorState, effective_ignore_chars};
    use crate::procserv::config::{ChildConfig, ProcServConfig};
    use crate::procserv::endpoint::{Endpoint, UnixEndpoint};
    use crate::procserv::error::{ProcServError, ProcServResult};
    use crate::procserv::restart::{RestartMode, RestartPolicy};
    use std::time::Duration;

    use crate::procserv::config::KeyBindings;

    const _: () = {
        const fn is_send_and_sync<T: Send + Sync>() {}
        is_send_and_sync::<ProcServ>()
    };

    fn full_keys() -> KeyBindings {
        KeyBindings {
            kill: Some(0x18),           // ^X
            toggle_restart: Some(0x14), // ^T
            restart: Some(0x12),        // ^R
            quit: Some(0x11),           // ^Q
            logout: Some(0x1d),         // ^]
        }
    }

    /// A bare config sufficient for the spawn-retry tests; only `restart`
    /// and `holdoff` are read there.
    fn min_config() -> ProcServConfig {
        ProcServConfig {
            foreground: true,
            listen: Default::default(),
            keys: Default::default(),
            child: ChildConfig {
                name: "test".into(),
                program: "/bin/echo".into(),
                args: Vec::new(),
                cwd: None,
                kill_signal: 9,
                ignore_chars: Vec::new(),
                core_size: None,
                child_exec: None,
            },
            logging: Default::default(),
            restart: RestartPolicy::default(),
            restart_mode: RestartMode::OnExit,
            holdoff: Duration::from_millis(10),
            wait_for_manual_start: false,
        }
    }

    /// R6-24 / C `procServ.cc:566-569`: in foreground mode the launching
    /// terminal is a client like any other. It must land in the same
    /// roster as an accepted socket, receive the same greeting, and feed
    /// the same party-line inbound — that is what makes `^X` / `^R` and
    /// typing into the IOC shell work without a separate telnet session.
    #[tokio::test]
    async fn console_client_joins_the_roster_and_the_party_line() {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        use crate::procserv::client::{ClientPeer, ClientStream, IncomingClient};
        use crate::procserv::console::ConsoleStream;

        let mut state = SupervisorState::for_test(min_config());
        let (terminal, near) = tokio::net::UnixStream::pair().unwrap();
        let near = near.into_std().unwrap();
        near.set_nonblocking(false).unwrap();
        let (mut screen_rx, mut keyboard) = terminal.into_split();

        state.handle_new_client(IncomingClient {
            stream: ClientStream::Console(ConsoleStream::over(near.into()).unwrap()),
            peer: ClientPeer::Console,
            readonly: false,
        });
        state.deliver().await;

        assert_eq!(
            state.clients.len(),
            1,
            "the console must join the client roster (C AddConnection)"
        );

        // The greeting reaches the terminal, as it does an accepted socket
        // (C writes it from the `clientItem` constructor).
        let mut screen = Vec::new();
        let banner = tokio::time::timeout(Duration::from_secs(2), async {
            while screen_rx.read_buf(&mut screen).await.unwrap() > 0 {
                if String::from_utf8_lossy(&screen).contains("@@@ Welcome to procServ") {
                    return true;
                }
            }
            false
        })
        .await;
        assert_eq!(
            banner,
            Ok(true),
            "the console must get the welcome banner; saw {:?}",
            String::from_utf8_lossy(&screen)
        );

        // Keystrokes reach the supervisor's inbound — the same channel a
        // telnet client's bytes arrive on, so the menu keys and the
        // child's stdin work from the terminal.
        keyboard.write_all(b"dbl\r").await.unwrap();
        let typed = tokio::time::timeout(Duration::from_secs(2), state.inbound_rx.recv())
            .await
            .expect("keystrokes must reach the supervisor within 2s")
            .expect("inbound channel open");
        match typed.1 {
            crate::procserv::client::InboundEvent::Data { bytes } => {
                assert_eq!(bytes, b"dbl\r".to_vec(), "console input forwarded verbatim")
            }
            other => panic!("expected console keystrokes as Data, got {other:?}"),
        }
    }

    /// The console is a client before the first child is launched
    /// (C procServ.cc:566-570), so the operator sees that launch.
    #[tokio::test]
    async fn the_console_sees_the_first_launch() {
        use std::io::Read;

        use crate::procserv::client::{ClientPeer, ClientStream, IncomingClient};
        use crate::procserv::console::ConsoleStream;

        let mut cfg = min_config();
        cfg.restart_mode = RestartMode::OneShot;
        let any_port = Endpoint::Tcp("127.0.0.1:0".parse().unwrap());
        cfg.listen.control.push(any_port);
        let (near, mut terminal) = std::os::unix::net::UnixStream::pair().unwrap();
        let console = IncomingClient {
            stream: ClientStream::Console(ConsoleStream::over(near.into()).unwrap()),
            peer: ClientPeer::Console,
            readonly: false,
        };
        let server = super::ProcServ::new(cfg).unwrap().with_console(console);
        assert_eq!(server.run().await.unwrap(), 0);
        let mut screen = Vec::new();
        terminal.set_nonblocking(true).unwrap();
        let more = terminal.read_to_end(&mut screen).unwrap_err();
        assert_eq!(more.kind(), std::io::ErrorKind::WouldBlock);
        let screen = String::from_utf8_lossy(&screen);
        let seen: Vec<_> = ["is SHUT DOWN", "Restarting child", "The PID of new child"]
            .map(|line| screen.find(line))
            .into();
        assert!(
            seen.iter().all(Option::is_some) && seen.is_sorted(),
            "{screen}"
        );
    }

    async fn connect(state: &mut SupervisorState) -> tokio::net::UnixStream {
        use crate::procserv::client::{ClientPeer, ClientStream, IncomingClient};

        let (sock, peer) = tokio::net::UnixStream::pair().unwrap();
        state.handle_new_client(IncomingClient {
            stream: ClientStream::Unix(sock),
            peer: ClientPeer::Unix(None),
            readonly: false,
        });
        state.deliver().await;
        peer
    }

    /// Clients in the middle of a write that their socket has no room for, with
    /// a full queue of frames of `len` bytes behind it.
    async fn connect_stalled(
        state: &mut SupervisorState,
        count: usize,
        len: usize,
    ) -> Vec<tokio::net::UnixStream> {
        use crate::procserv::client::OutboundFrame;

        let mut peers = Vec::new();
        for _ in 0..count {
            peers.push(connect(state).await);
        }
        for client in state.clients.values() {
            for len in std::iter::once(1 << 20).chain([len; 64]) {
                let frame = OutboundFrame::Bytes(vec![b'.'; len]);
                assert!(client.handle.send(frame).await);
            }
        }
        peers
    }

    #[tokio::test(start_paused = true)]
    async fn a_client_that_does_not_read_delays_no_other() {
        use tokio::io::AsyncReadExt;

        let mut state = SupervisorState::for_test(min_config());
        let _stalled = connect_stalled(&mut state, 8, 1).await;
        let mut viewer = connect(&mut state).await;
        let start = tokio::time::Instant::now();
        let told = async {
            let mut screen = Vec::new();
            while !screen.ends_with(b"@@@ told") {
                assert_ne!(viewer.read_buf(&mut screen).await.unwrap(), 0);
            }
            start.elapsed()
        };
        state.send_to_all(b"@@@ told", Origin::Server);
        let (told, ()) = tokio::join!(told, state.deliver());
        assert_eq!(told, Duration::ZERO);
        assert_eq!(state.clients.len(), 1);
    }

    /// The shutdown comes while the server waits for that client to be told of
    /// the launch.
    #[tokio::test]
    async fn a_shutdown_ends_the_child_before_a_client_that_does_not_read() {
        use crate::procserv::client::CLIENT_SEND_TIMEOUT;
        use tokio::io::AsyncReadExt;

        let mut cfg = min_config();
        cfg.child.program = "/bin/sleep".into();
        cfg.child.args = vec!["600".into()];
        let mut state = SupervisorState::for_test(cfg);
        let _stalled = connect_stalled(&mut state, 1, 1).await;
        let mut viewer = connect(&mut state).await;

        let start = tokio::time::Instant::now();
        let (ask, asked) = tokio::sync::oneshot::channel();
        let told = async {
            let mut screen = Vec::new();
            while !screen.windows(7).any(|w| w == b"The PID") {
                assert_ne!(viewer.read_buf(&mut screen).await.unwrap(), 0);
            }
            ask.send(()).unwrap();
            while !screen.windows(16).any(|w| w == b"is shutting down") {
                assert_ne!(viewer.read_buf(&mut screen).await.unwrap(), 0);
            }
            start.elapsed()
        };
        let ended = state.run_until(Box::pin(async { asked.await.unwrap() }));
        tokio::select! {
            told = told => assert!(told < CLIENT_SEND_TIMEOUT, "{told:?}"),
            ended = ended => panic!("{ended:?}"),
        }
    }

    /// A server whose child does `on_signal` when it gets the kill signal.
    async fn with_trap(dir: &std::path::Path, on_signal: &str) -> SupervisorState {
        let script = format!("trap '{on_signal}' USR1; echo ready; while :; do sleep 1; done");
        let mut cfg = min_config();
        cfg.child.program = "/bin/sh".into();
        cfg.child.args = vec!["-c".into(), script.into()];
        cfg.child.cwd = Some(dir.into());
        cfg.child.kill_signal = libc::SIGUSR1;
        let mut state = SupervisorState::for_test(cfg);
        state.launch_child(false).unwrap();
        // Anything it prints comes after its trap is set.
        let said = state.child.as_mut().unwrap().rx.recv().await;
        assert!(matches!(said, Some(ChildEvent::Output(_))), "{said:?}");
        state
    }

    #[tokio::test]
    async fn a_child_ends_by_itself_on_the_kill_signal() {
        let dir = tempfile::tempdir().unwrap();
        let mut state = with_trap(dir.path(), ": > cleaned; exit").await;

        let grace = fact_budget::FACT_BUDGET;
        let slot = state.child.as_mut().unwrap();
        slot.handle.signal(libc::SIGUSR1).unwrap();
        let ended = tokio::time::timeout(grace, slot.end(grace)).await;
        ended.expect("the child ends");
        assert!(dir.path().join("cleaned").exists());
    }

    #[tokio::test]
    async fn the_child_has_the_kill_signal_before_another_server_can_start() {
        struct Accepting(std::path::PathBuf);
        impl Drop for Accepting {
            fn drop(&mut self) {
                let start = std::time::Instant::now();
                while !self.0.exists() && start.elapsed() < fact_budget::FACT_BUDGET {
                    std::thread::yield_now();
                }
                assert!(self.0.exists());
            }
        }
        let dir = tempfile::tempdir().unwrap();
        let mut state = with_trap(dir.path(), ": > signalled").await;
        let accepting = Accepting(dir.path().join("signalled"));
        state.held.accepting.push(Box::pin(async move {
            let _accepting = accepting;
            std::future::pending().await
        }));

        let ended = state.run_until(Box::pin(std::future::ready(()))).await;
        assert_eq!(ended.unwrap(), 0);
    }

    #[tokio::test]
    async fn a_child_that_stays_on_the_kill_signal_is_killed() {
        let dir = tempfile::tempdir().unwrap();
        let mut state = with_trap(dir.path(), ":").await;

        let ended = state.run_until(Box::pin(std::future::ready(())));
        let ended = tokio::time::timeout(fact_budget::FACT_BUDGET, ended).await;
        assert_eq!(ended.expect("the server ends").unwrap(), 0);
        assert!(state.child.is_none());
    }

    /// The log is a pipe that is full.
    #[tokio::test]
    async fn a_client_is_told_of_the_end_whatever_the_log_and_the_others_do() {
        use std::io::Write;
        use std::os::unix::{ffi::OsStrExt, fs::OpenOptionsExt};
        use tokio::io::AsyncReadExt;

        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("log");
        let c_path = std::ffi::CString::new(path.as_os_str().as_bytes()).unwrap();
        // SAFETY: a path that ends in NUL.
        assert_eq!(unsafe { libc::mkfifo(c_path.as_ptr(), 0o600) }, 0);
        let mut pipe = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(libc::O_NONBLOCK)
            .open(&path)
            .unwrap();
        while pipe.write(&[b'.'; 4096]).is_ok() {}

        let mut cfg = min_config();
        cfg.child.program = "/bin/sleep".into();
        cfg.child.args = vec!["600".into()];
        cfg.logging.log_path = Some(path);
        let mut state = SupervisorState::for_test(cfg);
        let _stalled = connect_stalled(&mut state, 1, 1).await;
        let mut viewer = connect(&mut state).await;
        state.log = super::LogFile::new(&state.config.logging);
        assert!(state.log.as_ref().unwrap().is_open());
        state.launch_child(false).unwrap();

        let told = async {
            let mut screen = Vec::new();
            viewer.read_to_end(&mut screen).await.unwrap();
            String::from_utf8_lossy(&screen).into_owned()
        };
        tokio::select! {
            screen = told => {
                assert!(screen.contains("The PID"), "{screen}");
                assert!(screen.contains("is shutting down"), "{screen}");
            }
            ended = state.run_until(Box::pin(std::future::ready(()))) => panic!("{ended:?}"),
        }
        // The runtime waits for the write to the log: it has no reader now.
        drop(pipe);
    }

    /// A server at `s`, a TCP port, `pid` and `info` in `dir`, that launches
    /// nothing. Without a port it is any that is free.
    async fn serve(dir: &std::path::Path, port: u16) -> ProcServResult<SupervisorState> {
        let mut cfg = min_config();
        cfg.wait_for_manual_start = true;
        cfg.listen.control = vec![
            Endpoint::Unix(UnixEndpoint::filesystem(dir.join("s"))),
            Endpoint::Tcp(([127, 0, 0, 1], port).into()),
        ];
        cfg.logging.pid_path = Some(dir.join("pid"));
        cfg.logging.info_path = Some(dir.join("info"));
        SupervisorState::bootstrap(cfg.into(), None, None, None).await
    }

    fn there(dir: &std::path::Path) -> [bool; 3] {
        ["s", "info", "pid"].map(|file| dir.join(file).exists())
    }

    #[tokio::test(start_paused = true)]
    async fn the_next_server_starts_while_a_client_still_reads() {
        let dir = tempfile::tempdir().unwrap();
        let mut state = serve(dir.path(), 0).await.unwrap();
        assert_eq!(there(dir.path()), [true; 3]);
        let info = std::fs::read_to_string(dir.path().join("info")).unwrap();
        let port = info.lines().find_map(|l| l.strip_prefix("tcp:127.0.0.1:"));
        let port = port.unwrap().parse().unwrap();
        let _stalled = connect_stalled(&mut state, 1, 1).await;

        let next = async {
            while there(dir.path())[2] {
                tokio::task::yield_now().await;
            }
            serve(dir.path(), port).await.unwrap()
        };
        let mut ended = Box::pin(state.run_until(Box::pin(std::future::ready(()))));
        let next = tokio::select! {
            next = next => next,
            ended = &mut ended => panic!("{ended:?} before it gave anything up"),
        };
        assert_eq!(ended.await.unwrap(), 0);
        drop(state);
        assert_eq!(there(dir.path()), [true; 3]);
        drop(next);
        assert_eq!(there(dir.path()), [false; 3]);
    }

    #[tokio::test]
    async fn a_server_that_panics_leaves_nothing_behind() {
        let dir = tempfile::tempdir().unwrap();
        let state = serve(dir.path(), 0).await.unwrap();
        let ended = tokio::spawn(async move {
            let _state = state;
            panic!("as a bug would");
        });
        assert!(ended.await.unwrap_err().is_panic());
        assert_eq!(there(dir.path()), [false; 3]);
    }

    #[tokio::test]
    async fn what_another_server_has_put_there_stays() {
        let dir = tempfile::tempdir().unwrap();
        let state = serve(dir.path(), 0).await.unwrap();
        std::fs::remove_file(dir.path().join("s")).unwrap();
        let _other = std::os::unix::net::UnixListener::bind(dir.path().join("s")).unwrap();
        for file in ["info", "pid"] {
            std::fs::write(dir.path().join(file), "pid:1\n").unwrap();
        }
        drop(state);
        assert_eq!(there(dir.path()), [true; 3]);
    }

    #[tokio::test]
    async fn a_server_that_gets_no_endpoint_leaves_the_pid_file_alone() {
        let taken = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let dir = tempfile::tempdir().unwrap();
        let pid_file = dir.path().join("pid");
        std::fs::write(&pid_file, "1\n").unwrap();
        let mut cfg = min_config();
        cfg.listen.control = vec![Endpoint::Tcp(taken.local_addr().unwrap())];
        cfg.logging.pid_path = Some(pid_file.clone());
        let refused = ProcServ::new(cfg).unwrap().run().await;
        assert!(refused.is_err());
        assert_eq!(std::fs::read(&pid_file).unwrap(), b"1\n");
    }

    #[tokio::test]
    async fn nothing_is_launched_after_the_shutdown() {
        use tokio::io::AsyncReadExt;

        let mut state = SupervisorState::for_test(min_config());
        let mut viewer = connect(&mut state).await;
        let ended = state.run_until(Box::pin(std::future::ready(()))).await;
        assert_eq!(ended.unwrap(), 0);
        let mut screen = Vec::new();
        viewer.read_to_end(&mut screen).await.unwrap();
        let screen = String::from_utf8_lossy(&screen);
        assert!(screen.contains("Welcome"), "{screen}");
        assert!(!screen.contains("Restarting child"), "{screen}");
    }

    #[tokio::test(start_paused = true)]
    async fn the_end_waits_for_all_clients_within_one_deadline() {
        use crate::procserv::client::CLIENT_SEND_TIMEOUT;
        use tokio::io::AsyncReadExt;

        let mut cfg = min_config();
        cfg.wait_for_manual_start = true;
        let mut state = SupervisorState::for_test(cfg);
        for mut peer in connect_stalled(&mut state, 2, 256 * 1024).await {
            // Slow, yet every write is within its own deadline.
            tokio::spawn(async move {
                let mut screen = vec![0; 1 << 20];
                while peer.read_exact(&mut screen).await.is_ok() {
                    tokio::time::sleep(CLIENT_SEND_TIMEOUT / 2).await;
                }
            });
        }
        let start = tokio::time::Instant::now();
        let ended = state.run_until(Box::pin(std::future::ready(()))).await;
        assert_eq!(ended.unwrap(), 0);
        assert!(start.elapsed() < CLIENT_SEND_TIMEOUT * 2);
    }

    /// More than a terminal holds, for a child that reads none of it.
    #[tokio::test]
    async fn a_shutdown_does_not_wait_for_a_child_that_does_not_read() {
        use crate::procserv::client::{ClientId, InboundEvent};

        let mut cfg = min_config();
        cfg.child.program = "/bin/sleep".into();
        cfg.child.args = vec!["600".into()];
        let mut state = SupervisorState::for_test(cfg);
        let inbound = state.inbound_tx.clone();
        let bytes = b"0123456789abcde\n".repeat(64 * 1024);
        inbound
            .send((ClientId::new(), InboundEvent::Data { bytes }))
            .await
            .unwrap();
        // All the queue is free again once the loop has taken the event.
        let taken = async move {
            let _ = inbound.reserve_many(inbound.max_capacity()).await;
        };

        let ended = state.run_until(Box::pin(taken));
        let ended = tokio::time::timeout(fact_budget::FACT_BUDGET, ended).await;
        assert_eq!(ended.expect("the server ends").unwrap(), 0);
        assert!(state.child.is_none());
    }

    /// `cat` takes no more input while nobody takes its output.
    #[tokio::test]
    async fn a_long_paste_reaches_a_child_that_answers_it() {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        let mut cfg = min_config();
        cfg.child.program = "/bin/cat".into();
        let mut state = SupervisorState::for_test(cfg);
        let (mut screen, mut keys) = connect(&mut state).await.into_split();
        let typing = tokio::spawn(async move {
            let paste = b"0123456789abcde\n".repeat(16 * 1024);
            keys.write_all(&paste).await.unwrap();
            keys.write_all(b"the end\n").await.unwrap();
            keys
        });
        let seen = async move {
            let mut seen = Vec::new();
            while !seen.windows(7).any(|w| w == b"the end") {
                seen.drain(..seen.len().saturating_sub(6));
                assert_ne!(screen.read_buf(&mut seen).await.unwrap(), 0);
            }
        };

        let ended = state.run_until(Box::pin(seen));
        let ended = tokio::time::timeout(fact_budget::FACT_BUDGET, ended).await;
        assert_eq!(ended.expect("the child has it all").unwrap(), 0);
        typing.await.unwrap();
    }

    /// The shutdown comes while the end of the child is written to the log.
    #[tokio::test]
    async fn a_shutdown_leaves_no_message_half_told() {
        use crate::procserv::sidecar::LogFile;
        use tokio::io::AsyncReadExt;

        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("log");
        let mut cfg = min_config();
        cfg.logging.log_path = Some(path.clone());
        let mut state = SupervisorState::for_test(cfg);
        state.log = LogFile::new(&state.config.logging);
        let mut viewer = connect(&mut state).await;
        let logged = std::future::poll_fn(move |_| {
            let log = std::fs::read_to_string(&path).unwrap();
            if log.contains("Received a sigChild") {
                std::task::Poll::Ready(())
            } else {
                std::task::Poll::Pending
            }
        });

        let ended = state.run_until(Box::pin(logged)).await;
        assert_eq!(ended.unwrap(), 0);
        let mut screen = Vec::new();
        viewer.read_to_end(&mut screen).await.unwrap();
        let screen = String::from_utf8_lossy(&screen);
        assert!(screen.contains("Received a sigChild"), "{screen}");
        assert!(screen.contains("is shutting down"), "{screen}");
    }

    #[test]
    fn ignore_set_auto_appends_kill_toggle_logout_only() {
        // C appends killChar/toggleRestartChar/logoutChar — the keys
        // scanned on every keystroke — but NOT restartChar/quitChar, which
        // only fire when the child is already gone (procServ.cc:431-438).
        let set = effective_ignore_chars(&[], &full_keys());
        assert!(set.contains(&0x18), "kill key must be stripped");
        assert!(set.contains(&0x14), "toggle key must be stripped");
        assert!(set.contains(&0x1d), "logout key must be stripped");
        assert!(!set.contains(&0x12), "restart key must NOT be stripped");
        assert!(!set.contains(&0x11), "quit key must NOT be stripped");
    }

    #[test]
    fn ignore_set_unions_explicit_then_command_keys_without_dups() {
        // Explicit `--ignore` bytes come first; a command key already in
        // the explicit list is not duplicated (the child filter is a
        // membership test, but we keep the set minimal).
        let set = effective_ignore_chars(&[b'Z', 0x18], &full_keys());
        assert_eq!(set.iter().filter(|&&b| b == 0x18).count(), 1);
        assert!(set.contains(&b'Z'));
        assert!(set.contains(&0x14) && set.contains(&0x1d));
    }

    #[test]
    fn ignore_set_skips_disabled_keys() {
        // A disabled (None) command key contributes nothing.
        let keys = KeyBindings {
            kill: Some(0x18),
            toggle_restart: None,
            restart: None,
            quit: None,
            logout: None,
        };
        assert_eq!(effective_ignore_chars(&[], &keys), vec![0x18]);
    }

    /// A child that cannot be launched is a dead child: tried again after the
    /// hold-off, and the server stays, until `--max-restarts` gives up.
    #[tokio::test]
    async fn a_failed_spawn_is_retried_up_to_the_restart_limit() {
        let mut cfg = min_config();
        cfg.child.program = "with\0nul".into();
        cfg.restart = RestartPolicy {
            max_restarts: 1,
            window: Duration::from_secs(600),
            ..RestartPolicy::default()
        };
        let mut state = SupervisorState::for_test(cfg);
        let start = Instant::now();
        let err = state
            .event_loop(Box::pin(std::future::pending()))
            .await
            .expect_err("the limit is hit");
        assert!(
            matches!(err, ProcServError::RestartLimitExceeded { attempts: 1, .. }),
            "{err:?}"
        );
        assert!(state.child.is_none());
        assert!(start.elapsed() >= Duration::from_secs(1), "two hold-offs");
    }

    #[tokio::test]
    async fn a_oneshot_ends_with_the_status_of_its_run_and_with_1_without_one() {
        for (program, status) in [("/bin/true", 0), ("with\0nul", 1)] {
            let mut cfg = min_config();
            cfg.child.program = program.into();
            cfg.child.args.clear();
            cfg.restart_mode = RestartMode::OneShot;
            let mut state = SupervisorState::for_test(cfg);
            let ended = state.event_loop(Box::pin(std::future::pending())).await;
            assert_eq!(ended.unwrap(), status, "{program:?}");
        }
    }

    /// A loop pass that does not reschedule the relaunch arms no timer: the
    /// holdoff sleep is armed once and held across passes. Driven on a thread
    /// with no runtime, so it lands on the background timer, whose arms are
    /// counted.
    #[test]
    fn a_pass_that_keeps_the_holdoff_arms_no_timer() {
        use crate::procserv::client::{ClientId, InboundEvent};
        use epics_base_rs::runtime::task;

        // Only `for_test`'s SIGHUP registration needs a runtime.
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        let mut cfg = min_config();
        cfg.keys = full_keys();
        let mut state = {
            let _entered = rt.enter();
            SupervisorState::for_test(cfg)
        };
        state.sighup = None;
        let tx = state.inbound_tx.clone();
        let base = task::background_timer_scheduled_total();
        let supervisor = std::thread::spawn(move || {
            task::block_on_sync(async move {
                state
                    .gate
                    .launched(Instant::now(), Duration::from_secs(3600));
                state.event_loop(Box::pin(std::future::pending())).await
            })
            .expect("a plain thread parks")
        });
        // The holdoff is armed by the first pass that polls it.
        let started = std::time::Instant::now();
        while task::background_timer_scheduled_total() == base {
            assert!(
                started.elapsed() < Duration::from_secs(5),
                "holdoff never armed"
            );
            std::thread::yield_now();
        }
        let before = task::background_timer_scheduled_total();
        let stranger = ClientId::new();
        for _ in 0..8 {
            tx.try_send((stranger, InboundEvent::Disconnected)).unwrap();
            // Drained, then a moment to park on the holdoff arm again.
            while tx.capacity() < tx.max_capacity() {
                std::thread::yield_now();
            }
            std::thread::sleep(Duration::from_millis(2));
        }
        tx.try_send((
            stranger,
            InboundEvent::Data {
                bytes: vec![full_keys().quit.unwrap()],
            },
        ))
        .unwrap();
        assert_eq!(supervisor.join().unwrap().unwrap(), 0);
        assert_eq!(
            task::background_timer_scheduled_total() - before,
            0,
            "timers armed by passes that kept the holdoff"
        );
    }
}
