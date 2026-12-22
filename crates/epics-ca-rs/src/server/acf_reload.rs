//! What replaces the CA server's access-security policy while it runs.

use std::sync::Arc;

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::task::BlockingBridge;
use epics_base_rs::server::access_security::{
    self, AS_OFFLOAD, AccessSecurityConfig, as_check_client_ip,
};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::iocsh::IocShell;
use epics_base_rs::server::iocsh::registry::CommandOutcome;
use parking_lot::Mutex;
use tokio::sync::broadcast;

/// Reloads of a database's policy, for `CaServer::reload_acf*`, POST
/// /reload-acf and the HAG refresh alike.
///
/// A policy that was replaced never comes back: loads run one at a time, a
/// load without a path goes by the file of the policy in force, and a refresh
/// is of the policy in force and reads no file. For a policy not loaded from
/// here, that file is the one `asInit` reads.
#[derive(Clone)]
pub(crate) struct AcfReload {
    db: Arc<PvDatabase>,
    /// What a shell on `db` blocks with.
    bridge: BlockingBridge,
    /// Has every client recompute its access rights.
    clients: broadcast::Sender<()>,
    last: Arc<Mutex<Option<Load>>>,
    /// Held from a load's read to its publish, on a thread that may block.
    turn: Arc<Mutex<()>>,
}

/// A file and the policy it gave.
pub(crate) struct Load {
    pub path: String,
    pub policy: AccessSecurityConfig,
}

impl AcfReload {
    pub fn new(
        db: Arc<PvDatabase>,
        bridge: BlockingBridge,
        clients: broadcast::Sender<()>,
        last: Option<Load>,
    ) -> Self {
        Self {
            db,
            bridge,
            clients,
            last: Arc::new(Mutex::new(last)),
            turn: Arc::default(),
        }
    }

    /// The file of the policy in force, when it was loaded from here. The
    /// policy is the database's, so `asInit` or another server may have
    /// replaced it.
    pub fn path(&self) -> Option<String> {
        let in_force = self.db.acf().load_full();
        let last = self.last.lock();
        last.as_ref()
            .filter(|last| in_force.is_none_or(|now| now.same_load(&last.policy)))
            .map(|last| last.path.clone())
    }

    /// Load `path`, or the file of the policy in force, and return once its
    /// inputs have their first readings and the clients are told.
    pub async fn reload(&self, path: Option<&str>) -> CaResult<()> {
        // C never reads an ACF on a thread that is serving a CA client: RSRV
        // is thread-per-client (`caservertask.c` `create_tcp_client`), and
        // `asInit` parses inline on the iocsh thread. This front-end
        // multiplexes every client onto a few workers, so an inline read here
        // would stall clients on a slow NFS / FUSE mount.
        let (this, path) = (self.clone(), path.map(str::to_owned));
        let source = AS_OFFLOAD
            .run(move || this.load(path))
            .map_err(CaError::Io)?
            .await?;
        self.announce(&source).await;
        Ok(())
    }

    /// The first half of [`Self::reload`], up to the publish: the file it
    /// loaded, or `asInit`. Blocks.
    pub fn load(&self, path: Option<String>) -> CaResult<String> {
        let _turn = self.turn.lock();
        let Some(path) = path.or_else(|| self.path()) else {
            return self.as_init();
        };
        let content = std::fs::read(&path)
            .map_err(|e| CaError::Io(std::io::Error::new(e.kind(), format!("read {path}: {e}"))))?;
        let policy = access_security::parse_acf(content).map_err(|e| match e {
            CaError::Protocol(why) => CaError::Protocol(format!("parse {path}: {why}")),
            e => e,
        })?;
        *self.last.lock() = Some(Load {
            path: path.clone(),
            policy: policy.clone(),
        });
        self.db.acf().store(Some(Arc::new(policy)));
        Ok(path)
    }

    fn as_init(&self) -> CaResult<String> {
        // Not without a policy to replace: a first `asInit` is the startup
        // script's, and one that loads nothing turns the later ones away.
        let Some(before) = self.db.acf().load_full() else {
            return Err(CaError::InvalidValue(
                "no ACF source path registered and no policy in force; \
                 use reload_acf_from() with an explicit path"
                    .into(),
            ));
        };
        let shell = IocShell::new(self.db.clone(), self.bridge.clone());
        let done = matches!(shell.execute_line("asInit"), Ok(CommandOutcome::Continue));
        let now = self.db.acf().load_full();
        if done && now.is_some_and(|now| !now.same_load(&before)) {
            return Ok("asInit".into());
        }
        Err(CaError::InvalidValue(
            "no ACF source path registered for the policy in force, and asInit \
             loaded none (the IOC's stderr has the reason); use \
             reload_acf_from() with an explicit path"
                .into(),
        ))
    }

    /// The second half: what a new policy grants is known once its inputs
    /// have their first readings.
    pub async fn announce(&self, source: &str) {
        self.db.acf().wait_served_async().await;
        // No receiver is a server with no client.
        let clients = self.clients.send(()).unwrap_or(0);
        tracing::info!(
            source,
            clients,
            "ACF reloaded; pushed access-rights refresh"
        );
        metrics::counter!("ca_server_acf_reloads_total").increment(1);
    }

    /// Look the host names of the policy in force up again, and publish it
    /// when an address moved.
    pub async fn refresh_hags(&self) -> CaResult<()> {
        // Without `asCheckClientIP` a HAG holds names, which no lookup moves.
        if !as_check_client_ip() {
            return Ok(());
        }
        let this = self.clone();
        AS_OFFLOAD
            .run(move || {
                let Some(policy) = this.db.acf().load_full() else {
                    return;
                };
                if let Some(refreshed) = policy.with_refreshed_hags() {
                    // Drops it when an `asInit` landed during the lookups.
                    this.db.acf().replace_derived(&policy, refreshed);
                }
            })
            .map_err(CaError::Io)?
            .await;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use epics_base_rs::server::access_security::set_as_check_client_ip;

    /// A shell's `asInit` takes no turn with the refresh, so it may land at any
    /// point of one: what it loaded stays in force until the next load.
    #[epics_macros_rs::epics_test]
    async fn a_hag_refresh_never_replaces_a_newer_load() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        const REFRESHES: usize = 5_000;
        set_as_check_client_ip(true);
        let db = Arc::new(PvDatabase::new());
        let reload = AcfReload::new(
            db.clone(),
            BlockingBridge::capture(),
            broadcast::channel(1).0,
            None,
        );
        let done = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let loads = {
            let (cell, done) = (db.acf().clone(), done.clone());
            std::thread::spawn(move || {
                while !done.load(std::sync::atomic::Ordering::Relaxed) {
                    let mut policy =
                        access_security::parse_acf("HAG(h) { \"127.0.0.1\" }").unwrap();
                    // An address that moved since, for the refresh to find.
                    policy
                        .hag
                        .insert(b"h".to_vec(), vec![b"192.0.2.1".to_vec()]);
                    cell.store(Some(Arc::new(policy.clone())));
                    for _ in 0..200 {
                        let now = cell.load_full().unwrap();
                        assert!(now.same_load(&policy), "an older load came back");
                    }
                }
            })
        };
        for _ in 0..REFRESHES {
            reload.refresh_hags().await.unwrap();
        }
        done.store(true, std::sync::atomic::Ordering::Relaxed);
        loads.join().unwrap();
    }
}
