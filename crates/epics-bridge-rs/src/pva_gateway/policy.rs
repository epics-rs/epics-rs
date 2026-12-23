//! p4p's per-server `access` (ACF) and `pvlist` files, loaded together.

use std::fmt::Display;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::server::access_security::{AS_OFFLOAD, AccessSecurityConfig, parse_p4p_acf};
use parking_lot::Mutex;

use super::channel_cache::ChannelCache;
use super::error::{GwError, GwResult};
use super::lookups::HAG_NAMES;
use super::source::{GatewayChannelSource, Installing, ServerPolicy};
use crate::acf_inp::InpClient;
use crate::pvlist::{PvList, PvListSyntax, parse_pvlist};

/// The PVA gateway reads p4p's pvlist files.
pub(crate) const PVLIST_SYNTAX: PvListSyntax = PvListSyntax::P4P;

/// The files a gateway's policy is read from; `<prefix>:reload` re-reads them.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PolicyFiles {
    pub access: Option<PathBuf>,
    pub pvlist: Option<PathBuf>,
}

/// The ACF and pvlist read from [`PolicyFiles`]. A part is present iff its
/// file was given, and [`Self::install`] replaces only present parts, so the
/// default (no files) leaves a source serving every name unchanged.
#[derive(Clone, Debug, Default)]
pub struct GatewayPolicy {
    files: PolicyFiles,
    acf: Option<Arc<AccessSecurityConfig>>,
    pvlist: Option<Arc<PvList>>,
}

/// The order `<prefix>:reload`s take effect in, that of their asking: one
/// slow to read its files neither holds up a later one nor replaces what
/// that one installed.
#[derive(Default)]
pub(crate) struct Reloads(Mutex<ReloadNumbers>);

/// The number of the last reload asked for, and of the ones the servers'
/// ACF and pvlist come from.
#[derive(Default)]
struct ReloadNumbers {
    asked: u64,
    acf: u64,
    pvlist: u64,
}

impl Reloads {
    pub(crate) fn ask(&self) -> u64 {
        let mut numbers = self.0.lock();
        numbers.asked += 1;
        numbers.asked
    }

    /// Hand the parts of `policy`, loaded by the reload numbered `reload`,
    /// that no later reload has replaced to every one of `servers`.
    pub(crate) fn install(
        &self,
        reload: u64,
        policy: &GatewayPolicy,
        servers: &[ServerPolicy],
    ) -> Vec<Installing> {
        fn newest<T>(part: &Option<Arc<T>>, installed: &mut u64, reload: u64) -> Option<Arc<T>> {
            let part = part.clone().filter(|_| *installed < reload)?;
            *installed = reload;
            Some(part)
        }
        let mut numbers = self.0.lock();
        let policy = GatewayPolicy {
            files: policy.files.clone(),
            acf: newest(&policy.acf, &mut numbers.acf, reload),
            pvlist: newest(&policy.pvlist, &mut numbers.pvlist, reload),
        };
        servers.iter().map(|s| policy.install_on(s)).collect()
    }

    /// Whether the last ACF, and the last pvlist, handed to the servers are
    /// those of the reload numbered `reload`.
    pub(crate) fn stands(&self, reload: u64) -> (bool, bool) {
        let numbers = self.0.lock();
        (numbers.acf == reload, numbers.pvlist == reload)
    }
}

impl GatewayPolicy {
    /// Read and parse every given file, resolving `DENY FROM` hosts. A slow
    /// mount, or a name server slow to answer for a `HAG`'s host, holds none
    /// of the threads that serve.
    pub async fn load(files: PolicyFiles) -> GwResult<Self> {
        let acf = match files.access.clone() {
            Some(path) => {
                let shown = path.display().to_string();
                let acf = off_thread(move || read_acf(&path)).await?;
                warn_of_closed_reads(&shown, &acf);
                Some(Arc::new(acf))
            }
            None => None,
        };
        let pvlist = match files.pvlist.clone() {
            Some(path) => {
                let fail = pvlist_error(&path);
                let mut list = off_thread(move || read_pvlist(&path)).await?;
                list.resolve_hosts().await.map_err(|e| fail(&e))?;
                Some(Arc::new(list))
            }
            None => None,
        };
        Ok(Self { files, acf, pvlist })
    }

    pub fn files(&self) -> &PolicyFiles {
        &self.files
    }

    /// A source enforcing this policy from its first operation, the ACF's
    /// `INP*` inputs read through `inputs`.
    pub fn source(
        &self,
        cache: Arc<ChannelCache>,
        inputs: Option<Arc<dyn InpClient>>,
    ) -> GatewayChannelSource {
        self.warn_if_ungated();
        GatewayChannelSource::enforcing(cache, self.acf.clone(), self.pvlist.clone(), inputs)
    }

    /// The policy one server enforces, whether or not it proxies an
    /// upstream, the ACF's `INP*` inputs read through `inputs`. Without
    /// `inputs` they stay disconnected, as p4p's ACF engine without a
    /// client context leaves them, which is worth a warning. It forwards no
    /// `banned` name upstream.
    #[cfg(tokio_backend)]
    pub(crate) fn server_policy(
        &self,
        reactor: &epics_base_rs::runtime::task::Reactor,
        inputs: Option<Arc<dyn InpClient>>,
        banned: super::source::BannedNames,
    ) -> ServerPolicy {
        let reads_inputs = self
            .acf
            .as_ref()
            .is_some_and(|acf| acf.inputs().next().is_some());
        if let (None, true, Some(path)) = (&inputs, reads_inputs, &self.files.access) {
            tracing::warn!(
                "pva-gateway: ACF '{}' reads INP* inputs, but its server names no \
                 client to read them, so they stay disconnected; add key 'acf_client'",
                path.display()
            );
        }
        ServerPolicy::new(
            reactor,
            self.acf.clone(),
            self.pvlist.clone(),
            inputs,
            banned,
        )
    }

    /// Warn, for a server proxying an upstream, that with no ACF the upstream
    /// cannot refuse one peer a read.
    pub(crate) fn warn_if_ungated(&self) {
        if self.acf.is_none() {
            tracing::warn!(
                "pva-gateway: no gateway ACF; every peer's reads reach the upstream \
                 under the gateway's identity, so the upstream ACF cannot refuse \
                 one peer a read"
            );
        }
    }

    /// Replace the present parts on `source`. A new ACF reaches its gate,
    /// together with the new pvlist, only once its `INP*` inputs hold their
    /// first readings.
    pub async fn install(&self, source: &GatewayChannelSource) {
        self.install_on(&source.server_policy()).await;
    }

    /// [`Self::install`] on one server's policy, handed over by the call
    /// itself.
    pub(crate) fn install_on(&self, policy: &ServerPolicy) -> Installing {
        match &self.acf {
            Some(acf) => policy.store(Some(Arc::clone(acf)), self.pvlist.clone()),
            None => {
                if let Some(pvlist) = &self.pvlist {
                    policy.set_pvlist(Some(Arc::clone(pvlist)));
                }
                Box::pin(std::future::ready(()))
            }
        }
    }
}

async fn off_thread<T: Send + 'static>(
    read: impl FnOnce() -> GwResult<T> + Send + 'static,
) -> GwResult<T> {
    AS_OFFLOAD
        .run(read)
        .map_err(|e| GwError::Other(format!("no thread to read the policy files on: {e}")))?
        .await
}

/// How long the hosts the HAGs of one file name are looked up.
const HAG_WAIT: Duration = Duration::from_secs(10);

/// Blocks on the file, and on a name server for the hosts its HAGs name.
pub(super) fn read_acf(path: &Path) -> GwResult<AccessSecurityConfig> {
    let fail = |e: &dyn Display| GwError::Other(format!("ACF '{}': {e}", path.display()));
    let text = std::fs::read(path).map_err(|e| fail(&e))?;
    let text = String::from_utf8(text).map_err(|e| fail(&e))?;
    parse_p4p_acf(&text, |names| HAG_NAMES.look_up(names, HAG_WAIT)).map_err(|e| fail(&e))
}

/// p4p lets every client read; here a group's rules decide. One line for the
/// whole file names the groups an ACF written for p4p may count on.
fn warn_of_closed_reads(path: &str, acf: &AccessSecurityConfig) {
    let mut closed: Vec<_> = acf
        .asg
        .iter()
        .filter(|(_, group)| !group.lets_everyone_read())
        .map(|(name, _)| String::from_utf8_lossy(name))
        .collect();
    if closed.is_empty() {
        return;
    }
    closed.sort();
    tracing::warn!(
        "pva-gateway: in ACF '{path}', ASG {} have no rule that lets every client \
         read, as p4p's gateway does without one; add RULE(1,READ) where all may",
        closed.join(", ")
    );
}

fn read_pvlist(path: &Path) -> GwResult<PvList> {
    let fail = pvlist_error(path);
    let list = std::fs::read(path).map_err(|e| fail(&e))?;
    parse_pvlist(list, PVLIST_SYNTAX).map_err(|e| fail(&e))
}

fn pvlist_error(path: &Path) -> impl Fn(&dyn Display) -> GwError + use<> {
    let path = path.to_owned();
    move |e| GwError::Other(format!("pvlist '{}': {e}", path.display()))
}

// RTEMS-EXEC-MODEL-ALLOW(2): checked to pass on the exec backend under
// `EPICS_RS_BUILD_EXEC_BACKEND=thread cargo nextest run -p epics-bridge-rs
// --features pva-gateway`.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::logged;
    use epics_base_rs::server::access_security::AccessLevel;

    fn cache() -> Arc<ChannelCache> {
        ChannelCache::new(
            crate::test_reactor(),
            Arc::new(epics_pva_rs::client::PvaClient::builder().build()),
            epics_base_rs::runtime::task::Period::new(Duration::from_secs(60)).unwrap(),
        )
    }

    /// A gateway serving with no ACF says at startup that its reads pass
    /// the upstream's ACF under its own identity; one with an ACF does not.
    #[tokio::test]
    async fn a_policy_without_an_acf_warns_at_startup() {
        let open = logged(|| {
            GatewayPolicy::default().source(cache(), None);
        });
        assert!(
            open.contains("WARN") && open.contains("no gateway ACF"),
            "{open}"
        );
        let gated = GatewayPolicy {
            acf: Some(Arc::new(
                parse_p4p_acf("ASG(DEFAULT) { RULE(1, READ) }", |_| Default::default()).unwrap(),
            )),
            ..Default::default()
        };
        let quiet = logged(|| {
            gated.source(cache(), None);
        });
        assert!(!quiet.contains("no gateway ACF"), "{quiet}");
    }

    /// A server whose ACF reads `INP*` inputs and that names no client to
    /// read them, a status-only server without `acf_client`, warns at
    /// startup; one given a client, or whose ACF reads none, does not.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn an_acf_reading_inputs_without_a_client_warns_at_startup() {
        let with_acf = |text: &str| GatewayPolicy {
            files: PolicyFiles {
                access: Some("gw.acf".into()),
                pvlist: None,
            },
            acf: Some(Arc::new(
                parse_p4p_acf(text, |_| Default::default()).unwrap(),
            )),
            pvlist: None,
        };
        let reading = "ASG(DEFAULT) {\n INPA(gw:enable)\n RULE(1, READ)\n \
                       RULE(1, WRITE) { CALC(\"A=1\") }\n}\n";
        let reactor = crate::test_reactor();
        let unread = logged(|| {
            with_acf(reading).server_policy(&reactor, None, Default::default());
        });
        assert!(
            unread.contains("WARN") && unread.contains("ACF 'gw.acf' reads INP* inputs"),
            "{unread}"
        );
        let client: Arc<dyn InpClient> = crate::acf_inp::recording::Recording::new();
        let read = logged(|| {
            with_acf(reading).server_policy(&reactor, Some(client), Default::default());
        });
        assert!(!read.contains("INP*"), "{read}");
        let none = logged(|| {
            with_acf("ASG(DEFAULT) { RULE(1, READ) }").server_policy(
                &reactor,
                None,
                Default::default(),
            );
        });
        assert!(!none.contains("INP*"), "{none}");
    }

    /// A load says once which groups let nobody read without a condition, and
    /// a file whose groups all do says nothing.
    #[test]
    fn a_load_names_the_groups_that_do_not_let_everybody_read_once() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("gw.acf");
        let said_loading = |acf: &str| {
            std::fs::write(&path, acf).unwrap();
            let files = PolicyFiles {
                access: Some(path.clone()),
                pvlist: None,
            };
            logged(|| {
                let load = GatewayPolicy::load(files);
                epics_base_rs::runtime::task::block_on_sync(load)
                    .expect("a thread that may block")
                    .expect("the ACF loads");
            })
        };
        let closed = "UAG(ops) { alice }\nHAG(here) { h }\n\
                      ASG(DEFAULT) { RULE(1, UNCACHED) }\n\
                      ASG(HAGGED) { RULE(1, READ) { HAG(here) } }\n\
                      ASG(CALCED) { INPA(x) RULE(1, READ) { CALC(\"A=1\") } }\n\
                      ASG(PUTS) { RULE(1, PUT) }\n\
                      ASG(READS) { RULE(1, READ) RULE(1, WRITE) { UAG(ops) } }\n\
                      ASG(UAGGED) { RULE(1, WRITE) { UAG(ops) } }\n";
        let said = said_loading(closed);
        assert_eq!(said.lines().count(), 1, "{said}");
        assert!(
            said.contains("WARN")
                && said.contains("gw.acf")
                && said.contains("ASG CALCED, DEFAULT, HAGGED, UAGGED ")
                && said.contains("RULE(1,READ)"),
            "{said}"
        );
        let open = "ASG(DEFAULT) { RULE(1, RPC) }\nASG(RO) { RULE(0, READ) }\n";
        assert_eq!(said_loading(open), "");
    }

    /// An ACF loads whose rule in p4p's words names a group defined later or
    /// never, or has a CALC that does not compile.
    #[tokio::test]
    async fn a_file_written_for_p4p_does_not_stop_the_gateway() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("gw.acf");
        for rule in ["UAG(SPECIAL)", "UAG(NEVER)", "CALC(\"A=\")"] {
            let acf = format!(
                "ASG(DEFAULT) {{ RULE(1, READ) RULE(1, PUT) {{ {rule} }} }}\n\
                 UAG(SPECIAL) {{ root }}\n"
            );
            std::fs::write(&path, &acf).unwrap();
            let files = PolicyFiles {
                access: Some(path.clone()),
                pvlist: None,
            };
            GatewayPolicy::load(files).await.expect(&acf);
        }
    }

    /// A HAG that names a host lets in who connects from its address, and not
    /// who claims its name.
    #[test]
    fn a_hag_lets_in_a_host_by_the_address_its_name_has() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("gw.acf");
        let acf = "HAG(console) { LocalHost }\n\
                   ASG(DEFAULT) { RULE(1, WRITE) { HAG(console) } }\n";
        std::fs::write(&path, acf).unwrap();
        let acf = read_acf(&path).unwrap();
        let level = |host: &str| acf.check_access("DEFAULT", host, "alice");
        assert_eq!(level("127.0.0.1"), AccessLevel::ReadWrite);
        assert_eq!(level("localhost"), AccessLevel::NoAccess);
        assert_eq!(level("10.0.0.1"), AccessLevel::NoAccess);
    }

    /// p4p's `readnproc` exits over a pvlist whose `DENY FROM` host does not
    /// resolve: the load fails, naming the file and the host.
    #[tokio::test]
    async fn a_pvlist_deny_from_host_that_does_not_resolve_fails_the_load() {
        let dir = tempfile::tempdir().unwrap();
        let pvlist = dir.path().join("gw.pvlist");
        let host = "this.hostname.definitely.does.not.exist.invalid";
        std::fs::write(&pvlist, format!(".* ALLOW\nX DENY FROM {host}\n")).unwrap();
        let err = GatewayPolicy::load(PolicyFiles {
            access: None,
            pvlist: Some(pvlist.clone()),
        })
        .await
        .unwrap_err()
        .to_string();
        assert!(
            err.contains(&pvlist.display().to_string()) && err.contains(host),
            "{err}"
        );
    }
}
