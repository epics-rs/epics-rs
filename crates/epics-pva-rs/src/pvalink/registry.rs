//! Process-wide registry of open [`PvaLink`]s, keyed by PV name + pvRequest.
//!
//! Used by record handlers so multiple records pointing at the same PV
//! share a single underlying client connection.

// RTEMS-EXEC-MODEL-ALLOW(5): checked - these run and pass in the exec-backend
// suite. (1 live-upstream monitor test gated out on the exec backend below;
// §4.2, stage 3.)

use std::borrow::Borrow;
use std::collections::HashMap;
use std::hash::{Hash, Hasher};
use std::sync::{Arc, Weak};
use std::time::Duration;

use crate::client::PvaClient;
use epics_base_rs::server::database::LinkSerial;
use epics_base_rs::types::RecordName;
use parking_lot::RwLock;

use super::config::PvaLinkConfig;
use super::link::PvaLink;
use epics_base_rs::runtime::task::Reactor;

mod opener;
pub(crate) use opener::ChannelOpener;

/// Operation timeout of the IOC-wide pvalink client.
///
/// The value every link used to build its own client with, kept explicit
/// so it does not silently follow `PvaClientBuilder`'s default. pvalink
/// exposes **no** per-link timeout option (neither does pvxs's
/// `pvaLinkConfig`), so one client-level timeout is the whole surface; a
/// per-link timeout, if one is ever added, must be passed to the
/// per-operation call instead of forking the shared client. A link's put
/// is not bounded by it: it ends at its result, the put replacing it or the
/// channel's disconnect, as pvxs's.
const PVALINK_CLIENT_TIMEOUT: Duration = Duration::from_secs(5);

/// Registry cache key.
///
/// `(pv_name, pipeline, queue_size)` is pvxs's `channels_key_t =
/// (channelName, pvRequest)`, the pvRequest encoding `pipeline` and
/// `queueSize` (`pvxs/ioc/pvalink_lset.cpp:99-100`, `pvxs/ioc/pvalink.h:116`).
/// No direction: pvxs opens the same channel for an input and an output
/// link, so they share its monitor, its put and its counters. The key
/// deliberately does NOT include the per-link options (`field`,
/// `process`, `defer`, `retry`): pvxs caches one shared
/// `pvaLinkChannel` per `(channelName, pvRequest)` and keeps the
/// per-link `field`/`proc`/`defer`/`retry` on the child `pvaLink`
/// objects, not in the channel key (`pvxs/ioc/pvalink_lset.cpp:99-131`,
/// `pvxs/ioc/pvalink.h:65,116`).
///
/// Folding sibling OUT links to one upstream PV onto one shared
/// [`PvaLink`] is what lets several field writes coalesce into a
/// single upstream PUT: the shared owner gathers each link's staged
/// value (keyed by its `field`) and emits one combined PUT with the
/// process option resolved across all participating links
/// (`pvxs/ioc/pvalink_channel.cpp:220-263`). The per-link options
/// travel with each write via [`PvaLink::put_out_field`] rather than
/// being baked into the channel
/// identity (see `link.rs`'s `Outbox`).
///
/// INP per-link `field` / `sevr` / `time` divergence is likewise
/// handled at the getter level (see `integration.rs`), so INP links
/// that differ only in those collapse onto one monitor subscription.
type RegistryKey = (String, bool, usize);

/// A `RegistryKey` a lookup can borrow, so the lset's per-cycle lookups
/// build no `String`. Hashes as the owned tuple does: a `String` hashes
/// as its `str`, and a tuple hashes field by field.
trait KeyView {
    fn view(&self) -> (&str, bool, usize);
}

impl KeyView for RegistryKey {
    fn view(&self) -> (&str, bool, usize) {
        (&self.0, self.1, self.2)
    }
}

impl KeyView for (&str, bool, usize) {
    fn view(&self) -> (&str, bool, usize) {
        *self
    }
}

impl<'a> Borrow<dyn KeyView + 'a> for RegistryKey {
    fn borrow(&self) -> &(dyn KeyView + 'a) {
        self
    }
}

impl PartialEq for dyn KeyView + '_ {
    fn eq(&self, other: &Self) -> bool {
        self.view() == other.view()
    }
}

impl Eq for dyn KeyView + '_ {}

impl Hash for dyn KeyView + '_ {
    fn hash<H: Hasher>(&self, state: &mut H) {
        self.view().hash(state)
    }
}

/// One link on a channel: a record field's `pvaLink` on
/// `pvaLinkChannel::links` (`pvxs/ioc/pvalink.h:175-179`), with the
/// options it was opened with.
#[derive(Debug, Clone)]
pub struct ChannelLink {
    /// The link itself: a record field may hold several, on one channel or
    /// on several.
    pub link: LinkSerial,
    pub record: RecordName,
    pub field: Box<str>,
    pub config: Arc<PvaLinkConfig>,
}

/// One channel as pvxs `dbpvxr` prints it (`pvxs/ioc/pvalink.cpp:243-303`).
#[derive(Debug, Clone)]
pub struct ChannelDiag {
    pub pv_name: String,
    pub connected: bool,
    pub pipeline: bool,
    pub queue_size: usize,
    pub num_disconnect: usize,
    pub num_type_change: usize,
    /// pvxs `op_put` is set.
    pub put: bool,
    /// In pvxs `LinkSort` order: `monorder`, then attach order. Empty for
    /// a channel opened with no record (`pvxr`).
    pub links: Vec<ChannelLink>,
}

/// Cached PvaLink. Returns the same `Arc<PvaLink>` for repeated
/// `(pv_name, pipeline, queue_size)` tuples.
pub struct PvaLinkRegistry {
    /// The ONE [`PvaClient`] every link opened through this registry
    /// runs on — the single owner pvxs calls
    /// `linkGlobal->provider_remote`, built once in `linkGlobal_t::alloc()`
    /// (`pvxs/ioc/pvalink.h:107`, `pvxs/ioc/pvalink.cpp:51-64`).
    ///
    /// The registry, not the link, owns it because the registry is what
    /// constructs links: [`PvaLink::open`] takes a client and never builds
    /// one, so "a link owns a client" is not a representable state. All
    /// links therefore share one `ConnectionPool` (keyed on `SocketAddr`)
    /// and one search engine — two links to the same upstream IOC cost one
    /// TCP connection, not two, whatever their `pvRequest` (`Q`, pipeline)
    /// or direction.
    client: PvaClient,
    map: RwLock<Channels>,
    /// pvxs `pvaLinkChannel::links` of each channel, in attach order.
    /// [`Self::attach_link`] adds, [`Self::detach_link`] removes.
    channel_links: RwLock<HashMap<RegistryKey, Vec<ChannelLink>>>,
}

/// pvxs `linkGlobal->channels` and `linkGlobal->running`, under one lock: a
/// channel opened while its IOC builds is held, and
/// [`PvaLinkRegistry::ioc_built`] starts each held one
/// (`pvxs/ioc/pvalink_lset.cpp:131`, `pvalink.cpp:66-77`).
#[derive(Default)]
struct Channels {
    gate: Gate,
    by_key: HashMap<RegistryKey, Arc<PvaLink>>,
}

impl Channels {
    /// Whether the channel is held for [`PvaLinkRegistry::ioc_built`].
    fn insert(&mut self, key: RegistryKey, link: &Arc<PvaLink>) -> bool {
        self.by_key.insert(key, link.clone());
        match &mut self.gate {
            Gate::Building(held) => {
                held.push(Arc::downgrade(link));
                true
            }
            Gate::NoIoc | Gate::Built => false,
        }
    }
}

/// When a channel's monitor starts.
#[derive(Default)]
enum Gate {
    /// The registry serves no IOC: at the channel's open.
    #[default]
    NoIoc,
    /// Its IOC is building: at [`PvaLinkRegistry::ioc_built`]. The channels
    /// held for it, in the order their links opened.
    Building(Vec<Weak<PvaLink>>),
    /// Its IOC is built: at the channel's open.
    Built,
}

/// Build the `RegistryKey` for a config — the shared
/// `(channelName, pvRequest)` identity pvxs caches by.
fn key_of(config: &PvaLinkConfig) -> RegistryKey {
    (config.pv_name.clone(), config.pipeline, config.queue_size)
}

impl Default for PvaLinkRegistry {
    fn default() -> Self {
        Self::new()
    }
}

impl PvaLinkRegistry {
    /// A registry owning a freshly built IOC-wide client.
    pub fn new() -> Self {
        Self::with_client(PvaClient::builder().timeout(PVALINK_CLIENT_TIMEOUT).build())
    }

    /// A registry running every link on `client`.
    ///
    /// The injection seam for the IOC-wide client, matching pvxs building
    /// `linkGlobal->provider_remote` from the IOC server's client config
    /// (`pvxs/ioc/pvalink.cpp:60`) rather than from bare defaults. Tests
    /// use it to pin the whole registry at one `PvaServer` address.
    pub fn with_client(client: PvaClient) -> Self {
        Self {
            client,
            map: RwLock::default(),
            channel_links: RwLock::new(HashMap::new()),
        }
    }

    /// STAGE-5 PROBE: the IOC-wide client, so a target image with no shell
    /// can print `PvaClient::report()` on its console — the only way to
    /// observe "one upstream connection regardless of link count" from the
    /// guest side.
    pub fn client(&self) -> &PvaClient {
        &self.client
    }

    /// `record.field`'s link joins the channel `config` names, which may not
    /// be open yet: pvxs's `pvaLink` entering `pvaLinkChannel::links`.
    pub fn attach_link(
        &self,
        config: &Arc<PvaLinkConfig>,
        record: &RecordName,
        field: &str,
        link: LinkSerial,
    ) {
        self.channel_links
            .write()
            .entry(key_of(config))
            .or_default()
            .push(ChannelLink {
                link,
                record: record.clone(),
                field: field.into(),
                config: config.clone(),
            });
    }

    /// Undo [`Self::attach_link`]: pvxs `~pvaLink` erasing itself from
    /// `pvaLinkChannel::links` (`pvxs/ioc/pvalink_link.cpp:27-35`), so no
    /// put sends `link`'s write. The last link leaving closes the channel,
    /// as `~pvaLinkChannel` erases it from `linkGlobal->channels`
    /// (`pvxs/ioc/pvalink_channel.cpp:95-99`); `true` then. `reactor`
    /// runs the next put, if `link`'s leaving ends the channel's one.
    pub fn detach_link(&self, config: &PvaLinkConfig, link: LinkSerial, reactor: &Reactor) -> bool {
        let mut channels = self.channel_links.write();
        let key = key_of(config);
        let (stays, emptied) = match channels.get_mut(&key) {
            Some(links) => {
                if let Some(at) = links
                    .iter()
                    .position(|l| l.link == link && *l.config == *config)
                {
                    links.remove(at);
                }
                let stays = links.iter().any(|l| l.link == link);
                (stays, links.is_empty())
            }
            None => (false, false),
        };
        // Attached again under another config, the link stays on the
        // channel, and so do its writes.
        if !stays && let Some(channel) = self.map.read().by_key.get(&key) {
            channel.detach(link, reactor);
        }
        if !emptied {
            return false;
        }
        channels.remove(&key);
        self.map.write().by_key.remove(&key);
        true
    }

    /// Exact lookup for the full config's `RegistryKey`. Returns
    /// `None` when no link with that exact key has been opened.
    pub fn try_get(&self, config: &PvaLinkConfig) -> Option<Arc<PvaLink>> {
        self.try_get_channel(&config.pv_name, config.pipeline, config.queue_size)
    }

    /// Exact lookup by channel identity `(pv_name, pipeline,
    /// queue_size)`, pvxs's `channels_key_t = (channelName, pvRequest)`
    /// (`pvxs/ioc/pvalink.h:116-120`). Resolver hot paths use this
    /// instead of a bare-PV-name match so a `Q=1` record reads from its
    /// own monitor, never from a `Q=64` sibling that merely shares the
    /// upstream PV name.
    pub fn try_get_channel(
        &self,
        pv_name: &str,
        pipeline: bool,
        queue_size: usize,
    ) -> Option<Arc<PvaLink>> {
        self.lookup((pv_name, pipeline, queue_size))
    }

    fn lookup(&self, key: (&str, bool, usize)) -> Option<Arc<PvaLink>> {
        self.map.read().by_key.get(&key as &dyn KeyView).cloned()
    }

    /// Get an existing link or create a new one, its monitor started unless
    /// its IOC is building ([`Self::serve_ioc`]); private so every open goes
    /// through [`ChannelOpener::open`]'s `local` gate. Synchronous, as pvxs
    /// `pvaOpenLink` creates the channel under `linkGlobal->lock`
    /// (`pvxs/ioc/pvalink_lset.cpp:100-131`): two first callers create one.
    fn get_or_start(&self, config: PvaLinkConfig, reactor: &Reactor) -> Arc<PvaLink> {
        let key = key_of(&config);
        if let Some(existing) = self.map.read().by_key.get(&key).cloned() {
            return existing;
        }
        let mut channels = self.map.write();
        if let Some(existing) = channels.by_key.get(&key) {
            return existing.clone();
        }
        let link = Arc::new(PvaLink::held(config, self.client.clone()));
        if !channels.insert(key, &link) {
            link.start_monitor(None, reactor);
        }
        link
    }

    /// pvxs `linkGlobal_t::init` at `initHookAfterIocBuilt`
    /// (`pvxs/ioc/pvalink.cpp:66-77`): every channel opened before starts its
    /// monitor on `reactor`, and every one opened after starts at its open.
    ///
    /// One task opens the held ones in their order, so a record's links are
    /// searched in the order the record opened them.
    pub(crate) fn ioc_built(&self, reactor: &Reactor) {
        let was = std::mem::replace(&mut self.map.write().gate, Gate::Built);
        let Gate::Building(held) = was else {
            return;
        };
        let on = reactor.clone();
        reactor.spawn(async move {
            for link in held {
                if let Some(link) = link.upgrade() {
                    let hold = link.hold_channel().await;
                    link.start_monitor(hold, &on);
                }
            }
        });
    }

    /// The registry's links serve a database's IOC: until [`Self::ioc_built`]
    /// a channel opened holds its monitor. One that serves none starts each
    /// at its open.
    pub(crate) fn serve_ioc(&self) {
        let mut channels = self.map.write();
        if matches!(channels.gate, Gate::NoIoc) {
            channels.gate = Gate::Building(Vec::new());
        }
    }

    /// [`Self::attach_link`] and the channel the link joins, opened as
    /// [`Self::get_or_start`] opens one if it is not: pvxs `pvaOpenLink`
    /// (`pvxs/ioc/pvalink_lset.cpp:100-139`).
    /// Under the lock [`Self::detach_link`] closes the channel with, so the
    /// channel lives exactly while a link is attached to it.
    fn attach_started(
        &self,
        config: &Arc<PvaLinkConfig>,
        record: &RecordName,
        field: &str,
        link: LinkSerial,
        reactor: &Reactor,
    ) -> Arc<PvaLink> {
        let mut channels = self.channel_links.write();
        channels
            .entry(key_of(config))
            .or_default()
            .push(ChannelLink {
                link,
                record: record.clone(),
                field: field.into(),
                config: config.clone(),
            });
        self.get_or_start((**config).clone(), reactor)
    }

    pub fn close_all(&self) {
        self.map.write().by_key.clear();
        self.channel_links.write().clear();
    }

    /// Test-only: insert a pre-built [`PvaLink`] under its config's
    /// `RegistryKey`. Lets a test seed a cached link (e.g. an INP
    /// link with a pre-populated value) without standing up a PVA
    /// server, so the resolver getter paths can be exercised against
    /// a known cache state.
    #[cfg(test)]
    pub(crate) fn insert_for_test(&self, config: &PvaLinkConfig, link: Arc<PvaLink>) {
        self.map.write().insert(key_of(config), &link);
    }

    pub fn len(&self) -> usize {
        self.map.read().by_key.len()
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// The identities `(pv_name, pipeline, queue_size)` of every open
    /// channel, sorted for a stable order.
    ///
    /// Backs [`epics_base_rs::server::database::LinkSet::link_names`] (the `LinkSet` enumeration
    /// contract): each identity round-trips to an `is_connected(name)`
    /// query that lands on that channel's own monitor. (This enumeration is
    /// not consumed by the iocInit wait: that is CA-facility only and
    /// pvalink never blocks init — pvxs parity.)
    ///
    /// Two links to the same upstream PV with different `pipeline` /
    /// `queue_size` are DISTINCT channels (distinct subscriptions in pvxs,
    /// `pvxs/ioc/pvalink.h:116-120`), so each is reported separately.
    pub fn identities(&self) -> Vec<(String, bool, usize)> {
        let mut ids: Vec<(String, bool, usize)> = self.map.read().by_key.keys().cloned().collect();
        ids.sort();
        ids
    }

    /// Per-channel diagnostics snapshot for every open channel. Backs the
    /// `dbpvar` IOC shell command, the Rust counterpart of pvxs `dbpvxr`
    /// (`pvxs/ioc/pvalink.cpp:184-316`), which iterates
    /// `linkGlobal->channels` in its `std::map` order: by name, then by
    /// the formatted pvRequest, whose `pipeline` precedes its decimal
    /// `queueSize` (`pvxs/ioc/pvalink_link.cpp:49-66`).
    pub fn channel_diagnostics(&self) -> Vec<ChannelDiag> {
        let links = self.channel_links.read();
        let mut rows: Vec<(String, ChannelDiag)> = self
            .map
            .read()
            .by_key
            .iter()
            .map(|(key, link)| {
                let (pv, pipeline, qsize) = key;
                let mut links = links.get(key).cloned().unwrap_or_default();
                links.sort_by_key(|l| l.config.monorder);
                let diag = ChannelDiag {
                    pv_name: pv.clone(),
                    connected: link.is_connected(),
                    pipeline: *pipeline,
                    queue_size: *qsize,
                    num_disconnect: link.num_disconnect(),
                    num_type_change: link.num_type_change(),
                    put: link.put_in_flight(),
                    links,
                };
                (qsize.to_string(), diag)
            })
            .collect();
        rows.sort_by(|(qa, a), (qb, b)| {
            (&a.pv_name, a.pipeline, qa).cmp(&(&b.pv_name, b.pipeline, qb))
        });
        rows.into_iter().map(|(_, diag)| diag).collect()
    }
}

/// The opener of [`PvaLinkRegistry::ioc_built`] reaches `link`.
#[cfg(test)]
pub(super) async fn until_monitor_started(link: &PvaLink) {
    use epics_base_rs::runtime::{task, time};
    let deadline = time::deadline_from_now(fact_budget::FACT_BUDGET);
    while !link.monitor_started() {
        assert!(
            std::time::Instant::now() < deadline,
            "the monitor never started"
        );
        task::sleep(Duration::from_millis(10)).await;
    }
}

#[cfg(test)]
mod tests {
    use super::super::config::{LinkDirection, ProcMode};
    use super::*;
    use crate::client_native::search_engine::searched_names;

    #[tokio::test]
    async fn close_all_empties_registry() {
        let reg = PvaLinkRegistry::new();
        // Don't actually open links (would require a running PVA server);
        // just exercise the empty-state APIs.
        assert!(reg.is_empty());
        reg.close_all();
        assert_eq!(reg.len(), 0);
    }

    /// `identities` backs `link_names` (the lset enumeration contract):
    /// one identity per channel, so two links to one PV with different
    /// `queue_size` each surface, while links folded onto one channel —
    /// a `field`-only variant, or an output link with the same options —
    /// surface once.
    #[tokio::test]
    async fn identities_are_one_per_channel() {
        let reg = PvaLinkRegistry::new();
        let a1 = PvaLinkConfig {
            queue_size: 1,
            ..PvaLinkConfig::defaults_for("A:PV", LinkDirection::Inp)
        };
        let a8 = PvaLinkConfig {
            queue_size: 8,
            ..PvaLinkConfig::defaults_for("A:PV", LinkDirection::Inp)
        };
        let a1_field = PvaLinkConfig {
            field: "alarm.severity".to_string(),
            ..a1.clone()
        };
        let a1_out = PvaLinkConfig {
            direction: LinkDirection::Out,
            ..a1.clone()
        };
        let b = PvaLinkConfig::defaults_for("B:PV", LinkDirection::Out);
        for cfg in [&a1, &a8, &a1_field, &a1_out, &b] {
            reg.insert_for_test(cfg, Arc::new(PvaLink::for_test(cfg.clone(), None)));
        }
        let default_q = b.queue_size;
        assert_eq!(
            reg.identities(),
            vec![
                ("A:PV".to_string(), false, 1),
                ("A:PV".to_string(), false, 8),
                ("B:PV".to_string(), false, default_q),
            ]
        );
    }

    /// `channel_diagnostics` lists channels in pvxs's `channels` map
    /// order: by name, then by the formatted pvRequest, where `pipeline`
    /// comes first and `queueSize` compares as decimal text, so `Q=10`
    /// sorts before `Q=4`.
    #[tokio::test]
    async fn channel_diagnostics_follow_the_pvxs_channel_order() {
        let reg = PvaLinkRegistry::new();
        let at = |pv: &str, pipeline: bool, queue_size: usize| PvaLinkConfig {
            pipeline,
            queue_size,
            ..PvaLinkConfig::defaults_for(pv, LinkDirection::Inp)
        };
        for cfg in [
            at("B", false, 4),
            at("A", true, 2),
            at("A", false, 4),
            at("A", false, 10),
            at("A", false, 5),
        ] {
            reg.insert_for_test(&cfg, Arc::new(PvaLink::for_test(cfg.clone(), None)));
        }
        let order: Vec<(String, bool, usize)> = reg
            .channel_diagnostics()
            .into_iter()
            .map(|d| (d.pv_name, d.pipeline, d.queue_size))
            .collect();
        assert_eq!(
            order,
            [
                ("A", false, 10),
                ("A", false, 4),
                ("A", false, 5),
                ("A", true, 2),
                ("B", false, 4),
            ]
            .map(|(pv, pipe, q)| (pv.to_string(), pipe, q))
        );
    }

    /// A channel's links as pvxs `pvaLinkChannel::links` holds them: one per
    /// record field, whatever options fold onto the channel, in `LinkSort`
    /// order (`monorder`, then attach order; `pvxs/ioc/pvalink_channel.cpp:82-86`).
    #[tokio::test]
    async fn channel_diagnostics_lists_each_link() {
        let reg = PvaLinkRegistry::new();
        let inp = Arc::new(PvaLinkConfig::defaults_for("SRC:PV", LinkDirection::Inp));
        let inp_field = Arc::new(PvaLinkConfig {
            field: "alarm.severity".to_string(),
            ..(*inp).clone()
        });
        let early = Arc::new(PvaLinkConfig {
            monorder: -1,
            ..(*inp).clone()
        });
        reg.insert_for_test(&inp, Arc::new(PvaLink::for_test((*inp).clone(), None)));

        let rec = |name: &[u8]| RecordName::from(name);
        let leaving = LinkSerial::new();
        let new = LinkSerial::new;
        reg.attach_link(&inp, &rec(b"REC:B"), "INPA", new());
        reg.attach_link(&inp_field, &rec(b"REC:A"), "INP", new());
        reg.attach_link(&inp, &rec(b"REC:B"), "INPB", leaving);
        reg.attach_link(&inp, &rec(b"caf\xe9"), "INP", new());
        reg.attach_link(&early, &rec(b"REC:Z"), "INP", new());
        assert!(!reg.detach_link(&inp, leaving, &crate::test_reactor()));

        let links = |reg: &PvaLinkRegistry| -> Vec<(RecordName, String, String)> {
            reg.channel_diagnostics()
                .into_iter()
                .flat_map(|d| d.links)
                .map(|l| (l.record, l.field.to_string(), l.config.field.clone()))
                .collect()
        };
        assert_eq!(
            links(&reg),
            [
                (rec(b"REC:Z"), "INP", ""),
                (rec(b"REC:B"), "INPA", ""),
                (rec(b"REC:A"), "INP", "alarm.severity"),
                (rec(b"caf\xe9"), "INP", ""),
            ]
            .map(|(r, f, c)| (r, f.to_string(), c.to_string()))
        );

        reg.close_all();
        assert!(reg.channel_diagnostics().is_empty());
    }

    /// A link of a record field leaving a channel takes its write along,
    /// though another link of that field stays: `~pvaLink` erases only
    /// itself from `links` (`pvxs/ioc/pvalink_link.cpp:27-35`).
    #[epics_base_rs::epics_test]
    async fn a_link_moved_off_a_channel_leaves_its_siblings_write() {
        let reg = PvaLinkRegistry::new();
        let reactor = crate::test_reactor();
        let out = |pv: &str| {
            let cfg = Arc::new(PvaLinkConfig {
                defer: true,
                retry: true,
                ..PvaLinkConfig::defaults_for(pv, LinkDirection::Out)
            });
            reg.insert_for_test(&cfg, Arc::new(PvaLink::for_test((*cfg).clone(), None)));
            cfg
        };
        let (from, to) = (out("MOVE:FROM"), out("MOVE:TO"));
        let rec = RecordName::from(b"REC".as_slice());
        let [moved, sibling] = [LinkSerial::new(), LinkSerial::new()];
        let channel = reg.try_get(&from).unwrap();
        for link in [moved, sibling] {
            reg.attach_link(&from, &rec, "OUT", link);
            channel.write(link, "3").await.unwrap();
        }
        assert_eq!(channel.staged_count(), 2);
        reg.attach_link(&to, &rec, "OUT", moved);
        assert!(!reg.detach_link(&from, moved, &reactor));
        assert_eq!(channel.staged_count(), 1);
        assert!(reg.detach_link(&from, sibling, &reactor));
        assert_eq!(channel.staged_count(), 0);
    }

    /// pvxs `pvaOpenLink`'s `doOpen &= linkGlobal->running`
    /// (`pvxs/ioc/pvalink_lset.cpp:131`) and `linkGlobal_t::init`
    /// (`pvxs/ioc/pvalink.cpp:66-77`): a link attached before
    /// [`PvaLinkRegistry::ioc_built`] holds its channel's monitor,
    /// `ioc_built` starts every held one, and a link attached after starts
    /// its channel's at once.
    #[epics_base_rs::epics_test]
    async fn a_channel_monitor_starts_once_the_ioc_is_built() {
        let reg = PvaLinkRegistry::new();
        let reactor = crate::test_reactor();
        let rec = RecordName::from(b"REC".as_slice());
        let attach = |pv: &str| {
            let cfg = Arc::new(PvaLinkConfig::defaults_for(pv, LinkDirection::Inp));
            reg.attach_started(&cfg, &rec, "INP", LinkSerial::new(), &reactor)
        };
        reg.serve_ioc();
        let held = [attach("ZZ:BUILT:A"), attach("ZZ:BUILT:B")];
        assert!(held.iter().all(|l| !l.monitor_started()));
        reg.ioc_built(&reactor);
        assert!(attach("ZZ:BUILT:C").monitor_started());
        for link in &held {
            until_monitor_started(link).await;
        }
        reg.serve_ioc();
        assert!(attach("ZZ:BUILT:D").monitor_started());
    }

    /// The held channels are made in the order their links opened, which is
    /// then the order of every search for them; one whose last link left
    /// before is not made.
    #[epics_base_rs::epics_test]
    async fn an_iocs_channels_are_searched_in_the_order_their_links_opened() {
        const NAMES: [&str; 8] = [
            "IOC:H", "IOC:C", "IOC:F", "IOC:A", "IOC:G", "IOC:B", "IOC:E", "IOC:D",
        ];
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let client = PvaClient::builder()
            .auto_addr_list(false)
            .addr_list(vec![crate::config::Endpoint::from(
                sink.local_addr().unwrap(),
            )])
            .build();
        let reg = PvaLinkRegistry::with_client(client);
        let reactor = crate::test_reactor();
        let rec = RecordName::from(b"REC".as_slice());
        reg.serve_ioc();
        let attach = |pv: &str| {
            let cfg = Arc::new(PvaLinkConfig::defaults_for(pv, LinkDirection::Inp));
            let serial = LinkSerial::new();
            reg.attach_started(&cfg, &rec, "INP", serial, &reactor);
            (cfg, serial)
        };
        let (left, serial) = attach("IOC:LEFT");
        for name in NAMES {
            attach(name);
        }
        assert!(reg.detach_link(&left, serial, &reactor));
        reg.ioc_built(&reactor);
        assert_eq!(searched_names(&sink, NAMES.len()).await, NAMES);
    }

    /// A server of `names`, and a client that searches it and the sink.
    #[cfg(tokio_backend)]
    fn searched_server(
        names: &[String],
    ) -> (
        crate::server_native::PvaServer,
        std::net::UdpSocket,
        PvaClient,
    ) {
        use crate::pvdata::{FieldDesc, PvField, ScalarType, ScalarValue};
        use crate::server_native::{PvaServer, SharedPV, SharedSource};
        let pv = SharedPV::build_mailbox();
        pv.open(
            FieldDesc::Scalar(ScalarType::Double),
            PvField::Scalar(ScalarValue::Double(0.0)),
        )
        .unwrap();
        let source = SharedSource::new();
        for name in names {
            source.add(name.as_str(), pv.clone());
        }
        let server = PvaServer::isolated(Arc::new(source)).unwrap();
        let sink = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let server_udp = std::net::SocketAddr::from(([127, 0, 0, 1], server.report().udp_port));
        let client = PvaClient::builder()
            .auto_addr_list(false)
            .addr_list(vec![
                crate::config::Endpoint::from(server_udp),
                crate::config::Endpoint::from(sink.local_addr().unwrap()),
            ])
            .build();
        (server, sink, client)
    }

    #[cfg(tokio_backend)]
    async fn until_connected(links: &[Arc<PvaLink>]) {
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !links.iter().all(|l| l.is_connected()) {
            assert!(
                std::time::Instant::now() < deadline,
                "a link never connected"
            );
            epics_base_rs::runtime::task::sleep(Duration::from_millis(10)).await;
        }
    }

    /// The links of a server that goes away are searched again in the order
    /// they opened.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_lost_servers_links_are_searched_in_the_order_they_opened() {
        let names: Vec<String> = (0..64).map(|i| format!("LOST:{}", i * 37 % 64)).collect();
        let (server, sink, client) = searched_server(&names);
        let reg = PvaLinkRegistry::with_client(client);
        let reactor = crate::test_reactor();
        let rec = RecordName::from(b"REC".as_slice());
        reg.serve_ioc();
        let links: Vec<_> = names
            .iter()
            .map(|pv| {
                let cfg = Arc::new(PvaLinkConfig::defaults_for(pv, LinkDirection::Inp));
                reg.attach_started(&cfg, &rec, "INP", LinkSerial::new(), &reactor)
            })
            .collect();
        reg.ioc_built(&reactor);
        until_connected(&links).await;
        sink.set_nonblocking(true).unwrap();
        while sink.recv(&mut [0u8; 2048]).is_ok() {}

        server.stop();
        assert_eq!(searched_names(&sink, names.len()).await, names);
    }

    /// A link's channel is searched again by its circuit's end itself, not
    /// once its monitor wakes, which it does in no order among others.
    // Current-thread: no task runs between the end and the look.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn a_lost_link_is_searched_before_its_monitor_wakes() {
        for held in [false, true] {
            let name = "LOST:ONE".to_string();
            let (_server, _sink, client) = searched_server(std::slice::from_ref(&name));
            let reg = PvaLinkRegistry::with_client(client.clone());
            let reactor = crate::test_reactor();
            let rec = RecordName::from(b"REC".as_slice());
            if held {
                reg.serve_ioc();
            }
            let cfg = Arc::new(PvaLinkConfig::defaults_for(&name, LinkDirection::Inp));
            let link = reg.attach_started(&cfg, &rec, "INP", LinkSerial::new(), &reactor);
            reg.ioc_built(&reactor);
            until_connected(&[link]).await;
            let ch = client.channel(&name).await.unwrap();
            assert!(!ch.is_searched());
            ch.disconnect();
            assert!(ch.is_searched(), "held for its IOC: {held}");
        }
    }

    /// A registry that serves no IOC starts a channel's monitor at its open.
    #[epics_base_rs::epics_test]
    async fn a_channel_of_no_ioc_starts_at_its_open() {
        let reg = PvaLinkRegistry::new();
        let cfg = Arc::new(PvaLinkConfig::defaults_for(
            "ZZ:BUILT:FREE",
            LinkDirection::Inp,
        ));
        let rec = RecordName::from(b"REC".as_slice());
        let serial = LinkSerial::new();
        let link = reg.attach_started(&cfg, &rec, "INP", serial, &crate::test_reactor());
        assert!(link.monitor_started());
    }

    /// Two OUT links to the same remote PV that differ only in their
    /// behavior options (`field`, `proc`, `defer`, `retry`) must
    /// resolve to ONE shared [`PvaLink`] channel owner — the
    /// precondition for coalescing sibling field writes into a single
    /// upstream PUT. pvxs caches one `pvaLinkChannel` per
    /// `(channelName, pvRequest)` and keeps the per-link options on the
    /// child `pvaLink` objects, so two links to the same channel share
    /// the owner and each contributes its staged value with its own
    /// `field`/`proc` at PUT-build time
    /// (`pvxs/ioc/pvalink_lset.cpp:99-131`, `pvxs/ioc/pvalink_channel.cpp:127-184`).
    ///
    /// The per-link `field`/`proc`/`defer`/`retry` no longer live in
    /// the registry key (they travel with each write via
    /// `PvaLink::put_out_str` / `put_out_field`), so they cannot cause
    /// distinct cache entries. OUT-link `PvaLink::open` does no network
    /// I/O, so this exercises the real registry path without a PVA
    /// server.
    #[tokio::test]
    async fn mr_r14_out_links_share_one_channel_owner() {
        let reg = PvaLinkRegistry::new();

        let cfg_a = PvaLinkConfig {
            field: "fieldA".to_string(),
            proc: ProcMode::Default,
            defer: false,
            retry: false,
            ..PvaLinkConfig::defaults_for("MR_R14:PV", LinkDirection::Out)
        };
        let cfg_b = PvaLinkConfig {
            field: "fieldB".to_string(),
            proc: ProcMode::Pp,
            defer: true,
            retry: true,
            ..PvaLinkConfig::defaults_for("MR_R14:PV", LinkDirection::Out)
        };

        let link_a = reg.get_or_start(cfg_a, &crate::test_reactor());
        let link_b = reg.get_or_start(cfg_b, &crate::test_reactor());

        assert!(
            Arc::ptr_eq(&link_a, &link_b),
            "sibling OUT links to one PV must share a single channel owner \
             so their writes can coalesce into one upstream PUT"
        );
        assert_eq!(
            reg.len(),
            1,
            "differing OUT options must NOT spawn distinct cache entries"
        );
        // An input link with the same pvRequest is the same channel too
        // (`pvxs/ioc/pvalink_lset.cpp:99-131` keys no direction).
        let cfg_inp = PvaLinkConfig::defaults_for("MR_R14:PV", LinkDirection::Inp);
        let link_inp = reg.get_or_start(cfg_inp, &crate::test_reactor());
        assert!(Arc::ptr_eq(&link_a, &link_inp));
        assert_eq!(reg.len(), 1);
        // A differing `pipeline` / `queue_size` IS a distinct channel
        // (distinct upstream pvRequest, pvxs `channels_key_t`), so
        // those still key separately.
        let cfg_pipe = PvaLinkConfig {
            pipeline: true,
            ..PvaLinkConfig::defaults_for("MR_R14:PV", LinkDirection::Out)
        };
        let link_pipe = reg.get_or_start(cfg_pipe, &crate::test_reactor());
        assert!(
            !Arc::ptr_eq(&link_a, &link_pipe),
            "a different pvRequest (pipeline) is a different channel owner"
        );
        assert_eq!(reg.len(), 2, "two distinct channel owners cached");
    }

    /// Stage 0 gate: the registry owns ONE [`PvaClient`] for the whole IOC,
    /// so links that are deliberately *distinct* still cost the upstream IOC
    /// exactly **one** TCP connection.
    ///
    /// Two INP links to the same `pv_name` with different `queue_size` are
    /// different `pvRequest`s — pvxs `channels_key_t = (channelName,
    /// pvRequest)` (`pvxs/ioc/pvalink.h:116-120`) — hence distinct
    /// `RegistryKey`s and distinct `PvaLink`s, each with its own monitor
    /// subscription. What they must NOT have is distinct transports: both
    /// resolve through the one client's `ConnectionPool`, which is keyed on
    /// `SocketAddr`, so the server sees a single peer.
    ///
    /// Pre-fix, `PvaLink::open` built a `PvaClient` per link
    /// (`link.rs:297`), giving each link its own pool — the server saw
    /// TWO peers. On the RTEMS target that doubling is the resource
    /// ceiling, not a cosmetic cost (design §2.4, §4.3).
    ///
    /// The client is pinned at the test server's address, so this
    /// exercises the connection pool without any UDP search.
    // Drives two live pvalink monitor subscriptions to a real upstream server;
    // the link's monitor task now spawns onto the reactor-less callback pool
    // under `exec_backend`, where the client's `tokio::net` transport cannot
    // run. Reactor-dependent — gated out on the exec backend (stage 3).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn stage0_distinct_link_variants_share_one_upstream_connection() {
        use crate::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        let desc = FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
        };
        let initial = PvField::Structure(PvStructure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), PvField::Scalar(ScalarValue::Double(1.0)))],
        });
        let pv = SharedPV::build_mailbox();
        pv.open(desc, initial).unwrap();
        let source = SharedSource::new();
        source.add("STAGE0:SHARED:PV", pv.clone());
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let addr = server.tcp_addr();

        // The single IOC-wide client — pvxs `linkGlobal->provider_remote`.
        let reg = PvaLinkRegistry::with_client(
            PvaClient::builder()
                .server_addr(addr)
                .timeout(Duration::from_secs(3))
                .build(),
        );

        let cfg_q1 = PvaLinkConfig {
            monitor: true,
            queue_size: 1,
            ..PvaLinkConfig::defaults_for("STAGE0:SHARED:PV", LinkDirection::Inp)
        };
        let cfg_q8 = PvaLinkConfig {
            monitor: true,
            queue_size: 8,
            ..PvaLinkConfig::defaults_for("STAGE0:SHARED:PV", LinkDirection::Inp)
        };

        let link_q1 = reg.get_or_start(cfg_q1, &crate::test_reactor());
        let link_q8 = reg.get_or_start(cfg_q8, &crate::test_reactor());

        assert!(
            !Arc::ptr_eq(&link_q1, &link_q8),
            "a different queueSize is a different pvRequest — the two links \
             must stay distinct registry entries, or this gate would be \
             asserting nothing"
        );
        assert_eq!(reg.len(), 2, "two distinct channel owners cached");

        // The peer count only means something once both monitors have
        // actually reached the server; each proves liveness by delivering
        // its first event.
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(10));
        while std::time::Instant::now() < deadline
            && !(link_q1.is_connected() && link_q8.is_connected())
        {
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        assert!(
            link_q1.is_connected() && link_q8.is_connected(),
            "both monitor subscriptions must connect before the connection \
             count is meaningful (Q=1 connected: {}, Q=8 connected: {})",
            link_q1.is_connected(),
            link_q8.is_connected()
        );

        assert_eq!(
            server.report().peer_count,
            1,
            "two distinct pvalink channels sharing the IOC-wide client must \
             cost the upstream IOC exactly ONE TCP connection"
        );
    }
}
