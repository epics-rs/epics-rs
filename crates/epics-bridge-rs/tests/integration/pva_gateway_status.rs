//! p4p's gateway status PVs (`servers[].statusprefix`), served by a
//! multi-tenant gateway in front of one upstream server.

#![cfg(all(feature = "pva-gateway", tokio_backend))]

use std::net::{Ipv4Addr, SocketAddr};
use std::num::NonZeroU64;
use std::sync::Arc;
#[cfg(target_os = "linux")]
use std::time::Duration;

use epics_base_rs::runtime::task::{Instant, Period, deadline_from_now};
use epics_bridge_rs::pva_gateway::{
    GatewayPolicy, MultiTenantPvaGateway, MultiTenantPvaGatewayBuilder, PolicyFiles,
};
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::codec::PvaCodec;
use epics_pva_rs::nt::NTURI;
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};
use fact_budget::FACT_BUDGET;

fn reactor() -> epics_base_rs::runtime::task::Reactor {
    epics_base_rs::runtime::task::Reactor::current().expect("inside a test runtime")
}

fn nt_double(v: f64) -> (FieldDesc, PvField) {
    let desc = FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    };
    let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
    s.fields
        .push(("value".into(), PvField::Scalar(ScalarValue::Double(v))));
    (desc, PvField::Structure(s))
}

/// An upstream serving `ST:A` = 2.5.
fn upstream() -> PvaServer {
    let pv = SharedPV::new();
    let (desc, value) = nt_double(2.5);
    pv.open(desc, value).unwrap();
    let source = SharedSource::new();
    source.add("ST:A", pv);
    PvaServer::start(Arc::new(source), PvaServerConfig::isolated()).expect("upstream")
}

/// `(acf, pvlist)` written to a fresh directory, as a server's policy.
async fn policy(acf: &str, pvlist: &str) -> (GatewayPolicy, tempfile::TempDir) {
    let dir = tempfile::tempdir().unwrap();
    let access = dir.path().join("gw.acf");
    let list = dir.path().join("gw.pvlist");
    std::fs::write(&access, acf).unwrap();
    std::fs::write(&list, pvlist).unwrap();
    let policy = GatewayPolicy::load(PolicyFiles {
        access: Some(access),
        pvlist: Some(list),
    })
    .await
    .expect("policy loads");
    (policy, dir)
}

/// A gateway whose downstreams `(label, statusprefix)` all proxy `us`.
fn gateway(
    us: &PvaServer,
    downstreams: &[(&str, &str)],
    policy: GatewayPolicy,
) -> MultiTenantPvaGateway {
    builder(us, downstreams, policy)
        .start(&reactor())
        .expect("gateway starts")
}

/// The status period of a test that reads rates, which only a period's end
/// posts.
const TICK: Period = Period::from_millis(NonZeroU64::new(100).unwrap());

/// [`gateway`], with its rates posted every [`TICK`].
fn ticking_gateway(
    us: &PvaServer,
    downstreams: &[(&str, &str)],
    policy: GatewayPolicy,
) -> MultiTenantPvaGateway {
    builder(us, downstreams, policy)
        .status_period(TICK)
        .start(&reactor())
        .expect("gateway starts")
}

fn builder(
    us: &PvaServer,
    downstreams: &[(&str, &str)],
    policy: GatewayPolicy,
) -> MultiTenantPvaGatewayBuilder {
    let client = PvaClient::builder()
        .server_addr(us.tcp_addr())
        .timeout(FACT_BUDGET)
        .build();
    let mut b = MultiTenantPvaGatewayBuilder::new().add_upstream("up", Arc::new(client));
    for (label, prefix) in downstreams {
        b = b
            .add_downstream(*label, PvaServerConfig::isolated(), &["up"], None)
            .downstream_policy(policy.clone(), None)
            .downstream_status_prefix(*prefix);
    }
    b
}

fn client(gw: &MultiTenantPvaGateway, label: &str, user: &str) -> PvaClient {
    let addr = gw.downstream(label).expect("downstream").tcp_addr();
    PvaClient::builder()
        .server_addr(addr)
        .user(user)
        .timeout(FACT_BUDGET)
        .build()
}

/// Run an update now, as a site's `pvput <prefix>poke 1` does.
async fn poke(c: &PvaClient, prefix: &str) {
    c.pvput(&format!("{prefix}poke"), "1").await.expect("poke");
}

async fn get(c: &PvaClient, name: &str) -> PvStructure {
    match c.pvget(name).await.expect(name) {
        PvField::Structure(s) => s,
        other => panic!("{name}: {other:?}"),
    }
}

fn path<'a>(s: &'a PvStructure, path: &str) -> &'a PvField {
    let mut cur = s;
    let mut parts = path.split('.').peekable();
    while let Some(p) = parts.next() {
        let f = cur
            .get_field(p)
            .unwrap_or_else(|| panic!("no {path} in {s:?}"));
        if parts.peek().is_none() {
            return f;
        }
        cur = match f {
            PvField::Structure(s) => s,
            other => panic!("{path}: {other:?}"),
        };
    }
    unreachable!("empty path")
}

fn strings(f: &PvField) -> Vec<String> {
    scalars(f)
        .into_iter()
        .map(|v| match v {
            ScalarValue::String(s) => s.to_string(),
            other => panic!("{other:?}"),
        })
        .collect()
}

fn scalars(f: &PvField) -> Vec<ScalarValue> {
    match f {
        PvField::ScalarArray(items) => items.clone(),
        PvField::ScalarArrayTyped(t) => t.to_scalar_values(),
        other => panic!("{other:?}"),
    }
}

fn doubles(f: &PvField) -> Vec<f64> {
    scalars(f)
        .into_iter()
        .map(|v| match v {
            ScalarValue::Double(d) => d,
            other => panic!("{other:?}"),
        })
        .collect()
}

fn scalar(f: &PvField) -> &ScalarValue {
    match f {
        PvField::Scalar(v) => v,
        other => panic!("{other:?}"),
    }
}

/// One table as `(name, rate)` rows, after checking its labels.
fn table(s: &PvStructure, labels: &[&str]) -> Vec<(String, f64)> {
    assert_eq!(strings(path(s, "labels")), labels);
    let names = strings(path(s, "value.name"));
    let rates = doubles(path(s, "value.rate"));
    names.into_iter().zip(rates).collect()
}

/// `name` once a period's rates in it satisfy `want`. `via` GETs `traffic`
/// before every read, so every period it waits through carries some.
async fn rates_until(
    (via, traffic): (&PvaClient, &str),
    reader: &PvaClient,
    name: &str,
    labels: &[&str],
    want: impl Fn(&[(String, f64)]) -> bool,
) -> PvStructure {
    let deadline = deadline_from_now(FACT_BUDGET);
    loop {
        via.pvget(traffic).await.expect(traffic);
        let s = get(reader, name).await;
        if want(&table(&s, labels)) {
            return s;
        }
        assert!(Instant::now() < deadline, "{name}: {s:?}");
    }
}

fn rated(pv: &str) -> impl Fn(&[(String, f64)]) -> bool {
    move |rows| rows.iter().any(|(n, r)| n == pv && *r > 0.0)
}

const OPEN_ACF: &str = "ASG(DEFAULT) {\n RULE(1, READ)\n RULE(1, WRITE)\n}\n";

/// Downstream traffic groups by the upstream name the pvlist forwards to,
/// upstream traffic by the channel the gateway opened, and each host table
/// by the connection's peer.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn bandwidth_tables_group_the_interval_by_upstream_pv_and_host() {
    let us = upstream();
    let (policy, _dir) = policy(OPEN_ACF, "ST:.* ALLOW\nAL:(.*) ALIAS ST:\\1\n").await;
    let gw = ticking_gateway(&us, &[("down", "GW:")], policy);
    let alice = client(&gw, "down", "alice");
    let traffic = (&alice, "AL:A");

    let rows = table(
        &rates_until(
            traffic,
            &alice,
            "GW:ds:bypv:tx",
            &["PV", "TX (B/s)"],
            rated("ST:A"),
        )
        .await,
        &["PV", "TX (B/s)"],
    );
    assert!(!rows.iter().any(|(n, _)| n == "AL:A"), "{rows:?}");
    rates_until(
        traffic,
        &alice,
        "GW:ds:bypv:rx",
        &["PV", "RX (B/s)"],
        rated("ST:A"),
    )
    .await;
    rates_until(
        traffic,
        &alice,
        "GW:us:bypv:rx",
        &["PV", "RX (B/s)"],
        rated("ST:A"),
    )
    .await;
    rates_until(
        traffic,
        &alice,
        "GW:us:bypv:tx",
        &["PV", "TX (B/s)"],
        rated("ST:A"),
    )
    .await;

    let upstream_peer = us.tcp_addr().to_string();
    let rows = table(
        &rates_until(
            traffic,
            &alice,
            "GW:us:byhost:rx",
            &["Server", "RX (B/s)"],
            rated(&upstream_peer),
        )
        .await,
        &["Server", "RX (B/s)"],
    );
    assert_eq!(rows.len(), 1, "{rows:?}");
    table(
        &get(&alice, "GW:us:byhost:tx").await,
        &["Server", "TX (B/s)"],
    );

    let ds_host = rates_until(
        traffic,
        &alice,
        "GW:ds:byhost:tx",
        &["Account", "Client", "TX (B/s)"],
        |rows| !rows.is_empty(),
    )
    .await;
    let rows = table(&ds_host, &["Account", "Client", "TX (B/s)"]);
    assert_eq!(rows.len(), 1, "one client connection: {rows:?}");
    assert!(rows[0].0.starts_with("127.0.0.1:"), "{rows:?}");
    assert_eq!(strings(path(&ds_host, "value.account")), ["alice"]);
    table(
        &get(&alice, "GW:ds:byhost:rx").await,
        &["Account", "Client", "RX (B/s)"],
    );
}

/// Every `statusprefix` serves the one gateway status: traffic through one
/// downstream is reported under the other's prefix too.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn every_statusprefix_reports_the_whole_gateway() {
    let us = upstream();
    let (policy, _dir) = policy(OPEN_ACF, ".* ALLOW\n").await;
    let gw = ticking_gateway(&us, &[("a", "GA:"), ("b", "GB:")], policy);
    let a = client(&gw, "a", "alice");
    let b = client(&gw, "b", "bob");
    rates_until(
        (&a, "ST:A"),
        &b,
        "GB:ds:bypv:tx",
        &["PV", "TX (B/s)"],
        rated("ST:A"),
    )
    .await;
    let cache = get(&a, "GA:cache").await;
    assert_eq!(strings(path(&cache, "value")), ["ST:A"]);
}

/// `clients` names the upstream servers the gateway talks to, `cache` the
/// channels it holds, `stats` their count, `StatsTime` the update's cost;
/// `poke` completes once they hold the update it asked for.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn clients_cache_and_stats_name_what_the_gateway_holds() {
    let us = upstream();
    let (policy, _dir) = policy(OPEN_ACF, ".* ALLOW\n").await;
    let gw = gateway(&us, &[("down", "GW:")], policy);
    let alice = client(&gw, "down", "alice");
    alice.pvget("ST:A").await.expect("GET");
    poke(&alice, "GW:").await;

    let clients = get(&alice, "GW:clients").await;
    assert_eq!(clients.struct_id, "epics:nt/NTScalarArray:1.0");
    assert_eq!(
        strings(path(&clients, "value")),
        [us.tcp_addr().to_string()]
    );
    let cache = get(&alice, "GW:cache").await;
    assert_eq!(strings(path(&cache, "value")), ["ST:A"]);

    let stats = get(&alice, "GW:stats").await;
    assert_eq!(stats.struct_id, "epics:p2p/Stats:1.0");
    assert_eq!(
        scalar(path(&stats, "ccacheSize.value")),
        &ScalarValue::ULong(1)
    );
    for zero in ["gcacheSize", "banHostSize", "banPVSize", "banHostPVSize"] {
        assert_eq!(
            scalar(path(&stats, &format!("{zero}.value"))),
            &ScalarValue::ULong(0)
        );
    }

    let took = get(&alice, "GW:StatsTime").await;
    assert!(matches!(scalar(path(&took, "value")), ScalarValue::Double(t) if *t >= 0.0));
    let poke_pv = get(&alice, "GW:poke").await;
    assert_eq!(scalar(path(&poke_pv, "value")), &ScalarValue::Int(0));
}

/// `refs` posts only the types whose count changed since the last update.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn refs_posts_the_counts_that_changed() {
    let us = upstream();
    let (policy, _dir) = policy(OPEN_ACF, ".* ALLOW\n").await;
    let gw = gateway(&us, &[("down", "GW:")], policy);
    let alice = client(&gw, "down", "alice");
    let refs = get(&alice, "GW:refs").await;
    assert_eq!(strings(path(&refs, "labels")), ["Type", "Count", "Delta"]);
    poke(&alice, "GW:").await;
    poke(&alice, "GW:").await;
    let quiet = get(&alice, "GW:refs").await;
    assert_eq!(strings(path(&quiet, "value.type")), Vec::<String>::new());

    alice.pvget("ST:A").await.expect("GET opens two channels");
    poke(&alice, "GW:").await;
    let refs = get(&alice, "GW:refs").await;
    let types = strings(path(&refs, "value.type"));
    let deltas: Vec<i32> = scalars(path(&refs, "value.delta"))
        .into_iter()
        .map(|v| match v {
            ScalarValue::Int(i) => i,
            other => panic!("{other:?}"),
        })
        .collect();
    let delta = |t: &str| {
        deltas[types
            .iter()
            .position(|x| x == t)
            .unwrap_or_else(|| panic!("{t} in {types:?}"))]
    };
    assert_eq!(delta("ServerChan"), 1, "{types:?} {deltas:?}");
    assert_eq!(delta("Channel"), 1, "{types:?} {deltas:?}");
}

fn as_test_args(args: &[(&str, &str)]) -> (FieldDesc, PvField) {
    let mut uri = NTURI::new();
    for (name, _) in args {
        uri = uri.arg_scalar(*name, ScalarType::String);
    }
    let desc = uri.build();
    let mut value = uri.create();
    if let PvField::Structure(root) = &mut value
        && let Some(PvField::Structure(query)) = root.get_field_mut("query")
    {
        for (name, v) in args {
            query.set(name, PvField::Scalar(ScalarValue::String((*v).into())));
        }
    }
    (desc, value)
}

async fn as_test(c: &PvaClient, args: &[(&str, &str)]) -> Result<PvStructure, String> {
    let (desc, value) = as_test_args(args);
    match c.pvrpc("GW:asTest", &desc, &value).await {
        Ok(reply) => match reply.into_value() {
            Some((_, PvField::Structure(s))) => Ok(s),
            other => panic!("{other:?}"),
        },
        Err(e) => Err(e.to_string()),
    }
}

/// `asTest` answers with the pvlist's group and level and the ACF's rights,
/// for the caller by default or for the user and host it names; a name the
/// pvlist refuses is `Denied`.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn as_test_reports_the_pvlist_and_acf_rights() {
    let us = upstream();
    let acf = "UAG(ops) {alice}\nASG(DEFAULT) {\n RULE(1, READ)\n RULE(1, WRITE, TRAPWRITE) { UAG(ops) }\n}\n";
    let (policy, _dir) = policy(acf, ".* ALLOW DEFAULT 1\nNO:.* DENY\n").await;
    let gw = gateway(&us, &[("down", "GW:")], policy);
    let alice = client(&gw, "down", "alice");

    let mine = as_test(&alice, &[("pv", "ST:A")]).await.expect("asTest");
    assert_eq!(mine.struct_id, "epics:p2p/Permission:1.0");
    assert_eq!(
        scalar(path(&mine, "account")),
        &ScalarValue::String("alice".into())
    );
    assert_eq!(
        scalar(path(&mine, "peer")),
        &ScalarValue::String("127.0.0.1".into())
    );
    assert_eq!(
        scalar(path(&mine, "asg")),
        &ScalarValue::String("DEFAULT".into())
    );
    assert_eq!(scalar(path(&mine, "asl")), &ScalarValue::Int(1));
    for (right, granted) in [
        ("put", true),
        ("rpc", true),
        ("uncached", false),
        ("audit", true),
    ] {
        assert_eq!(
            scalar(path(&mine, &format!("permission.{right}"))),
            &ScalarValue::Boolean(granted),
            "{right}"
        );
    }

    let bob = as_test(
        &alice,
        &[("pv", "ST:A"), ("user", "bob"), ("peer", "10.0.0.7")],
    )
    .await
    .expect("asTest for bob");
    assert_eq!(
        scalar(path(&bob, "account")),
        &ScalarValue::String("bob".into())
    );
    assert_eq!(
        scalar(path(&bob, "peer")),
        &ScalarValue::String("10.0.0.7".into())
    );
    assert_eq!(
        scalar(path(&bob, "permission.put")),
        &ScalarValue::Boolean(false)
    );

    let denied = as_test(&alice, &[("pv", "NO:X")]).await.unwrap_err();
    assert!(denied.contains("Denied"), "{denied}");

    let shown = get(&alice, "GW:asTest").await;
    assert_eq!(
        scalar(path(&shown, "value")),
        &ScalarValue::String("Only RPC supported.".into())
    );
}

/// `asTest` judges a test of the caller with the caller's method, and one
/// of a named user with the `method=` it names, none when it names none.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn as_test_judges_a_named_user_by_the_method_it_names() {
    let us = upstream();
    let acf = "ASG(DEFAULT) {\n RULE(1, READ)\n RULE(1, WRITE) { METHOD(\"ca\") }\n}\n";
    let (policy, _dir) = policy(acf, ".* ALLOW\n").await;
    let gw = gateway(&us, &[("down", "GW:")], policy);
    let alice = client(&gw, "down", "alice");
    for (args, put) in [
        (&[("pv", "ST:A")][..], true),
        (&[("pv", "ST:A"), ("user", "alice")], false),
        (&[("pv", "ST:A"), ("user", "alice"), ("method", "ca")], true),
    ] {
        let r = as_test(&alice, args).await.expect("asTest");
        assert_eq!(
            scalar(path(&r, "permission.put")),
            &ScalarValue::Boolean(put),
            "{args:?}"
        );
    }
}

/// The `roles=` array of an `asTest` is judged as the named user's roles.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn as_test_judges_a_named_user_by_the_roles_it_names() {
    let us = upstream();
    let acf = "UAG(ops) {\"role/operators\"}\nASG(DEFAULT) {\n RULE(1, READ)\n RULE(1, WRITE) { UAG(ops) }\n}\n";
    let (policy, _dir) = policy(acf, ".* ALLOW\n").await;
    let gw = gateway(&us, &[("down", "GW:")], policy);
    let alice = client(&gw, "down", "alice");
    for (roles, put) in [
        (&[][..], false),
        (&["guests"], false),
        (&["guests", "operators"], true),
    ] {
        let uri = NTURI::new()
            .arg_scalar("pv", ScalarType::String)
            .arg_scalar("user", ScalarType::String)
            .arg("roles", FieldDesc::ScalarArray(ScalarType::String));
        let string = |s: &str| ScalarValue::String(s.into());
        let mut value = uri.create();
        if let PvField::Structure(root) = &mut value
            && let Some(PvField::Structure(query)) = root.get_field_mut("query")
        {
            query.set("pv", PvField::Scalar(string("ST:A")));
            query.set("user", PvField::Scalar(string("bob")));
            query.set(
                "roles",
                PvField::ScalarArray(roles.iter().map(|r| string(r)).collect()),
            );
        }
        let reply = alice.pvrpc("GW:asTest", &uri.build(), &value).await;
        let Ok(Some((_, PvField::Structure(r)))) = reply.map(|r| r.into_value()) else {
            panic!("{roles:?}: no permission");
        };
        assert_eq!(strings(path(&r, "roles")), roles, "{roles:?}");
        assert_eq!(
            scalar(path(&r, "permission.put")),
            &ScalarValue::Boolean(put),
            "{roles:?}"
        );
    }
}

/// An IPv4 peer of a dual-stack listener, the default bind, reaches the
/// gateway IPv4-mapped. `DENY FROM` its dotted address refuses it GET and
/// PUT, `asTest` answers what those are answered, for the caller and for a
/// mapped `peer=`, and a name the rule does not cover is served.
#[cfg(target_os = "linux")]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_ipv4_mapped_peer_is_judged_by_its_ipv4_host() {
    let source = SharedSource::new();
    for name in ["ST:A", "ST:HOSTED"] {
        let pv = SharedPV::build_mailbox();
        let (desc, value) = nt_double(2.5);
        pv.open(desc, value).unwrap();
        source.add(name, pv);
    }
    let us = PvaServer::start(Arc::new(source), PvaServerConfig::isolated()).expect("upstream");
    let acf =
        "HAG(here) {127.0.0.1}\nASG(DEFAULT) {\n RULE(1, READ)\n RULE(1, WRITE) { HAG(here) }\n}\n";
    let (policy, _dir) = policy(acf, ".* ALLOW\nST:HOSTED DENY FROM 127.0.0.1\n").await;
    let up = PvaClient::builder()
        .server_addr(us.tcp_addr())
        .timeout(FACT_BUDGET)
        .build();
    let mapped = PvaServerConfig {
        bind_ip: Ipv4Addr::LOCALHOST.to_ipv6_mapped().into(),
        ..PvaServerConfig::isolated()
    };
    let gw = MultiTenantPvaGatewayBuilder::new()
        .add_upstream("up", Arc::new(up))
        .add_downstream("down", mapped, &["up"], None)
        .downstream_policy(policy, None)
        .downstream_status_prefix("GW:")
        .start(&reactor())
        .expect("gateway starts");
    let port = gw.downstream("down").expect("downstream").tcp_addr().port();
    let alice = |timeout| {
        PvaClient::builder()
            .server_addr(SocketAddr::from((Ipv4Addr::LOCALHOST, port)))
            .user("alice")
            .timeout(timeout)
            .build()
    };
    // A refused channel is retried until the operation's own timeout.
    let refused = alice(Duration::from_secs(1));
    let alice = alice(FACT_BUDGET);

    alice.pvput("ST:A", "3").await.expect("an uncovered name");
    let (got, put) = tokio::join!(refused.pvget("ST:HOSTED"), refused.pvput("ST:HOSTED", "3"));
    got.expect_err("GET refused");
    put.expect_err("PUT refused");

    for peer in [&[][..], &[("peer", "::ffff:127.0.0.1")]] {
        let mine = as_test(&alice, &[&[("pv", "ST:A")], peer].concat())
            .await
            .expect("asTest");
        assert_eq!(
            scalar(path(&mine, "peer")),
            &ScalarValue::String("127.0.0.1".into())
        );
        assert_eq!(
            scalar(path(&mine, "permission.put")),
            &ScalarValue::Boolean(true)
        );
        let denied = as_test(&alice, &[&[("pv", "ST:HOSTED")], peer].concat())
            .await
            .unwrap_err();
        assert!(denied.contains("Denied"), "{denied}");
    }
}

/// A server proxying no upstream still serves its control PVs, and their
/// `reload` installs the re-read ACF on that server's policy.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_status_only_server_serves_its_control_pvs() {
    let us = upstream();
    let (policy, dir) = policy("ASG(DEFAULT) {\n RULE(1, READ)\n}\n", ".* ALLOW\n").await;
    let control_acf = dir.path().join("control.acf");
    std::fs::write(&control_acf, "ASG(DEFAULT) {\n RULE(1, WRITE)\n}\n").unwrap();
    let gw = builder(&us, &[], policy.clone())
        .add_downstream(
            "status",
            PvaServerConfig::isolated(),
            &[],
            Some("CTL".into()),
        )
        .downstream_policy(policy, None)
        .downstream_control_acf(Some(control_acf.display().to_string()), None)
        .downstream_status_prefix("GW:")
        .start(&reactor())
        .expect("gateway starts");
    let c = client(&gw, "status", "alice");

    let count = get(&c, "CTL:upstreamCount").await;
    assert_eq!(scalar(path(&count, "value")), &ScalarValue::Long(0));
    assert!(c.pvput("GW:poke", "1").await.is_err(), "no WRITE yet");
    std::fs::write(
        dir.path().join("gw.acf"),
        "ASG(DEFAULT) {\n RULE(1, WRITE)\n}\n",
    )
    .unwrap();
    let (desc, value) = as_test_args(&[]);
    c.pvrpc("CTL:reload", &desc, &value).await.expect("reload");
    poke(&c, "GW:").await;
}

/// What a test of a gateway whose client reaches the gateway sees, in order.
#[derive(Debug)]
enum Seen {
    /// The nth SEARCH datagram from the gateway's client naming the watched
    /// PV.
    Searched(usize),
    /// A downstream GET through `theserver` returned a value.
    Served,
}

/// p4p's `example.conf` on one host: `theserver` (control prefix `thectl`)
/// proxies `theclient`, whose SEARCH reaches the status-only `stserver`
/// (status prefix `stsc:`, control prefix `stctl`) of the same gateway
/// through a relay telling the receiver of each datagram naming `watched`.
async fn self_reaching_gateway(
    watched: &'static str,
) -> (
    MultiTenantPvaGateway,
    epics_base_rs::runtime::sync::mpsc::UnboundedSender<Seen>,
    epics_base_rs::runtime::sync::mpsc::UnboundedReceiver<Seen>,
) {
    let relay = tokio::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0))
        .await
        .expect("relay binds");
    let theclient = PvaClient::builder()
        .addr_list(vec![relay.local_addr().expect("relay address").into()])
        .auto_addr_list(false)
        .timeout(FACT_BUDGET)
        .build();
    let gw = MultiTenantPvaGatewayBuilder::new()
        .add_upstream("theclient", Arc::new(theclient))
        .connect_timeout(FACT_BUDGET)
        .add_downstream(
            "theserver",
            PvaServerConfig::isolated(),
            &["theclient"],
            Some("thectl".into()),
        )
        .add_downstream(
            "stserver",
            PvaServerConfig::isolated(),
            &[],
            Some("stctl".into()),
        )
        .downstream_status_prefix("stsc:")
        .start(&reactor())
        .expect("gateway starts");
    let stserver = gw.downstream("stserver").expect("stserver");
    let stserver = SocketAddr::from((Ipv4Addr::LOCALHOST, stserver.config().udp_port));
    let (tx, rx) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let seen = tx.clone();
    tokio::spawn(async move {
        let mut buf = vec![0u8; 65536];
        let mut count = 0;
        while let Ok((n, _)) = relay.recv_from(&mut buf).await {
            let datagram = &buf[..n];
            let _ = relay.send_to(datagram, stserver).await;
            if datagram
                .windows(watched.len())
                .any(|w| w == watched.as_bytes())
            {
                count += 1;
                let _ = seen.send(Seen::Searched(count));
            }
        }
    });
    (gw, tx, rx)
}

/// The gateway's clients drop the search replies of its own servers, as
/// p4p's `ignoreByGUID` has them (`gw.py:703-708`): `theserver` serves none
/// of `stserver`'s PVs through itself, and `theclient` searches on past
/// `stserver`'s answers.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_gateway_whose_client_reaches_its_own_server_serves_none_of_it() {
    const OWN: &str = "stctl:upstreamCount";
    let (gw, served, mut seen) = self_reaching_gateway(OWN).await;
    let down = client(&gw, "theserver", "alice");
    tokio::spawn(async move {
        if down.pvget(OWN).await.is_ok() {
            let _ = served.send(Seen::Served);
        }
    });
    fact_budget::barrier::until_async(
        "theclient searched for the gateway's own PV a third time",
        |e: &Seen| matches!(e, Seen::Served),
        |e: &Seen| matches!(e, Seen::Searched(3)),
        async |remaining| {
            tokio::time::timeout(remaining, seen.recv())
                .await
                .ok()
                .flatten()
        },
    )
    .await;
}

/// No client of the gateway holds a channel for the gateway's own status
/// PVs, as p4p bans them on its clients (`gw.py:674-676`): `theserver`,
/// answering SEARCHes in order, answers a later one with nothing held for
/// the status PV searched first.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_gateway_holds_no_upstream_channel_for_its_own_status_pv() {
    const PROBE_ID: u32 = 0x5052_4f42;
    let (gw, _, _) = self_reaching_gateway("stsc:").await;
    let theserver = gw.downstream("theserver").expect("theserver");
    let theserver = SocketAddr::from((Ipv4Addr::LOCALHOST, theserver.config().udp_port));
    let searcher = tokio::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0))
        .await
        .expect("searcher binds");
    let port = searcher.local_addr().expect("searcher address").port();
    let codec = PvaCodec { big_endian: false };
    let searches = [
        (1, 0x5354_5343, "stsc:clients"),
        (2, PROBE_ID, "thectl:upstreamCount"),
    ];
    for (sequence, id, name) in searches {
        let search = codec.build_search(sequence, id, name, [0; 4], port, true);
        searcher
            .send_to(&search, theserver)
            .await
            .expect("SEARCH sent");
    }
    let mut reply = vec![0u8; 65536];
    let probe = PROBE_ID.to_le_bytes();
    tokio::time::timeout(FACT_BUDGET, async {
        loop {
            let n = searcher.recv(&mut reply).await.expect("reply read");
            if reply[..n].windows(probe.len()).any(|w| w == probe) {
                break;
            }
        }
    })
    .await
    .expect("theserver answered the later SEARCH");
    let held = gw
        .upstream_cache("theclient")
        .expect("theclient's cache")
        .names()
        .await;
    assert!(!held.iter().any(|n| n.starts_with("stsc:")), "{held:?}");
}

/// `poke`, which runs a full update, is checked as the server's proxied
/// names are: it needs the ACF's WRITE, and a read-only server refuses it.
/// `asTest` and `asDebug` answer every peer, as p4p's do.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn poke_needs_write_on_a_writable_server_and_as_test_does_not() {
    let us = upstream();
    let acf = "UAG(ops) {alice}\nASG(DEFAULT) {\n RULE(1, READ)\n RULE(1, WRITE) { UAG(ops) }\n}\n";
    for read_only in [false, true] {
        let (policy, _dir) = policy(acf, ".* ALLOW\n").await;
        let gw = builder(&us, &[("down", "GW:")], policy)
            .downstream_access(None, read_only, None)
            .start(&reactor())
            .expect("gateway starts");
        for (user, may_poke) in [("alice", !read_only), ("bob", false)] {
            let c = client(&gw, "down", user);
            let poked = c.pvput("GW:poke", "1").await;
            assert_eq!(
                poked.is_ok(),
                may_poke,
                "{user} poke, read_only {read_only}"
            );
            let shown = get(&c, "GW:poke").await;
            assert_eq!(scalar(path(&shown, "value")), &ScalarValue::Int(0));
            as_test(&c, &[("pv", "ST:A")])
                .await
                .unwrap_or_else(|e| panic!("{user} asTest, read_only {read_only}: {e}"));
            let (desc, value) = as_test_args(&[]);
            c.pvrpc("GW:asDebug", &desc, &value)
                .await
                .unwrap_or_else(|e| panic!("{user} asDebug, read_only {read_only}: {e}"));
        }
    }
}

/// The PVA gateway reads p4p pvlists: a rule naming no ASL, and the
/// implicit rule when there is no pvlist, are at p4p's level 0, so a
/// `RULE(0, ...)` grants there and not at an explicit level 1.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn as_test_reports_p4p_default_level() {
    let us = upstream();
    let acf = "ASG(DEFAULT) {\n RULE(1, READ)\n RULE(0, WRITE)\n}\n";
    let (listed, _listed_dir) = policy(acf, ".* ALLOW\nST:B ALLOW DEFAULT 1\n").await;
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(dir.path().join("gw.acf"), acf).unwrap();
    let unlisted = GatewayPolicy::load(PolicyFiles {
        access: Some(dir.path().join("gw.acf")),
        pvlist: None,
    })
    .await
    .expect("ACF loads");

    for (policy, label) in [(listed, "pvlist"), (unlisted, "no pvlist")] {
        let gw = gateway(&us, &[("down", "GW:")], policy);
        let alice = client(&gw, "down", "alice");
        let r = as_test(&alice, &[("pv", "ST:A")]).await.expect(label);
        assert_eq!(scalar(path(&r, "asl")), &ScalarValue::Int(0), "{label}");
        assert_eq!(
            scalar(path(&r, "permission.put")),
            &ScalarValue::Boolean(true),
            "{label}: RULE(0, WRITE) applies at level 0"
        );
    }

    let (listed, _listed_dir) = policy(acf, ".* ALLOW\nST:B ALLOW DEFAULT 1\n").await;
    let gw = gateway(&us, &[("down", "GW:")], listed);
    let alice = client(&gw, "down", "alice");
    let r = as_test(&alice, &[("pv", "ST:B")]).await.expect("ST:B");
    assert_eq!(scalar(path(&r, "asl")), &ScalarValue::Int(1));
    assert_eq!(
        scalar(path(&r, "permission.put")),
        &ScalarValue::Boolean(false)
    );
}

/// `asDebug` lists every ACF input with its value and whether it holds one.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn as_debug_lists_each_acf_input() {
    let us = upstream();
    let acf = "ASG(DEFAULT) {\n RULE(1, READ)\n}\nASG(G) {\n INPA(\"ST:A\")\n RULE(1, WRITE) { CALC(\"A>0\") }\n}\n";
    let (policy, _dir) = policy(acf, ".* ALLOW\n").await;
    let gw = gateway(&us, &[("down", "GW:")], policy);
    let alice = client(&gw, "down", "alice");
    // Admission waits for the inputs' first readings.
    alice.pvget("ST:A").await.expect("GET");

    let (desc, value) = as_test_args(&[]);
    let reply = alice
        .pvrpc("GW:asDebug", &desc, &value)
        .await
        .expect("asDebug");
    let Some((_, PvField::Structure(t))) = reply.into_value() else {
        panic!("asDebug reply");
    };
    assert_eq!(t.struct_id, "epics:nt/NTTable:1.0");
    assert_eq!(strings(path(&t, "value.asg")), ["G"]);
    assert_eq!(strings(path(&t, "value.var")), ["A"]);
    assert_eq!(doubles(path(&t, "value.value")), [2.5]);
    assert_eq!(
        scalars(path(&t, "value.connected")),
        [ScalarValue::Boolean(true)]
    );
}

/// `threads` answers an RPC with one line per thread of the process.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn threads_describes_the_process_threads() {
    let us = upstream();
    let (policy, _dir) = policy(OPEN_ACF, ".* ALLOW\n").await;
    let gw = gateway(&us, &[("down", "GW:")], policy);
    let alice = client(&gw, "down", "alice");
    let shown = get(&alice, "GW:threads").await;
    assert_eq!(
        scalar(path(&shown, "value")),
        &ScalarValue::String("RPC only".into())
    );
    let (desc, value) = as_test_args(&[]);
    let reply = alice
        .pvrpc("GW:threads", &desc, &value)
        .await
        .expect("threads");
    let Some((_, PvField::Structure(s))) = reply.into_value() else {
        panic!("threads reply");
    };
    let ScalarValue::String(dump) = scalar(path(&s, "value")) else {
        panic!("threads value");
    };
    let dump = dump.to_string();
    assert!(dump.lines().count() > 1, "{dump}");
    assert!(dump.lines().all(|l| l.starts_with("Thread ")), "{dump}");
}

/// A gateway whose server cannot bind leaves alone the statsdb another,
/// running gateway writes: the file is reset only once every server listens.
#[cfg(feature = "pva-gateway-statsdb")]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_gateway_failing_to_bind_leaves_the_statsdb_alone() {
    let us = upstream();
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("stats.db");
    let db = rusqlite::Connection::open(&path).expect("statsdb");
    db.execute_batch(
        "CREATE TABLE us(usname, optx, oprx, peer, trtx, trrx);\n\
         INSERT INTO us VALUES ('RUNNING', 1, 1, 'ioc:5075', 1, 1);",
    )
    .unwrap();
    let mut unbindable = PvaServerConfig::isolated();
    unbindable.bind_ip = "192.0.2.1".parse().unwrap();
    let client = PvaClient::builder().server_addr(us.tcp_addr()).build();
    let started = MultiTenantPvaGatewayBuilder::new()
        .add_upstream("up", Arc::new(client))
        .add_downstream("down", unbindable, &["up"], None)
        .downstream_status_prefix("GW:")
        .statsdb(&path)
        .start(&reactor());
    assert!(started.is_err(), "a server bound 192.0.2.1");
    let running: i64 = db
        .query_row(
            "SELECT count(*) FROM us WHERE usname = 'RUNNING'",
            [],
            |r| r.get(0),
        )
        .expect("the running gateway's table");
    assert_eq!(running, 1);
}

/// With `statsdb`, each period's rates also land in the sqlite file, under
/// the tables p4p's readers query.
#[cfg(feature = "pva-gateway-statsdb")]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn statsdb_holds_each_update() {
    let us = upstream();
    let (policy, dir) = policy(OPEN_ACF, "ST:.* ALLOW\nAL:(.*) ALIAS ST:\\1\n").await;
    let path = dir.path().join("stats.db");
    let upstream_client = PvaClient::builder()
        .server_addr(us.tcp_addr())
        .timeout(FACT_BUDGET)
        .build();
    let gw = MultiTenantPvaGatewayBuilder::new()
        .add_upstream("up", Arc::new(upstream_client))
        .add_downstream("down", PvaServerConfig::isolated(), &["up"], None)
        .downstream_policy(policy, None)
        .downstream_status_prefix("GW:")
        .status_period(TICK)
        .statsdb(&path)
        .start(&reactor())
        .expect("gateway starts");
    let alice = client(&gw, "down", "alice");
    alice.pvget("AL:A").await.expect("aliased GET");

    let db = rusqlite::Connection::open(&path).expect("statsdb");
    let names = |sql: &str| -> Vec<(String, String)> {
        let mut st = db.prepare(sql).unwrap();
        st.query_map([], |r| Ok((r.get(0)?, r.get(1)?)))
            .unwrap()
            .collect::<Result<_, _>>()
            .unwrap()
    };
    let deadline = deadline_from_now(FACT_BUDGET);
    while !names("SELECT usname, dsname FROM ds").contains(&("ST:A".into(), "AL:A".into())) {
        assert!(
            Instant::now() < deadline,
            "{:?}",
            names("SELECT usname, dsname FROM ds")
        );
        tokio::task::yield_now().await;
    }
    assert_eq!(
        names("SELECT usname, peer FROM us"),
        [("ST:A".to_owned(), us.tcp_addr().to_string())]
    );
    assert_eq!(
        names("SELECT account, peer FROM dsbypeer")
            .into_iter()
            .map(|(a, _)| a)
            .collect::<Vec<_>>(),
        ["alice"]
    );
}
