# 12 — Service discovery (mDNS / DNS-SD)

`epics-ca-rs` adds optional **service discovery** so clients no
longer need to maintain `EPICS_CA_ADDR_LIST` by hand. IOCs announce
themselves; clients pick up the addresses automatically.

Two transport mechanisms, same `_epics-ca._tcp` service type:

- **mDNS** (RFC 6762, link-local multicast) — single subnet only.
  Zero infrastructure: pure UDP multicast 224.0.0.251:5353.
- **DNS-SD over unicast DNS** (RFC 6763) — works across subnets,
  WAN, anywhere standard DNS reaches. Requires SRV/PTR/TXT records
  on a site DNS server (e.g. BIND, dnsmasq, AD DNS).

Both are gated behind the `discovery` cargo feature.

## When to use which

| Topology | Recommended |
|----------|-------------|
| Single subnet / VLAN | mDNS — auto-detect, no config |
| 2–3 subnets behind one router | mDNS reflector (Avahi) or DNS-SD |
| Site-wide (5+ subnets, WAN) | DNS-SD against a real DNS server |
| Cloud-native (Kubernetes) | DNS-SD against in-cluster DNS or `ExternalDNS` |
| Legacy (NAT traversal, fixed peers) | Existing `EPICS_CA_NAME_SERVERS` (unchanged) |

The `Backend` trait makes all of this pluggable — sites with
exotic discovery needs (Consul, etcd, internal CMDB) can implement
their own backend without modifying the crate.

## Quick start

### Server: announce yourself

```bash
# CLI
softioc-rs --pv MOTOR:X:VAL:double:0.0 \
           --mdns motor-ioc \
           --mdns-txt version=4.13 \
           --mdns-txt asg=BEAM
```

```rust
// Programmatic
CaServer::builder()
    .pv("MOTOR:X:VAL", value)
    .announce_mdns("motor-ioc")
    .announce_txt("version", "4.13")
    .build().await?;
```

That's it — same-LAN clients with discovery enabled will now find
this IOC at `<hostname>.local:5064`.

### Client: discover IOCs

```bash
# Env-var driven (no code change)
export EPICS_CA_DISCOVERY="mdns"
caget-rs MOTOR:X:VAL

# Or against unicast DNS-SD
export EPICS_CA_DISCOVERY="dnssd:facility.local"
caget-rs MOTOR:X:VAL

# Combined: try mDNS first, fall back to DNS-SD
export EPICS_CA_DISCOVERY="mdns dnssd:facility.local"
```

```rust
// Programmatic
let client = CaClient::new_with_config(CaClientConfig {
    discovery: Some(DiscoveryConfig::Mdns),
    ..Default::default()
}).await?;
```

## DNS-SD setup (BIND example)

For multi-subnet deployments, drop a snippet like this into your
`facility.local` zone file:

```bind
$TTL 60

; Service-type PTR — one per IOC instance
_epics-ca._tcp                  PTR    motor-ioc._epics-ca._tcp
                                PTR    bpm-ioc._epics-ca._tcp
                                PTR    vacuum-ioc._epics-ca._tcp

; Per-instance SRV (host:UDP search port) + TXT (metadata)
motor-ioc._epics-ca._tcp        SRV    0 0 5064 motor-host
                                TXT    "version=4.13" "asg=BEAM"
bpm-ioc._epics-ca._tcp          SRV    0 0 5064 bpm-host
                                TXT    "version=4.13" "asg=DIAG"

; Hosts → IPs (usually already in your zone)
motor-host                      A      10.0.5.42
bpm-host                        A      10.0.6.17
```

Reload (`rndc reload`), and any client with
`EPICS_CA_DISCOVERY=dnssd:facility.local` immediately sees both
IOCs. Adding a new IOC = appending one PTR + one SRV (+ optional
TXT) and reloading.

If you'd rather not edit zone files by hand, the
`ZoneSnippet::render()` helper produces the snippet
programmatically.

An instance name can be any text of up to 63 bytes of UTF-8, such as
`BL7 motor (spare)`; `render()` writes it with the escapes that a zone file
needs. A longer name that is not ASCII is written in punycode (`xn--...`), as
0.38.2 registered it, if it fits in 63 bytes that way. Two characters have to be
escaped by you: a dot in the name is `\.` and a backslash is `\\`, so
`Motor 1.5` is given as `Motor 1\.5`. A plain dot begins another DNS label. A
`DnsUpdater` (next section) takes the name in the same form and registers the
same records.

## Self-registering IOCs (RFC 2136 Dynamic DNS UPDATE)

Editing the zone file every time an IOC is added or moved is
operationally painful. The `discovery-dns-update` cargo feature
lets the IOC do it itself:

- on startup, the server sends an `UPDATE` message adding `SRV` / `PTR` /
  `TXT` records, signed if a TSIG key is configured;
- once registered, it looks up the instance name and deletes the `SRV`
  record that an earlier run of this IOC left: one for the same host, on
  a port nothing there holds any more. To find out, it sends an empty UDP
  datagram to the port at each address of the machine, which refuses it
  when nothing holds the port. An address where every port is silent, such
  as one in a VRF, does not count unless the host's `A` records name it, so
  an IOC that listens only there needs a host name with that address. A
  record that stays because its port may be in use is logged. Records of
  other IOCs at that name stay, and one that takes such a port during the
  delete gets its record back.
  The old record stays too when the lookup fails, which is logged, when the
  IOC stops before the delete is done, or when the host's `A` records are
  missing or are not addresses of the machine the IOC runs on, as in a
  container: the IOC cannot tell then whether the port is still in use;
- an `UPDATE` that fails is logged, with the response code if the DNS server
  refused it, or else with the reason, such as a refused connection, and
  with what to check. A registration is then tried again every `keepalive`
  interval until the server takes it; a delete is not. The IOC's console,
  where `softioc-rs` shows nothing of the log, says once that the
  registration fails, why and what to check, and once that it works again.
  In between it says more only when the server does something else: it gives
  no answer, for whatever reason, it answers with another response code, or
  its answer is not valid, such as one with a wrong signature. Only settings
  that no server could take, such as an instance name that is too long, stop
  the registration for good: `softioc-rs` then does not start and prints the
  reason, while a `CaServer` logs it and serves without the registration.
  Call `DnsRegistration::check()` to find out beforehand. `softioc-rs` also
  does not start with a `--dns-update-*` option but not all of server, zone
  and instance. Without `--dns-update-host`, the `SRV` record names
  `$HOSTNAME`, or else the system's host name. A name that no other machine
  can use is passed over: an empty one, `localhost`, alone or with a domain,
  `(none)` and an IP address. If neither is left, it does not start either,
  nor with an IP address as `--dns-update-host`;
- a background keepalive task adds the records again every `keepalive`
  interval, so records that the zone lost come back. So does one that two
  IOCs have in common, such as an empty `TXT` at a shared instance name,
  after the first of them to stop has deleted it;
- when the IOC stops, its `SRV` and `TXT` records are deleted, and the `PTR`
  record too unless another IOC is still registered under the same instance
  name. A `CaServer`, and so `softioc-rs`, does this at `exit`, at end of
  input (a terminal that closes included), on SIGTERM and SIGINT, and when
  its `run()` is dropped. The process ends once the DNS server has answered,
  or after 2 seconds, when the records may still be in the zone; the log
  says which, and the console says so if they may be. A program with a
  `DnsUpdater` of its own calls `DnsUpdater::shutdown().await` before it
  exits, which waits in the same way: dropping a `DnsUpdater` sends the
  deletes without waiting for them. An `UPDATE` that the server has not
  answered yet may be applied later, so the deletes are also sent after it
  on its own connection. If the IOC has exited before the server gets to
  them, BIND deletes the `SRV` and `TXT` records but closes the connection
  before it reaches the `PTR` record's delete. A client that finds this
  `PTR` record logs that the name has no `SRV` record and goes on; the next
  IOC to stop under the name deletes it. An IOC restarted while the DNS
  server hangs can lose its new records until the next `keepalive` (30
  seconds by default), if the server then serves the new IOC's connection
  before those of the old one.

An IOC that crashes, or whose host dies, leaves its records in the zone:
DNS does not expire them, since a TTL only limits how long a client may
cache an answer. Until they are gone, a discovering client sends its
searches to that address as well, and gets no answer from it. The IOC's
next registration deletes the old `SRV` record, within the limits above,
but not one for another host, nor a `TXT` record with other values: after
such a change, delete them by hand (`nsupdate`). Up to 0.38.2 the full name of
a host in the zone got the zone added, as in
`ioc1.facility.local.facility.local`. That counts as the same host if the DNS
server says that the name has no address, neither `A` nor `AAAA`. If it knows
one, or does not say so in full, as with an answer that is cut short or only
names other servers to ask, the name is another host's and its records stay. A
wildcard such as `*.facility.local` gives the name an address too: delete the
old record by hand then.

The host that the `SRV` record names is one in the zone or a full name.
`softioc-rs` takes a name as full if it lies in the zone or ends with a dot,
so `ioc1.facility.local` is one in the zone `facility.local.`. It adds the zone
to any other name, from `--dns-update-host` and from the system alike: `ioc1`
gives `ioc1.facility.local`, and `ioc7.bl2` gives `ioc7.bl2.facility.local`. A
machine of another domain, whose system name is `ioc1.example.org`, therefore
needs `--dns-update-host ioc1.example.org.`, with the dot at its end. When the
zone is added to a system name that has a dot in it, the console says at the
start which host the record names; `--dns-update-host` with the right name
ends that line. The `host` of a `DnsRegistration` is a full name only if it
ends with a dot.

```bash
softioc-rs --pv MOTOR:X:VAL:double:0.0 \
    --dns-update-server 10.0.0.1:53 \
    --dns-update-zone facility.local. \
    --dns-update-instance motor-ioc \
    --dns-update-host motor-host \
    --dns-update-tsig-key /etc/epics/tsig.key
```

```rust
let key = TsigKey::from_bind_file("/etc/epics/tsig.key")?;
let reg = DnsRegistration {
    server: "10.0.0.1:53".parse()?,
    zone: "facility.local.".into(),
    instance: "motor-ioc".into(),
    host: "motor-host".into(),
    port: 5064,
    txt: vec![("version".into(), "4.13".into())],
    ttl: Duration::from_secs(60),
    keepalive: Period::from_secs(NonZeroU64::new(30).unwrap()),
    tsig: Some(key),
};
CaServer::builder().register_dns_update(reg).build().await?;
```

### TSIG key (BIND)

Generate a shared key on the DNS server:

```bash
tsig-keygen -a hmac-sha256 epics-key > /etc/bind/epics.key
```

The same file ships to every IOC. If you write or edit it by hand, put the
secret in quotes and end each statement with a `;`: a `key` statement that
`nsupdate -k` refuses is an error here too, with the file and line. If the file
has several, only the last is used and checked. An `include` in it is not
followed. Reference the file from `named.conf.local`:

```bind
include "/etc/bind/epics.key";

zone "facility.local" {
    type master;
    file "/var/lib/bind/db.facility.local";
    update-policy {
        grant epics-key zonesub ANY;
    };
};
```

### Choosing TTL and keepalive

The two are independent. `ttl` is how long clients and resolvers may keep
using an address after the IOC has moved or gone. `keepalive` is how long
records stay missing after the zone lost them, and how soon a failed
registration is tried again. The defaults are 60 s and 30 s; for stable
facilities, `ttl=600 keepalive=200` reduces DNS traffic.

### When dynamic UPDATE is NOT a fit

- DNS server doesn't allow `UPDATE` (Active Directory DNS
  sometimes locks this down site-wide). Work with IT to either
  enable secure dynamic updates or fall back to the static zone
  snippet.
- Stateless / single-shot IOCs that come and go faster than the
  TTL, or are killed without a graceful shutdown — better served by
  mDNS (no zone churn, and nothing left behind).
- Air-gapped clusters with no DNS server reachable. Static
  `EPICS_CA_ADDR_LIST` is fine; keep things simple.

## EPICS_CA_DISCOVERY syntax

Whitespace-separated tokens, evaluated in order:

| Token | Effect |
|-------|--------|
| `mdns` | Enable mDNS browse |
| `dnssd:<zone>` | Enable DNS-SD against the given zone |
| `static:<addr>,<addr>,...` | Static address list (alternative to `EPICS_CA_ADDR_LIST`) |

Examples:

```bash
EPICS_CA_DISCOVERY="mdns"                                    # LAN only
EPICS_CA_DISCOVERY="dnssd:facility.local"                    # site DNS
EPICS_CA_DISCOVERY="mdns dnssd:facility.local"               # both
EPICS_CA_DISCOVERY="dnssd:opera.example dnssd:diag.example"  # multi-zone
EPICS_CA_DISCOVERY="static:10.0.0.5:5064,10.0.0.6:5064"      # explicit
```

## Defaults

- The `discovery` cargo feature is **off by default**. Default builds
  carry no mDNS / DNS-SD code.
- Even with the feature, `EPICS_CA_DISCOVERY` is not set by default,
  so clients fall back to the existing `EPICS_CA_ADDR_LIST` /
  `EPICS_CA_AUTO_ADDR_LIST` flow.
- Server: `announce_mdns(...)` must be called explicitly. By
  default the server announces nothing.

Discovery is purely additive — discovered addresses are merged with
whatever `EPICS_CA_ADDR_LIST` / `EPICS_CA_AUTO_ADDR_LIST` already
provide. There's no way for discovery to *prevent* search from
reaching a previously-known address.

## Subnet boundaries (the honest answer)

mDNS uses TTL=1 multicast → packets are dropped at the first router.
For multi-subnet deployments:

1. **mDNS reflector** — Avahi-daemon's `enable-reflector=yes` mode
   forwards mDNS across local subnets. Works for 2–3 segments;
   beyond that, multicast becomes unwieldy.
2. **DNS-SD over unicast DNS** — the proper solution for site-wide
   discovery. Uses standard DNS routing.
3. **Custom Backend** — implement the trait to query your existing
   service registry (Consul, etcd, k8s, internal CMDB).

For most facility deployments option 2 is the answer: leverage the
DNS infrastructure your site IT team already runs.

## Security notes

mDNS is unauthenticated by design — anyone on the link-local
segment can announce a service. Don't trust mDNS results for
authentication; use ACF (or mTLS, see
[`11-tls-design.md`](11-tls-design.md)) on the resulting
connection.

DNS-SD over unicast DNS inherits whatever guarantees your DNS
infrastructure offers. For tamper-resistance, sign the zone with
DNSSEC; for confidentiality of queries, run DNS-over-TLS or
DNS-over-HTTPS.

## Custom backends

Sites with their own service registry (Consul, etcd, an HTTP CMDB,
a Kafka topic, …) plug in by implementing
`discovery::Backend` and adding it to `CaClientConfig::extra_backends`:

```rust
struct MyRegistry { /* … */ }

#[async_trait]
impl Backend for MyRegistry {
    async fn discover(&self) -> Vec<SocketAddr> { /* fetch */ }
    fn subscribe(&self) -> Option<UnboundedReceiver<DiscoveryEvent>> {
        /* push live updates */
    }
}

CaClient::new_with_config(CaClientConfig {
    extra_backends: vec![Box::new(MyRegistry::new())],
    ..Default::default()
}).await?;
```

A worked example with three backend templates (file-based,
HTTP-API, push-style) is at
`examples/custom_discovery_backend.rs`.

## Status

- mDNS server announce: ✅
- mDNS client discover (with subscribe stream): ✅
- DNS-SD unicast client (PTR / SRV / TXT): ✅
- Zone snippet generator (`ZoneSnippet`): ✅
- `EPICS_CA_DISCOVERY` env var: ✅
- softioc-rs `--mdns` / `--mdns-txt` CLI: ✅
- RFC 2136 dynamic DNS UPDATE with TSIG, keepalive, and cleanup on
  shutdown (`discovery-dns-update` feature): ✅
- softioc-rs `--dns-update-*` CLI: ✅
- Custom backends (`extra_backends` field + `Backend` trait): ✅
  template at `examples/custom_discovery_backend.rs`. No bundled
  Consul / etcd integrations — implement to taste.
