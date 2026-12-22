# 12 — Auth + TLS

PVA has a two-stage authentication model:

1. **CONNECTION_VALIDATION** — over the (possibly TLS-protected) TCP
   handshake, the client advertises the auth method it will use and
   any authentication payload (e.g. `user` and `host` for the `ca`
   method).
2. **TLS** (optional) — when the connection itself is wrapped in
   TLS, the server may *additionally* require a verified client
   certificate (mTLS) and use the certificate's identity for
   authorization.

`pva-rs` supports both stages.

## Modules

| Module | Role |
|--------|------|
| `auth/mod.rs` | `osd_get_roles()`, the server's group lookup; `ClientTls`, what a client does about TLS |
| `auth/tls.rs` | `TlsClientConfig` / `TlsServerConfig`, env-driven loaders |
| `client_native/transport.rs` | which protocols a SEARCH offers and which servers are dialled over TLS |
| `client_native/login.rs` | who a client logs in as: the method it answers with and whether it presents its certificate |
| `client_native/server_conn.rs::dial_circuit` | the client's TCP or TLS dial, for channels and name servers alike |
| `server_native/config.rs` | `ClientCredentials`; `PvaServerConfig::tls`, the server-side TLS config slot |

## CONNECTION_VALIDATION

See [`02-wire-protocol.md`](02-wire-protocol.md) for the byte layout.
The server offers a list of methods (`["ca", "anonymous"]` by
default); the client picks one and emits a method-specific payload.

For `"ca"`, the payload is a Variant of:

```text
struct {
    string user
    string host
}
```

as pvxs `buildCAMethod` builds it (`client.cpp:513-516`); neither client
sends the user's groups.

`server_native/tcp.rs::parse_client_credentials` takes only `user`: the
ACF host is the connection's peer address. It does **not** read a wire
`groups`/`roles` field: trusting client-advertised roles would let any client self-assign
group membership to satisfy an ACF `member group:X` rule (ACL bypass).
Instead the server re-derives the account's roles itself from the local
passwd/group database (`auth::osd_get_roles`, mirroring pvxs
`ClientCredentials::roles()` → `osdGetRoles`). The credential is passed to
the `PvaServerConfig::auth_complete` hook, where ACF / ACL belongs.
The protocol layer always `Status::ok()`s.

For `"anonymous"`, no payload follows the method string. The server
still gets the connection's peer-addr for logging.

For `"x509"` (when mTLS is in effect), the payload is empty: the
server-side identity comes from the verified client cert
(`TlsServerConfig::peer_credentials`): the account is the CommonName of
the client's certificate, the authority that of the root in
`trust_roots` it was verified against.

A client with an asserted identity (`PvaClient::with_asserted_identity`,
which the PVA gateway puts and calls through) presents no certificate, so
the server sees the user the gateway names and not the gateway itself.

For a downstream peer without an account there is
`PvaClient::with_anonymous_identity`: it presents no certificate either and
answers `"anonymous"` whatever the server offers.

A server with `client_cert=require` refuses both, as the gateway has no
certificate to vouch for the user with. Behind such a server the gateway's
reads (GET and monitors, which it makes under its own certificate) work,
while puts and RPCs do not: they fail with an error that says the server
requires a client certificate.

## TLS (transport layer)

| Direction | Knob |
|-----------|------|
| Client, every connection | `PvaClientBuilder::with_tls(Arc<TlsClientConfig>)` |
| Client, offered to servers that have it | `EPICS_PVA_TLS_KEYCHAIN`, `EPICS_PVA_TLS_CA_KEYCHAIN` |
| Server opt-in | `PvaServerConfig::tls = Some(Arc<TlsServerConfig>)`, or `EPICS_PVAS_TLS_KEYCHAIN` with `PvaServerConfig::with_env` |
| mTLS policy | `EPICS_PVAS_TLS_OPTIONS=client_cert=optional` or `client_cert=require` |
| Refuse plaintext | `PvaServerConfig::disable_plaintext`, or `EPICS_PVAS_TLS_OPTIONS=disable_plaintext=true` |
| Disable | `EPICS_PVA_TLS_DISABLE=YES`, server and client |

A server with TLS names `tls` in its beacons and search replies. A client
names in its SEARCH the protocols it takes, ignores a reply for any other,
and dials what the reply names:

| Client | SEARCH offers | Server given by address, name server |
|--------|---------------|--------------------------------------|
| without TLS | `tcp` | plaintext |
| TLS offered | `tls`, `tcp` | plaintext, as nothing says it has TLS |
| every connection | `tls` | TLS |

A TLS connection that fails is not tried again in plaintext.

### Loading

`auth::load_client_config()` and `load_server_config()` read the
[env vars](08-environment.md#tls), load the keychain (PEM or PKCS#12) and
build a `rustls::*Config`; `Ok(None)` means none is named.
`PvaClient::builder` and `PvaServerConfig::with_env` call them. A keychain
that is named but cannot be loaded never means plaintext: `with_env` and
`PvaClientBuilder::try_build` return the error, every operation of a client
from `build()` fails with it, and the command-line tools print it and exit
with 1.

## Threading

TLS handshake is synchronous-async (`tokio_rustls::TlsConnector` /
`TlsAcceptor`). Each accept spawns a task that runs the handshake
before delegating to `handle_connection_io`. Existing clients continue to
serve traffic while new TLS handshakes are in flight on other
threads — the TLS handshake is per-accept, not per-server.

## Mixed environments

A server with TLS serves plaintext and TLS clients on its TCP port,
telling them apart by the first byte a client sends, and listens on
`PvaServerConfig::tls_port` too. `disable_plaintext` turns the
plaintext clients away.

A changed keychain takes effect when the server or client is started
again.
