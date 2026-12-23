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
The server offers the methods `["anonymous", "ca"]`, in pvxs's order; the
client picks one, `"ca"` if it is offered, and emits a method-specific
payload.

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
The protocol layer answers `Status::ok()` to a method it offered. To any
other it answers `Status::Error`, as pvxs does, and keeps the connection open
with the credential it had before.

For `"anonymous"`, no payload follows the method string. The server
still gets the connection's peer-addr for logging.

A client whose certificate the server verified (mTLS) has the method
`"x509"`, which is never on the wire: whatever the client claims in its
payload, its identity comes from the certificate
(`TlsServerConfig::peer_credentials`). The account is the CommonName of the
client's certificate, the authority that of the root in `trust_roots` it was
verified against.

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

A server with TLS answers a search that offers `tls` with `tls` and
the TLS port, and one that offers only `tcp` with `tcp` and the
plaintext port. A UDP search finds nothing when it offers neither, or
only `tcp` to a server with `disable_plaintext`; the same search over
a connection to the server is answered with the transport its beacons
name. Beacons name the plaintext port, and the TLS port only when
there is no plaintext one.
A server with TLS names `tls` in its beacons and search replies. A client
dials what a search reply names, and ignores a reply for a protocol it does
not take:

| Client | SEARCH offers | Replies taken | Server given by address, name server |
|--------|---------------|---------------|--------------------------------------|
| without TLS | `tcp` | `tcp` | plaintext |
| TLS offered | `tls`, `tcp` | `tls`, `tcp` | plaintext, as nothing says it has TLS |
| every connection | `tls`, `tcp` | `tls` | TLS |

The last one offers `tcp` because pvxs answers no UDP search without it. A
server without TLS is never dialled for it: of two servers with one name, the
one with TLS is used.

A TLS connection that fails is not tried again in plaintext.

A client from `with_asserted_identity` or `with_anonymous_identity` searches
through the client it was made from, so a gateway opens no search sockets per
user. The connection to a TCP name server (`EPICS_PVA_NAME_SERVERS`) is the
gateway's own, under its login and certificate, and names no user.

Every circuit verifies the certificate of its peer: TLS sessions are not
resumed, by server or client, even where a config set in code keeps them
(`session_storage`, `ticketer`, `resumption`). A certificate that has expired is
refused by the next circuit. One that was revoked is refused only where a config
set in code has a verifier with the revocation list, as none is read from a
keychain. A circuit that is already up stays up.

### Loading

`auth::load_client_config()` and `load_server_config()` read the
[env vars](08-environment.md#tls), load the keychain (PEM or PKCS#12) and
build a `rustls::*Config`; `Ok(None)` means to run without TLS.
`PvaClient::builder` and `PvaServerConfig::with_env` call them, and
`PvaServerConfig::with_tls_env` for the TLS variables alone. A keychain
that is named but cannot be loaded never means plaintext where TLS can be
served: `with_env`, or the start of the server where the variable is the shared
one, and `PvaClientBuilder::try_build` return the error, every operation of a
client from `build()` fails with it, and the command-line tools print it and
exit with 1.

`with_env` takes each TLS setting from the environment, else from the code, else
the default, so a `tls` that requires client certificates still does under a
keychain that the environment names. It is an error where the keychain's root
CAs or `client_cert` would change how that `tls` verifies clients and lose what
rustls does not let us copy (a verifier of its own, such as one with revocation
lists, its TLS versions, `max_tls13_tickets` or `require_ems`): set `tls` after
`with_env` then, or name a keychain without a root CA and no other
`client_cert`.

The variable decides about a file that loads but has no certificate and key a
server can use. In `EPICS_PVA_TLS_KEYCHAIN`, which clients share, it is a
client's: `load_server_config()` logs a warning and gives `Ok(None)`, and the
server runs without TLS. In `EPICS_PVAS_TLS_KEYCHAIN`, or with
`client_cert=require`, it is an error.

A server asks its clients for a certificate only if it has a root CA to verify
them with. If neither its keychain nor a `tls` set in code gives one, it starts,
as pvxs does, and an error on the console says that no client is asked for a
certificate, and why:

- The keychain has no root CA: the server serves TLS to clients without a
  certificate, and access rules that need one never match. pvxs serves plaintext
  then.
- `client_cert=require`, and the keychain has no root CA: the server serves
  plaintext, because TLS would let in the clients that `require` keeps out.
- `client_cert=require`, and no keychain is named, or `EPICS_PVA_TLS_DISABLE` is
  on: the server serves plaintext.

With `disable_plaintext=true` the last two do not start.

`load_client_config()` does the same for an `EPICS_PVA_TLS_KEYCHAIN` that
loads but leaves the client without a root CA to verify a server with: one
warning, and a client without TLS. With a root, but a certificate of its own
that is a CA's or for servers only, the client uses TLS and shows servers no
certificate, also with one warning. An `EPICS_PVA_TLS_CA_KEYCHAIN` without a
root CA is an error, and a client given its TLS by
`PvaClientBuilder::with_tls` never goes without. The warning and the error say
of each certificate in the file why it is not a root CA.

A keychain may hold several certificates for its key, as after a renewal. The
one a PKCS#12 file ties to the key (`localKeyID`) is taken, else the first in
the file. Only if that one has expired, another takes its place, wherever it
stands. That one must be valid, be of X.509 version 3 (`openssl x509 -req` makes
version 1 unless it is given extensions), and be allowed to identify a server
(or a client, where a client loads the file). It must have the same issuer as
the one it replaces, or lead to a root CA in the file without a CA certificate
on the way that has expired. Of several it is one that leads to such a root,
then one with the key's `localKeyID`, then the one that ends last. If there is
none, it stays with the first. pvxs takes the first, expired or not.

A keychain's own certificate that has expired is shown to nobody, since every
peer refuses it. A server then starts and serves plaintext, by whichever
variable the keychain is named, because a date passes without anybody touching
the setup. An error on the console names the variable, the file, the certificate
and the date. With `client_cert=require` or `disable_plaintext=true` the server
does not start, with the same text. A client goes on with TLS and shows servers
no certificate, with the same error. The dates are looked at when the keychain
is loaded, not while a server runs.

Some peers accept any other certificate, so it is shown and TLS stays, whatever
the options. One error on the console says what is wrong and who accepts it:

- It is not valid yet, by this host's clock. That may be wrong, as on a board
  that starts before its clock is set, and peers with a right clock accept the
  certificate. Setting the clock is enough; the server need not be restarted.
  But the certificate is chosen before that: in a file that also holds an older
  one for the key, put the current one first.
- An intermediate in the file has expired, and the file has no other way to a
  root. Peers that hold another certificate of that CA accept it, such as the
  self-signed one of a CA whose certificate from an older root has run out.
- The file has a root CA, but not the certificate of the CA that issued its own
  certificate. Peers that hold that CA accept it. If it is an intermediate, add
  its certificate to the file, as no peer can do without it.
- The root CA in the file has expired. This crate's peers accept it, pvxs's do
  not.

A server's self-signed certificate is not a root CA unless it is a CA's
(`basicConstraints` has `CA:TRUE`), and neither pvxs nor this client trusts it.
Up to 0.38 `EPICS_PVA_TLS_CA_KEYCHAIN` did, together with whatever that
server's key signed. Give such a server a certificate from a root CA, and the
clients that CA's.

With these keychains a client accepts a server's certificate, as pvxs does,
when it leads to a trusted root CA, is within its dates and may be used by a
server (`extendedKeyUsage`, if present, has `serverAuth`). It need not name the
server, and pvxs's own certificates do not: a certificate that lists IP
addresses in its `subjectAltName` is good for those only, any other for every
address. Any holder of a server certificate from the site's CA is thus accepted
as a server; the check does not prove which one answered. List the server's IP
addresses in its certificate to tie it to them, or give
`PvaClientBuilder::with_tls` a `rustls::ClientConfig` with a stricter verifier.

A server that asks for TLS it cannot serve does not start. That is
`disable_plaintext` on a server without TLS, whatever the reason: no keychain
is named, the shared one is a client's, `EPICS_PVA_TLS_DISABLE` is set, or the
build or driver has none. It is also `PvaServerConfig::tls` on a driver that
serves plain TCP only (`BlockingPvaServer`, `ReactorPvaServer` and
`BoundPva`, the ones RTEMS runs).

Where the keychain comes from `EPICS_PVA_TLS_KEYCHAIN`, which the host's clients
share, and neither `disable_plaintext=true` nor `client_cert=require` is set,
such a driver serves plaintext and logs one warning, whether or not the file
can be loaded. So does a server built without the `tls` feature.
`EPICS_PVAS_TLS_KEYCHAIN`, or `tls` set by hand, is an error on both.
`PvaServerConfig::shared_tls` tells the drivers which of the two `tls` is, or
why the shared file gave none. A server that can serve TLS does not start then.

`with_env` and `with_tls_env` refuse a TLS option whose value they cannot
read, such as `disable_plaintext=on` or `client_cert=yes`, and unknown options
that stand for one of the two above, such as `clientcert=require` or
`client cert = require`: the server would be less strict than its site asked.
The unknown options are read together as one text, in which any run of blanks
and punctuation, or nothing, may stand for the `_` and for the `=`. They stand
for one of the two if its name is anywhere in that text, if at most two letters,
inserted, dropped, changed or swapped with their neighbour, turn a part of it
into the name, or if `plain` is in it. Options are separated by whitespace:
`a=b,disable_plaintext=true` is one option, and is refused. `client_cert` and
`disable_plaintext` are thus in force where they are written, or the server does
not start, or the console says why it asks no client for a certificate
([Loading](#loading)). pvxs logs and ignores both kinds. Any other unknown option
is logged and ignored here too, so that a newer pvxs's options do not stop this
server.

## Threading

TLS handshake is synchronous-async (`tokio_rustls::TlsConnector` /
`TlsAcceptor`). Each accept spawns a task that runs the handshake
before delegating to `handle_connection_io`. Existing clients continue to
serve traffic while new TLS handshakes are in flight on other
threads — the TLS handshake is per-accept, not per-server.

## Mixed environments

A server with TLS serves plaintext and TLS clients at once: both on
`tcp_port`, which looks at a client's first byte to tell them apart,
and TLS alone on `tls_port` when that is another port. An interface whose
TCP port is `tls_port` serves both on that one port, so `tls_port = tcp_port`
needs a single port open in a firewall. If `tls_port` is taken on any
interface, the server logs a warning and serves TLS on one free port of every
interface, which its search replies name. With `disable_plaintext` both ports serve
TLS alone. A TLS-only port gives a client `tls_handshake_timeout` to
complete its handshake; `tcp_port` takes one that has sent nothing for
100 ms for a plaintext client. `PvaServerConfig::tcp_listeners` gives the
addresses a server will ask for.

A changed keychain takes effect when the server or client is started
again.
