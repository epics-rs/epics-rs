# epics-pva-rs internals

For people who change the crate. How to use it is in the [README](../README.md).

| File | Topic |
|------|-------|
| [01-overview.md](01-overview.md) | architecture and module map; start here |
| [02-wire-protocol.md](02-wire-protocol.md) | header, control and application messages |
| [03-pvdata-types.md](03-pvdata-types.md) | pvData types, BitSet |
| [04-client.md](04-client.md) | connections, search, channels, operations |
| [05-server.md](05-server.md) | TCP, UDP responder, SharedPV, monitors |
| [06-state-machines.md](06-state-machines.md) | channel lifecycle, reconnect, monitors |
| [07-introspection-cache.md](07-introspection-cache.md) | type cache of a connection |
| [08-environment.md](08-environment.md) | environment variables |
| [10-observability.md](10-observability.md) | tracing events, metrics |
| [11-gateway.md](11-gateway.md) | PVA gateway |
| [12-auth-tls.md](12-auth-tls.md) | authentication, TLS |
| [functional-review-2026-05-20.md](functional-review-2026-05-20.md) | review against pvxs |
