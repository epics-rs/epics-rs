# epics-ca-rs internals

For people who change the crate. How to use it is in the [README](../README.md).

| File | Topic |
|------|-------|
| [01-overview.md](01-overview.md) | architecture and module map; start here |
| [02-wire-protocol.md](02-wire-protocol.md) | header, opcodes, DBR layout |
| [03-client.md](03-client.md) | search, transport, subscriptions, beacon monitor |
| [04-server.md](04-server.md) | TCP listener, UDP responder, beacons, monitors |
| [05-state-machines.md](05-state-machines.md) | channel lifecycle, search backoff, reconnection |
| [06-dbr-types.md](06-dbr-types.md) | DBR types and their encoding |
| [07-flow-control.md](07-flow-control.md) | client queue, server flow control |
| [08-environment.md](08-environment.md) | environment variables |
| [10-observability.md](10-observability.md) | tracing events, metrics, exporters |
| [11-tls-design.md](11-tls-design.md) | CA over TLS |
| [12-discovery.md](12-discovery.md) | DNS-SD, custom backends |
| [functional-review-2026-05-20.md](functional-review-2026-05-20.md) | review against EPICS base |
| [../TESTING.md](../TESTING.md) | unit, interop, load and soak tests |
