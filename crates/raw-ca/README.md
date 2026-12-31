# raw-ca

Test-only, not published: a Channel Access client that writes its frames by hand
over a `TcpStream`, without `CaClient` and without tokio.

```rust
use std::sync::Arc;

use epics_base_rs::runtime::task::block_on_sync;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::protocol::CA_PROTO_READ_NOTIFY;
use raw_ca::*;

#[test]
fn read_notify_gives_the_value() {
    let db = Arc::new(PvDatabase::new());
    block_on_sync(db.add_pv("T:AI", EpicsValue::Double(1.5))).unwrap().unwrap();
    let (server, addr, accept) = start_server(db);

    let mut c = connect_and_handshake(addr);
    let sid = create_channel(&mut c, 1, "T:AI");
    c.send(&read_notify_frame(sid, 1));
    assert_eq!(payload_double(&c.expect(CA_PROTO_READ_NOTIFY, "the read")), 1.5);

    server.shutdown();
    accept.join().unwrap();
}
```

`Circuit` keeps every frame until an `expect…` call takes it, and a
`CA_PROTO_ERROR` frame fails the test. `scripted::Server` is a server whose
frames the test writes; `line::Line` stands between a client and an IOC and can
be cut or held. The frame builders write one `DBR_DOUBLE`.
