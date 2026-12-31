# named-port

Test-only, not published: gives a test a port number it has to name, for example
for a child process that takes its port from an environment variable. A server
in the test's own process binds port 0 and needs none of this.

```rust
use std::io::ErrorKind;
use std::net::TcpListener;

#[test]
fn listens_on_a_number_it_was_given() {
    let (_lease, listener) =
        named_port::on_a_named_port(|port| match TcpListener::bind(("127.0.0.1", port)) {
            Ok(listener) => Some(listener),
            Err(e) if e.kind() == ErrorKind::AddrInUse => None, // the next number
            Err(e) => panic!("{e}"),
        });
    drop(listener);
}
```

Return `None` only when the number was taken by somebody else; every other
failure panics. Keep the lease while the port is in use. The numbers are 10000
to 19999, leased among all test processes of the user.

`HeldPort` leases one number without the retry: `tcp`, `udp`, `tcp_and_udp`, and
`closed_tcp` or `unanswered_tcp` for a peer that refuses or does not answer.
