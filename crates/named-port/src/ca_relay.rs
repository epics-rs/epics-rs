//! The way to the CA server of another IOC, which a test can cut.
//!
//! The client searches over the circuit
//! (`own_process::ca_name_servers([relay])`); the relay puts its own port into
//! the answers, so the channels' circuit goes through it too.

use std::io::{Read, Write};
use std::net::{Ipv4Addr, Shutdown, TcpListener, TcpStream};
use std::sync::{Arc, Mutex};
use std::thread;

const CA_PROTO_SEARCH: u16 = 6;

struct Way {
    server: u16,
    /// Both ends of every circuit; `None` while the way is cut.
    open: Option<Vec<TcpStream>>,
}

pub struct CaRelay(Arc<Mutex<Way>>);

impl CaRelay {
    /// Relays `port` to the CA server at `server`, both on the loopback.
    pub fn start(port: u16, server: u16) -> Self {
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, port)).unwrap();
        let way = Arc::new(Mutex::new(Way {
            server,
            open: Some(Vec::new()),
        }));
        let relay = CaRelay(Arc::clone(&way));
        thread::spawn(move || {
            for client in listener.incoming().flatten() {
                let mut way = way.lock().unwrap();
                let server = way.server;
                let Some(open) = &mut way.open else { continue };
                let Ok(server) = TcpStream::connect((Ipv4Addr::LOCALHOST, server)) else {
                    continue;
                };
                open.extend([&client, &server].map(|end| end.try_clone().unwrap()));
                let ends = [&client, &server].map(|end| end.try_clone().unwrap());
                thread::spawn(move || {
                    relay_circuit(ends, |from, to| std::io::copy(from, to).map(drop))
                });
                thread::spawn(move || {
                    relay_circuit([server, client], |from, to| answers(from, to, port))
                });
            }
        });
        relay
    }

    /// Closes the circuits, and every one that is opened before [`Self::mend`].
    pub fn cut(&self) {
        for end in self.0.lock().unwrap().open.take().into_iter().flatten() {
            let _ = end.shutdown(Shutdown::Both);
        }
    }

    /// Lets circuits through again, to `server`.
    pub fn mend(&self, server: u16) {
        *self.0.lock().unwrap() = Way {
            server,
            open: Some(Vec::new()),
        };
    }
}

/// Runs `copy` from the first end to the second until one of them is closed,
/// which closes both.
fn relay_circuit(
    [mut from, mut to]: [TcpStream; 2],
    copy: impl FnOnce(&mut TcpStream, &mut TcpStream) -> std::io::Result<()>,
) {
    let _ = copy(&mut from, &mut to);
    let _ = from.shutdown(Shutdown::Both);
    let _ = to.shutdown(Shutdown::Both);
}

/// The messages of the server, with `port` as its port in the search answers.
fn answers(from: &mut TcpStream, to: &mut TcpStream, port: u16) -> std::io::Result<()> {
    loop {
        let mut message = vec![0; 16];
        from.read_exact(&mut message)?;
        let u16_at = |m: &[u8], at: usize| u16::from_be_bytes([m[at], m[at + 1]]);
        let mut size = usize::from(u16_at(&message, 2));
        if size == 0xffff && u16_at(&message, 6) == 0 {
            message.resize(24, 0);
            from.read_exact(&mut message[16..])?;
            size = u32::from_be_bytes(message[16..20].try_into().unwrap()) as usize;
        }
        if u16_at(&message, 0) == CA_PROTO_SEARCH {
            message[4..6].copy_from_slice(&port.to_be_bytes());
        }
        let header = message.len();
        message.resize(header + size, 0);
        from.read_exact(&mut message[header..])?;
        to.write_all(&message)?;
    }
}
