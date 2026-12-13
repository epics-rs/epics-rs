//! C `caPutLogClient.c`: the log servers every line goes to, one
//! [`LogClient`] each.

use std::net::SocketAddr;
use std::sync::{Arc, Mutex};

use epics_libcom_rs::runtime::log::{ErrlogSevEnum, errlog_sev_printf};
use epics_libcom_rs::runtime::log_client::LogClient;
use epics_libcom_rs::runtime::socket::a_to_ip_addr;
use epics_libcom_rs::runtime::stdio::with_stderr;

use crate::{CA_PUT_LOG_ERROR, CA_PUT_LOG_SUCCESS};

/// C `EPICS_CA_PUT_LOG_ADDR` (`caPutLogClient.c:46`), default empty.
pub const EPICS_CA_PUT_LOG_ADDR: &str = "EPICS_CA_PUT_LOG_ADDR";

/// `caPutLogClientInit`'s `default_port` (`caPutLogClient.c:88`), which is
/// also `CaPutJsonLogTask::default_port` (`caPutJsonLogTask.h:72`).
const DEFAULT_PORT: u16 = 7011;

struct ClientItem {
    /// The token as given, which a repeat is compared against.
    addr: Vec<u8>,
    client: Arc<LogClient>,
}

/// C `caPutLogClients` (`caPutLogClient.c:48-53`).
pub struct Clients {
    list: Mutex<Vec<ClientItem>>,
}

static CLIENTS: Clients = Clients::new();

/// The process's list, which C keeps in a file static.
pub fn clients() -> &'static Clients {
    &CLIENTS
}

impl Default for Clients {
    fn default() -> Self {
        Self::new()
    }
}

impl Clients {
    pub const fn new() -> Self {
        Self {
            list: Mutex::new(Vec::new()),
        }
    }

    /// The clients not stopped by an exit run; a stopped one is dropped, so
    /// its address is made again as `iocLogInit` makes its client again.
    fn list(&self) -> std::sync::MutexGuard<'_, Vec<ClientItem>> {
        let mut list = self.list.lock().unwrap_or_else(|e| e.into_inner());
        list.retain(|c| c.client.is_live());
        list
    }

    /// C `caPutLogClientInit` (`caPutLogClient.c:84-144`): a client for each
    /// whitespace-separated address not already configured. With no address
    /// it keeps the clients it has, else reads [`EPICS_CA_PUT_LOG_ADDR`].
    pub fn init(&self, addr_str: Option<&[u8]>) -> i32 {
        let env;
        let addr_str = match addr_str {
            Some(s) if !s.is_empty() => Some(s),
            _ => {
                if !self.list().is_empty() {
                    return CA_PUT_LOG_SUCCESS;
                }
                env = epics_libcom_rs::runtime::env::get(EPICS_CA_PUT_LOG_ADDR)
                    .map(|v| v.to_string_lossy().into_owned().into_bytes());
                env.as_deref().filter(|v| !v.is_empty())
            }
        };
        let Some(addr_str) = addr_str else {
            errlog_sev_printf(
                ErrlogSevEnum::Major,
                "caPutLog: server address not specified\n",
            );
            return CA_PUT_LOG_ERROR;
        };

        for token in tokens(addr_str) {
            let shown = String::from_utf8_lossy(token);
            match self.add(token) {
                Added::New => {}
                Added::Repeated => {
                    stderr_line(format!("caPutLog: address {shown} already configured\n"))
                }
                Added::BadAddress => {
                    stderr_line(format!("caPutLog: bad address or host name {shown}\n"))
                }
                Added::NoClient => {
                    stderr_line(format!("caPutLog: cannot create logClient {shown}\n"))
                }
            }
        }
        if self.is_empty() {
            CA_PUT_LOG_ERROR
        } else {
            CA_PUT_LOG_SUCCESS
        }
    }

    /// A client for one address token, unless one is configured already:
    /// the part of `caPutLogClientInit` (`caPutLogClient.c:112-138`) and of
    /// `configureServerLogging` (`caPutJsonLogTask.cpp:253-285`) that each
    /// reports in words of its own.
    pub(crate) fn add(&self, token: &[u8]) -> Added {
        let mut list = self.list();
        if list.iter().any(|c| c.addr == token) {
            return Added::Repeated;
        }
        let Some((addr, _)) = std::str::from_utf8(token)
            .ok()
            .and_then(|t| a_to_ip_addr(t, DEFAULT_PORT))
        else {
            return Added::BadAddress;
        };
        let Some(client) = LogClient::create(SocketAddr::V4(addr)) else {
            return Added::NoClient;
        };
        list.push(ClientItem {
            addr: token.to_vec(),
            client,
        });
        Added::New
    }

    pub fn is_empty(&self) -> bool {
        self.list().is_empty()
    }

    /// C `caPutLogClientSend` (`caPutLogClient.c:149-157`).
    pub fn send(&self, message: &[u8]) {
        for c in self.list().iter() {
            c.client.send(message);
        }
    }

    /// C `caPutLogClientFlush` (`caPutLogClient.c:58-66`).
    pub fn flush(&self) {
        for c in self.list().iter() {
            c.client.flush();
        }
    }

    /// C `caPutLogClientShow` (`caPutLogClient.c:71-79`): what
    /// `logClientShow` prints for each client.
    pub fn show(&self, level: u32) -> Vec<u8> {
        self.list()
            .iter()
            .flat_map(|c| c.client.show(level))
            .collect()
    }
}

/// What [`Clients::add`] did with an address.
pub(crate) enum Added {
    New,
    Repeated,
    /// `aToIPAddr` failed.
    BadAddress,
    /// `logClientCreate` failed.
    NoClient,
}

/// The address tokens of a list, split as `strtok_r(.., " \t\n\r", ..)`.
pub(crate) fn tokens(list: &[u8]) -> impl Iterator<Item = &[u8]> {
    list.split(|b| b" \t\n\r".contains(b))
        .filter(|t| !t.is_empty())
}

/// C `fprintf(stderr, ...)` under `epicsStdio.h`: the thread's stderr.
pub(crate) fn stderr_line(line: String) {
    with_stderr(|e| {
        let _ = e.write_all(line.as_bytes());
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use fact_budget::FACT_BUDGET;
    use std::io::{BufRead, BufReader, Write};
    use std::net::TcpListener;

    fn listener() -> (TcpListener, u16) {
        let l = TcpListener::bind("127.0.0.1:0").expect("bind");
        let port = l.local_addr().expect("addr").port();
        (l, port)
    }

    fn read_line(l: &TcpListener) -> Vec<u8> {
        let (s, _) = l.accept().expect("accept");
        s.set_read_timeout(Some(FACT_BUDGET)).expect("timeout");
        let mut line = Vec::new();
        BufReader::new(s)
            .read_until(b'\n', &mut line)
            .expect("read");
        line
    }

    #[test]
    fn every_configured_server_receives_each_line() {
        let (a, pa) = listener();
        let (b, pb) = listener();
        let clients = Clients::new();
        let addrs = format!("127.0.0.1:{pa}\t127.0.0.1:{pb}");
        assert_eq!(clients.init(Some(addrs.as_bytes())), CA_PUT_LOG_SUCCESS);
        clients.send(b"one line\n");
        assert_eq!(read_line(&a), b"one line\n");
        assert_eq!(read_line(&b), b"one line\n");
    }

    #[test]
    fn a_repeated_address_is_reported_and_kept_once() {
        let (_l, port) = listener();
        let clients = Clients::new();
        let addr = format!("127.0.0.1:{port}");
        assert_eq!(clients.init(Some(addr.as_bytes())), CA_PUT_LOG_SUCCESS);

        let err = Arc::new(Mutex::new(Vec::new()));
        let status =
            epics_libcom_rs::runtime::stdio::redirect_stderr(SharedBuf(Arc::clone(&err)), || {
                clients.init(Some(addr.as_bytes()))
            });
        assert_eq!(status, CA_PUT_LOG_SUCCESS);
        // caPutLogClient.c:115-117.
        assert_eq!(
            String::from_utf8_lossy(&err.lock().unwrap()),
            format!("caPutLog: address {addr} already configured\n")
        );
        // logClient.c:522-528, once.
        let shown = String::from_utf8(clients.show(0)).unwrap();
        assert_eq!(shown.matches("log server at").count(), 1, "{shown}");
        assert!(
            shown.ends_with(&format!(" log server at '{addr}'\n")),
            "{shown}"
        );
    }

    #[test]
    fn with_clients_an_empty_address_keeps_them() {
        let (_l, port) = listener();
        let clients = Clients::new();
        let addr = format!("127.0.0.1:{port}");
        assert_eq!(clients.init(Some(addr.as_bytes())), CA_PUT_LOG_SUCCESS);
        // caPutLogClient.c:97-98: no address, clients exist, nothing read.
        assert_eq!(clients.init(Some(b"")), CA_PUT_LOG_SUCCESS);
        assert_eq!(clients.init(None), CA_PUT_LOG_SUCCESS);
        let shown = String::from_utf8(clients.show(0)).unwrap();
        assert_eq!(shown.matches("log server at").count(), 1, "{shown}");
    }

    /// An exit run stops every client, as C's `logClientDestroy` does; a
    /// later init for the same address makes its client again, as a later
    /// `iocLogInit` does, instead of keeping the stopped one.
    #[test]
    fn an_init_after_an_exit_run_makes_a_stopped_client_again() {
        if own_process::rerun_with_env::<Option<&str>>(&[]) {
            return;
        }
        let (server, port) = listener();
        let clients = Clients::new();
        let addr = format!("127.0.0.1:{port}");
        assert_eq!(clients.init(Some(addr.as_bytes())), CA_PUT_LOG_SUCCESS);
        let _first = server.accept().expect("accept");
        epics_libcom_rs::runtime::exit::call_at_exits();

        let err = Arc::new(Mutex::new(Vec::new()));
        let status =
            epics_libcom_rs::runtime::stdio::redirect_stderr(SharedBuf(Arc::clone(&err)), || {
                clients.init(Some(addr.as_bytes()))
            });
        assert_eq!(status, CA_PUT_LOG_SUCCESS);
        assert_eq!(String::from_utf8_lossy(&err.lock().unwrap()), "");
        clients.send(b"after the exit\n");
        assert_eq!(read_line(&server), b"after the exit\n");
    }

    struct SharedBuf(Arc<Mutex<Vec<u8>>>);

    impl Write for SharedBuf {
        fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
            self.0.lock().unwrap().extend_from_slice(buf);
            Ok(buf.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }
}
