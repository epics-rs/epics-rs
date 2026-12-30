//! Every thread a PVA client starts takes the band of the pvxs thread that
//! does the same work: the context's worker `PVXCTCP` at `CAServerLow`
//! (`client.cpp:1386`) for circuits, dials, search and callbacks, and the UDP
//! manager's `PVXUDP` at `CAServerLow-4` (`udp_collector.cpp:93`) for beacons.

// RTEMS-EXEC-MODEL-ALLOW(1): checked - this runs under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};

use tokio::io::{AsyncReadExt, AsyncWriteExt};

use epics_base_rs::runtime::task::{ThreadPriority, thread_report};
use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::config::Endpoint;
use epics_pva_rs::proto::{
    Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into, encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc, ScalarType};
use fact_budget::FACT_BUDGET;

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;
const PV: &str = "CONN:PV";

fn app_frame(cmd: u8, payload: Vec<u8>) -> Vec<u8> {
    let mut out = Vec::new();
    PvaHeader::application(true, ORDER, cmd, payload.len() as u32).write_into(&mut out);
    out.extend_from_slice(&payload);
    out
}

fn u32_at(p: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([p[at], p[at + 1], p[at + 2], p[at + 3]])
}

fn pv_type() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    }
}

/// Serves one circuit: CREATE_CHANNEL and GET.
async fn serve_conn(mut sock: tokio::net::TcpStream, next_sid: Arc<AtomicU32>) {
    let mut hello = Vec::new();
    PvaHeader::control(true, ORDER, ControlCommand::SetByteOrder.code(), 0).write_into(&mut hello);
    let mut p = Vec::new();
    p.put_u32(0x10000, ORDER);
    p.put_u16(32_767, ORDER);
    encode_size_into(1, ORDER, &mut p);
    encode_string_into("anonymous", ORDER, &mut p);
    hello.extend_from_slice(&app_frame(Command::ConnectionValidation.code(), p));
    if sock.write_all(&hello).await.is_err() {
        return;
    }

    let mut buf = Vec::new();
    let mut chunk = [0u8; 4096];
    loop {
        let Ok(got) = sock.read(&mut chunk).await else {
            return;
        };
        if got == 0 {
            return;
        }
        buf.extend_from_slice(&chunk[..got]);
        while buf.len() >= 8 {
            let len = u32_at(&buf, 4) as usize;
            if buf.len() < 8 + len {
                break;
            }
            let cmd = buf[3];
            let payload = buf[8..8 + len].to_vec();
            buf.drain(..8 + len);

            let reply = if cmd == Command::ConnectionValidation.code() {
                app_frame(Command::ConnectionValidated.code(), vec![0xFF])
            } else if cmd == Command::CreateChannel.code() {
                let mut p = Vec::new();
                p.put_u32(u32_at(&payload, 2), ORDER);
                p.put_u32(next_sid.fetch_add(1, Ordering::SeqCst), ORDER);
                Status::ok().write_into(ORDER, &mut p);
                app_frame(Command::CreateChannel.code(), p)
            } else if cmd == Command::Get.code() {
                let (ioid, subcmd) = (u32_at(&payload, 4), payload[8]);
                let mut p = Vec::new();
                p.put_u32(ioid, ORDER);
                p.put_u8(subcmd);
                Status::ok().write_into(ORDER, &mut p);
                if subcmd & 0x08 != 0 {
                    epics_pva_rs::pvdata::encode::encode_type_desc(&pv_type(), ORDER, &mut p);
                } else {
                    p.put_u8(0x01); // changed bitset: one byte follows
                    p.put_u8(0x02); // bit 1 = `value`
                    p.extend_from_slice(&1.0f64.to_le_bytes());
                }
                app_frame(Command::Get.code(), p)
            } else {
                continue;
            };
            if sock.write_all(&reply).await.is_err() {
                return;
            }
        }
    }
}

async fn spawn_server() -> std::net::SocketAddr {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let next_sid = Arc::new(AtomicU32::new(42));
    tokio::spawn(async move {
        while let Ok((sock, _)) = listener.accept().await {
            tokio::spawn(serve_conn(sock, next_sid.clone()));
        }
    });
    addr
}

/// Blocks until a SEARCH naming `pv` reaches `sink`, up to FACT_BUDGET.
fn await_search(sink: &std::net::UdpSocket, pv: &str) {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    let mut buf = [0u8; 2048];
    loop {
        let remaining = deadline.saturating_duration_since(std::time::Instant::now());
        assert!(!remaining.is_zero(), "no SEARCH for {pv} went out");
        sink.set_read_timeout(Some(remaining))
            .expect("read timeout");
        if let Ok(n) = sink.recv(&mut buf)
            && buf[..n].windows(pv.len()).any(|w| w == pv.as_bytes())
        {
            return;
        }
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn every_client_thread_takes_its_pvxs_band() {
    let direct = PvaClient::builder()
        .server_addr(spawn_server().await)
        .timeout(FACT_BUDGET)
        .build();
    direct.pvget(PV).await.expect("GET");
    let _connect = direct
        .connect(PV)
        .on_connect(|| {})
        .exec()
        .await
        .expect("connect");

    // Nothing answers the search, so the GET only runs it, and ends once its
    // SEARCH is out.
    let held = named_port::HeldPort::udp();
    let port = held.port;
    let sink = std::net::UdpSocket::bind("127.0.0.1:0").expect("bind the sink");
    let searching = PvaClient::builder()
        .share_udp(true)
        .addr_list(vec![Endpoint::from(sink.local_addr().expect("sink addr"))])
        .auto_addr_list(false)
        .broadcast_port(port)
        .timeout(FACT_BUDGET)
        .build();
    let get = tokio::spawn({
        let searching = searching.clone();
        async move {
            let _ = searching.pvget("NO:SUCH:PV").await;
        }
    });
    tokio::task::spawn_blocking(move || await_search(&sink, "NO:SUCH:PV"))
        .await
        .expect("join");
    get.abort();

    let worker = ThreadPriority::CaServerLow.value();
    let udp_manager = worker - 4;
    // The thread backend's executors and poller; tokio runs those as tasks.
    let expected: &[&str] = if cfg!(exec_backend) {
        &["PVAC-cb", "PVACTASK", "PVACPOLL", "PVXUDP"]
    } else {
        &["PVAC-cb", "PVXUDP"]
    };
    // A thread is in the report from when it runs, not from its start.
    let start = std::time::Instant::now();
    let threads = loop {
        let threads: Vec<_> = thread_report()
            .into_iter()
            .filter(|t| t.name().starts_with("PVAC") || t.name() == "PVXUDP")
            .collect();
        let listed = |name: &&str| threads.iter().any(|t| t.name().starts_with(name));
        if start.elapsed() > FACT_BUDGET || expected.iter().all(listed) {
            break threads;
        }
        tokio::time::sleep(std::time::Duration::from_millis(10)).await;
    };
    let wrong: Vec<_> = threads
        .iter()
        .filter(|t| {
            let band = if t.name() == "PVXUDP" {
                udp_manager
            } else {
                worker
            };
            t.epics_priority() != band
        })
        .map(|t| format!("{} at {}", t.name(), t.epics_priority()))
        .collect();
    assert!(
        wrong.is_empty(),
        "client threads off their pvxs band: {wrong:?}"
    );

    for name in expected {
        assert!(
            threads.iter().any(|t| t.name().starts_with(name)),
            "no {name} thread in {:?}",
            threads.iter().map(|t| t.name()).collect::<Vec<_>>()
        );
    }
}
