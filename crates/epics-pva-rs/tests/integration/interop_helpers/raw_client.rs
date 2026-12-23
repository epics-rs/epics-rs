//! A PVA client that writes its own frames, for what a test must put on the
//! wire or see there exactly.

use std::io::Cursor;
use std::net::SocketAddr;
use std::time::Duration;

use epics_pva_rs::proto::{
    ByteOrder, Command, PvaHeader, ReadExt, Status, WriteExt, encode_string_into,
};
use epics_pva_rs::pvdata::FieldDesc;
use epics_pva_rs::pvdata::encode::encode_type_desc;
use fact_budget::FACT_BUDGET;
use tokio::io::{AsyncRead, AsyncReadExt, AsyncWrite, AsyncWriteExt};
use tokio::net::TcpStream;

pub const ORDER: ByteOrder = ByteOrder::Little;

pub const INIT: u8 = 0x08;

/// A validated circuit to a PVA server.
pub struct RawClient<S = TcpStream> {
    pub sock: S,
    /// Read and not yet taken as a message.
    buf: Vec<u8>,
}

/// The start of an op reply: `ioid`, `subcmd` and the status.
pub struct OpReply {
    pub ioid: u32,
    pub subcmd: u8,
    pub status: Status,
}

pub fn message(cmd: Command, payload: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    PvaHeader::application(false, ORDER, cmd.code(), payload.len() as u32).write_into(&mut out);
    out.extend_from_slice(payload);
    out
}

/// `sid`, `ioid`, `subcmd` and `body` as an op message.
pub fn op_message(cmd: Command, sid: u32, ioid: u32, subcmd: u8, body: &[u8]) -> Vec<u8> {
    let mut p = Vec::new();
    p.put_u32(sid, ORDER);
    p.put_u32(ioid, ORDER);
    p.put_u8(subcmd);
    p.extend_from_slice(body);
    message(cmd, &p)
}

/// The pvRequest `field(name)`.
pub fn request_for(name: &str) -> FieldDesc {
    let empty = || FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![].into(),
    };
    let field = FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![(name.into(), empty())].into(),
    };
    FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![("field".into(), field)].into(),
    }
}

/// `desc` on the wire, defining type `id` of the circuit's type cache.
pub fn define(id: u16, desc: &FieldDesc) -> Vec<u8> {
    let mut p = vec![0xFD];
    p.put_u16(id, ORDER);
    encode_type_desc(desc, ORDER, &mut p);
    p
}

/// A reference to type `id` of the circuit's type cache.
pub fn refer(id: u16) -> Vec<u8> {
    let mut p = vec![0xFE];
    p.put_u16(id, ORDER);
    p
}

impl RawClient {
    pub async fn connect(addr: SocketAddr) -> Self {
        let sock = TcpStream::connect(addr).await.expect("connect");
        sock.set_nodelay(true).ok();
        Self::over(sock).await
    }
}

impl<S: AsyncRead + AsyncWrite + Unpin> RawClient<S> {
    /// Validate the circuit on a connected `sock`.
    pub async fn over(sock: S) -> Self {
        let mut client = Self {
            sock,
            buf: Vec::new(),
        };
        client.next(Command::ConnectionValidation).await;
        let mut p = Vec::new();
        p.put_u32(0x10000, ORDER);
        p.put_u16(32_767, ORDER);
        p.put_u16(0, ORDER);
        encode_string_into("anonymous", ORDER, &mut p);
        client
            .write(&message(Command::ConnectionValidation, &p))
            .await;
        let validated = client.next(Command::ConnectionValidated).await;
        let status = Status::decode(&mut Cursor::new(&validated[..]), ORDER).expect("a status");
        assert!(status.is_success(), "{status:?}");
        client
    }

    pub async fn write(&mut self, bytes: &[u8]) {
        self.sock
            .write_all(bytes)
            .await
            .expect("write to the server");
    }

    /// The message at the front of `buf`, once it is there whole.
    fn take(&mut self) -> Option<(u8, Vec<u8>)> {
        let hdr = self.buf.get(..PvaHeader::SIZE)?;
        let header = PvaHeader::decode(&mut Cursor::new(hdr)).expect("a PVA header");
        let len = if header.flags.is_control() {
            0
        } else {
            header.payload_length as usize
        };
        let payload = self
            .buf
            .get(PvaHeader::SIZE..PvaHeader::SIZE + len)?
            .to_vec();
        self.buf.drain(..PvaHeader::SIZE + len);
        Some((header.command, payload))
    }

    /// The next message, its command and payload, `None` once `within` passes
    /// without one. `Err` is the server closing the circuit.
    pub async fn poll(&mut self, within: Duration) -> Result<Option<(u8, Vec<u8>)>, String> {
        let deadline = epics_base_rs::runtime::task::deadline_from_now(within);
        loop {
            if let Some(message) = self.take() {
                return Ok(Some(message));
            }
            let read = self.sock.read_buf(&mut self.buf);
            match tokio::time::timeout_at(deadline, read).await {
                Err(_) => return Ok(None),
                Ok(Ok(0)) => return Err("end of stream".into()),
                Ok(Ok(_)) => {}
                Ok(Err(e)) => return Err(e.to_string()),
            }
        }
    }

    /// The payload of the next `cmd` message.
    pub async fn next(&mut self, cmd: Command) -> Vec<u8> {
        loop {
            let (got, payload) = self
                .poll(FACT_BUDGET)
                .await
                .unwrap_or_else(|e| panic!("waiting for {cmd:?}, the server closed: {e}"))
                .unwrap_or_else(|| panic!("no {cmd:?} from the server"));
            if got == cmd.code() {
                return payload;
            }
        }
    }

    /// The next reply to an op of `cmd`.
    pub async fn next_reply(&mut self, cmd: Command) -> OpReply {
        let payload = self.next(cmd).await;
        let mut cur = Cursor::new(&payload[..]);
        let ioid = cur.get_u32(ORDER).expect("ioid");
        let subcmd = cur.get_u8().expect("subcmd");
        let status = Status::decode(&mut cur, ORDER).expect("a status");
        OpReply {
            ioid,
            subcmd,
            status,
        }
    }

    /// CREATE_CHANNEL `pv`; returns its sid.
    pub async fn create_channel(&mut self, cid: u32, pv: &str) -> u32 {
        let (sid, status) = self.ask_for_channel(cid, pv).await;
        assert!(status.is_success(), "CREATE_CHANNEL {pv}: {status:?}");
        sid
    }

    pub async fn refused_channel(&mut self, cid: u32, pv: &str) {
        let (_, status) = self.ask_for_channel(cid, pv).await;
        assert!(!status.is_success(), "CREATE_CHANNEL {pv}: {status:?}");
    }

    async fn ask_for_channel(&mut self, cid: u32, pv: &str) -> (u32, Status) {
        let mut p = Vec::new();
        p.put_u16(1, ORDER);
        p.put_u32(cid, ORDER);
        encode_string_into(pv, ORDER, &mut p);
        self.write(&message(Command::CreateChannel, &p)).await;
        let reply = self.next(Command::CreateChannel).await;
        let mut cur = Cursor::new(&reply[..]);
        assert_eq!(cur.get_u32(ORDER).expect("cid"), cid);
        let sid = cur.get_u32(ORDER).expect("sid");
        (sid, Status::decode(&mut cur, ORDER).expect("a status"))
    }
}
