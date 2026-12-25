//! An update that reads the channel's options encodes that read itself:
//! nothing is allocated on the delivering thread beyond the read.

use epics_base_rs::server::pv::MonitorEvent;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::snapshot::{DisplayInfo, PropertySupport, Snapshot};
use epics_base_rs::types::{DBR_GR_DOUBLE, EpicsValue};

use super::monitor::with_live_options;

#[global_allocator]
static ALLOC: alloc_count::Counting = alloc_count::Counting;

#[test]
fn a_gr_update_allocates_nothing_beyond_the_read() {
    epics_base_rs::runtime::task::test_ioc_thread(
        a_gr_update_allocates_nothing_beyond_the_read_body,
    );
}

fn a_gr_update_allocates_nothing_beyond_the_read_body() {
    let mut read = Snapshot::new(EpicsValue::Double(1.0), 0, 0, std::time::UNIX_EPOCH);
    read.properties = PropertySupport::NUMERIC;
    read.display = Some(DisplayInfo {
        units: "mm".into(),
        precision: 3,
        upper_disp_limit: 10.0,
        ..Default::default()
    });
    let mut posted = Snapshot::new(EpicsValue::Double(2.5), 3, 1, std::time::UNIX_EPOCH);
    let event = MonitorEvent::read_log(&mut posted, EventMask::VALUE);
    let stage = super::DeliveryStage::plain();
    let mut dst = Vec::with_capacity(256);
    let (mut slot, mut log) = (None, None);
    let window = alloc_count::thread::open();
    let update = with_live_options(
        DBR_GR_DOUBLE,
        std::borrow::Cow::Owned(event),
        &mut slot,
        || Some(read),
    )
    .expect("a read");
    let delivery = update
        .prepare(&stage, 0, &mut log)
        .expect("an identity stage drops nothing");
    delivery
        .encode_dbr_into(&mut dst, DBR_GR_DOUBLE)
        .expect("encodes");
    let allocs = window.close().allocs;
    assert!(
        epics_base_rs::runtime::task::in_test_ioc_thread(),
        "counted off an IOC thread"
    );
    drop(delivery);
    assert_eq!(allocs, 0);
    assert_eq!(&dst[..4], &[0, 3, 0, 1], "the log's status and severity");
}

/// C's event task frames every update of a pass into the one `client->send`
/// buffer; a send's worth of frames staged before the writer takes them
/// allocates nothing once the buffers have their size.
#[test]
fn frames_staged_between_sends_allocate_nothing() {
    epics_base_rs::runtime::task::test_ioc_thread(
        frames_staged_between_sends_allocate_nothing_body,
    );
}

fn frames_staged_between_sends_allocate_nothing_body() {
    use super::outbox::{Credit, FrameSink, MONITOR_CREDIT, Outbox, OutboxDrain};
    use crate::protocol::{CA_MINOR_VERSION, CA_PROTO_EVENT_ADD, CaHeader};

    fn send(outbox: &Outbox, drain: &mut OutboxDrain) {
        for _ in 0..MONITOR_CREDIT {
            outbox.frame_with(16, 24, Credit::none(), |frame| {
                frame.dst().extend_from_slice(&2.5f64.to_be_bytes());
                let mut hdr = CaHeader::new(CA_PROTO_EVENT_ADD);
                hdr.set_payload_size(frame.payload_len(), 1, CA_MINOR_VERSION)
                    .ok()?;
                Some(hdr)
            });
        }
        let mut batch = drain.take();
        assert_eq!(
            batch.pieces().map(|piece| piece.len()).sum::<usize>(),
            MONITOR_CREDIT * 24
        );
        batch.written();
    }

    let (outbox, mut drain) = super::outbox::channel();
    send(&outbox, &mut drain);
    let ((), counts) = alloc_count::thread::counted(|| send(&outbox, &mut drain));
    assert_eq!(counts.allocs, 0);
}

/// A frame larger than a send is sent from the buffer it was built in, which
/// keeps its size, as C's send buffer keeps the size `casExpandSendBuffer`
/// gave it: a waveform's next update allocates nothing.
#[test]
fn a_large_frame_allocates_nothing_once_the_buffers_have_their_size() {
    epics_base_rs::runtime::task::test_ioc_thread(
        a_large_frame_allocates_nothing_once_the_buffers_have_their_size_body,
    );
}

fn a_large_frame_allocates_nothing_once_the_buffers_have_their_size_body() {
    use super::outbox::{Credit, FrameSink, Outbox, OutboxDrain};
    use crate::protocol::{CA_MINOR_VERSION, CA_PROTO_EVENT_ADD, CaHeader};
    const PAYLOAD: usize = 4 << 20;

    fn send(outbox: &Outbox, drain: &mut OutboxDrain) {
        outbox.frame_with(24, 24 + PAYLOAD, Credit::none(), |frame| {
            frame.dst().extend(std::iter::repeat_n(7u8, PAYLOAD));
            let mut hdr = CaHeader::new(CA_PROTO_EVENT_ADD);
            hdr.set_payload_size(frame.payload_len(), (PAYLOAD / 8) as u32, CA_MINOR_VERSION)
                .ok()?;
            Some(hdr)
        });
        let mut batch = drain.take();
        assert_eq!(
            batch.pieces().map(|piece| piece.len()).sum::<usize>(),
            24 + PAYLOAD
        );
        batch.written();
    }

    let (outbox, mut drain) = super::outbox::channel();
    send(&outbox, &mut drain);
    send(&outbox, &mut drain);
    let ((), counts) = alloc_count::thread::counted(|| send(&outbox, &mut drain));
    assert_eq!(counts.allocs, 0);
}
