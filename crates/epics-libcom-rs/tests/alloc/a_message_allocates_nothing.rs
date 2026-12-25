//! A channel allocates nothing for the messages in it while they are 16 at
//! most, nor to count them, and gives back what it allocated for more.

use std::task::{Context, Waker};

use alloc_count::thread::counted;
use epics_libcom_rs::runtime::sync::mpsc::unbounded_channel;

#[test]
fn up_to_16_allocate_nothing_and_a_burst_gives_its_memory_back() {
    let (tx, mut rx) = unbounded_channel::<[u64; 8]>();
    let mut turn = |messages: u64| {
        let ((), counts) = counted(|| {
            for waits in [true, false, true] {
                if waits {
                    let mut cx = Context::from_waker(Waker::noop());
                    assert!(rx.poll_recv(&mut cx).is_pending());
                }
                (0..messages).for_each(|n| tx.send([n; 8]).unwrap());
                for n in 0..messages {
                    assert_eq!(rx.len() as u64, messages - n);
                    assert_eq!(rx.try_recv(), Ok([n; 8]));
                }
            }
        });
        (counts.allocs, counts.frees)
    };
    for messages in [1, 16] {
        assert_eq!(turn(messages), (0, 0), "{messages} at a time");
    }
    let (allocated, freed) = turn(200);
    assert_eq!(allocated, freed);
    assert!((1..=3 * 184).contains(&allocated), "{allocated}");
}
