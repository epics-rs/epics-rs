//! A message through `runtime::answered` allocates nothing while no more wait
//! in the queue than its first buffer holds, and a burst's buffer is not grown
//! again by the next burst of that size.

use alloc_count::thread::counted;
use epics_libcom_rs::runtime::answered;

#[test]
fn a_message_allocates_nothing() {
    let (tx, mut rx) = answered::channel::<[u64; 8]>();
    let ((), counts) = counted(|| {
        for waiting in (1..=32).cycle().take(1000) {
            (0..waiting).for_each(|n| tx.send([n; 8]).unwrap());
            (0..waiting).for_each(|n| assert_eq!(rx.try_recv(), Ok([n; 8])));
        }
    });
    assert_eq!((counts.allocs, counts.frees), (0, 0));

    let mut burst = || {
        let (sent, counts) = counted(|| (0..200).try_for_each(|n| tx.send([n; 8])));
        sent.unwrap();
        while rx.try_recv().is_ok() {}
        counts.allocs
    };
    assert_eq!((burst(), burst()), (3, 0));
}
