//! Input lost between the end of an I/O Intr record's run and the record's
//! cycle: the cycle shows the loss, and the record listens on.

use asyn_rs::port_handle::PortHandle;
use epics_base_rs::runtime::background::DEFAULT_QUEUE_SIZE as KEPT;
use epics_base_rs::runtime::task::test_block_on;

use super::a_driver_callback_waits_for_no_record::{Ioc, ioc, wait_until};
use super::the_end_of_init_brings_io_intr_back::{driver, input, polls};

const RECORDS: &str = r#"
record(longin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") }
"#;

async fn takes(ioc: &Ioc, value: &str) {
    let line = format!("{value}\n");
    driver(ioc, move |port| input(port, &line));
    ioc.until("REC", value).await;
    ioc.until("REC.SEVR", "0").await;
}

/// `flood` calls back a line, which ends the run, and with it more than is
/// kept while the record is held.
fn listens_on(flood: impl FnOnce(&PortHandle) + Send + 'static) {
    test_block_on(async {
        let ioc = ioc("Terminator = LF; p { in \"%d\"; }", RECORDS, false, |_| {}).await;
        wait_until("the I/O Intr run", || polls(&ioc));
        takes(&ioc, "7").await;
        ioc.while_held("REC", || driver(&ioc, flood));
        ioc.until("REC.SEVR", "3").await;
        takes(&ioc, "8").await;
        takes(&ioc, "9").await;
    });
}

#[test]
fn one_line_more_than_is_kept() {
    if crate::common::ran_in_own_process() {
        return;
    }
    listens_on(|port| {
        for _ in 0..=KEPT {
            input(port, "1\n");
        }
    });
}

#[test]
fn a_flood_of_lines() {
    if crate::common::ran_in_own_process() {
        return;
    }
    listens_on(|port| {
        for _ in 0..3 * KEPT {
            input(port, "1\n");
        }
    });
}

#[test]
fn a_line_and_the_pieces_of_the_next() {
    if crate::common::ran_in_own_process() {
        return;
    }
    listens_on(|port| {
        input(port, "1\n");
        for _ in 0..KEPT {
            input(port, "0");
        }
        input(port, "\n");
    });
}
