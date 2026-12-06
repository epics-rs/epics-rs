//! The CA gateway's [`InpClient`]: its upstream CA client, as `gateAsCa.cc`
//! runs its channels on the gateway's own CA context.

use std::sync::Arc;

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::server::access_security::{InpEvent, InpReading};
use epics_base_rs::server::record::AlarmSeverity;
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::DBR_STS_DOUBLE;
use epics_ca_rs::client::{CaClient, DbrType};
use epics_ca_rs::protocol::{DBE_ALARM, DBE_VALUE, ECA_NORDACCESS};

use crate::acf_inp::{InpClient, InpSink, InpWatch};

pub struct CaInpClient {
    client: Arc<CaClient>,
}

impl CaInpClient {
    pub fn new(client: Arc<CaClient>) -> Self {
        Self { client }
    }
}

#[async_trait::async_trait]
impl InpClient for CaInpClient {
    async fn watch(&self, name: &str, sink: InpSink) -> Option<InpWatch> {
        let channel = self.client.create_channel(name);
        let sts_double = DbrType::new(DBR_STS_DOUBLE).expect("DBR_STS_DOUBLE is a buffer type");
        let subscribed = channel
            .subscribe_callback_dbr_type(DBE_VALUE | DBE_ALARM, sts_double, 1, move |update| {
                if let Some(event) = inp_event(update) {
                    sink.post(event);
                }
            })
            .await;
        match subscribed {
            Ok(monitor) => Some(Box::new(monitor)),
            Err(e) => {
                tracing::warn!(channel = name, error = %e, "gateAsCa: ca_create_subscription failed");
                None
            }
        }
    }

    fn first_readings(&self, inputs: &[(&str, bool)]) {
        report_connections(inputs);
    }
}

/// `gateAsCa`'s report at the end of its wait (gateAsCa.cc:196-223).
fn report_connections(inputs: &[(&str, bool)]) {
    for (name, _) in inputs.iter().filter(|(_, connected)| !connected) {
        epics_base_rs::epics_println!("Access security did not connect to {name}");
    }
    if !inputs.is_empty() {
        let connected = inputs.iter().filter(|(_, connected)| *connected).count();
        epics_base_rs::epics_println!(
            "Access security connected to {connected} of {} INP PVs",
            inputs.len()
        );
    }
}

/// `gateAsCa.cc` `eventCB` for one callback: a disconnect or lost read access
/// makes the input bad; any other failed status only reports.
fn inp_event(update: CaResult<Snapshot>) -> Option<InpEvent> {
    match update {
        Ok(snapshot) => Some(InpEvent::Reading(InpReading {
            value: snapshot.value.to_f64()?,
            severity: AlarmSeverity::from_u16(snapshot.alarm.severity),
        })),
        Err(CaError::Disconnected | CaError::ServerError(ECA_NORDACCESS)) => {
            Some(InpEvent::Disconnected)
        }
        Err(e) => {
            tracing::warn!(error = %e, "asCa: eventCallback error");
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use std::cell::RefCell;
    use std::io;
    use std::rc::Rc;

    use epics_base_rs::runtime::stdio::redirect_stdout;

    use super::report_connections;

    #[derive(Clone, Default)]
    struct Sink(Rc<RefCell<Vec<u8>>>);

    impl io::Write for Sink {
        fn write(&mut self, b: &[u8]) -> io::Result<usize> {
            self.0.borrow_mut().extend_from_slice(b);
            Ok(b.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    fn stdout_of(inputs: &[(&str, bool)]) -> String {
        let sink = Sink::default();
        redirect_stdout(sink.clone(), || report_connections(inputs));
        String::from_utf8(sink.0.take()).unwrap()
    }

    #[test]
    fn the_connection_report_prints_gate_as_ca_s_lines() {
        assert_eq!(
            stdout_of(&[("AS:a", true), ("AS:b", false), ("AS:a", true)]),
            "Access security did not connect to AS:b\n\
             Access security connected to 2 of 3 INP PVs\n"
        );
        assert_eq!(stdout_of(&[]), "", "no INP, no report");
    }

    /// `gateAsCa.cc` `eventCB` makes the input bad on a disconnect or lost
    /// read access, and only reports any other failed status.
    #[test]
    fn a_disconnect_or_lost_read_access_makes_the_input_bad() {
        use epics_base_rs::error::CaError;
        use epics_base_rs::error::eca::{ECA_GETFAIL, ECA_NORDACCESS};
        use epics_base_rs::server::access_security::InpEvent;

        use super::inp_event;

        assert_eq!(
            inp_event(Err(CaError::Disconnected)),
            Some(InpEvent::Disconnected)
        );
        assert_eq!(
            inp_event(Err(CaError::ServerError(ECA_NORDACCESS))),
            Some(InpEvent::Disconnected)
        );
        assert_eq!(inp_event(Err(CaError::ServerError(ECA_GETFAIL))), None);
    }
}
