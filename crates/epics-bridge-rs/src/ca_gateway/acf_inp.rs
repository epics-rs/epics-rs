//! The CA gateway's [`InpClient`]: its upstream CA client, as `gateAsCa.cc`
//! runs its channels on the gateway's own CA context.

use std::sync::Arc;

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::server::access_security::{InpEvent, InpReading};
use epics_base_rs::server::record::AlarmSeverity;
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::DBR_STS_DOUBLE;
use epics_ca_rs::client::{CaClient, DbrType};
use epics_ca_rs::protocol::{DBE_ALARM, DBE_VALUE, ECA_DISCONN, ECA_NORDACCESS};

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
}

/// `gateAsCa.cc` `eventCB` for one callback: a disconnect or lost read access
/// makes the input bad; any other failed status only reports.
fn inp_event(update: CaResult<Snapshot>) -> Option<InpEvent> {
    match update {
        Ok(snapshot) => Some(InpEvent::Reading(InpReading {
            value: snapshot.value.to_f64()?,
            severity: AlarmSeverity::from_u16(snapshot.alarm.severity),
        })),
        Err(CaError::ServerError(ECA_DISCONN | ECA_NORDACCESS)) => Some(InpEvent::Disconnected),
        Err(e) => {
            tracing::warn!(error = %e, "asCa: eventCallback error");
            None
        }
    }
}
