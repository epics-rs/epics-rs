//! The client of a test whose server runs beside it.

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::server_native::PvaServer;
use fact_budget::FACT_BUDGET;

/// [`PvaServer::client_config`] with an operation limit that outlasts a
/// machine at a standstill. It stays below the 40 s after which the client
/// gives up a silent circuit and asks again: a reply the server never sent
/// must end the operation, not come from a second circuit.
pub(crate) fn client_of(server: &PvaServer) -> PvaClient {
    PvaClient::builder()
        .server_addr(server.tcp_addr())
        .timeout(FACT_BUDGET / 2)
        .build()
}
