use epics_libcom_rs::runtime::stdlib::atoi;

use crate::error::{MqttError, MqttResult};

/// MQTT Quality of Service level.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum QoS {
    AtMostOnce = 0,
    #[default]
    AtLeastOnce = 1,
    ExactlyOnce = 2,
}

impl QoS {
    pub fn from_int(v: i32) -> Self {
        match v {
            0 => Self::AtMostOnce,
            2 => Self::ExactlyOnce,
            _ => Self::AtLeastOnce,
        }
    }
}

impl From<QoS> for rumqttc::QoS {
    fn from(q: QoS) -> Self {
        use rumqttc::QoS as V5;
        match q {
            QoS::AtMostOnce => V5::AtMostOnce,
            QoS::AtLeastOnce => V5::AtLeastOnce,
            QoS::ExactlyOnce => V5::ExactlyOnce,
        }
    }
}

/// MQTT driver configuration.
#[derive(Debug, Clone)]
pub struct MqttConfig {
    pub broker_host: String,
    pub broker_port: u16,
    pub client_id: String,
    pub qos: QoS,
    pub keep_alive_secs: u64,
    pub clean_session: bool,
}

impl Default for MqttConfig {
    fn default() -> Self {
        Self {
            broker_host: "localhost".into(),
            broker_port: 1883,
            client_id: "epics-mqtt".into(),
            qos: QoS::default(),
            keep_alive_secs: 20,
            clean_session: true,
        }
    }
}

impl MqttConfig {
    /// Parse a broker URL like `mqtt://host:port`, `tcp://[::1]` or just `host`;
    /// a path is ignored and the port is 1883 if absent.
    pub fn parse_broker_url(url: &str) -> MqttResult<(String, u16)> {
        let refused = |why: String| Err(MqttError::InvalidBrokerUrl(format!("\"{url}\": {why}")));
        let address = match url.split_once("://") {
            Some(("mqtt" | "tcp", address)) => address,
            Some((scheme, _)) => {
                return refused(format!("scheme \"{scheme}\" is not mqtt or tcp"));
            }
            None => url,
        };
        let address = address.split_once('/').map_or(address, |(a, _)| a);
        let (host, port) = match address.rsplit_once(':') {
            Some((_, tail)) if address.starts_with('[') && tail.contains(']') => (address, ""),
            Some(split) => split,
            None => (address, ""),
        };
        if port.is_empty() {
            return Ok((host.to_string(), 1883));
        }
        match u16::try_from(atoi(port)) {
            Ok(number) if number > 0 => Ok((host.to_string(), number)),
            _ => refused(format!("port \"{port}\" is not in 1..65535")),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_broker_url_gives_its_host_and_port() {
        for (url, host, port) in [
            ("mqtt://broker.local:1884", "broker.local", 1884),
            ("tcp://myhost:9883", "myhost", 9883),
            ("192.168.1.10:1883", "192.168.1.10", 1883),
            ("localhost", "localhost", 1883),
            ("mqtt://localhost:", "localhost", 1883),
            ("mqtt://localhost/", "localhost", 1883),
            ("mqtt://localhost:1884/", "localhost", 1884),
            ("localhost:1884/a:b/c", "localhost", 1884),
            ("mqtt://localhost/a:1885", "localhost", 1883),
            ("mqtt://localhost:1884 ", "localhost", 1884),
            ("mqtt://localhost:1", "localhost", 1),
            ("mqtt://localhost:65535", "localhost", 65535),
            ("mqtt://[::1]", "[::1]", 1883),
            ("mqtt://[::1]/a", "[::1]", 1883),
            ("mqtt://[::1]:1884", "[::1]", 1884),
            ("::1:1884", "::1", 1884),
        ] {
            let parsed = MqttConfig::parse_broker_url(url);
            assert_eq!(parsed.unwrap(), (host.to_string(), port), "{url}");
        }
    }

    #[test]
    fn a_broker_url_of_another_scheme_or_a_bad_port_is_refused() {
        for (url, named) in [
            ("ws://localhost:1884", "\"ws\""),
            ("mqtts://localhost", "\"mqtts\""),
            ("MQTT://localhost", "\"MQTT\""),
            ("://localhost", "\"\""),
            ("mqtt://localhost:0", "\"0\""),
            ("mqtt://localhost:65536", "\"65536\""),
            ("mqtt://localhost:-1", "\"-1\""),
            ("mqtt://localhost:mqtt/a", "\"mqtt\""),
            ("[::1]:x", "\"x\""),
        ] {
            let error = MqttConfig::parse_broker_url(url).unwrap_err().to_string();
            assert!(error.contains(url) && error.contains(named), "{error}");
        }
    }

    #[test]
    fn qos_from_int() {
        assert_eq!(QoS::from_int(0), QoS::AtMostOnce);
        assert_eq!(QoS::from_int(1), QoS::AtLeastOnce);
        assert_eq!(QoS::from_int(2), QoS::ExactlyOnce);
        assert_eq!(QoS::from_int(99), QoS::AtLeastOnce); // fallback
    }
}
