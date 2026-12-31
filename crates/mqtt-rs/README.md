# mqtt-rs

MQTT v5 client driver for EPICS records: input records follow topics of a
broker, output records publish to them. A port of
[epicsMQTT](https://github.com/epics-modules/mqtt)'s `drvMqtt` onto asyn-rs.

## Usage

```toml
[dependencies]
asyn-rs = { version = "0.38", features = ["epics"] }
epics-base-rs = "0.38"
epics-ca-rs = "0.38"
mqtt-rs = { version = "0.38", features = ["ioc"] }
```

`ioc` (off by default) adds the st.cmd commands. An IOC with them:

```rust
use epics_ca_rs::server::{ioc_app::IocApplication, run_ca_ioc_app};

#[epics_base_rs::epics_main]
async fn main() -> epics_base_rs::error::CaResult<()> {
    let handle = epics_base_rs::runtime::task::runtime_handle();
    let mut app = IocApplication::new();
    app = asyn_rs::adapter::register_asyn_device_support(app);
    app = mqtt_rs::ioc::register_mqtt_commands(app, handle);
    app = mqtt_rs::z2m::register_z2m_commands(app);
    run_ca_ioc_app(app.startup_script("st.cmd")).await
}
```

`st.cmd`:

```
mqttDriverConfigure("MQTT1", "mqtt://broker:1883", "my-ioc", 1, "IOC:MQTT:Connected")
dbLoadRecords("sensors.db")
iocInit()
```

`sensors.db`:

```
record(ai, "ROOM:Humidity") {
    field(DTYP, "asynFloat64")
    field(INP,  "@asyn(MQTT1) JSON:FLOAT sensors/environment humidity")
    field(SCAN, "I/O Intr")
}
```

## Commands

`mqttDriverConfigure portName brokerUrl clientId [qos] [connPvName]`

- `brokerUrl` is `host`, `host:port`, `mqtt://host:port` or `tcp://host:port`;
  the port is 1883 if absent. There is no TLS and no user name or password.
- `qos` is 0, 1 or 2, and 0 if absent.
- `connPvName` creates a `bi` record that is 1 while the broker is connected
  and 0 with a MAJOR alarm otherwise.

A put while the broker is not connected fails; it is not kept for later.

Six commands create the topics and records of a Zigbee2MQTT device. They take
`portName prefix devName mqttTopic` and must stand **before**
`mqttDriverConfigure`; after it, `SetState` no longer turns `1`, `on` or `true`
into `ON` and `0`, `off` or `false` into `OFF`.

| Command | Records `<prefix><devName>:…` |
|---|---|
| `mqttZ2mPlug` | `Power`, `Energy`, `DevTemp`, `State`, `SetState` |
| `mqttZ2mLight` | `Brightness`, `ColorTemp`, `State`, `SetState`, `SetBright` |
| `mqttZ2mSwitch` | `State`, `SetState` |
| `mqttZ2mTempSensor` | `Temp`, `Hum`, `Batt` |
| `mqttZ2mMotion` | `Occ`, `Batt` |
| `mqttZ2mRemote2` | `Act`, `Batt` |

## Topic addresses

The text after `@asyn(PORT)` is `FLAT:TYPE topic` or `JSON:TYPE topic field`.
Topics have no wildcards.

| `TYPE` | `DTYP` |
|---|---|
| `INT` | `asynInt32` |
| `FLOAT` | `asynFloat64` |
| `DIGITAL` | `asynUInt32Digital` |
| `STRING` | `asynOctetRead`, `asynOctetWrite` |
| `INTARRAY` | `asynInt32ArrayIn`, `asynInt32ArrayOut` |
| `FLOATARRAY` | `asynFloat64ArrayIn`, `asynFloat64ArrayOut` |

- `FLAT` takes the whole payload as the value; an array is `1,2,3` or `1 2 3`.
- `JSON` reads the key named `field` at any depth. The search goes through the
  keys in alphabetical order, not in the message's:
  `{"value":1,"data":{"value":2}}` gives 2 for `value`.
- `a.b` is one key on a read, but a write publishes `{"a":{"b":value}}`.
- A `JSON` topic with spaces stands in double quotes, escaped in the link:
  `JSON:FLOAT \"zigbee2mqtt/living room plug\" power`.

## Messages

Errors appear on the console as the port's asyn trace. To see connects,
subscriptions and publishes too:

```
asynSetTraceMask("MQTT1", 0, "ERROR|DRIVER")
```

## Links

- [API documentation](https://docs.rs/mqtt-rs)
- [mqtt-ioc](../../examples/mqtt-ioc/), an example IOC with both kinds of records
