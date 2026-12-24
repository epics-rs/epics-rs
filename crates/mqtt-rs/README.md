# mqtt-rs

MQTT driver for [epics-rs](https://github.com/epics-rs/epics-rs) — publish/subscribe MQTT topics as EPICS records.

An asyn PortDriver that bridges MQTT brokers to the EPICS record layer. Incoming MQTT messages update PVs via I/O Intr scanning; EPICS output record writes are published to the broker.

A port of [epicsMQTT](https://github.com/epics-modules/mqtt)'s `drvMqtt` (C++ on autoparamDriver + Paho; revision `278a6a4`, the tree has no tags) onto asyn-rs and rumqttc.

## Features

- **Generic MQTT** — works with any MQTT broker and topic structure
- **FLAT payloads** — single values: `INT`, `FLOAT`, `DIGITAL`, `STRING`, `INTARRAY`, `FLOATARRAY`
- **JSON payloads** — an inbound field is found by its whole key at any depth
  (C `findJsonField`'s sorted-key search); a write publishes the value under
  the key, a dotted key building nested objects
- **Bidirectional** — input records subscribe, output records publish
- **Auto-reconnect** — rumqttc handles broker reconnection transparently
- **Connection status PV** — bi record with alarm on disconnect; tracked via ConnAck *and* inbound activity (Publish / PingResp) so the PV cannot get stuck at 0 after a recoverable rumqttc error
- **Zigbee2MQTT builders** — optional device type builders for Z2M (Plug, Light, Switch, TempSensor, Motion, Remote)

## Topic Address Format

Records reference MQTT topics through the asyn drvInfo string:

```
FORMAT:TYPE topic/name [json_field]
```

| Field | Values |
|-------|--------|
| FORMAT | `FLAT`, `JSON` |
| TYPE | `INT`, `FLOAT`, `DIGITAL`, `STRING`, `INTARRAY`, `FLOATARRAY` |
| topic | MQTT topic (no wildcards; FLAT takes the rest of the line, JSON a topic with spaces in double quotes) |
| json_field | JSON key, matched whole, never split on `.` (required for JSON) |

Examples:
```
FLAT:FLOAT sensors/temperature
FLAT:INT   sensors/counter
FLAT:STRING device/status
JSON:FLOAT sensors/environment humidity
JSON:INT   sensors/data value
```

## Generic MQTT Usage

For any MQTT broker and topic structure — no Z2M dependency.

### Database (.db file)

```
record(ai, "$(P)Temperature") {
    field(DTYP, "asynFloat64")
    field(INP,  "@asyn($(PORT)) FLAT:FLOAT sensors/temperature")
    field(SCAN, "I/O Intr")
    field(EGU,  "degC")
    field(PREC, "2")
}

record(ao, "$(P)Setpoint") {
    field(DTYP, "asynFloat64")
    field(OUT,  "@asyn($(PORT)) FLAT:FLOAT actuators/setpoint")
}

record(ai, "$(P)Humidity") {
    field(DTYP, "asynFloat64")
    field(INP,  "@asyn($(PORT)) JSON:FLOAT sensors/environment humidity")
    field(SCAN, "I/O Intr")
}
```

### Startup Script

```bash
# Create driver with optional connection status PV.
# No topics are pre-declared: each record creates its topic on demand when it
# binds during iocInit (C parity with Autoparam::Driver).
mqttDriverConfigure("MQTT1", "mqtt://localhost:1883", "epics-client", 1, "TEST:MQTT:Connected")

# Load records — their INP/OUT links carry the topic addresses
dbLoadRecords("db/mqtt.db", "P=TEST:,PORT=MQTT1")

iocInit()
```

### IOC Binary

The iocsh commands and the device-support binding are behind the `ioc`
feature, which is **not** on by default: `mqtt-rs = { version = "0.36",
features = ["ioc"] }`.

```rust
use mqtt_rs::ioc::register_mqtt_commands;

let handle = epics_base_rs::runtime::task::runtime_handle();

let mut app = IocApplication::new();
app = asyn_rs::adapter::register_asyn_device_support(app);
app = register_mqtt_commands(app, handle);

// The `_app` entry point runs C's `rsrvRegistrar` before the script.
epics_ca_rs::server::run_ca_ioc_app(app.startup_script("st.cmd")).await
```

## Zigbee2MQTT Builders

Optional device type builders that auto-register topics AND create EPICS records — no `.db` file needed. Each builder knows the Z2M JSON payload structure for its device type.

Z2M-specific behavior:
- ON/OFF normalization on `/set state` topics: `"1"`/`"on"`/`"true"` → `"ON"`, `"0"`/`"off"`/`"false"` → `"OFF"`
- This normalization only applies to Z2M builder topics, not generic MQTT topics

### Startup Script (Z2M)

```bash
mqttZ2mPlug("MQTT1",       "TEST:MQTT:", "LR:Plug",     "zigbee2mqtt/living room plug")
mqttZ2mTempSensor("MQTT1", "TEST:MQTT:", "LR:Sens",     "zigbee2mqtt/living room sensor")
mqttZ2mLight("MQTT1",      "TEST:MQTT:", "Desk",        "zigbee2mqtt/desk light")
mqttZ2mSwitch("MQTT1",     "TEST:MQTT:", "Bath:Light",  "zigbee2mqtt/bathroom light")
mqttZ2mMotion("MQTT1",     "TEST:MQTT:", "ENT:Motion",  "zigbee2mqtt/entrance motion")
mqttZ2mRemote2("MQTT1",    "TEST:MQTT:", "Bath:Sw",     "zigbee2mqtt/bathroom switch")

mqttDriverConfigure("MQTT1", "mqtt://localhost:1883", "epics-mqtt", 1, "TEST:MQTT:Connected")

iocInit()
```

### Z2M Device Types

| Command | Records Created | Fields |
|---------|----------------|--------|
| `mqttZ2mPlug` | ai, ai, longin, stringin, stringout | power, energy, device_temp, state, set_state |
| `mqttZ2mTempSensor` | ai, ai, longin | temperature, humidity, battery |
| `mqttZ2mLight` | longin, longin, stringin, stringout, longout | brightness, color_temp, state, set_state, set_brightness |
| `mqttZ2mSwitch` | stringin, stringout | state, set_state |
| `mqttZ2mMotion` | stringin, longin | occupancy, battery |
| `mqttZ2mRemote2` | stringin, longin | action, battery |

### IOC Binary (with Z2M)

```rust
use mqtt_rs::ioc::register_mqtt_commands;
use mqtt_rs::z2m::register_z2m_commands;

let mut app = IocApplication::new();
app = asyn_rs::adapter::register_asyn_device_support(app);
app = register_mqtt_commands(app, handle);
app = register_z2m_commands(app);  // adds mqttZ2m* commands
```

## iocsh Commands

### Core

| Command | Arguments | Description |
|---------|-----------|-------------|
| `mqttDriverConfigure` | `portName brokerUrl clientId [qos] [connPvName]` | Create driver, connect to broker |

`brokerUrl` is `[mqtt://|tcp://]host[:port]`, port 1883 if absent; a path after it is ignored. Any other scheme, and a port that is not a number in 1..65535, is refused with an error line and creates no port.

### Z2M Builders

| Command | Arguments | Description |
|---------|-----------|-------------|
| `mqttZ2mPlug` | `port prefix dev topic` | Smart plug (power/energy/temp/state) |
| `mqttZ2mTempSensor` | `port prefix dev topic` | Temp/humidity sensor |
| `mqttZ2mLight` | `port prefix dev topic` | Dimmable light |
| `mqttZ2mSwitch` | `port prefix dev topic` | On/off switch |
| `mqttZ2mMotion` | `port prefix dev topic` | Motion sensor |
| `mqttZ2mRemote2` | `port prefix dev topic` | 2-button remote |

**QoS values:** 0 = at most once (an omitted `qos`, as in C), 1 = at least once, 2 = exactly once

## Supported Record Types

| asyn Interface | FLAT Types | JSON Types | Direction |
|---------------|------------|------------|-----------|
| asynInt32 | `FLAT:INT` | `JSON:INT` | Read / Write |
| asynFloat64 | `FLAT:FLOAT` | `JSON:FLOAT` | Read / Write |
| asynUInt32Digital | `FLAT:DIGITAL` | `JSON:DIGITAL` | Read / Write |
| asynOctet | `FLAT:STRING` | `JSON:STRING` | Read / Write |
| asynInt32Array | `FLAT:INTARRAY` | `JSON:INTARRAY` | Read / Write |
| asynFloat64Array | `FLAT:FLOATARRAY` | `JSON:FLOATARRAY` | Read / Write |

## Connection Status PV

`mqttDriverConfigure`'s optional 5th argument creates a `bi` record wired to an
internal `_MQTT_CONNECTED` asyn parameter:

```
mqttDriverConfigure("MQTT1", "mqtt://broker:1883", "clientId", 1, "TEST:MQTT:Connected")
```

The record is defined with `ZNAM="Disconnected"`, `ONAM="Connected"`, and
`ZSV="MAJOR"` (disconnect raises a MAJOR alarm). The driver flips the
underlying value based on the MQTT event stream:

| Event | Connected PV |
|-------|--------------|
| `Incoming::ConnAck` (fresh handshake / every reconnect) | `1` |
| `Incoming::Publish` (subscribed topic message) — when flag is `0` | `1` |
| `Incoming::PingResp` (keep-alive response) — when flag is `0` | `1` |
| `eventloop.poll()` returns `Err(_)` (any `ConnectionError`) | `0` |

Publish/PingResp fallbacks exist because some `rumqttc` errors are recoverable
state errors (e.g. packet-id collision) that return `Err` *without* tearing
down the TCP/MQTT session. Without these fallbacks the PV would latch at `0`
even while data keeps flowing. Any subsequent proof-of-life packet (a
subscribed Publish, a PingResp to the keep-alive heartbeat) will automatically
restore the PV to `1`.

## Logging

Driver diagnostics go through the port's asyn trace, with C `drvMqtt`'s text
and masks, so `asynSetTraceMask` / `asynSetTraceFile` govern them:

| Event | Mask | Message |
|-------|------|---------|
| Live session lost | `ERROR` | `MqttDriver::onDisconnectCb: Connection lost. Reconnecting...` |
| Before that line, when the session ended on a DISCONNECT of the broker or an error of the protocol, not on the loss of the TCP connection or a broker gone silent | `ERROR` | `MqttDriver: MQTT session ended: <cause>` |
| Boot connect failed: every attempt while the address lookup, `socket()` or `connect()` fails at once (`<error>` empty), else only the first, with paho's `TCP/TLS connect failure`, `TCP connect completion failure`, `TCP connect timeout`, `CONNACK return code` or `Received disconnect`; subscribe or publish failed | `ERROR` | `MqttDriver::onFailCb: MQTT Operation error: 'Error: <error>\n'` |
| Broker refused a subscribe or publish (SUBACK/PUBACK/PUBREC/PUBCOMP reason ≥ 0x80); the session stays up | `ERROR` | `MqttDriver::onFailCb: MQTT Operation error: 'Error: \n'` |
| A subscribe or publish written and still unacked when its session ends, on a loss (before the `onDisconnectCb` line) or at the exit disconnect; one not yet written waits for the next session, as paho's command queue keeps it | `ERROR` | `MqttDriver::onFailCb: MQTT Operation error: 'Error: \n'` |
| ConnAck after a loss, or after a boot failure met once the connect was in flight | `ERROR\|DRIVER` | `MqttDriver::onConnectCb: Reconnected.` |
| Every ConnAck | `DRIVER` | `MqttDriver::onConnectCb: Connected to broker` |
| SUBACK granted / PUBLISH acked (QoS 0: written, QoS 1: PUBACK, QoS 2: PUBCOMP) | `DRIVER` | `MqttDriver::onSubscribeCb: Subscribed to topic '<t>'` / `MqttDriver::onPublishCb: Published to topic '<t>'` |
| Inbound payload a record cannot take | `ERROR` | `MqttDriver::onMessageCb: ...` |
| Write failed | `ERROR` | `MqttDriver::<x>Write: Failed to set value for topic '<t>': ...` |

The `\n` in the `onFailCb` rows is the newline paho ends its error text with
(`mqttClient.cpp:167`): the closing quote opens the next line, as in C.

The Connected PV recovery path (`MQTT {Publish,PingResp} received while
Connected=0 — restoring Connected=1`) and the shutdown lines are `tracing`
events at `debug`/`info`; they are silent unless your binary installs a
subscriber, as the `mqtt-ioc` example does.

## Dependencies

- [rumqttc-v5-next](https://crates.io/crates/rumqttc-v5-next) — async MQTT v5 client
- [serde_json](https://crates.io/crates/serde_json) — JSON parsing
- [asyn-rs](../asyn-rs/) — PortDriver framework
- epics-base-rs, epics-ca-rs — the record and iocsh side, `ioc` feature only

## Examples

- [`examples/mqtt-ioc/`](../../examples/mqtt-ioc/) — Z2M device builders demo
- [`examples/mqtt-ioc/db/mqtt.db`](../../examples/mqtt-ioc/db/mqtt.db) — generic MQTT records (no Z2M)
