# Record templates of epics-modbus-rs

The templates of the EPICS modbus module's `modbusApp/Db`. Macros most of them
share: `P` and `R` (record name), `PORT` (the port of `drvModbusAsynConfigure`),
`OFFSET` (register or coil, counted from the port's start address) and `SCAN`
(`I/O Intr` on a port that polls; in `statistics.template` a period such as
`10 second`, `I/O Intr` is not valid there).

The text after a link's `@asyn(PORT OFFSET)` is one of these:

- `MODBUS_DATA`, or nothing: the port's own data type.
- A data type, for this record only:
  - `INT16`, `INT16SM`, `UINT16`, `BCD_SIGNED`, `BCD_UNSIGNED`
  - `INT32`, `UINT32`, `INT64`, `UINT64`, `FLOAT32` or `FLOAT64`, followed by
    `_LE`, `_LE_BS`, `_BE` or `_BE_BS`
  - `STRING` or `ZSTRING`, followed by `_HIGH`, `_LOW`, `_HIGH_LOW` or
    `_LOW_HIGH`; `=N` behind it limits the length, the terminating zero
    counted: `STRING_HIGH=6` reads five characters.
- `MODBUS_READ` (`poll_trigger.template`): a put reads the port now, and is done
  when the read is; C only starts it.
- `POLL_DELAY` (`poll_delay.template`): the poll time in seconds.
- `READ_OK`, `WRITE_OK`, `IO_ERRORS`, `LAST_IO_TIME`, `MAX_IO_TIME`,
  `ENABLE_HISTOGRAM`, `READ_HISTOGRAM`, `HISTOGRAM_BIN_TIME`,
  `HISTOGRAM_TIME_AXIS` (`statistics.template`).
