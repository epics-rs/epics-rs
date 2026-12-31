# pvxs golden bytes

`capture.cpp` prints the bytes pvxs's own encoder writes, one `key=hex` line
per fixture. `fixtures.txt` holds them for the `wire_golden_pvxs` tests, which
read them with `golden(key)`.

To capture again, with `PVXS_HOME` and `EPICS_BASE` naming built trees:

```sh
./build.sh
./capture > fixtures.txt
cd ../../../..
cargo nextest run -p epics-pva-rs --profile interop
```

Rules for a fixture:

1. Its bytes come out of pvxs at run time, never from reading its source or
   from the Rust encoder.
2. It covers a wire shape that no other fixture or test covers.

A changed line in `fixtures.txt` is a change of the wire format. The pvxs
commit in use is named at the top of `capture.cpp`; update it with the capture.
