# Fuzz targets of epics-ca-rs

Needs a nightly toolchain and `cargo install cargo-fuzz`.

```bash
cd crates/epics-ca-rs
cargo +nightly fuzz run fuzz_header_parse -- -max_total_time=60
```

| Target | Input for |
|--------|-----------|
| `fuzz_header_parse` | `CaHeader::from_bytes` |
| `fuzz_header_extended` | `CaHeader::from_bytes_extended` |
| `fuzz_dbr_decode` | `decode_dbr` |
| `fuzz_pad_string_input` | `pad_string` |

A crash is saved under `fuzz/artifacts/<target>/`. Add a test that reproduces
it to `tests/integration/property_tests.rs`.
