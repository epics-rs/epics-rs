# Fuzz targets of epics-pva-rs

Needs a nightly toolchain and `cargo install cargo-fuzz`.

```bash
cd crates/epics-pva-rs
cargo +nightly fuzz run fuzz_pva_header -- -max_total_time=60
```

| Target | Input for |
|--------|-----------|
| `fuzz_pva_header` | `PvaHeader::decode` |
| `fuzz_search_response` | `decode_search_response` |
| `fuzz_type_desc` | `decode_type_desc` |
| `fuzz_pv_field` | `decode_pv_field`, with an NTScalar type |
| `fuzz_op_response` | `decode_op_response` |
