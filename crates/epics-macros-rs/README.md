# epics-macros-rs

The workspace's procedural macros.

| macro | what it is for |
|---|---|
| `#[derive(EpicsRecord)]` | the `Record` trait's get/put dispatch, from a struct definition, so each record file carries only its own processing logic |
| `#[epics_main]` | an IOC entry point — what `#[tokio::main]` would be, routed through the runtime seam so the RTEMS build works too |
| `#[epics_test]` | the same for an async test (`#[tokio::test]`) |
| `#[derive(NTScalar)]`, `#[derive(NTTable)]` | a PVA NormativeType's `FieldDesc` and value, from a struct |
| `#[pva_service]` | a PVA RPC service `impl` block — request decode and response encode around plain typed `async fn`s |

The rest of this file is about `#[derive(EpicsRecord)]`.

**Repository:** <https://github.com/epics-rs/epics-rs>

## Usage

```rust
use epics_macros_rs::EpicsRecord;

#[derive(EpicsRecord)]
#[record(type = "bi", crate_path = "epics_base_rs")]
pub struct BiRecord {
    pub val: u16,
    pub znam: String,
    pub onam: String,
    pub zsv: i16,

    #[field(read_only)]
    pub mlst: u16,
}
```

## Attributes

### Container: `#[record(...)]`

| Attribute | Required | Description |
|-----------|----------|-------------|
| `type = "..."` | Yes | EPICS record type name (e.g., `"ai"`, `"bo"`, `"longin"`) |
| `crate_path = "..."` | No | Override crate path for cross-crate usage (default: `crate`) |
| `constant_init = "LINK:TARGET,..."` | No | the record's C `recGblInitConstantLink` table, emitted as `constant_init_links` |
| `init = some_fn` | No | a `fn(&mut Self, u8) -> CaResult<()>` to emit as `init_record`; without it the trait's no-op applies |
| `metadata_override = some_fn` | No | a `fn(&Self, &str) -> Option<FieldMetadataOverride>` for the fields the C rset answers itself |
| `link_metadata_field = some_fn` | No | a `fn(&Self, &str) -> Option<String>` naming the LINK field a metadata answer comes from |
| `link_read_as(LINK = Variant, ...)` | No | each named link's `LinkReadAs` (C `dbGetLink`'s `dbrType`), emitted as `input_link_request`; `Native` for the rest |
| `soft_input_read_as = Variant` | No | one `LinkReadAs` for INP under every soft DTYP, emitted as `soft_input_request` |
| `take_cycle_posted_fields = some_fn` | No | a `fn(&mut Self) -> CycleMarks` for what the record's C `monitor()` posts, taken every cycle |
| `process_status = SOME_CONST` | No | the record's `ProcessStatusRule`, emitted as `process_status_rule` |
| `spill(FIELD, ...)` | No | the declared fields the struct keeps no member for, stored by the framework; with it, a declared field neither a `#[field]` nor named here does not compile (`spill()` when there are none) |
| `monitor = some_fn` | No | a `fn(&mut Self, &mut Monitor<'_>)` for the record's C `monitor()`; without it VAL is deadbanded against MDEL/ADEL |
| `dset_owns_udf_on_computed` | No | the dset, not the framework, rederives UDF on a computed read |
| `seeds_trackers` | No | seed MLST/ALST/LALM from VAL after a dset init that did not fail (`longin`, `int64in`) |

Each of the five function-valued attributes takes a free function rather than
an inherent method, so the derive never has to assume a method exists.

### Field: `#[field(...)]`

| Attribute | Required | Description |
|-----------|----------|-------------|
| `read_only` | No | a `SPC_NOMOD` member: `put_field` stores it and only `slot_ref` maps it; the database's NOMOD gate refuses a client put |

## Member Types

Every member that is not `#[state]` is the `.dbd` field of its upper-cased
name, and that field's `DBF_*` decides how it is held
(`server::record::store`):

| `.dbd` type | Rust type | EpicsValue Variant |
|-------------|-----------|-------------------|
| `DBF_DOUBLE` | `f64` | `EpicsValue::Double` |
| `DBF_FLOAT` | `f32` | `EpicsValue::Float` |
| `DBF_LONG` | `i32` | `EpicsValue::Long` |
| `DBF_INT64` | `i64` | `EpicsValue::Int64` |
| `DBF_SHORT` | `i16` | `EpicsValue::Short` |
| `DBF_CHAR` | `u8` | `EpicsValue::Char` |
| `DBF_USHORT` | `u16` | `EpicsValue::UShort` |
| `DBF_ENUM` | `u16` | `EpicsValue::Enum` |
| `DBF_MENU` | `i16` | `EpicsValue::Short`, served as `DBR_ENUM` with the `.dbd`'s `menu()` choices |
| `DBF_STRING` | `PvString`, or `String` (stored lossily) | `EpicsValue::String` |
| `DBF_INLINK`/`OUTLINK`/`FWDLINK` | `PvString` | `EpicsValue::String`; the text is lent through `link_text_ref` |

`DBF_ENUM` and `DBF_USHORT` members also accept `Long` and `Short` values on
put (cast to u16). Any other pairing, or a member the `.dbd` does not declare,
does not compile.

## Generated Code

The macro generates a `Record` trait implementation with:

- **`record_type()`** — returns the type string from `#[record(type = "...")]`
- **`get_field(name)`** — match-based getter converting struct fields to `EpicsValue`
- **`put_field(name, value)`** — match-based setter with type checking, calling `validate_put()` and `on_put()` hooks
- one method per optional `#[record(...)]` attribute above, and
  `link_text_ref` for the link members
- `slot_ref`/`slot_mut` for every `DBF_DOUBLE`, `FLOAT`, `LONG`, `INT64`,
  `ENUM` or `USHORT` member and every `PvString` `DBF_STRING` one, at
  `dbd_generated::slots::<type>::<FIELD>`; `declared_store` with `spill()`;
  `simm_cells`, `seq_group_cells` and `cycle_cell`/`put_cycle_cell` when the
  struct carries those members

A derived struct therefore needs a record type whose `.dbd` `epics-base-rs`
vendors; a record type defined elsewhere implements `Record` by hand.

The field *declaration* is not generated. A record type's fields, their DBF
types, menus and `special(SPC_NOMOD)` come from its `.dbd`: for a base record
type from the table `tools/dbd-codegen` generates into
`server::record::dbd_generated`, and for a downstream record type from its own
crate's generated table, returned through `Record::declared_fields`. The two
are mutually exclusive, which is what keeps one declaration per record type.

Field names are converted from `snake_case` to `UPPER_CASE` (e.g., `znam` -> `"ZNAM"`).

## License

[EPICS Open License](../../LICENSE)
