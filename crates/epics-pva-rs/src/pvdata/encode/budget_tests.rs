//! The memory a peer's bytes can make a decode take.

use super::*;
use crate::test_alloc::peak_bytes;

const BE: ByteOrder = ByteOrder::Big;

/// No refused message below is long enough to be allowed more than this.
const SMALL: usize = 8 << 20;

fn reference(slot: u16) -> Vec<u8> {
    let mut f = vec![0xFE];
    f.extend_from_slice(&slot.to_be_bytes());
    f
}

fn structure_of(id: &str, members: usize, member: &[u8]) -> Vec<u8> {
    let mut f = vec![TAG_STRUCTURE];
    encode_string_into(id, BE, &mut f);
    encode_size_into(members as u32, BE, &mut f);
    for i in 0..members {
        encode_string_into(&format!("m{i}"), BE, &mut f);
        f.extend_from_slice(member);
    }
    f
}

fn define(cache: &mut TypeCache, slot: u16, body: &[u8]) -> Result<FieldDesc, DecodeError> {
    let mut f = vec![0xFD];
    f.extend_from_slice(&slot.to_be_bytes());
    f.extend_from_slice(body);
    decode_type_desc_cached(&mut Cursor::new(&f[..]), BE, cache)
}

/// Slots 0 to 4, slot 4 a type of 11111 structures none of which has a leaf:
/// a value of it is no bytes on the wire.
fn wide_type(cache: &mut TypeCache) -> FieldDesc {
    define(cache, 0, &structure_of("", 0, &[])).unwrap();
    for slot in 1..4 {
        define(cache, slot, &structure_of("", 10, &reference(slot - 1))).unwrap();
    }
    define(cache, 4, &structure_of("", 10, &reference(3))).unwrap()
}

fn size(n: usize) -> Vec<u8> {
    let mut f = Vec::new();
    encode_size_into(n as u32, BE, &mut f);
    f
}

fn string(s: &str) -> Vec<u8> {
    let mut f = Vec::new();
    encode_string_into(s, BE, &mut f);
    f
}

fn array(n: usize, element: &[u8]) -> Vec<u8> {
    [size(n), element.repeat(n)].concat()
}

/// The client reader's walk over a complete value.
fn walk(
    desc: &FieldDesc,
    wire: &[u8],
    cache: &mut TypeCache,
) -> Result<Option<Vec<u8>>, DecodeError> {
    let mut all = crate::proto::BitSet::new();
    all.set(0);
    flatten_value_markers(wire, 0, desc, &all, BE, cache).map(|(_, rewritten)| rewritten)
}

/// `wire` is refused by the decoder and by the client reader's walk, neither
/// having taken more than [`SMALL`].
fn refused(desc: &FieldDesc, wire: &[u8], cache: &mut TypeCache) {
    let (decoded, peak) =
        peak_bytes(|| decode_pv_field_cached(desc, &mut Cursor::new(wire), BE, cache).is_ok());
    assert!(!decoded, "decoded, taking {peak} bytes");
    assert!(peak < SMALL, "refused after taking {peak} bytes");
    let (walked, peak) = peak_bytes(|| walk(desc, wire, cache).is_ok());
    assert!(!walked, "walked, taking {peak} bytes");
    assert!(peak < SMALL, "refused after taking {peak} bytes");
}

#[test]
fn slots_that_wrap_one_type_share_it() {
    let mut cache = TypeCache::new();
    wide_type(&mut cache);
    let (_, peak) = peak_bytes(|| {
        for slot in 5..205 {
            define(&mut cache, slot, &structure_of("", 1, &reference(4))).unwrap();
        }
    });
    assert!(peak < 1 << 20, "200 slots took {peak} bytes");
}

#[test]
fn any_elements_of_a_referenced_type_are_paid_for() {
    let mut cache = TypeCache::new();
    wide_type(&mut cache);
    let element = [&[0x01][..], &reference(4)].concat();
    refused(&FieldDesc::VariantArray, &array(50, &element), &mut cache);
}

/// Slot 5 an array of [`wide_type`], and the memory that type takes spelled
/// out.
fn wide_array_type(cache: &mut TypeCache) -> usize {
    wide_type(cache);
    let array = [&[TAG_STRUCTURE_ARRAY][..], &reference(4)].concat();
    define(cache, 5, &array).unwrap();
    let m = cache.get(&5).unwrap().metrics;
    (m.nodes as usize - 1) * MEMBER_BYTES + m.text
}

/// An `any[]` of a string of `padding` bytes and `n` empty arrays of slot 5's
/// type.
fn padded_wide_arrays(padding: usize, n: usize) -> Vec<u8> {
    let long = [&[0x01, 0x60][..], &string(&"p".repeat(padding))].concat();
    let element = [&[0x01][..], &reference(5), &[0]].concat();
    [&size(n + 1)[..], &long, &element.repeat(n)].concat()
}

/// An empty array of a slot's type is no memory in the message it came in, but
/// the reader's rewrite spells the type out for each one.
#[test]
fn any_elements_of_a_shared_type_are_paid_for_spelled_out() {
    let mut cache = TypeCache::new();
    let spelled_out = wide_array_type(&mut cache);
    let any = FieldDesc::VariantArray;
    refused(&any, &padded_wide_arrays(0, 50), &mut cache);

    let wire = |n| padded_wide_arrays(1 << 16, n);
    let fits = |n: usize| spelled_out * n <= MESSAGE_FLOOR + MESSAGE_FACTOR * wire(n).len();
    let most = (1..).take_while(|&n| fits(n)).last().unwrap();
    accepted(&any, &wire(most), &mut cache);
    let outside = wire(most + 1);
    decode_pv_field_cached(&any, &mut Cursor::new(&outside[..]), BE, &mut cache)
        .expect_err("outside");
    walk(&any, &outside, &mut cache).expect_err("outside");
}

/// A server refuses a long message just past its ceiling, which a client does
/// not have.
#[test]
fn a_long_message_is_refused_just_past_the_ceiling() {
    let any = FieldDesc::VariantArray;
    let takes = |cache: &mut TypeCache, n: usize| {
        let wire = padded_wide_arrays(2 << 20, n);
        let decoded = decode_pv_field_cached(&any, &mut Cursor::new(&wire[..]), BE, cache).is_ok();
        (decoded, walk(&any, &wire, cache).is_ok())
    };
    let mut server = TypeCache::new();
    let most = MESSAGE_CEILING / wide_array_type(&mut server);
    assert_eq!(takes(&mut server, most), (true, true), "inside");
    assert_eq!(takes(&mut server, most + 1), (false, false), "outside");
    let wire = padded_wide_arrays(2 << 20, most + 1);
    let err = decode_pv_field_cached(&any, &mut Cursor::new(&wire[..]), BE, &mut server)
        .unwrap_err()
        .to_string();
    assert!(err.contains(&format!("at most {MESSAGE_CEILING}")), "{err}");

    let mut client = TypeCache::without_ceiling();
    for _ in 0..2 {
        wide_array_type(&mut client);
        assert_eq!(takes(&mut client, most + 1), (true, true), "a client");
        client.clear();
    }
}

/// Arrays whose elements take a slot and nothing else: the type, an element and
/// the slot's size.
fn slots_alone() -> Vec<(FieldDesc, Vec<u8>, usize)> {
    let union = FieldDesc::UnionArray {
        struct_id: String::new(),
        variants: vec![("b".into(), FieldDesc::Scalar(ScalarType::Byte))],
    };
    let structure = FieldDesc::StructureArray {
        struct_id: String::new(),
        fields: vec![].into(),
    };
    let any = FieldDesc::VariantArray;
    let null = vec![0x00];
    let selects_nothing = vec![0x01, 0xFF];
    let [any_slot, union_slot, structure_slot] = [
        size_of::<Option<VariantValue>>(),
        size_of::<Option<UnionItem>>(),
        size_of::<Option<PvStructure>>(),
    ];
    vec![
        (any.clone(), null.clone(), any_slot),
        (any, selects_nothing.clone(), any_slot),
        (union.clone(), null.clone(), union_slot),
        (union, selects_nothing, union_slot),
        (structure.clone(), null, structure_slot),
        (structure, vec![0x01], structure_slot),
        (
            FieldDesc::ScalarArray(ScalarType::String),
            vec![0x00],
            size_of::<PvString>(),
        ),
    ]
}

/// The slots of an array are memory a server is short of, null or not.
#[test]
fn array_slots_are_refused_just_past_the_ceiling() {
    const CEILING: usize = 1 << 20;
    let mut server = TypeCache {
        ceiling: CEILING,
        ..TypeCache::default()
    };
    for (desc, element, slot) in slots_alone() {
        let most = CEILING / slot;
        accepted(&desc, &array(most, &element), &mut server);
        let outside = array(most + 1, &element);
        refused(&desc, &outside, &mut server);
        accepted(&desc, &outside, &mut TypeCache::without_ceiling());
    }
}

/// What `array_slots_are_refused_just_past_the_ceiling` charges is all it takes.
#[test]
fn a_string_array_takes_its_slots_once() {
    const N: usize = 1 << 16;
    let desc = FieldDesc::ScalarArray(ScalarType::String);
    let wire = array(N, &[0]);
    let (value, peak) = peak_bytes(|| decode_pv_field(&desc, &mut Cursor::new(&wire[..]), BE));
    let slots = N * size_of::<PvString>();
    assert!(value.is_ok() && peak < slots + 1024, "{peak} for {slots}");
}

/// A string array may announce any count: it is refused before its slots are
/// taken unless each could have a byte.
#[test]
fn a_string_array_longer_than_its_message_takes_nothing() {
    let desc = FieldDesc::ScalarArray(ScalarType::String);
    for announced in [4, 1 << 30] {
        let wire = [size(announced), vec![0; 3]].concat();
        let mut client = TypeCache::without_ceiling();
        let (value, peak) = peak_bytes(|| {
            decode_pv_field_cached(&desc, &mut Cursor::new(&wire[..]), BE, &mut client)
        });
        assert!(value.is_err() && peak < 1024, "{announced}: {peak}");
    }
}

/// Null slots leave all that a message's length allows to its other elements.
#[test]
fn null_slots_are_not_charged_to_the_length() {
    const NULLS: usize = 1 << 16;
    let mut client = TypeCache::without_ceiling();
    let spelled_out = wide_array_type(&mut client);
    let any = FieldDesc::VariantArray;
    let element = [&[0x01][..], &reference(5), &[0]].concat();
    let wire = |n: usize| [size(NULLS + n), vec![0; NULLS], element.repeat(n)].concat();
    let fits = |n: usize| spelled_out * n <= MESSAGE_FLOOR + MESSAGE_FACTOR * wire(n).len();
    let most = (1..).take_while(|&n| fits(n)).last().unwrap();
    accepted(&any, &wire(most), &mut client);
    decode_pv_field_cached(&any, &mut Cursor::new(&wire(most + 1)[..]), BE, &mut client)
        .expect_err("outside");
}

/// Two updates waiting in a client's queue merge, however long they are.
#[test]
fn updates_past_the_servers_ceiling_are_squashed() {
    use crate::pvdata::monitor_squash::{MonitorBody, Squashed, squash_monitor_bodies};
    // Every element of `value` holds the type's id.
    const ID: usize = 1 << 20;
    let desc = FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![
            (
                "value".into(),
                FieldDesc::StructureArray {
                    struct_id: "i".repeat(ID),
                    fields: vec![("s".into(), FieldDesc::Scalar(ScalarType::String))].into(),
                },
            ),
            ("other".into(), FieldDesc::Scalar(ScalarType::Byte)),
        ]
        .into(),
    };
    let n = MESSAGE_CEILING / ID;
    let padding = [&[0x01][..], &string(&"p".repeat(2 << 20))].concat();
    let value = [size(n + 1), padding, [0x01, 0].repeat(n)].concat();
    // A body is the changed bits, the values and the overrun bits.
    let long = [&[1, 1 << 1][..], &value, &[0]].concat();
    let short = [1, 1 << 2, 5, 0];
    let merged = [&[1, 0b110][..], &value, &[5, 0]].concat();
    for (older, newer) in [(&long[..], &short[..]), (&short, &long)] {
        let [older, newer] = [older, newer].map(|bytes| MonitorBody { bytes, order: BE });
        match squash_monitor_bodies(&desc, older, newer, BE) {
            Ok(Squashed::Body(body)) => assert!(body == merged),
            Ok(Squashed::Newer) => panic!("the older update is lost"),
            Err(e) => panic!("{e}"),
        }
    }
}

/// An array announcing more elements than its message holds takes memory for
/// those that came.
#[test]
fn an_array_takes_room_as_its_elements_arrive() {
    let string_type = [ScalarType::String.type_code()];
    let long = string(&"s".repeat(1 << 20));
    let endless = size(i32::MAX as usize);
    let text = || FieldDesc::Scalar(ScalarType::String);
    let struct_id = String::new;
    let cases = [
        (FieldDesc::ScalarArray(ScalarType::String), vec![]),
        (
            FieldDesc::StructureArray {
                struct_id: struct_id(),
                fields: vec![("s".into(), text())].into(),
            },
            vec![0x01],
        ),
        (
            FieldDesc::UnionArray {
                struct_id: struct_id(),
                variants: vec![("s".into(), text())],
            },
            vec![0x01, 0x00],
        ),
        (
            FieldDesc::VariantArray,
            [&[0x01][..], &string_type].concat(),
        ),
        (
            FieldDesc::VariantArray,
            [
                [&[0x01, TAG_VARIANT_ARRAY][..], &endless]
                    .concat()
                    .repeat(8),
                [&[0x01][..], &string_type].concat(),
            ]
            .concat(),
        ),
    ];
    // A server's ceiling would refuse the count itself.
    let mut cache = TypeCache::without_ceiling();
    for (desc, first) in cases {
        refused(&desc, &[&endless[..], &first, &long].concat(), &mut cache);
    }
    for tag in [TAG_STRUCTURE, TAG_UNION] {
        let wire = [&[tag, 0][..], &endless, &long, &string_type].concat();
        let (decoded, peak) =
            peak_bytes(|| decode_type_desc(&mut Cursor::new(&wire[..]), BE).is_ok());
        assert!(!decoded);
        assert!(
            peak < SMALL,
            "tag {tag:#x} refused after taking {peak} bytes"
        );
    }
}

#[test]
fn structure_elements_of_no_bytes_are_paid_for() {
    let mut cache = TypeCache::new();
    let FieldDesc::Structure { struct_id, fields } = wide_type(&mut cache) else {
        unreachable!()
    };
    let desc = FieldDesc::StructureArray { struct_id, fields };
    refused(&desc, &array(50, &[0x01]), &mut cache);
}

/// An element that is a null or an empty array costs its peer one or two
/// bytes, so it may not cost a walk of the type it is an array of.
#[test]
fn an_array_without_elements_does_not_read_its_type() {
    let (done, finished) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let mut cache = TypeCache::new();
        let wide = define(&mut cache, 0, &structure_of("", 60_000, &[0x22])).unwrap();
        let FieldDesc::Structure { struct_id, fields } = wide else {
            unreachable!()
        };
        let inner = FieldDesc::StructureArray { struct_id, fields };
        let desc = FieldDesc::StructureArray {
            struct_id: String::new(),
            fields: vec![("i".to_string(), inner)].into(),
        };
        accepted(&desc, &array(500_000, &[0x01, 0x00]), &mut cache);
        accepted(&desc, &array(500_000, &[0x01, 0x01, 0x00]), &mut cache);
        done.send(()).unwrap();
    });
    finished
        .recv_timeout(fact_budget::FACT_BUDGET)
        .expect("each empty array read all of its type");
}

#[test]
fn union_elements_of_no_bytes_are_paid_for() {
    let mut cache = TypeCache::new();
    let desc = FieldDesc::UnionArray {
        struct_id: String::new(),
        variants: vec![("wide".into(), wide_type(&mut cache))],
    };
    refused(&desc, &array(50, &[0x01, 0x00]), &mut cache);
}

#[test]
fn a_long_id_is_paid_for_at_every_reference() {
    let mut cache = TypeCache::new();
    define(&mut cache, 0, &structure_of(&"i".repeat(1 << 18), 0, &[])).unwrap();
    let element = [&[0x01][..], &reference(0)].concat();
    refused(&FieldDesc::VariantArray, &array(50, &element), &mut cache);
}

#[test]
fn a_union_is_paid_for_at_every_reference() {
    let mut cache = TypeCache::new();
    let mut union = structure_of("", 2000, &[TAG_VARIANT]);
    union[0] = TAG_UNION;
    define(&mut cache, 0, &union).unwrap();
    // A null union: its type is copied and its value is one byte.
    let element = [&[0x01][..], &reference(0), &[0xFF]].concat();
    refused(&FieldDesc::VariantArray, &array(50, &element), &mut cache);
}

/// `wire` decodes, in one piece and through the client reader's walk.
fn accepted(desc: &FieldDesc, wire: &[u8], cache: &mut TypeCache) -> PvField {
    let walked = walk(desc, wire, cache).expect("walked");
    let value = decode_pv_field_cached(desc, &mut Cursor::new(wire), BE, cache).expect("decoded");
    let flat = walked.as_deref().unwrap_or(wire);
    assert_eq!(
        decode_pv_field(desc, &mut Cursor::new(flat), BE).expect("decoded from the walked bytes"),
        value
    );
    value
}

#[test]
fn large_honest_messages_still_decode() {
    let byte = FieldDesc::Scalar(ScalarType::Byte);
    let cache = &mut TypeCache::new();

    // An image, a table of 500 columns, and 100000 rows of byte flags.
    let image = array(4 << 20, &[7]);
    accepted(&FieldDesc::ScalarArray(ScalarType::UByte), &image, cache);

    let table = FieldDesc::Structure {
        struct_id: "epics:nt/NTTable:1.0".into(),
        fields: (0..500)
            .map(|i| {
                let column = FieldDesc::ScalarArray(ScalarType::Double);
                (format!("column{i}"), column)
            })
            .collect(),
    };
    accepted(&table, &array(1000, &[0u8; 8]).repeat(500), cache);

    let rows = FieldDesc::StructureArray {
        struct_id: "row_t".into(),
        fields: ["enabled", "connected", "acknowledged"]
            .map(|name| (name.to_string(), byte.clone()))
            .into_iter()
            .collect(),
    };
    accepted(&rows, &array(100_000, &[0x01, 1, 0, 1]), cache);

    // The same rows as `any`s that name their type by reference.
    define(cache, 9, &structure_of("row_t", 3, &[0x20])).unwrap();
    let row = [&[0x01][..], &reference(9), &[1, 0, 1]].concat();
    accepted(&FieldDesc::VariantArray, &array(100_000, &row), cache);
}

#[test]
fn a_pv_request_of_thousands_of_fields_decodes_from_a_reference() {
    let mut cache = TypeCache::new();
    let empty = structure_of("", 0, &[]);
    let desc = define(&mut cache, 0, &structure_of("", 5000, &empty)).unwrap();
    let again = decode_type_desc_cached(&mut Cursor::new(&reference(0)[..]), BE, &mut cache);
    assert_eq!(again.unwrap(), desc);
    accepted(&desc, &[], &mut cache);
}

/// The type of a monitor is agreed at INIT, so an update pays only for what it
/// brings.
#[test]
fn an_update_of_a_wide_type_may_be_short() {
    let mut cache = TypeCache::new();
    let FieldDesc::Structure { struct_id, fields } = wide_type(&mut cache) else {
        unreachable!()
    };
    let mut fields = fields.into_vec();
    fields.extend(fields.clone());
    fields.push(("last".into(), FieldDesc::Scalar(ScalarType::Byte)));
    let desc = FieldDesc::Structure {
        struct_id,
        fields: fields.into(),
    };
    let last = desc.total_bits() - 1;
    let mut changed = crate::proto::BitSet::new();
    changed.set(last);
    let value = decode_pv_field_with_bitset_cached(
        &desc,
        &changed,
        0,
        &mut Cursor::new(&[5][..]),
        BE,
        &mut cache,
    )
    .unwrap();
    let PvField::Structure(s) = value else {
        unreachable!()
    };
    assert_eq!(
        s.fields.last().unwrap().1,
        PvField::Scalar(ScalarValue::Byte(5))
    );
}

/// `any[]` of `n` empty structures with an id of `ID` bytes, each a reference:
/// the id is charged for the type and again for the value.
#[test]
fn a_message_is_refused_just_past_its_allowance() {
    const ID: usize = 1 << 10;
    let mut cache = TypeCache::new();
    define(&mut cache, 0, &structure_of(&"i".repeat(ID), 0, &[])).unwrap();
    let element = [&[0x01][..], &reference(0)].concat();
    let fits = |n: usize| 2 * ID * n <= MESSAGE_FLOOR + MESSAGE_FACTOR * array(n, &element).len();
    let most = (1..).take_while(|&n| fits(n)).last().unwrap();

    let mut decode = |n: usize| {
        let wire = array(n, &element);
        decode_pv_field_cached(
            &FieldDesc::VariantArray,
            &mut Cursor::new(&wire[..]),
            BE,
            &mut cache,
        )
    };
    decode(most).expect("inside");
    let e = decode(most + 1).expect_err("outside");
    assert!(e.to_string().contains("too much memory"), "{e}");
    decode(most).expect("each message has an allowance of its own");
}

#[test]
fn a_connection_is_refused_just_past_what_its_slots_may_hold() {
    let id = 1 << 20;
    let slot_bytes = size_of::<CachedType>() + id;
    let most = (MAX_HELD_BYTES / slot_bytes) as u16;
    let body = structure_of(&"i".repeat(id), 0, &[]);
    let mut cache = TypeCache::new();
    for slot in 0..most {
        define(&mut cache, slot, &body).expect("inside");
    }
    let e = define(&mut cache, most, &body).expect_err("outside");
    assert!(e.to_string().contains("type cache"), "{e}");
    // A slot already bound keeps its type and takes nothing more.
    define(&mut cache, 0, &body).expect("bound already");
    cache.clear();
    define(&mut cache, 0, &body).expect("a cleared cache holds nothing");
}

#[test]
fn a_descriptor_is_refused_just_past_its_text() {
    // Two members, `a` and `b`, of a type whose id is given once.
    let two = |id: usize| {
        let mut f = vec![TAG_STRUCTURE, 0xFF, 2, 1, b'a', 0xFD, 0, 0];
        f.extend_from_slice(&structure_of(&"i".repeat(id), 0, &[]));
        f.extend_from_slice(&[1, b'b']);
        f.extend_from_slice(&reference(0));
        f
    };
    let most = MAX_FIELD_TEXT / 2 - 1;
    let decode = |f: Vec<u8>| decode_type_desc(&mut Cursor::new(&f[..]), BE);
    decode(two(most)).expect("inside");
    let e = decode(two(most + 1)).expect_err("outside");
    assert!(e.to_string().contains("MAX_FIELD_TEXT"), "{e}");
}

#[test]
fn a_seeded_slot_measures_as_a_defined_one() {
    let mut cache = TypeCache::new();
    let mut union = structure_of("u_t", 3, &structure_of("s_t", 2, &[TAG_VARIANT]));
    union[0] = TAG_UNION;
    let body = structure_of("top_t", 2, &union);
    for body in [union, body] {
        cache.clear();
        let desc = define(&mut cache, 0, &body).unwrap();
        let (defined, measured) = (
            cache.get(&0).unwrap().metrics,
            CachedType::new(desc).metrics,
        );
        assert_eq!(
            (defined.nodes, defined.height, defined.text, defined.copy),
            (
                measured.nodes,
                measured.height,
                measured.text,
                measured.copy
            )
        );
    }
}
