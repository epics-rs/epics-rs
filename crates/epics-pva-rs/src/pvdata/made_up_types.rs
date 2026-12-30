//! Types whose members are named `a`, `b`, `a.b` and `a.b.a`, in every mix, for
//! the tests of whatever takes a dotted path, and what each path means in one:
//! found by trying every reading of the text, not as the product finds it.

use super::{FieldDesc, PvField, ScalarType, ScalarValue};

const NAMES: [&str; 4] = ["a", "b", "a.b", "a.b.a"];

/// Structures up to three deep, each of whose members is an int or one more.
pub(crate) fn types() -> Vec<FieldDesc> {
    let mut seed = 473u64;
    (0..3000).map(|_| structure(&mut seed, 3)).collect()
}

fn draw(seed: &mut u64, below: usize) -> usize {
    *seed = (seed.wrapping_mul(6364136223846793005)).wrapping_add(1442695040888963407);
    (*seed >> 33) as usize % below
}

fn structure(seed: &mut u64, depth: usize) -> FieldDesc {
    let mut names = NAMES.to_vec();
    let members = (0..1 + draw(seed, 4)).map(|_| {
        let name = names.swap_remove(draw(seed, names.len()));
        let desc = match depth > 1 && draw(seed, 2) == 0 {
            true => structure(seed, depth - 1),
            false => FieldDesc::Scalar(ScalarType::Int),
        };
        (name.to_string(), desc)
    });
    FieldDesc::Structure {
        struct_id: String::new(),
        fields: members.collect::<Vec<_>>().into(),
    }
}

/// Every path of one to six names out of `a` and `b`.
pub(crate) fn paths() -> Vec<String> {
    let longer = |paths: &Vec<String>| {
        let one_more = |p: &String| [format!("{p}.a"), format!("{p}.b")];
        Some(paths.iter().flat_map(one_more).collect())
    };
    let one = vec!["a".to_string(), "b".to_string()];
    (std::iter::successors(Some(one), longer).take(6))
        .flatten()
        .collect()
}

/// The bit and type `path` means: of all the ways to read it, the one whose
/// first name is of the fewest parts, then its second, and so on.
pub(crate) fn meant<'a>(desc: &'a FieldDesc, path: &str) -> Option<(usize, &'a FieldDesc)> {
    let mut readings = Vec::new();
    read(desc, 0, &[], path, &mut readings);
    let first = readings.into_iter().min_by(|a, b| a.0.cmp(&b.0));
    first.map(|(_, bit, desc)| (bit, desc))
}

fn read<'a>(
    desc: &'a FieldDesc,
    bit: usize,
    parts: &[usize],
    path: &str,
    readings: &mut Vec<(Vec<usize>, usize, &'a FieldDesc)>,
) {
    let FieldDesc::Structure { fields, .. } = desc else {
        return;
    };
    let mut bit = bit + 1;
    for (name, child) in fields {
        let parts = [parts, &[name.split('.').count()]].concat();
        if name == path {
            readings.push((parts, bit, child));
        } else if let Some(rest) = path.strip_prefix(&format!("{name}.")) {
            read(child, bit, &parts, rest, readings);
        }
        bit += child.total_bits();
    }
}

/// A value of the type, every int 0.
pub(crate) fn zeros(desc: &FieldDesc) -> PvField {
    super::encode::default_value_for(desc)
}

/// The bits of the ints that are not 0.
pub(crate) fn written(value: &PvField) -> Vec<usize> {
    fn walk(value: &PvField, bit: &mut usize, written: &mut Vec<usize>) {
        match value {
            PvField::Structure(s) => {
                for (_, member) in &s.fields {
                    *bit += 1;
                    walk(member, bit, written);
                }
            }
            PvField::Scalar(ScalarValue::Int(0)) => {}
            _ => written.push(*bit),
        }
    }
    let mut bits = Vec::new();
    walk(value, &mut 0, &mut bits);
    bits
}

mod tests {
    use super::*;
    use crate::proto::BitSet;
    use crate::pv_request::request_to_mask;
    use crate::pvdata::{Renumber, Value};

    /// What `bit_span_for_path` was before a name could hold dots.
    fn as_before(desc: &FieldDesc, path: &str) -> Option<(usize, usize)> {
        let (mut desc, mut bit) = (desc, 0);
        for head in path.split('.') {
            let FieldDesc::Structure { fields, .. } = desc else {
                return None;
            };
            let at = fields.iter().position(|(name, _)| name == head)?;
            let before = fields[..at].iter().map(|(_, d)| d.total_bits());
            bit += 1 + before.sum::<usize>();
            desc = &fields[at].1;
        }
        Some((bit, bit + desc.total_bits()))
    }

    /// For each bit the names down to its member.
    fn names(desc: &FieldDesc) -> Vec<Vec<&str>> {
        let mut all = vec![Vec::new()];
        if let FieldDesc::Structure { fields, .. } = desc {
            for (name, child) in fields {
                let below = names(child).into_iter();
                all.extend(below.map(|names| [&[name.as_str()][..], &names].concat()));
            }
        }
        all
    }

    #[test]
    fn a_mark_is_of_the_member_of_the_same_names_in_another_type() {
        let (mut found, mut none) = (0, 0);
        for pair in types().windows(2) {
            let (here, there) = (names(&pair[0]), names(&pair[1]));
            let map = Renumber::between(&pair[0], &pair[1]);
            for (bit, at) in here.iter().enumerate() {
                let want = there.iter().position(|names| names == at);
                let mut mark = BitSet::new();
                mark.set(bit);
                let marks: Vec<_> = map.apply(&mark).iter().collect();
                assert_eq!(
                    marks,
                    Vec::from_iter(want),
                    "{at:?}: {} in {}",
                    pair[0],
                    pair[1]
                );
                *want.map_or(&mut none, |_| &mut found) += 1;
            }
        }
        assert!(found > 3000 && none > 3000, "{found} {none}");
    }

    /// The first `v` of a type is the first `v` of the other.
    #[test]
    fn a_mark_of_a_repeated_name_keeps_its_turn() {
        let of = |names: [&str; 3]| FieldDesc::Structure {
            struct_id: String::new(),
            fields: names
                .map(|n| (n.to_string(), FieldDesc::Scalar(ScalarType::Int)))
                .to_vec()
                .into(),
        };
        let map = Renumber::between(&of(["v", "v", "w"]), &of(["w", "v", "v"]));
        for (bit, want) in [(1, 2), (2, 3), (3, 1)] {
            let mut mark = BitSet::new();
            mark.set(bit);
            assert_eq!(map.apply(&mark).iter().collect::<Vec<_>>(), [want]);
        }
    }

    #[test]
    fn a_path_means_its_most_nested_reading() {
        let (mut as_ever, mut new, mut none) = (0, 0, 0);
        for desc in types() {
            for path in paths() {
                let want = meant(&desc, &path).map(|(bit, d)| (bit, bit + d.total_bits()));
                assert_eq!(desc.bit_span_for_path(&path), want, "{path} in {desc}");
                match (as_before(&desc, &path), want) {
                    (Some(before), _) => {
                        assert_eq!(Some(before), want, "{path} in {desc}");
                        as_ever += 1;
                    }
                    (None, Some(_)) => new += 1,
                    (None, None) => none += 1,
                }
            }
        }
        assert!(
            as_ever > 1000 && new > 1000 && none > 1000,
            "{as_ever} {new} {none}"
        );
    }

    #[test]
    fn a_path_with_an_empty_name_means_nothing() {
        for desc in types() {
            for path in [".", ".a", "a.", "a..b", "a.b."] {
                assert_eq!(desc.bit_for_path(path), None, "{path} in {desc}");
            }
            assert_eq!(desc.bit_for_path(""), Some(0));
        }
    }

    #[test]
    fn a_value_is_set_and_read_at_the_member_meant() {
        for desc in types() {
            let mut value = Value::from_parts(desc.clone(), zeros(&desc), BitSet::new());
            for path in paths() {
                let want = meant(&desc, &path);
                assert_eq!(value.has(&path), want.is_some(), "{path} in {desc}");
                let Some((bit, FieldDesc::Scalar(_))) = want else {
                    assert!(value.set(&path, 7).is_err(), "{path} in {desc}");
                    continue;
                };
                value.set(&path, 7).unwrap();
                assert_eq!(written(value.field()), [bit], "{path} in {desc}");
                assert_eq!(value.marks().iter().collect::<Vec<_>>(), [bit]);
                assert_eq!(value.get_as::<i32>(&path), Ok(7));
                value.set(&path, 0).unwrap();
                value.unmark(&path).unwrap();
            }
        }
    }

    #[test]
    fn a_request_selects_the_member_meant() {
        let empty = |fields: Vec<(String, FieldDesc)>| FieldDesc::Structure {
            struct_id: String::new(),
            fields: fields.into(),
        };
        for desc in types() {
            for path in paths() {
                let nested = (path.rsplit('.')).fold(empty(vec![]), |sub, name| {
                    empty(vec![(name.to_string(), sub)])
                });
                let whole = empty(vec![(path.clone(), empty(vec![]))]);
                let marks = |selector| {
                    let request = empty(vec![("field".to_string(), selector)]);
                    let mask = request_to_mask(&desc, Some(&request));
                    mask.map(|mask| mask.iter().collect::<Vec<_>>()).ok()
                };
                let want = meant(&desc, &path)
                    .map(|(bit, d)| [0].into_iter().chain(bit..bit + d.total_bits()).collect());
                assert_eq!(marks(whole), want, "{path} in {desc}");
                // Every structure on the way has its own bit too.
                let nested = marks(nested).unwrap_or_default();
                let missing = (want.into_iter().flatten()).find(|bit| !nested.contains(bit));
                assert_eq!(missing, None, "{path} in {desc}");
            }
        }
    }
}
