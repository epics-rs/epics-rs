//! Flat value storage, pvxs's `data.h` layout: a type is laid out depth
//! first once, and a value is one slot per node, so a node's slot index is
//! its pvData `BitSet` bit and the field names live only in the shared type.
//! A GET reply frames a [`FlatValue`] without building a [`PvField`] tree.

use std::collections::HashMap;
use std::fmt;
use std::sync::{Arc, Mutex, PoisonError, Weak};

use super::encode::{EncodeError, default_value_for, encode_pv_field};
use super::value_check::Pairing;
use super::{FieldDesc, PvField, PvStructure};
use crate::proto::{BitSet, ByteOrder};

struct Node {
    /// The descriptor of a leaf; `None` for a structure, whose storage is
    /// its children.
    leaf: Option<FieldDesc>,
    /// Nodes in this subtree, itself included (pvxs `FieldDesc::size()`).
    size: usize,
    /// Structure id of a structure node.
    id: String,
    /// The name and index of each member of a structure node.
    members: Vec<(String, usize)>,
}

/// The layout of one descriptor, shared by every [`FlatValue`] of it.
pub struct FlatType {
    desc: Arc<FieldDesc>,
    nodes: Vec<Node>,
    /// Dotted path of every node but the root, to its index (pvxs `mlookup`).
    lookup: HashMap<String, usize>,
    /// The type default of each leaf; `Null` for a structure.
    defaults: Vec<PvField>,
    /// The last other descriptor `Arc` proven equal to `desc`: an op's
    /// opened descriptor is its own `Arc`, compared deeply only once.
    proven: Mutex<Weak<FieldDesc>>,
}

impl fmt::Debug for FlatType {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("FlatType")
            .field("desc", &self.desc)
            .finish_non_exhaustive()
    }
}

impl FlatType {
    pub fn new(desc: Arc<FieldDesc>) -> Arc<Self> {
        fn walk(
            d: &FieldDesc,
            path: &str,
            nodes: &mut Vec<Node>,
            lookup: &mut HashMap<String, usize>,
        ) {
            let at = nodes.len();
            if !path.is_empty() {
                lookup.insert(path.to_owned(), at);
            }
            let (leaf, id) = match d {
                FieldDesc::Structure { struct_id, .. } => (None, struct_id.clone()),
                other => (Some(other.clone()), String::new()),
            };
            nodes.push(Node {
                leaf,
                size: 1,
                id,
                members: Vec::new(),
            });
            if let FieldDesc::Structure { fields, .. } = d {
                let mut members = Vec::with_capacity(fields.len());
                for (n, c) in fields.iter() {
                    let p = if path.is_empty() {
                        n.clone()
                    } else {
                        format!("{path}.{n}")
                    };
                    members.push((n.clone(), nodes.len()));
                    walk(c, &p, nodes, lookup);
                }
                nodes[at].members = members;
            }
            nodes[at].size = nodes.len() - at;
        }
        let mut nodes = Vec::new();
        let mut lookup = HashMap::new();
        walk(&desc, "", &mut nodes, &mut lookup);
        let defaults = nodes
            .iter()
            .map(|n| n.leaf.as_ref().map_or(PvField::Null, default_value_for))
            .collect();
        Arc::new(Self {
            desc,
            nodes,
            lookup,
            defaults,
            proven: Mutex::new(Weak::new()),
        })
    }

    pub fn desc(&self) -> &Arc<FieldDesc> {
        &self.desc
    }

    fn describes(&self, desc: &Arc<FieldDesc>) -> bool {
        if Arc::ptr_eq(&self.desc, desc) {
            return true;
        }
        let mut proven = self.proven.lock().unwrap_or_else(PoisonError::into_inner);
        // The `Weak` keeps its allocation, so a live `desc` at its address
        // is the descriptor it was proven for.
        if std::ptr::eq(proven.as_ptr(), Arc::as_ptr(desc)) {
            return true;
        }
        let equal = *self.desc == **desc;
        if equal {
            *proven = Arc::downgrade(desc);
        }
        equal
    }

    /// The bit of the node at the dotted `path`; the empty path is the root.
    pub fn bit_of(&self, path: &str) -> Option<usize> {
        self.index(path)
    }

    /// Whether [`FlatValue::assign`] at `bit` takes a value of `desc`.
    pub fn admits(&self, bit: usize, desc: &FieldDesc) -> bool {
        let Some(node) = self.nodes.get(bit) else {
            return false;
        };
        if node.leaf.is_some() {
            return true;
        }
        let FieldDesc::Structure { struct_id, fields } = desc else {
            return false;
        };
        let mut pairing = Pairing::default();
        *struct_id == node.id
            && fields.len() == node.members.len()
            && (0..fields.len()).all(|i| {
                pairing
                    .find(&node.members, i, fields)
                    .is_some_and(|at| self.admits(node.members[i].1, &fields[at].1))
            })
    }

    /// The node at a dotted path; the empty path is the root.
    fn index(&self, path: &str) -> Option<usize> {
        if path.is_empty() {
            return Some(0);
        }
        self.lookup.get(path).copied()
    }

    fn selected<'a>(&'a self, sel: &'a BitSet) -> Selected<'a> {
        Selected {
            nodes: &self.nodes,
            sel,
            next: 0,
            whole_until: 0,
        }
    }

    /// The wire changed-bitset of a value marked `marks` under the request
    /// `mask`: the marked leaves the mask selects, pvxs `to_wire_valid`
    /// (`dataencode.cpp:414-439`). The flat form of
    /// [`marked_wire_changed_bitset`](super::encode::marked_wire_changed_bitset),
    /// with a marked root standing for `marked: None`.
    pub(crate) fn wire_changed(&self, marks: &BitSet, mask: &BitSet) -> BitSet {
        let mut out = BitSet::new();
        for (i, _) in self.selected(marks) {
            if mask.get(i) {
                out.set(i);
            }
        }
        out
    }
}

/// The leaves a selection bitset selects, in wire order: a set structure bit
/// selects every leaf below it and a set leaf bit that leaf, the rule
/// `encode_pv_field_with_bitset` encodes by.
struct Selected<'a> {
    nodes: &'a [Node],
    sel: &'a BitSet,
    next: usize,
    /// End of the selected structure being walked: every leaf before it is
    /// yielded.
    whole_until: usize,
}

impl<'a> Iterator for Selected<'a> {
    type Item = (usize, &'a FieldDesc);

    fn next(&mut self) -> Option<Self::Item> {
        while let Some(node) = self.nodes.get(self.next) {
            let i = self.next;
            match &node.leaf {
                Some(leaf) => {
                    self.next += 1;
                    if i < self.whole_until || self.sel.get(i) {
                        return Some((i, leaf));
                    }
                }
                None if i < self.whole_until => self.next += 1,
                None if self.sel.get(i) => {
                    self.whole_until = i + node.size;
                    self.next += 1;
                }
                None if self.sel.any_in(i..i + node.size) => self.next += 1,
                None => self.next += node.size,
            }
        }
        None
    }
}

/// One value of a [`FlatType`]: a slot per node, plus the nodes the source
/// assigned (pvxs `Value::mark`), which are the leaves a GET reply frames.
#[derive(Clone)]
pub struct FlatValue {
    ty: Arc<FlatType>,
    slots: Vec<PvField>,
    marks: BitSet,
}

impl fmt::Debug for FlatValue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("FlatValue")
            .field("value", &self.to_tree())
            .field("marks", &self.marks)
            .finish()
    }
}

impl FlatValue {
    /// A value of `ty`: every leaf at its type default, nothing marked.
    pub fn new(ty: Arc<FlatType>) -> Self {
        Self {
            slots: ty.defaults.clone(),
            marks: BitSet::new(),
            ty,
        }
    }

    pub fn ty(&self) -> &Arc<FlatType> {
        &self.ty
    }

    /// Assign the leaf at the dotted `path` and mark it. Returns `false`,
    /// changing nothing, when the type has no leaf there. The value meets
    /// its descriptor where a tree read does: the server checks every reply
    /// against the channel's type before framing it.
    pub fn set(&mut self, path: &str, value: PvField) -> bool {
        let Some(i) = self.ty.index(path) else {
            return false;
        };
        let Some(slot) = self.slot_mut(i) else {
            return false;
        };
        *slot = value;
        self.marks.set(i);
        true
    }

    /// Assign the node at `bit` from a value of its shape, leaving the marks
    /// as they are: a leaf takes `value` whole, a structure a structure of
    /// its id with exactly its members, each assigned to the child of its
    /// name. Returns `false`, the node partly assigned, when the server's
    /// tree gate would refuse `value` at that node for its shape.
    pub fn assign(&mut self, bit: usize, value: PvField) -> bool {
        fn assign_at(ty: &FlatType, slots: &mut [PvField], bit: usize, value: PvField) -> bool {
            let Some(node) = ty.nodes.get(bit) else {
                return false;
            };
            if node.leaf.is_some() {
                slots[bit] = value;
                return true;
            }
            let PvField::Structure(mut s) = value else {
                return false;
            };
            if s.struct_id != node.id || s.fields.len() != node.members.len() {
                return false;
            }
            let mut pairing = Pairing::default();
            (0..node.members.len()).all(|i| {
                pairing.find(&node.members, i, &s.fields).is_some_and(|at| {
                    let value = std::mem::replace(&mut s.fields[at].1, PvField::Null);
                    assign_at(ty, slots, node.members[i].1, value)
                })
            })
        }
        assign_at(&self.ty, &mut self.slots, bit, value)
    }

    /// Mark the node at the dotted `path` as assigned: a marked structure
    /// carries every leaf below it, and the empty path is the whole value.
    /// Returns `false` when the type has no node there.
    pub fn mark(&mut self, path: &str) -> bool {
        let Some(i) = self.ty.index(path) else {
            return false;
        };
        self.marks.set(i);
        true
    }

    pub fn to_tree(&self) -> PvField {
        self.tree_at(0)
    }

    fn tree_at(&self, i: usize) -> PvField {
        let node = &self.ty.nodes[i];
        if node.leaf.is_some() {
            return self.slots[i].clone();
        }
        let members = node.members.iter();
        PvField::Structure(PvStructure {
            struct_id: node.id.clone(),
            fields: members
                .map(|(name, at)| (name.clone(), self.tree_at(*at)))
                .collect(),
        })
    }

    pub fn marks(&self) -> &BitSet {
        &self.marks
    }

    /// The leaf at bit `i`; `None` for a structure.
    pub(crate) fn slot_mut(&mut self, i: usize) -> Option<&mut PvField> {
        match self.ty.nodes.get(i) {
            Some(Node { leaf: Some(_), .. }) => self.slots.get_mut(i),
            _ => None,
        }
    }

    /// The leaf at the dotted `path`; `None` for a structure or a path the
    /// type does not carry.
    pub(crate) fn leaf_mut(&mut self, path: &str) -> Option<&mut PvField> {
        let i = self.ty.index(path)?;
        self.slot_mut(i)
    }

    /// Whether this value's type lays `desc` out, so that its changed bits
    /// and slots are `desc`'s.
    pub(crate) fn lays_out(&self, desc: &Arc<FieldDesc>) -> bool {
        self.ty.describes(desc)
    }

    pub(crate) fn wire_changed(&self, mask: &BitSet) -> BitSet {
        self.ty.wire_changed(&self.marks, mask)
    }

    /// Serialize the leaves `bits` selects, the bytes
    /// `encode_pv_field_with_bitset` writes for [`Self::to_tree`], or its
    /// error, with `out` as it was.
    pub(crate) fn encode_with_bitset(
        &self,
        bits: &BitSet,
        order: ByteOrder,
        out: &mut Vec<u8>,
    ) -> Result<(), EncodeError> {
        let start = out.len();
        for (i, leaf) in self.ty.selected(bits) {
            encode_pv_field(&self.slots[i], leaf, order, out).map_err(|e| {
                out.truncate(start);
                match self.ty.lookup.iter().find(|(_, at)| **at == i) {
                    Some((path, _)) => e.within(path),
                    None => e,
                }
            })?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pvdata::encode::{
        canonical_changed_bitset, changed_bitset_paths, encode_pv_field_with_bitset,
        marked_wire_changed_bitset,
    };
    use crate::pvdata::{ScalarType, ScalarValue, value_matches_descriptor};

    fn desc() -> Arc<FieldDesc> {
        Arc::new(FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![
                ("value".into(), FieldDesc::Scalar(ScalarType::Double)),
                (
                    "alarm".into(),
                    FieldDesc::Structure {
                        struct_id: "alarm_t".into(),
                        fields: vec![
                            ("severity".into(), FieldDesc::Scalar(ScalarType::Int)),
                            ("message".into(), FieldDesc::Scalar(ScalarType::String)),
                        ]
                        .into(),
                    },
                ),
                ("arr".into(), FieldDesc::ScalarArray(ScalarType::Double)),
            ]
            .into(),
        })
    }

    fn bits(n: usize, m: u32) -> BitSet {
        let mut b = BitSet::new();
        for i in (0..n).filter(|i| m & (1 << i) != 0) {
            b.set(i);
        }
        b
    }

    #[test]
    fn a_node_index_is_its_wire_bit() {
        let d = desc();
        let ty = FlatType::new(d.clone());
        assert_eq!(ty.nodes.len(), d.total_bits());
        for path in ["value", "alarm", "alarm.severity", "alarm.message", "arr"] {
            assert_eq!(ty.index(path), d.bit_for_path(path), "{path}");
        }
    }

    /// A structure lands member by member whatever its member order, and
    /// only a structure the tree gate would admit at that node lands, as
    /// [`FlatType::admits`] tells from its type.
    #[test]
    fn assign_takes_a_structure_of_the_node_s_shape() {
        let alarm = |id: &str, fields: Vec<(&str, PvField)>| {
            PvField::Structure(PvStructure {
                struct_id: id.into(),
                fields: fields.into_iter().map(|(n, v)| (n.into(), v)).collect(),
            })
        };
        let sevr = || PvField::Scalar(ScalarValue::Int(2));
        let msg = || PvField::Scalar(ScalarValue::String("hi".into()));
        let ty = FlatType::new(desc());
        let at = ty.bit_of("alarm").unwrap();

        let mut v = FlatValue::new(ty.clone());
        v.mark("value");
        let marks = v.marks().clone();
        let taken = alarm("alarm_t", vec![("message", msg()), ("severity", sevr())]);
        assert!(ty.admits(at, &taken.wire_descriptor().unwrap()));
        assert!(v.assign(at, taken));
        let mut want = FlatValue::new(ty.clone());
        want.set("alarm.severity", sevr());
        want.set("alarm.message", msg());
        assert_eq!(v.to_tree(), want.to_tree());
        assert_eq!(v.marks(), &marks);

        for refused in [
            alarm("alarm_t", vec![("severity", sevr())]),
            alarm(
                "alarm_t",
                vec![("severity", sevr()), ("message", msg()), ("x", sevr())],
            ),
            alarm("other_t", vec![("severity", sevr()), ("message", msg())]),
            sevr(),
        ] {
            assert!(
                !ty.admits(at, &refused.wire_descriptor().unwrap()),
                "{refused}"
            );
            assert!(
                !FlatValue::new(ty.clone()).assign(at, refused.clone()),
                "{refused}"
            );
            let mut tree = FlatValue::new(ty.clone()).to_tree();
            let PvField::Structure(root) = &mut tree else {
                unreachable!()
            };
            root.fields[1].1 = refused;
            assert!(value_matches_descriptor(&tree, &desc()).is_err());
        }
    }

    #[test]
    fn wire_changed_matches_marked_wire_changed_bitset() {
        let d = desc();
        let ty = FlatType::new(d.clone());
        let n = ty.nodes.len();
        for m in 0u32..(1 << n) {
            let marks = bits(n, m);
            for k in 0u32..(1 << n) {
                let mask = bits(n, k);
                let want = if marks.get(0) {
                    canonical_changed_bitset(&d, &mask)
                } else {
                    marked_wire_changed_bitset(&d, &changed_bitset_paths(&d, &marks), &mask)
                };
                assert_eq!(
                    ty.wire_changed(&marks, &mask),
                    want,
                    "marks {m:#b} mask {k:#b}"
                );
            }
        }
    }

    #[test]
    fn flat_wire_matches_tree_wire_for_every_bitset() {
        let d = desc();
        let ty = FlatType::new(d.clone());
        let mut flat = FlatValue::new(ty.clone());
        assert!(flat.lays_out(&d));
        for (path, v) in [
            ("value", PvField::Scalar(ScalarValue::Double(2.5))),
            ("alarm.severity", PvField::Scalar(ScalarValue::Int(3))),
            (
                "alarm.message",
                PvField::Scalar(ScalarValue::String("m".into())),
            ),
            ("arr", PvField::scalar_array_double(vec![1.0, 2.0])),
        ] {
            assert!(flat.set(path, v), "{path}");
        }
        assert!(!flat.set("alarm", PvField::Null));
        assert!(!flat.set("nope", PvField::Null));
        let tree = flat.to_tree();
        for o in [ByteOrder::Little, ByteOrder::Big] {
            for m in 0u32..(1 << ty.nodes.len()) {
                let bs = bits(ty.nodes.len(), m);
                let mut a = Vec::new();
                encode_pv_field_with_bitset(&tree, &d, &bs, 0, o, &mut a).unwrap();
                let mut b = Vec::new();
                flat.encode_with_bitset(&bs, o, &mut b).unwrap();
                assert_eq!(a, b, "bits {m:#b}");
            }
        }
    }

    #[test]
    fn a_leaf_off_its_type_encodes_as_the_tree_does() {
        let d = desc();
        for (value, fails) in [
            (PvField::Scalar(ScalarValue::Int(1)), false),
            (PvField::Scalar(ScalarValue::String("abc".into())), true),
            (PvField::Null, true),
        ] {
            let mut flat = FlatValue::new(FlatType::new(d.clone()));
            assert!(flat.set("value", value));
            let all = bits(flat.ty.nodes.len(), 1);
            let (mut tree, mut out) = (vec![7u8], vec![7u8]);
            let want = encode_pv_field_with_bitset(
                &flat.to_tree(),
                &d,
                &all,
                0,
                ByteOrder::Big,
                &mut tree,
            );
            let got = flat.encode_with_bitset(&all, ByteOrder::Big, &mut out);
            assert_eq!(got.is_err(), fails, "{got:?}");
            assert_eq!((got, &out), (want, &tree));
            assert_eq!(out == [7], fails, "a failed encode leaves nothing behind");
        }
    }

    #[test]
    fn a_proven_descriptor_admits_no_other() {
        let d = desc();
        let flat = FlatValue::new(FlatType::new(desc()));
        let unequal = Arc::new(FieldDesc::Scalar(ScalarType::Double));
        assert!(flat.lays_out(&d));
        assert!(!flat.lays_out(&unequal));
        assert!(flat.lays_out(&d), "the proven Arc is still laid out");
        drop(d);
        assert!(
            !flat.lays_out(&unequal),
            "a dropped proven Arc admits nothing new"
        );
        assert!(
            flat.lays_out(&desc()),
            "an equal descriptor is proven afresh"
        );
    }

    /// Members of one name each land in their own node.
    #[test]
    fn members_of_one_name_keep_their_places() {
        let int = || FieldDesc::Scalar(ScalarType::Int);
        let of = |fields: Vec<(String, FieldDesc)>| FieldDesc::Structure {
            struct_id: String::new(),
            fields: fields.into(),
        };
        let desc = Arc::new(of(vec![
            ("x".into(), int()),
            ("y".into(), int()),
            ("x".into(), int()),
            ("x".into(), of(vec![("z".into(), int())])),
            ("x".into(), int()),
        ]));
        let x = |i| PvField::Scalar(ScalarValue::Int(i));
        let tree = |m: Vec<(&str, PvField)>| {
            PvField::Structure(PvStructure {
                struct_id: String::new(),
                fields: m.into_iter().map(|(n, v)| (n.to_string(), v)).collect(),
            })
        };
        let inner = tree(vec![("z", x(3))]);
        let mut members = vec![("x", x(1)), ("y", x(0)), ("x", x(2)), ("x", inner)];
        members.push(("x", x(4)));
        let whole = tree(members.clone());
        members.swap(0, 1);
        let mut v = FlatValue::new(FlatType::new(desc.clone()));
        for given in [whole.clone(), tree(members.clone())] {
            assert!(v.ty().admits(0, &given.wire_descriptor().unwrap()));
            assert!(v.assign(0, given));
            assert_eq!(v.to_tree(), whole);
            assert!(v.lays_out(&desc));
        }
        members[2].0 = "y";
        assert!(!v.assign(0, tree(members)));
    }
}
