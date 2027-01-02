//! Every menu of our areaDetector templates is ADCore's, text by text with its
//! value: a client that checks a menu against C's (ophyd-async does at
//! connect) refuses the whole device over one choice more.
#![cfg(feature = "ioc")]

use std::collections::{BTreeMap, HashMap};
use std::path::Path;

use ad_core_rs::AD_CORE_DIR;
use epics_base_rs::reference::{ReferenceTree, reference_path};
use epics_base_rs::server::db_loader::{DbLoadConfig, parse_db_file};

/// Its `substitute "R=$(R)1:"` names R by R, which neither msi nor our reader
/// resolves; its menus are those of NDROIStat and NDROIStatN.
const UNREADABLE: &str = "NDROIStat8.template";

const TEXTS: [(&str, &str); 18] = [
    ("ZNAM", ""),
    ("ONAM", ""),
    ("ZRST", "ZRVL"),
    ("ONST", "ONVL"),
    ("TWST", "TWVL"),
    ("THST", "THVL"),
    ("FRST", "FRVL"),
    ("FVST", "FVVL"),
    ("SXST", "SXVL"),
    ("SVST", "SVVL"),
    ("EIST", "EIVL"),
    ("NIST", "NIVL"),
    ("TEST", "TEVL"),
    ("ELST", "ELVL"),
    ("TVST", "TVVL"),
    ("TTST", "TTVL"),
    ("FTST", "FTVL"),
    ("FFST", "FFVL"),
];

/// Record name to its type and its choices, each with its value.
type Menus = BTreeMap<String, (String, Vec<(&'static str, String, Option<String>)>)>;

fn menus(dir: &Path, template: &str) -> Menus {
    let macros: HashMap<String, String> = [
        ("P", "T:"),
        ("R", "R:"),
        ("PORT", "PORT"),
        ("ATTR_IND", "0"),
        ("DATA_IND", "0"),
        ("N", "1"),
        ("O", "O:"),
        ("AXIS", "X"),
    ]
    .into_iter()
    .map(|(k, v)| (k.into(), v.into()))
    .collect();
    let config = DbLoadConfig {
        include_paths: vec![dir.to_path_buf()],
        ..DbLoadConfig::default()
    };
    let records = parse_db_file(&dir.join(template), &macros, &config)
        .unwrap_or_else(|e| panic!("{}/{template}: {e}", dir.display()));
    let mut menus = Menus::new();
    for def in records {
        if !["bo", "bi", "mbbo", "mbbi"].contains(&def.record_type.as_str()) {
            continue;
        }
        // A later definition of a record adds to the first, as dbLoadRecords does.
        let mut fields: HashMap<String, String> = HashMap::new();
        for field in &def.fields {
            fields.insert(field.name.clone(), field.value.to_string());
        }
        let (_, choices) = menus
            .entry(def.name.to_string())
            .or_insert_with(|| (def.record_type.clone(), Vec::new()));
        for (text, value) in TEXTS {
            if let Some(t) = fields.get(text).filter(|t| !t.is_empty()) {
                choices.retain(|(name, ..)| *name != text);
                choices.push((text, t.clone(), fields.get(value).cloned()));
            }
        }
    }
    menus
}

#[test]
fn every_menu_has_c_s_choices() {
    let ours = Path::new(AD_CORE_DIR).join("db");
    let cs = reference_path(ReferenceTree::Modules, "ADCore/ADApp/Db");
    let mut templates: Vec<String> = std::fs::read_dir(&ours)
        .unwrap()
        .map(|e| e.unwrap().file_name().into_string().unwrap())
        .filter(|n| n.ends_with(".template") && n != UNREADABLE && cs.join(n).is_file())
        .collect();
    templates.sort();
    let (mut compared, mut differ) = (0, Vec::new());
    for template in &templates {
        let (rs, c) = (menus(&ours, template), menus(&cs, template));
        compared += c.len();
        for name in rs.keys().chain(c.keys().filter(|n| !rs.contains_key(*n))) {
            if rs.get(name) != c.get(name) {
                differ.push(format!(
                    "{template} {name}:\n  C  {:?}\n  rs {:?}",
                    c.get(name),
                    rs.get(name)
                ));
            }
        }
    }
    assert!(compared > 200, "{compared} menus in {templates:?}");
    assert!(differ.is_empty(), "{}", differ.join("\n"));
}
