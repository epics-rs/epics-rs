//! The zstd codecs are ours, not ADCore's, so the HDF5 and codec menus name
//! them only when the template is loaded with `ZSTD=`. Their places in the menu
//! are taken, and read back, either way.
#![cfg(feature = "ioc")]

use std::collections::HashMap;
use std::sync::Arc;

use ad_core_rs::AD_CORE_DIR;
use ad_core_rs::codec::CodecName;
use ad_core_rs::plugin::runtime::{
    DEFAULT_PLUGIN_THREADS, NDPluginProcess, PluginRuntimeHandle, create_plugin_runtime,
};
use ad_core_rs::plugin::wiring::WiringRegistry;
use ad_plugins_rs::codec::{CodecMode, CodecProcessor};
use ad_plugins_rs::file_hdf5::Hdf5FileProcessor;
use asyn_rs::adapter::register_asyn_device_support_for_builder;
use asyn_rs::asyn_record::asyn_record_factory;
use epics_base_rs::error::CaResult;
use epics_base_rs::runtime::task::{self, timeout};
use epics_base_rs::server::autosave::backup::BackupConfig;
use epics_base_rs::server::autosave::save_set::{SaveSetConfig, SaveStrategy};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::busy::BusyRecord;
use epics_base_rs::types::EpicsValue;
use fact_budget::FACT_BUDGET;

/// A plugin, its menu record, and what the menu holds.
struct Menu {
    template: &'static str,
    record: &'static str,
    cs: &'static [&'static str],
    /// The place, the name and the plugin's own value of each of ours.
    ours: [(u16, &'static str, f64); 2],
}

const HDF5: Menu = Menu {
    template: "NDFileHDF5.template",
    record: "T:R:Compression",
    cs: &[
        "None", "N-bit", "szip", "zlib", "Blosc", "BSLZ4", "LZ4", "JPEG",
    ],
    ours: [(8, "ZSTD", 9.0), (9, "BSZSTD", 10.0)],
};

const CODEC: Menu = Menu {
    template: "NDCodec.template",
    record: "T:R:Compressor",
    cs: &["None", "JPEG", "Zlib", "Blosc", "LZ4", "LZ4HDF5", "BSLZ4"],
    ours: [(7, "Zstd", 7.0), (8, "BSZstd", 8.0)],
};

struct Rig {
    menu: &'static Menu,
    db: Arc<PvDatabase>,
    _plugin: PluginRuntimeHandle,
}

impl Rig {
    async fn hdf5(zstd: Option<&str>) -> Self {
        Self::new(&HDF5, Hdf5FileProcessor::new(), zstd, None).await
    }

    async fn codec(zstd: Option<&str>) -> Self {
        Self::new(&CODEC, codec(), zstd, None).await
    }

    /// An IOC whose template has `zstd` for ZSTD; `saved`, the number autosave
    /// wrote for the menu record before the last exit.
    async fn new<P: NDPluginProcess>(
        menu: &'static Menu,
        processor: P,
        zstd: Option<&str>,
        saved: Option<u16>,
    ) -> Self {
        let db = Arc::new(PvDatabase::new());
        let claim = asyn_rs::registry::claim_port("ZSTD_MENU").unwrap();
        let (plugin, _) = create_plugin_runtime(
            &claim,
            processor,
            0,
            10,
            0,
            "",
            Arc::new(WiringRegistry::new()),
            DEFAULT_PLUGIN_THREADS,
        );
        claim
            .publish(
                plugin.port_runtime().port_handle().clone(),
                db.scan_control().interrupt_gate(),
            )
            .unwrap();

        let mut macros: HashMap<String, String> = [
            ("P", "T:"),
            ("R", "R:"),
            ("PORT", "ZSTD_MENU"),
            ("NDARRAY_PORT", ""),
        ]
        .map(|(k, v)| (k.into(), v.into()))
        .into();
        macros.extend(zstd.map(|v| ("ZSTD".into(), v.into())));
        let db_dir = format!("{AD_CORE_DIR}/db");
        // nextest gives each test a process of its own.
        unsafe { std::env::set_var("EPICS_DB_INCLUDE_PATH", &db_dir) };
        let (asyn_type, asyn_record) = asyn_record_factory();
        let mut builder =
            register_asyn_device_support_for_builder(IocBuilder::new().with_database(db.clone()))
                .register_record_type("busy", || Box::new(BusyRecord::default()))
                .register_record_type(asyn_type, asyn_record)
                .db_file(&format!("{db_dir}/{}", menu.template), &macros)
                .unwrap();
        let dir = tempfile::tempdir().unwrap();
        if let Some(saved) = saved {
            let save_path = dir.path().join("menu.sav");
            let text = format!(
                "# save/restore V5.10.2\tAutomatically generated - DO NOT MODIFY - 261020-120000\n\
                 {} {saved}\n<END>\n",
                menu.record
            );
            std::fs::write(&save_path, text).unwrap();
            let config = SaveSetConfig {
                name: "menu".into(),
                save_path,
                request_file: None,
                request_pvs: vec![menu.record.into()],
                backup: BackupConfig { enable_savb: false },
                macros: HashMap::new(),
                macro_string: None,
                search_paths: Vec::new(),
            };
            builder = builder.autosave(config, SaveStrategy::Manual);
        }
        let ioc = builder.build_ioc().await.expect("iocBuild");
        assert!(ioc.run().await, "iocRun");
        Self {
            menu,
            db,
            _plugin: plugin,
        }
    }

    fn choices(&self, record: &str) -> Vec<String> {
        let record = self.db.get_record(record).unwrap();
        let states = record.read().record.enum_state_strings().unwrap();
        states
            .iter()
            .map(|s| s.as_str_lossy().into_owned())
            .collect()
    }

    async fn put(&self, value: EpicsValue) -> CaResult<()> {
        self.db
            .put_record_field_from_ca_no_notify(self.menu.record, "VAL", value)
            .await
    }

    /// The plugin reports its own value `raw`, at `place` in the menu.
    async fn reads_back(&self, place: u16, raw: f64) {
        let get = |pv: String| self.db.get_pv(pv).unwrap();
        let rbv = format!("{}_RBV", self.menu.record);
        let seen = async {
            while get(rbv.clone()) != EpicsValue::Enum(place) {
                task::yield_now().await;
            }
        };
        timeout(FACT_BUDGET, seen)
            .await
            .unwrap_or_else(|_| panic!("{rbv} is {:?}, not {place}", get(rbv.clone())));
        assert_eq!(get(format!("{rbv}.RVAL")).to_f64(), Some(raw));
    }

    fn offers(&self, ours: bool) {
        let mut want = self.menu.cs.to_vec();
        if ours {
            want.extend(self.menu.ours.map(|(_, name, _)| name));
        }
        for record in [self.menu.record.into(), format!("{}_RBV", self.menu.record)] {
            assert_eq!(self.choices(&record), want, "{record}");
        }
    }

    /// Each of ours put as its place in the menu, as a client writes a number.
    async fn takes_ours_by_number(&self) {
        for (place, _, raw) in self.menu.ours {
            self.put(EpicsValue::Double(place.into())).await.unwrap();
            self.reads_back(place, raw).await;
        }
    }

    async fn takes_ours_by_name(&self) {
        for (place, name, raw) in self.menu.ours {
            self.put(EpicsValue::String(name.into())).await.unwrap();
            self.reads_back(place, raw).await;
        }
    }

    /// A string is looked up in the menu, and its number there ends with it.
    async fn refuses_ours_as_a_string(&self) {
        for (place, name, _) in self.menu.ours {
            for text in [name.to_owned(), place.to_string()] {
                let put = self.put(EpicsValue::String(text.as_str().into())).await;
                assert!(put.is_err(), "{text}");
            }
        }
        self.reads_back(0, 0.0).await;
    }
}

fn codec() -> CodecProcessor {
    CodecProcessor::new(CodecMode::Compress {
        codec: CodecName::None,
        quality: 85,
    })
}

#[epics_base_rs::epics_test]
async fn hdf5_has_c_s_menu_and_takes_ours_by_number() {
    let rig = Rig::hdf5(None).await;
    rig.offers(false);
    rig.refuses_ours_as_a_string().await;
    rig.takes_ours_by_number().await;
}

#[epics_base_rs::epics_test]
async fn hdf5_names_ours_with_the_macro() {
    let rig = Rig::hdf5(Some("")).await;
    rig.offers(true);
    rig.takes_ours_by_name().await;
    rig.takes_ours_by_number().await;
}

#[epics_base_rs::epics_test]
async fn codec_has_c_s_menu_and_takes_ours_by_number() {
    let rig = Rig::codec(None).await;
    rig.offers(false);
    rig.refuses_ours_as_a_string().await;
    rig.takes_ours_by_number().await;
}

#[epics_base_rs::epics_test]
async fn codec_names_ours_with_the_macro() {
    let rig = Rig::codec(Some("")).await;
    rig.offers(true);
    rig.takes_ours_by_name().await;
    rig.takes_ours_by_number().await;
}

/// A site that had chosen one of ours finds it again after the upgrade.
#[epics_base_rs::epics_test]
async fn a_saved_bszstd_is_restored_at_boot_without_the_macro() {
    let rig = Rig::new(&HDF5, Hdf5FileProcessor::new(), None, Some(9)).await;
    rig.reads_back(9, 10.0).await;
}

#[epics_base_rs::epics_test]
async fn a_saved_codec_bszstd_is_restored_at_boot_without_the_macro() {
    let rig = Rig::new(&CODEC, codec(), None, Some(8)).await;
    rig.reads_back(8, 8.0).await;
}
