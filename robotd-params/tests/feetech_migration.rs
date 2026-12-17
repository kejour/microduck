use robotd_params::edit::Model;
use robotd_params::registry::{Kind, entry_for};
use robotd_params::{
    Bno08xFusion, ImuBusProtocol, Params, ParamsError, TrunkImuParams, TrunkImuSource,
};

fn load(text: &str) -> Result<Params, ParamsError> {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("robotd.toml");
    std::fs::write(&path, text).unwrap();
    Params::load(&path, true)
}

fn values(text: &str) -> toml::Value {
    toml::Value::try_from(load(text).unwrap()).unwrap()
}

fn module(protocol: &str, source: &str, address: u8, device: &str, raw_log: &str) -> String {
    format!(
        "[bus]\nprotocol = {protocol:?}\n[trunk_imu]\nsource = {source:?}\n\
         i2c_address = {address}\ni2c_device = {device:?}\nbno08x_raw_log = {raw_log:?}\n"
    )
}

#[test]
fn load_retains_explicit_feetech_protocol() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("robotd.toml");
    std::fs::write(&path, "[bus]\nprotocol = \"feetech\"\n").unwrap();

    // Older builds accept the file by pruning this key, silently losing the selected bus.
    let params = Params::load(&path, true).unwrap();
    let value = toml::Value::try_from(&params).unwrap();
    assert_eq!(
        value.get("bus").and_then(|bus| bus.get("protocol")),
        Some(&toml::Value::String("feetech".into()))
    );
}

#[test]
fn defaults_keep_existing_bus_behavior_and_inert_trunk_settings() {
    let value = values("");
    assert_eq!(value["bus"]["protocol"].as_str(), Some("dynamixel"));
    assert_eq!(value["bus"]["imu_protocol"].as_str(), Some("auto"));
    assert!(value["bus"].get("feetech_calibration").is_none());
    assert_eq!(value["bus"]["port"].as_str(), Some("/dev/ttyS2"));
    assert_eq!(value["bus"]["fast_sync_read"].as_bool(), Some(true));
    assert_eq!(value["trunk_imu"]["source"].as_str(), Some("bus"));
    assert_eq!(
        value["trunk_imu"]["i2c_device"].as_str(),
        Some("/dev/i2c-4")
    );
    assert_eq!(value["trunk_imu"]["i2c_address"].as_integer(), Some(0x4B));
    assert_eq!(value["trunk_imu"]["bno08x_fusion"].as_str(), Some("chip"));
    assert_eq!(value["trunk_imu"]["bno08x_raw_log"].as_str(), Some("off"));
}

#[test]
fn enum_values_round_trip_and_match_registry_choices() {
    for (key, labels) in [
        ("bus.protocol", &["dynamixel", "feetech"][..]),
        ("bus.imu_protocol", &["auto", "feetech", "dxl2"][..]),
        ("trunk_imu.source", &["bus", "bno08x", "lsm6dsv16x"][..]),
        ("trunk_imu.bno08x_fusion", &["chip", "gyro"][..]),
    ] {
        assert_eq!(
            entry_for(key).map(|entry| entry.kind),
            Some(Kind::Choice(labels))
        );
        let (section, field) = key.split_once('.').unwrap();
        for label in labels {
            // Deserialization alone checks every enum spelling, even inert module settings.
            let text = format!("[{section}]\n{field} = {label:?}\n");
            let params: Params = toml::from_str(&text).unwrap();
            let serialized = toml::Value::try_from(params).unwrap();
            assert_eq!(serialized[section][field].as_str(), Some(*label));
            let restored: Params = serialized.try_into().unwrap();
            assert_eq!(
                toml::Value::try_from(restored).unwrap()[section][field].as_str(),
                Some(*label)
            );
        }
    }
    assert_eq!(
        entry_for("bus.feetech_calibration").unwrap().kind,
        Kind::OptionalPath
    );
    assert_eq!(entry_for("trunk_imu.i2c_device").unwrap().kind, Kind::Text);
    assert_eq!(
        entry_for("trunk_imu.i2c_address").unwrap().kind,
        Kind::Integer
    );
    assert_eq!(
        entry_for("trunk_imu.bno08x_raw_log").unwrap().kind,
        Kind::Text
    );
}

#[test]
fn source_helpers_expose_the_serialized_labels_and_chip_addresses() {
    assert_eq!(
        TrunkImuSource::ALL.map(TrunkImuSource::label),
        ["bus", "bno08x", "lsm6dsv16x"]
    );
    assert_eq!(Bno08xFusion::ALL.map(Bno08xFusion::label), ["chip", "gyro"]);
    assert_eq!(
        [
            ImuBusProtocol::Auto,
            ImuBusProtocol::Feetech,
            ImuBusProtocol::Dxl2
        ]
        .map(ImuBusProtocol::label),
        ["auto", "feetech", "dxl2"]
    );
    assert!(TrunkImuSource::Bus.i2c_addresses().is_empty());
    assert_eq!(TrunkImuSource::Bno08x.i2c_addresses(), &[0x4A, 0x4B]);
    assert_eq!(TrunkImuSource::Lsm6dsv16x.i2c_addresses(), &[0x6A, 0x6B]);
    for (raw_log, expected) in [
        ("", None),
        ("off", None),
        ("relative.csv", None),
        ("/tmp/reports.csv", Some("/tmp/reports.csv")),
    ] {
        let params = TrunkImuParams {
            bno08x_raw_log: raw_log.into(),
            ..TrunkImuParams::default()
        };
        assert_eq!(params.bno08x_raw_log_path(), expected);
    }
}

#[test]
fn recognized_migration_fields_survive_recursive_unknown_key_pruning() {
    let value = values(
        r#"
[bus]
protocol = "feetech"
imu_protocol = "dxl2"
feetech_calibration = "relative/missing-calibration.json"
port = "/dev/ttyUSB9"
fast_sync_read = false
future_timing = 42
[trunk_imu]
source = "bno08x"
i2c_device = "/dev/i2c-9"
i2c_address = 74
bno08x_fusion = "gyro"
bno08x_raw_log = "/tmp/trunk-reports.csv"
future_alignment = "unrecognized"
[board]
version = "beta"
future_wiring = true
[pad_axes.drive.vyaw]
gain = 0.5
future_response = "soft"
[future]
setting = true
"#,
    );
    assert_eq!(value["bus"]["protocol"].as_str(), Some("feetech"));
    assert_eq!(value["bus"]["imu_protocol"].as_str(), Some("dxl2"));
    assert_eq!(
        value["bus"]["feetech_calibration"].as_str(),
        Some("relative/missing-calibration.json")
    );
    assert_eq!(value["bus"]["port"].as_str(), Some("/dev/ttyUSB9"));
    assert_eq!(value["bus"]["fast_sync_read"].as_bool(), Some(false));
    assert_eq!(value["trunk_imu"]["source"].as_str(), Some("bno08x"));
    assert_eq!(
        value["trunk_imu"]["i2c_device"].as_str(),
        Some("/dev/i2c-9")
    );
    assert_eq!(value["trunk_imu"]["i2c_address"].as_integer(), Some(74));
    assert_eq!(value["trunk_imu"]["bno08x_fusion"].as_str(), Some("gyro"));
    assert_eq!(
        value["trunk_imu"]["bno08x_raw_log"].as_str(),
        Some("/tmp/trunk-reports.csv")
    );
    assert_eq!(value["board"]["version"].as_str(), Some("beta"));
    assert_eq!(
        value["pad_axes"]["drive"]["vyaw"]["gain"].as_float(),
        Some(0.5)
    );
    assert_eq!(
        value["pad_axes"]["drive"]["vyaw"]["source"].as_str(),
        Some("right_x")
    );
    assert_eq!(
        value["pad_axes"]["drive"]["vyaw"]["invert"].as_bool(),
        Some(true)
    );
}

#[test]
fn unknown_future_keys_do_not_hide_invalid_recognized_enums() {
    for (section, field, invalid) in [
        ("bus", "protocol", "auto"),
        ("bus", "imu_protocol", "guess"),
        ("trunk_imu", "source", "autodetect"),
        ("trunk_imu", "bno08x_fusion", "automatic"),
    ] {
        let text =
            format!("[{section}]\n{field} = {invalid:?}\nfuture_key = true\n[future]\nkey = 1\n");
        let error = load(&text).unwrap_err();
        assert!(matches!(error, ParamsError::Parse { .. }), "{error}");
        assert!(error.to_string().contains(invalid), "{error}");
    }
}

#[test]
fn module_sources_validate_bus_pairing_and_chip_addresses() {
    for protocol in ["dynamixel", "feetech"] {
        for source in ["bno08x", "lsm6dsv16x"] {
            for address in [0, 0x4A, 0x4B, 0x6A, 0x6B, 0x7F] {
                let valid_address = match source {
                    "bno08x" => [0x4A, 0x4B].contains(&address),
                    _ => [0x6A, 0x6B].contains(&address),
                };
                let result = load(&module(protocol, source, address, "/dev/i2c-4", "off"));
                assert_eq!(
                    result.is_ok(),
                    protocol == "feetech" && valid_address,
                    "protocol={protocol}, source={source}, address={address:#04x}: {result:?}"
                );
                if let Err(error) = result {
                    assert!(error.to_string().contains("trunk_imu"), "{error}");
                    if protocol == "dynamixel" {
                        assert!(error.to_string().contains("bus.protocol"), "{error}");
                    } else {
                        assert!(error.to_string().contains("i2c_address"), "{error}");
                    }
                }
            }
        }
    }
}

#[test]
fn module_devices_must_be_nonblank_but_need_not_exist_or_be_absolute() {
    for (source, address) in [("bno08x", 0x4B), ("lsm6dsv16x", 0x6B)] {
        for device in ["", " ", "\t\n"] {
            let error = load(&module("feetech", source, address, device, "off")).unwrap_err();
            assert!(error.to_string().contains("i2c_device is empty"), "{error}");
        }
        assert!(
            load(&module(
                "feetech",
                source,
                address,
                "missing-relative-device",
                "off"
            ))
            .is_ok()
        );
    }
}

#[test]
fn bno_raw_logs_accept_only_source_sentinels_or_unix_absolute_paths() {
    for raw_log in ["", "off", "/tmp/missing-parent/reports.csv", "/"] {
        assert!(
            load(&module("feetech", "bno08x", 0x4B, "/dev/i2c-4", raw_log)).is_ok(),
            "{raw_log:?}"
        );
    }
    for raw_log in [
        "reports.csv",
        "./reports.csv",
        "OFF",
        "Off",
        " off ",
        "C:\\reports.csv",
        " ",
    ] {
        let error = load(&module("feetech", "bno08x", 0x4B, "/dev/i2c-4", raw_log)).unwrap_err();
        assert!(error.to_string().contains("bno08x_raw_log"), "{error}");
    }
}

#[test]
fn bus_ignores_inert_i2c_settings_and_lsm_ignores_bno_log_semantics() {
    for protocol in ["dynamixel", "feetech"] {
        assert!(load(&module(protocol, "bus", 0, " ", "relative.csv")).is_ok());
    }
    assert!(
        load(&module(
            "feetech",
            "lsm6dsv16x",
            0x6A,
            "/dev/i2c-4",
            "relative.csv"
        ))
        .is_ok()
    );
}

#[test]
fn independent_bus_protocol_overrides_and_calibration_paths_remain_permitted() {
    for protocol in ["dynamixel", "feetech"] {
        for imu_protocol in ["auto", "feetech", "dxl2"] {
            for calibration in ["", "relative/missing.json", "/nonexistent/calibration.json"] {
                let text = format!(
                    "[bus]\nprotocol={protocol:?}\nimu_protocol={imu_protocol:?}\nfeetech_calibration={calibration:?}\n"
                );
                let value = values(&text);
                assert_eq!(value["bus"]["protocol"].as_str(), Some(protocol));
                assert_eq!(value["bus"]["imu_protocol"].as_str(), Some(imu_protocol));
                assert_eq!(
                    value["bus"]["feetech_calibration"].as_str(),
                    Some(calibration)
                );
            }
        }
    }
}

#[test]
fn editor_saves_valid_module_config_and_rejects_invalid_pair_without_replacing_file() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("robotd.toml");
    let original = "# operator notes\n[control]\nhz = 75 # keep this comment\n";
    std::fs::write(&path, original).unwrap();
    let mut model = Model::load(&path).unwrap();
    for (key, input) in [
        ("bus.protocol", "feetech"),
        ("bus.imu_protocol", "dxl2"),
        ("bus.feetech_calibration", "relative/missing.json"),
        ("trunk_imu.source", "bno08x"),
        ("trunk_imu.i2c_address", "74"),
        ("trunk_imu.bno08x_fusion", "gyro"),
        ("trunk_imu.bno08x_raw_log", "/tmp/reports.csv"),
    ] {
        model.edit(entry_for(key).unwrap(), input).unwrap();
    }
    // A newer writer can add keys after this editor opens; save must merge and preserve them.
    let future = "\n# newer writer's section\n[future]\nopaque = 'keep exactly'\n";
    std::fs::write(&path, format!("{original}{future}")).unwrap();
    model.save().unwrap();
    let saved = std::fs::read_to_string(&path).unwrap();
    assert!(saved.contains("# operator notes"));
    assert!(saved.contains("hz = 75 # keep this comment"));
    assert!(saved.contains(future));
    let params = Params::load(&path, true).unwrap();
    let value = toml::Value::try_from(params).unwrap();
    assert_eq!(value["bus"]["protocol"].as_str(), Some("feetech"));
    assert_eq!(value["trunk_imu"]["source"].as_str(), Some("bno08x"));
    assert_eq!(value["trunk_imu"]["i2c_address"].as_integer(), Some(74));

    model
        .edit(entry_for("bus.protocol").unwrap(), "dynamixel")
        .unwrap();
    let error = model.save().unwrap_err();
    assert!(error.contains("trunk_imu"), "{error}");
    assert!(error.contains("bus.protocol"), "{error}");
    assert_eq!(std::fs::read_to_string(&path).unwrap(), saved);
    assert!(!path.with_extension("toml.new").exists());
}
