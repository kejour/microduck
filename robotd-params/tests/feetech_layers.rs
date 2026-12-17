//! The official image/user layers must retain the local Feetech profile semantics.
use robotd_params::Params;
use std::path::Path;

#[test]
fn custom_feetech_params_remain_standalone() {
    assert!(
        robotd_params::user_layer_for(Path::new("/etc/robot/feetech-ft5/robotd.toml")).is_none()
    );
    assert_eq!(
        robotd_params::user_layer_for(Path::new(robotd_params::DEFAULT_PATH)),
        Some(Path::new(robotd_params::USER_PATH).to_path_buf())
    );
}

#[test]
fn feetech_layer_merge_retains_protocol_defaults_and_explicit_user_timeout() {
    let dir = tempfile::tempdir().unwrap();
    let base = dir.path().join("base.toml");
    let user = dir.path().join("user.toml");
    std::fs::write(
        &base,
        "[bus]\nprotocol = \"feetech\"\nport = \"/dev/test-only\"\n",
    )
    .unwrap();
    std::fs::write(&user, "[control]\nhz = 100\n[future]\nuntouched = true\n").unwrap();
    let params = Params::load_layered(&base, &user, true).unwrap();
    assert_eq!(params.netpad.timeout_ms, 250);
    assert_eq!(params.control.hz, 100);
    assert_eq!(params.bus.port, "/dev/test-only");
    assert!(params.user_layer_rejected.is_none());

    std::fs::write(&user, "[netpad]\nenabled = true\ntimeout_ms = 350\n").unwrap();
    assert_eq!(
        Params::load_layered(&base, &user, true)
            .unwrap()
            .netpad
            .timeout_ms,
        350
    );
}

#[test]
fn invalid_feetech_user_layer_is_rejected_as_a_whole() {
    let dir = tempfile::tempdir().unwrap();
    let base = dir.path().join("base.toml");
    let user = dir.path().join("user.toml");
    std::fs::write(&base, "[bus]\nprotocol = \"feetech\"\n").unwrap();
    std::fs::write(
        &user,
        "[netpad]\nenabled = true\ntimeout_ms = 1000\n[control]\nhz = 100\n",
    )
    .unwrap();
    let params = Params::load_layered(&base, &user, true).unwrap();
    assert!(params.user_layer_rejected.is_some());
    assert_eq!(params.control.hz, 50);
    assert!(!params.netpad.enabled);
    assert_eq!(params.netpad.timeout_ms, 250);
}

#[test]
fn layered_editor_uses_the_inherited_feetech_profile_and_base_default() {
    let dir = tempfile::tempdir().unwrap();
    let base = dir.path().join("base.toml");
    let user = dir.path().join("user.toml");
    std::fs::write(
        &base,
        "[bus]\nprotocol = \"feetech\"\n[netpad]\ntimeout_ms = 350\n",
    )
    .unwrap();
    std::fs::write(&user, "# keep this\n[future]\nx = true\n").unwrap();
    let original_base = std::fs::read(&base).unwrap();
    let mut model = robotd_params::edit::Model::load_layered(&base, &user).unwrap();
    let row = model
        .rows()
        .into_iter()
        .find(|r| r.entry.key == "netpad.timeout_ms")
        .unwrap();
    assert_eq!(
        row.default, "350",
        "reset follows the image's explicit setting"
    );
    model.edit(row.entry, "400").unwrap();
    model
        .save()
        .expect("the inherited Feetech profile applies to user edits");
    assert_eq!(
        Params::load_layered(&base, &user, true)
            .unwrap()
            .netpad
            .timeout_ms,
        400
    );
    assert_eq!(std::fs::read(&base).unwrap(), original_base);
    assert!(std::fs::read_to_string(&user).unwrap().contains("[future]"));
    model.edit(row.entry, "350").unwrap();
    model.save().unwrap();
    assert!(
        !std::fs::read_to_string(&user)
            .unwrap()
            .contains("timeout_ms")
    );
}

#[test]
fn pure_captured_layer_validation_uses_the_daemons_whole_config_gate() {
    let base = "[netpad]\nenabled = true\n";
    assert!(
        Params::from_layered_text(
            base,
            Some("[netpad]\nenabled = false\n[future]\nx = true\n")
        )
        .is_ok()
    );
    assert!(
        Params::from_layered_text(base, Some("[control]\nhz = 0\n[netpad]\nenabled = false\n"))
            .is_err()
    );
    assert!(
        Params::from_layered_text("[control]\nhz = 0\n", Some("[control]\nhz = 50\n")).is_err()
    );
}

#[test]
fn clearing_protocol_to_the_feetech_base_retains_its_input_defaults() {
    let dir = tempfile::tempdir().unwrap();
    let base = dir.path().join("base.toml");
    let user = dir.path().join("user.toml");
    std::fs::write(&base, "[bus]\nprotocol = 'feetech'\n").unwrap();
    std::fs::write(&user, "# owner\n").unwrap();
    let mut model = robotd_params::edit::Model::load_layered(&base, &user).unwrap();
    model
        .edit(
            robotd_params::registry::entry_for("bus.protocol").unwrap(),
            "feetech",
        )
        .unwrap();
    let rows = model.rows();
    let row = |key| rows.iter().find(|r| r.entry.key == key).unwrap();
    assert_eq!(row("netpad.timeout_ms").default, "250");
    assert_eq!(row("pad.a").default, "ground_pick");
    model.edit(row("pad.a").entry, "bow").unwrap();
    model
        .save()
        .expect("resetting to the inherited protocol keeps queued Feetech edits valid");
    assert_eq!(
        Params::load_layered(&base, &user, true)
            .unwrap()
            .bus
            .protocol,
        robotd_params::BusProtocol::Feetech
    );
}

#[test]
fn an_invalid_base_cannot_be_opened_or_repaired_through_the_owner_editor() {
    let dir = tempfile::tempdir().unwrap();
    let base = dir.path().join("base.toml");
    let user = dir.path().join("user.toml");
    std::fs::write(&base, "[control]\nhz = 0\n").unwrap();
    std::fs::write(&user, "[control]\nhz = 50\n").unwrap();
    assert!(Params::load_layered(&base, &user, true).is_err());
    assert!(
        robotd_params::edit::Model::load_layered(&base, &user).is_err(),
        "the editor cannot open a base the daemon refuses independently"
    );
}

#[test]
fn custom_community_consent_requires_a_valid_standalone_config() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("custom.toml");
    std::fs::write(
        &path,
        "[control]\nhz = 0\n[policy]\nallow_community = true\n",
    )
    .unwrap();
    assert!(Params::load(&path, true).is_err());
    assert!(
        !robotd_params::PolicyParams::community_allowed(&path),
        "an invalid standalone config cannot grant consent"
    );
}
