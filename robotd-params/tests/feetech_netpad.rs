use robotd_params::{Params, edit::Model, registry};
use std::path::Path;

const FT: &str = "[bus]\nprotocol = \"feetech\"\n";

fn parse(text: &str) -> Result<Params, robotd_params::ParamsError> {
    Params::from_text(Path::new("private.toml"), text)
}

#[test]
fn feetech_implicit_udp_timeout_is_250_without_changing_official_serde_defaults() {
    assert_eq!(parse(FT).unwrap().netpad.timeout_ms, 250);
    assert_eq!(
        parse(&format!("{FT}[netpad]\nenabled = true\n"))
            .unwrap()
            .netpad
            .timeout_ms,
        250
    );
    assert_eq!(Params::default().netpad.timeout_ms, 1000);
    assert_eq!(parse("").unwrap().netpad.timeout_ms, 1000);
    assert_eq!(
        toml::from_str::<Params>(FT).unwrap().netpad.timeout_ms,
        1000
    );
}

#[test]
fn feetech_enabled_udp_uses_legacy_timeout_and_port_gates() {
    for values in ["timeout_ms = 250", "timeout_ms = 350\nstale_ms = 0"] {
        assert!(
            parse(&format!("{FT}[netpad]\nenabled = true\n{values}\n")).is_ok(),
            "{values}"
        );
    }
    for values in [
        "timeout_ms = 0",
        "timeout_ms = 500",
        "timeout_ms = 1000",
        "port = 0",
        "timeout_ms = \"wrong\"",
    ] {
        assert!(
            parse(&format!("{FT}[netpad]\nenabled = true\n{values}\n")).is_err(),
            "{values}"
        );
    }
    assert!(
        parse(&format!(
            "{FT}[netpad]\nenabled = true\ntimeout_ms = 500\n[safety]\ndeadman_ms = 800\n"
        ))
        .is_ok()
    );
    assert!(
        parse(&format!(
            "{FT}[netpad]\nenabled = false\ntimeout_ms = 0\nport = 0\n"
        ))
        .is_ok()
    );
    // The official two-stage freshness/session rules retain their own defaults and gates.
    assert_eq!(
        parse("[netpad]\nenabled = true\n")
            .unwrap()
            .netpad
            .timeout_ms,
        1000
    );
    assert!(parse("[netpad]\nenabled = true\ntimeout_ms = 250\n").is_err());
    assert!(parse("[netpad]\nenabled = true\nstale_ms = 0\n").is_err());
}

#[test]
fn explicit_feetech_timeout_is_retained_in_inline_and_quoted_tables() {
    for text in [
        "netpad = { enabled = true, timeout_ms = 350 }\n[bus]\nprotocol = \"feetech\"\n[future]\nx = true\n",
        "[bus]\nprotocol = \"feetech\"\n[\"netpad\"]\nenabled = true\ntimeout_ms = 350\n",
    ] {
        assert_eq!(parse(text).unwrap().netpad.timeout_ms, 350);
    }
}

#[test]
fn disabled_explicit_u64_timeouts_survive_the_presence_check() {
    for value in [9223372036854775808_u64, u64::MAX] {
        for protocol in ["feetech", "dynamixel"] {
            let text = format!(
                "[bus]\nprotocol = \"{protocol}\"\n[netpad]\nenabled = false\ntimeout_ms = {value}\n"
            );
            assert_eq!(parse(&text).unwrap().netpad.timeout_ms, value);
        }
    }
}

#[test]
fn binding_readers_keep_explicit_and_empty_a_with_unrelated_large_u64() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("robotd.toml");
    for protocol in ["feetech", "dynamixel"] {
        for skill in ["custom", ""] {
            for value in [9223372036854775808_u64, u64::MAX] {
                let text = format!(
                    "[bus]\nprotocol = \"{protocol}\"\n[netpad]\nenabled = false\ntimeout_ms = {value}\n[pad]\na = \"{skill}\"\n"
                );
                std::fs::write(&path, &text).unwrap();
                assert_eq!(Params::load(&path, true).unwrap().netpad.timeout_ms, value);
                let bindings = robotd_params::edit::pad_bindings(&path).unwrap();
                assert_eq!(bindings.skill("a"), Some(skill));
            }
        }
    }
}

#[test]
fn binding_projection_keeps_the_shared_type_gate_and_ignores_retired_down() {
    let path = Path::new("private.toml");
    for key in ["a", "dpad_down"] {
        assert!(
            robotd_params::PadBindings::from_text(path, &format!("{FT}[pad]\n{key} = 7\n"), None)
                .is_err()
        );
    }
    let bindings =
        robotd_params::PadBindings::from_text(path, "[pad]\ndpad_down = 7\na = \"\"\n", None)
            .unwrap();
    assert_eq!(bindings.skill("a"), Some(""));
    assert_eq!(bindings.skill("dpad_down"), None);
}

#[test]
fn feetech_editor_displays_and_resets_the_effective_udp_default() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("robotd.toml");
    std::fs::write(
        &path,
        format!("# preserved\n{FT}[netpad]\ntimeout_ms = 400\n[future]\nx = true\n"),
    )
    .unwrap();
    let mut model = Model::load(&path).unwrap();
    let row = model
        .rows()
        .into_iter()
        .find(|row| row.entry.key == "netpad.timeout_ms")
        .unwrap();
    assert_eq!(row.default, "250");
    model.edit(row.entry, &row.default).unwrap();
    model.save().unwrap();
    let text = std::fs::read_to_string(&path).unwrap();
    assert!(!text.contains("timeout_ms ="));
    assert!(text.contains("# preserved") && text.contains("[future]"));
    assert_eq!(Params::load(&path, true).unwrap().netpad.timeout_ms, 250);
}

#[test]
fn queued_udp_reset_cannot_change_meaning_across_input_profiles() {
    for (initial, default, target, final_default) in
        [(FT, "250", "dynamixel", 1000), ("", "1000", "feetech", 250)]
    {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("robotd.toml");
        std::fs::write(&path, initial).unwrap();
        let mut model = Model::load(&path).unwrap();
        let timeout = registry::entry_for("netpad.timeout_ms").unwrap();
        model.edit(timeout, default).unwrap();
        model
            .edit(registry::entry_for("bus.protocol").unwrap(), target)
            .unwrap();
        assert!(model.save().is_err());
        assert_eq!(std::fs::read_to_string(&path).unwrap(), initial);
        let row = model
            .rows()
            .into_iter()
            .find(|row| row.entry.key == timeout.key)
            .unwrap();
        model.edit(row.entry, &row.default).unwrap();
        model.save().unwrap();
        assert_eq!(
            Params::load(&path, true).unwrap().netpad.timeout_ms,
            final_default
        );
    }
}
