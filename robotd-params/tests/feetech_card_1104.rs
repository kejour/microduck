//! The public 1104 image's `/etc/robot/feetech-ft5/robotd.toml`, byte for byte as it is on the
//! card (control.48 wrote it), read through the loader `robotd --params <file>` uses. A key this
//! build cannot read would be dropped with only a warning, and the duck would quietly behave
//! differently; this pins every key the card has.
use robotd_params::{BusProtocol, ImuBusProtocol, Mode, Params, Slot};
use std::path::{Path, PathBuf};

fn card(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../test-data/card-1104")
        .join(name)
}

const MODELS: &str = "/opt/robot/feetech-ft5-r5/models";

fn model(hash: &str) -> PathBuf {
    PathBuf::from(format!("{MODELS}/{hash}/policy.onnx"))
}

#[test]
fn the_1104_card_config_loads_with_nothing_dropped() {
    let path = card("robotd.toml");
    // What `robotd --params /etc/robot/feetech-ft5/robotd.toml` runs: not the layered default
    // path, so the file is read on its own.
    assert!(robotd_params::user_layer_for(&path).is_none());
    let p = Params::load(&path, true).expect("the card's robotd.toml loads");

    // Nothing silently ignored. (`[pad] dpad_down` is the Feetech pad's own key and is read
    // by the pad bindings below, not by `Params`.)
    let text = std::fs::read_to_string(&path).unwrap();
    let (_, ignored) = Params::parse(&text).unwrap();
    assert!(ignored.is_empty(), "keys this build drops: {ignored:?}");

    // [bus]
    assert_eq!(p.bus.protocol, BusProtocol::Feetech);
    assert_eq!(p.bus.imu_protocol, ImuBusProtocol::Auto);
    assert_eq!(p.bus.port, "/dev/ttyS2");
    assert_eq!(
        p.bus.feetech_calibration.as_deref(),
        Some(Path::new("/etc/robot/feetech-ft5/hd1910-calibration.toml"))
    );
    assert_eq!(p.control.hz, 50);

    // [policy]
    let policy = &p.policy;
    assert!(policy.custom_only, "control.48's self-trained-only switch");
    assert!(policy.enabled);
    assert_eq!(policy.mode, Mode::Walk);
    let walk = model("1cbf8730eadd75a5704332c9f3c10f60");
    let sitstand = model("1c94934c6421ec72ed48079cea749668");
    let ground_pick = model("b14e3a8b56ddbb8d2d831e727774a168");
    let kick_left = model("ee0376c927044cdece056ba1d3e6eac7");
    let kick_right = model("67ad09d82f4865d222a7ae06f250cf9f");
    let roulade = model("59e15d7b04d0c40e9b11b8a70bdecae6");
    assert_eq!(policy.slot(Slot::Walk).as_deref(), Some(walk.as_path()));
    assert_eq!(policy.slot(Slot::SitStand).as_deref(), Some(sitstand.as_path()));
    assert_eq!(policy.slot(Slot::Stand).as_deref(), Some(Path::new("none")));
    assert_eq!(
        policy.slot(Slot::GroundPick).as_deref(),
        Some(ground_pick.as_path())
    );
    assert_eq!(policy.slot(Slot::KickLeft).as_deref(), Some(kick_left.as_path()));
    assert_eq!(
        policy.slot(Slot::KickRight).as_deref(),
        Some(kick_right.as_path())
    );
    assert_eq!(policy.slot(Slot::Roulade).as_deref(), Some(roulade.as_path()));
    assert_eq!(policy.gain, 5);
    assert_eq!(policy.action_scale, Some(0.7));
    assert_eq!(policy.standing_action_scale, 1.0);
    assert_eq!(policy.ground_pick_period, Some(4.0));
    assert_eq!(policy.ground_pick_action_scale, Some(1.0));
    assert_eq!(policy.ground_pick_gain_ratio, 1.0);

    let resolved = policy.resolved();
    assert_eq!(resolved.walk, walk);
    assert_eq!(resolved.stand, None, "\"none\" switches the slot off");
    assert_eq!(resolved.sitstand, Some(sitstand));
    assert_eq!(resolved.roulade, Some(roulade.clone()));
    assert_eq!(resolved.gain, 5);
    assert_eq!(resolved.action_scale, 0.7);

    // [[policy.skill]], in the card's order, with every field the card wrote.
    let skills = &policy.skills;
    let names: Vec<&str> = skills.iter().map(|s| s.name.as_str()).collect();
    assert_eq!(names, ["roulade", "kick_right", "kick_left", "roller_stand"]);
    let roll = &skills[0];
    assert_eq!(roll.path, None, "roulade's path is [policy] roulade");
    assert_eq!(roll.duration, 1.0);
    assert!(roll.chain);
    assert_eq!(roll.command, [0.0; 3]);
    assert_eq!(roll.unwind, [0.0; 3]);
    assert_eq!(roll.unwind_s, 0.0);
    assert_eq!(roll.params.action_scale, Some(1.0));
    assert_eq!(roll.params.gain_ratio, Some(1.0));
    for (skill, path) in [(&skills[1], &kick_right), (&skills[2], &kick_left)] {
        assert_eq!(skill.path.as_ref(), Some(path), "{}", skill.name);
        assert_eq!(skill.duration, 0.5);
        assert!(!skill.chain);
        assert_eq!(skill.params.action_scale, Some(1.0));
        assert_eq!(skill.params.gain_ratio, None);
    }
    let roller = &skills[3];
    assert_eq!(
        roller.path.as_deref(),
        Some(Path::new(
            "/opt/robot/feetech-ft5-r5/roller/standup/policy.onnx"
        ))
    );
    assert_eq!(roller.duration, 5.0);
    assert!(!roller.chain);
    assert_eq!(roller.params.action_scale, Some(1.0));

    // [safety]
    assert!(!p.safety.limp_fall);
    assert!(!p.safety.battery_empty_shutdown);

    // [audio]
    assert!(p.audio.enabled);
    assert_eq!(p.audio.device, "plughw:aic3104");
    assert_eq!(p.audio.bank, Path::new("/var/lib/robot/sounds"));
}

/// The card's five pad bindings, through the reader robotd's `pad.bindings` and `padd` use.
#[test]
fn the_1104_card_pad_bindings_are_all_five() {
    let path = card("robotd.toml");
    let bindings = robotd_params::edit::pad_bindings(&path).expect("pad bindings load");
    assert_eq!(bindings.profile, robotd_params::PadProfile::Feetech);
    for (button, skill) in [
        ("a", "ground_pick"),
        ("x", "roulade"),
        ("lb", "kick_left"),
        ("rb", "kick_right"),
        ("dpad_down", "sit_toggle"),
    ] {
        assert_eq!(bindings.skill(button), Some(skill), "{button}");
    }
    // And padd-feetech's own read of the same text.
    let text = std::fs::read_to_string(&path).unwrap();
    assert_eq!(
        robotd_params::PadBindings::from_text(
            &path,
            &text,
            Some(robotd_params::PadProfile::Feetech)
        )
        .unwrap(),
        bindings
    );
}
