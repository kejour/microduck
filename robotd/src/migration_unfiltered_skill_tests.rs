use super::*;
use duck_control::{Sensors, imu::ImuData, model::MOUTH_INDEX, policy::PolicyPaths};
use std::path::Path;

/// Old exports retain their independent raw-action EMA and target low-pass stages.
#[test]
#[ignore = "requires ONNX Runtime >= 1.23"]
fn legacy_contract_keeps_home_scale_ema_and_raw_action_feedback() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"));
    let source = root.join("../test-data/roulade-legacy");
    let temp = tempfile::tempdir().unwrap();
    for name in ["policy.onnx", "manifest.json", "deployment-contract.json"] {
        std::fs::copy(source.join(name), temp.path().join(name)).unwrap();
    }
    let contract_path = temp.path().join("deployment-contract.json");
    let mut json: serde_json::Value =
        serde_json::from_slice(&std::fs::read(&contract_path).unwrap()).unwrap();
    json["action_ema_old_weight"] = serde_json::json!(0.25);
    json["actions"]["joint_pos"]["scale"] = serde_json::json!(0.6);
    for joint in json["model"]["joints"].as_array_mut().unwrap() {
        if let Some(home) = joint["home_rad"].as_f64() {
            joint["home_rad"] = serde_json::json!(home + 0.17);
        }
    }
    std::fs::write(contract_path, serde_json::to_vec(&json).unwrap()).unwrap();
    let paths = PolicyPaths {
        walk: root.join("../duck-control/tests/fixtures/feedforward.onnx"),
        skills: vec![temp.path().join("policy.onnx")],
        ..Default::default()
    };
    let mut reference = Policy::load(&paths, 0.05).unwrap();
    let contract = reference.contract(Net::Skill(0)).unwrap().clone();
    assert_eq!(contract.scale, 0.6);
    assert_eq!(contract.ema_old_weight, 0.25);
    let mut skill = robotd_params::SkillDef {
        name: "legacy_roll".into(),
        duration: 1.0,
        ..Default::default()
    };
    skill.params.action_scale = Some(0.8);
    let mut c = Controller::new(
        Policy::load(&paths, 0.05).unwrap(),
        Tuning::default(),
        SkillTuning {
            skills: vec![skill],
            ..Default::default()
        },
    );
    c.start_skill(0).unwrap();
    let mut raw = [0.0f32; NUM_JOINTS];
    let mut ema_before = contract.home;
    let mut filtered_before: Option<[f64; NUM_JOINTS]> = None;
    for frame in 0..12 {
        let sample = sensors(&contract.home, frame);
        let obs = Observation::build(
            duck_control::obs::Family::Legacy,
            &sample.imu,
            &sample.positions,
            &sample.velocities,
            &contract.home,
            &raw,
            &Command::default(),
        );
        let action = reference.infer(&obs, Net::Skill(0)).unwrap();
        raw = action.joints().0;
        let step = c
            .step(&sample, &Command::default(), false, 0.02, 1.1)
            .unwrap();
        assert_eq!(
            crate::control::legacy_slots(&c.last_action),
            crate::control::action_slots(&action)
        );
        let offsets = Observation::scatter_action(&crate::control::action_slots(&action));
        let ema = std::array::from_fn::<_, NUM_JOINTS, _>(|j| {
            0.25 * ema_before[j] + 0.75 * (contract.home[j] + 0.6 * 0.8 * 1.1 * offsets[j])
        });
        let expected = std::array::from_fn::<_, NUM_JOINTS, _>(|j| {
            let alpha = if HEAD_JOINTS.contains(&j) {
                0.5
            } else if j == MOUTH_INDEX {
                1.0
            } else {
                0.7
            };
            filtered_before.map_or(ema[j], |previous| {
                alpha * ema[j] + (1.0 - alpha) * previous[j]
            })
        });
        for j in 0..NUM_JOINTS {
            assert!(
                (step.targets[j] - expected[j]).abs() < 1e-9,
                "frame {frame}, joint {j}"
            );
        }
        ema_before = ema;
        filtered_before = Some(expected);
    }
}

const ROLL_SHA: &str = "59e15d7b04d0c40e9b11b8a70bdecae6da87a5e096efc204fb58eea304fcbbac";
const PICK_SHA: &str = "b14e3a8b56ddbb8d2d831e727774a168c8f5b00194e3e431ae7593a840498c69";
const WALK_SHA: &str = "1cbf8730eadd75a5704332c9f3c10f60bfa9412135b907831c9dbd731ce1795f";

fn configured() -> (Controller, Policy) {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../policies");
    let paths = PolicyPaths {
        walk: root.join("walk/policy.onnx"),
        ground_pick: Some(root.join("ground_pick/policy.onnx")),
        skills: vec![root.join("roulade/policy.onnx")],
        ..Default::default()
    };
    let mut roll = robotd_params::SkillDef {
        name: "roulade".into(),
        duration: 1.0,
        chain: true,
        ..Default::default()
    };
    roll.params.action_scale = Some(1.0);
    roll.path = Some(paths.skills[0].clone());
    let skills = SkillTuning {
        skills: vec![roll],
        ..Default::default()
    };
    assert_eq!(skills.ground_pick_period, 4.0);
    assert_eq!(skills.ground_pick_end_phase, 0.7);
    assert_eq!(skills.ground_pick_action_scale, 1.0);
    let c = Controller::new(
        Policy::load(&paths, 0.05).unwrap(),
        Tuning {
            action_scale: 0.63,
            head_lowpass: Some(0.42),
            legs_lowpass: Some(0.68),
            ..Default::default()
        },
        skills,
    );
    (c, Policy::load(&paths, 0.05).unwrap())
}

fn sensors(home: &[f64; NUM_JOINTS], i: usize) -> Sensors {
    let t = i as f64 * 0.02;
    Sensors {
        positions: std::array::from_fn(|j| home[j] + (t + j as f64 * 0.2).sin() * 0.08),
        velocities: std::array::from_fn(|j| (t + j as f64 * 0.2).cos() * 0.08),
        imu: ImuData {
            gyro: [t.sin() * 0.2, t.cos() * 0.1, -0.12],
            gravity: [t.sin(), 0.0, -t.cos()],
            ..Default::default()
        },
        ..Default::default()
    }
}

/// Build the network input without the Controller/Observation builder. Hardware
/// feedback is already encoder-side: neither model asks for synthetic lash,
/// simulated sensor delays or filtered/scaled previous policy outputs.
fn raw_observation(
    s: &Sensors,
    home: &[f64; NUM_JOINTS],
    previous: &[f32; duck_control::obs::ACTION_LEN],
    twist: [f64; 3],
) -> Observation {
    let mut data = [0.0; 61];
    data[..3].copy_from_slice(&s.imu.gyro.map(|v| v as f32));
    data[3..6].copy_from_slice(&s.imu.gravity.map(|v| v as f32));
    for (slot, joint) in (0..NUM_JOINTS).filter(|j| *j != MOUTH_INDEX).enumerate() {
        data[6 + slot] = (s.positions[joint] - home[joint]) as f32;
        data[20 + slot] = s.velocities[joint] as f32;
    }
    data[34..48].copy_from_slice(previous);
    data[48..51].copy_from_slice(&twist.map(|v| v as f32));
    Observation::from(data)
}

fn assert_direct(c: &Controller, actual: &Step, home: &[f64; NUM_JOINTS], voltage: f64) {
    assert_eq!(c.applied_action_scale(), Some(voltage));
    assert_eq!(c.active_target_filters(), (1.0, 1.0));
    assert!(!c.active_uniform_profile());
    for joint in (0..NUM_JOINTS).filter(|j| *j != MOUTH_INDEX) {
        let expected = home[joint] + voltage * c.last_action[joint] as f64;
        assert!(
            (actual.targets[joint] - expected).abs() < 1e-9,
            "joint {joint}"
        );
    }
    assert_eq!(actual.targets[MOUTH_INDEX], home[MOUTH_INDEX]);
}

fn assert_returns_to_joint_walk(c: &mut Controller, home: &[f64; NUM_JOINTS]) {
    let before = c.previous.unwrap();
    let step = c
        .step(&sensors(home, 0), &Command::default(), false, 0.02, 1.1)
        .unwrap();
    assert_eq!(step.label, "walk");
    assert_eq!(c.active_model().unwrap().sha256, WALK_SHA);
    assert_eq!(c.applied_action_scale(), Some(1.1));
    assert_eq!(c.active_target_filters(), (0.5, 0.7));
    assert!(c.active_uniform_profile());
    let offsets = crate::control::legacy_offsets(&c.last_action);
    for j in 0..NUM_JOINTS {
        let alpha = if HEAD_JOINTS.contains(&j) {
            0.5
        } else if j == MOUTH_INDEX {
            1.0
        } else {
            0.7
        };
        let expected = alpha * (home[j] + 1.1 * offsets[j]) + (1.0 - alpha) * before[j];
        assert!(
            (step.targets[j] - expected).abs() < 1e-9,
            "return joint {j}"
        );
    }
}

/// A previous Walk EMA target must not contaminate either new direct-target
/// skill, while the normal Walk filter history remains available after it ends.
#[test]
#[ignore = "requires ONNX Runtime >= 1.23"]
fn new_roulade_original_onnx_uses_direct_targets_raw_feedback_and_existing_window() {
    let (mut c, mut reference) = configured();
    let home = c.policy.contract(Net::Skill(0)).unwrap().home;
    c.step(&sensors(&home, 0), &Command::default(), false, 0.02, 1.0)
        .unwrap();
    let mut previous = crate::control::legacy_slots(&c.last_action);
    c.start_skill(0).unwrap();
    for i in 0..50 {
        let sample = sensors(&home, i);
        let expected_raw = reference
            .infer(
                &raw_observation(&sample, &home, &previous, [0.0; 3]),
                Net::Skill(0),
            )
            .unwrap();
        let voltage = [1.0, 1.1, 0.95][i % 3];
        let step = c
            .step(
                &sample,
                &Command {
                    twist: [0.9, -0.4, 0.3],
                    head: [0.3; 4],
                    mouth: Command::default().mouth,
                    body: duck_control::obs::BodyPose {
                        z: 0.05,
                        roll: 0.1,
                        pitch: 0.2,
                    },
                },
                false,
                0.02,
                voltage,
            )
            .unwrap();
        assert_eq!(step.label, "roulade");
        assert_eq!(c.active_model().unwrap().sha256, ROLL_SHA);
        assert_eq!(
            crate::control::legacy_slots(&c.last_action),
            crate::control::action_slots(&expected_raw),
            "raw encoder observation and previous output at frame {i}"
        );
        assert_direct(&c, &step, &home, voltage);
        previous = crate::control::action_slots(&expected_raw);
    }
    assert_returns_to_joint_walk(&mut c, &home);
}

/// The A-button request still encodes a four-second cycle in cos/sin slots and
/// ends at phase .7 (140 ticks). Pad head/body/twist cannot replace those slots.
#[test]
#[ignore = "requires ONNX Runtime >= 1.23"]
fn new_backlash_pick_original_onnx_keeps_phase_cutoff_and_encoder_observation() {
    let (mut c, mut reference) = configured();
    let home = c.policy.contract(Net::GroundPick).unwrap().home;
    c.step(&sensors(&home, 0), &Command::default(), false, 0.02, 1.0)
        .unwrap();
    let mut previous = crate::control::legacy_slots(&c.last_action);
    let mut phase: f64 = 0.0;
    c.start_ground_pick().unwrap();
    for i in 0..140 {
        let sample = sensors(&home, i);
        let angle = std::f64::consts::TAU * phase;
        let expected_raw = reference
            .infer(
                &raw_observation(&sample, &home, &previous, [angle.cos(), angle.sin(), 0.0]),
                Net::GroundPick,
            )
            .unwrap();
        let voltage = [1.1, 0.95, 1.0][i % 3];
        let step = c
            .step(
                &sample,
                &Command {
                    twist: [0.8, 0.3, -0.2],
                    head: [-0.2; 4],
                    mouth: Command::default().mouth,
                    body: duck_control::obs::BodyPose {
                        z: 0.03,
                        roll: -0.1,
                        pitch: -0.2,
                    },
                },
                false,
                0.02,
                voltage,
            )
            .unwrap();
        assert_eq!(step.label, "ground_pick");
        assert_eq!(c.active_model().unwrap().sha256, PICK_SHA);
        assert_eq!(
            crate::control::legacy_slots(&c.last_action),
            crate::control::action_slots(&expected_raw),
            "phase/encoder/raw action mapping at frame {i}"
        );
        assert_direct(&c, &step, &home, voltage);
        previous = crate::control::action_slots(&expected_raw);
        phase += 0.02 / 4.0;
    }
    assert!(c.ground_pick.is_none());
    assert_returns_to_joint_walk(&mut c, &home);
}

#[test]
#[ignore = "requires ONNX Runtime >= 1.23"]
fn new_roulade_still_chains_from_held_pad_requests_and_home_cancels() {
    let (mut c, _) = configured();
    let home = c.policy.contract(Net::Skill(0)).unwrap().home;
    for i in 0..120 {
        c.start_skill(0).unwrap();
        let step = c
            .step(&sensors(&home, i), &Command::default(), false, 0.02, 1.0)
            .unwrap();
        assert_eq!(step.label, "roulade");
        assert_direct(&c, &step, &home, 1.0);
    }
    for _ in 0..50 {
        c.step(&sensors(&home, 0), &Command::default(), false, 0.02, 1.0)
            .unwrap();
    }
    assert_eq!(c.active_model().unwrap().sha256, WALK_SHA);
    c.start_skill(0).unwrap();
    c.reset_for_home();
    assert!(!c.busy());
    assert_eq!(c.last_action, [0.0; NUM_JOINTS]);
    assert!(c.previous.is_none());
    let step = c
        .step(&sensors(&home, 0), &Command::default(), false, 0.02, 1.0)
        .unwrap();
    assert_eq!(step.label, "walk");
    assert_eq!(c.active_target_filters(), (0.5, 0.7));
}
