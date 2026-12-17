//! Test-only native bus at the actual control/Unix-RPC boundary; never a daemon mode.
use super::*;
use duck_control::feetech::FeetechControlStatus;
use duck_control::feetech_snapshot as snap;
use duck_control::io::{JointTargets, Result, Sensors, SlowSensors};
use sha2::{Digest, Sha256};

const IDS: [u8; NUM_JOINTS] = [20, 21, 22, 23, 24, 30, 31, 32, 33, 34, 10, 11, 12, 13, 14];

fn isolated_child(name: &str, marker: &str) {
    let private = tempfile::tempdir().unwrap();
    let output = std::process::Command::new(std::env::current_exe().unwrap())
        .args([
            "--exact",
            name,
            "--ignored",
            "--nocapture",
            "--test-threads=1",
        ])
        .env(marker, name)
        .env("DUCK_RUNTIME_DIR", private.path().join("run"))
        .current_dir(private.path())
        .output()
        .unwrap();
    print!("{}", String::from_utf8_lossy(&output.stdout));
    assert!(
        output.status.success(),
        "isolated {name} failed:\n{}",
        String::from_utf8_lossy(&output.stderr)
    );
}

#[test]
#[ignore = "requires ORT and IMAGE15_PYTHON / IMAGE15_PROJECT; private namespace only"]
fn native_fixture_leaves_parent_deployment_uninitialized() {
    const NAME: &str =
        "image15_consumer_tests::native_fixture_leaves_parent_deployment_uninitialized";
    if std::env::var("IMAGE15_DEPLOYMENT_PROOF_CHILD").as_deref() != Ok(NAME) {
        isolated_child(NAME, "IMAGE15_DEPLOYMENT_PROOF_CHILD");
        return;
    }
    // This probe itself lives in a fresh process: proving an install remains
    // possible must not initialize the parallel test harness's OnceLocks.
    actual_api45_python_consumers_and_configuration();
    let mut probe = duck_control::deployment::Contract::load(
        &Path::new(env!("CARGO_MANIFEST_DIR")).join("../policies/walk/policy.onnx"),
    )
    .unwrap();
    probe.home[0] = 0.12345;
    probe.firmware_p = 7;
    duck_control::deployment::install(&probe)
        .expect("native fixture initialized its parent's deployment OnceLocks");
    assert_eq!(duck_control::deployment::home(), probe.home);
    assert_eq!(duck_control::deployment::firmware_p(), 7);
    println!(
        "IMAGE15_PARENT_ISOLATION: fresh nondefault HOME and firmware P installed after native fixture returned"
    );
}

// A portable ModelProto: one float input and a constant zero action initializer.
// Real ORT runs this graph; learned closed-loop dynamics are outside this test.
fn deterministic_onnx() -> Vec<u8> {
    fn varint(mut value: usize) -> Vec<u8> {
        let mut out = Vec::new();
        while value >= 128 {
            out.push((value as u8 & 127) | 128);
            value >>= 7;
        }
        out.push(value as u8);
        out
    }
    fn scalar(field: usize, value: usize) -> Vec<u8> {
        [varint(field << 3), varint(value)].concat()
    }
    fn bytes(field: usize, data: &[u8]) -> Vec<u8> {
        [varint((field << 3) | 2), varint(data.len()), data.to_vec()].concat()
    }
    fn info(name: &str, width: usize) -> Vec<u8> {
        let shape = [bytes(1, &scalar(1, 1)), bytes(1, &scalar(1, width))].concat();
        let tensor = [scalar(1, 1), bytes(2, &shape)].concat();
        [bytes(1, name.as_bytes()), bytes(2, &bytes(1, &tensor))].concat()
    }
    let tensor = [
        scalar(1, 1),
        scalar(1, 14),
        scalar(2, 1),
        bytes(8, b"actions"),
        bytes(9, &[0; 56]),
    ]
    .concat();
    let graph = [
        bytes(2, b"image15-native-consumer"),
        bytes(5, &tensor),
        bytes(11, &info("obs", 61)),
        bytes(12, &info("actions", 14)),
    ]
    .concat();
    [
        scalar(1, 8),
        bytes(2, b"test-only"),
        bytes(7, &graph),
        bytes(8, &scalar(2, 13)),
    ]
    .concat()
}

struct NativeIo {
    inner: FakeIo,
    positions: [f64; NUM_JOINTS],
    target: [f64; NUM_JOINTS],
    torque: bool,
    control: PathBuf,
    held: bool,
}

impl RobotIo for NativeIo {
    fn read(&mut self) -> Result<Sensors> {
        let mode = std::fs::read_to_string(&self.control).unwrap_or_default();
        self.held = mode.trim() == "held";
        self.positions = self.target;
        if mode.trim() == "moving" {
            self.positions[0] += 0.4;
        }
        let mut sensors = self.inner.read()?;
        sensors.positions = self.positions;
        Ok(sensors)
    }
    fn write(&mut self, targets: &JointTargets) -> Result<()> {
        self.target = targets.positions;
        self.inner.write(targets)
    }
    fn set_gain(&mut self, gain: u16) -> Result<()> {
        self.inner.set_gain(gain)
    }
    fn set_torque(&mut self, on: bool) -> Result<()> {
        self.torque = on;
        self.inner.set_torque(on)
    }
    fn reboot(&mut self, id: u8) -> Result<()> {
        self.inner.reboot(id)
    }
    fn slow_sensors(&mut self) -> Result<SlowSensors> {
        self.inner.slow_sensors()
    }
    fn imu_ready(&self) -> bool {
        true
    }
    fn feetech_control_status(&self) -> Option<FeetechControlStatus> {
        Some(FeetechControlStatus {
            all_joints_fresh: !self.held,
            imu_mount_verified: true,
            imu_ready: true,
            torque_state_confirmed: Some(self.torque),
            joints_held: self.held,
        })
    }
    fn feetech_snapshot(&self) -> Option<snap::Snapshot> {
        let metadata = Arc::new(snap::Metadata {
            configured_imu_profile: "legacy",
            backend: "feetech_ft6",
            imu_source: "bno08x",
            imu_bus: None,
            read_timing_revision: "test-only-native-consumers",
            motion_enabled: true,
            calibration_complete: true,
            imu_mount_verified: true,
            velocity_source: "test",
            velocity_rad_s_per_count: None,
            current_available: false,
            joints: duck_control::JOINT_NAMES
                .iter()
                .enumerate()
                .map(|(i, name)| snap::JointMetadata {
                    name: (*name).into(),
                    id: IDS[i],
                    calibrated: true,
                })
                .collect(),
        });
        let mut joints = snap::Samples::default();
        joints.len = NUM_JOINTS;
        for (i, joint) in joints.values.iter_mut().enumerate() {
            *joint = snap::Joint {
                id: IDS[i],
                position_rad: Some(self.positions[i]),
                feedback_fresh: !self.held,
                read_recovery: if self.held { "holding" } else { "fresh" },
                ..Default::default()
            };
        }
        let mut held = snap::Samples::default();
        if self.held {
            held.values[0] = IDS[0];
            held.len = 1;
        }
        Some(snap::Snapshot {
            metadata: metadata.clone(),
            dynamic: snap::Dynamic {
                servo_observations: duck_control::feetech::observations::Snapshot::empty(
                    metadata.clone(),
                ),
                imu_observation: None,
                torque_enabled: self.torque,
                torque_state_confirmed: Some(self.torque),
                gain_mode: "test",
                sample_age_ms: Some(0),
                imu_ready: true,
                imu_sequence: Some(1),
                imu_age_ms: Some(0),
                imu_age_upper_bound_ms: Some(0),
                imu_status: None,
                imu_reader: None,
                command_clamps_total: 0,
                partial_samples_total: 0,
                all_joints_fresh: !self.held,
                stale_joint_ids: held.clone(),
                held_joint_ids: held,
                joints: snap::JointSamples {
                    samples: joints,
                    metadata,
                },
                sync: Default::default(),
                telemetry: Default::default(),
                hd1910: snap::HdState {
                    temporary_gains_applied: false,
                    restore_pending: false,
                },
            },
            hd1910: duck_control::hd1910::State::default().diagnostics(),
            imu_fusion: None,
        })
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
#[ignore = "requires ORT and IMAGE15_PYTHON / IMAGE15_PROJECT; private namespace only"]
async fn actual_api45_python_consumers_and_configuration() {
    assert_eq!(
        proto::API_VERSION,
        47,
        "this fixture exercises the combined local contract"
    );
    const NAME: &str = "image15_consumer_tests::actual_api45_python_consumers_and_configuration";
    if std::env::var("IMAGE15_NATIVE_FIXTURE_CHILD").as_deref() != Ok(NAME) {
        // HOME and firmware P are process-global OnceLocks; this test must not
        // install either into the parallel parent harness, even at default values.
        isolated_child(NAME, "IMAGE15_NATIVE_FIXTURE_CHILD");
        return;
    }
    let python = std::env::var("IMAGE15_PYTHON").expect("explicit private Python");
    let project = PathBuf::from(std::env::var("IMAGE15_PROJECT").expect("project checkout"));
    let temp = tempfile::tempdir().unwrap();
    let source = Path::new(env!("CARGO_MANIFEST_DIR")).join("../policies");
    for (dest, source_name) in [
        ("walk", "walk"),
        // The public tree has no sitstand weights. The deterministic test graph
        // below exercises admission and phases without claiming trained quality.
        ("sitstand", "walk"),
        ("named-walk", "walk"),
    ] {
        let dir = temp.path().join(dest);
        std::fs::create_dir(&dir).unwrap();
        for name in [
            "policy.onnx",
            "manifest.json",
            "deployment-contract.json",
            "deployment-runtime.json",
            "deployment-execution.json",
        ] {
            if dest == "sitstand"
                && matches!(
                    name,
                    "deployment-runtime.json" | "deployment-execution.json"
                )
            {
                continue;
            }
            std::fs::copy(source.join(source_name).join(name), dir.join(name)).unwrap();
        }
        if dest == "sitstand" {
            std::fs::copy(
                source.join("sitstand/deployment-contract.json"),
                dir.join("deployment-contract.json"),
            )
            .unwrap();
            for name in ["manifest.json"] {
                let path = dir.join(name);
                let mut value: serde_json::Value =
                    serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
                value["task"] = serde_json::json!("Mjlab-SitStand-Flat-MicroDuck");
                std::fs::write(path, serde_json::to_vec(&value).unwrap()).unwrap();
            }
        }
        let model = deterministic_onnx();
        let digest = Sha256::digest(&model)
            .iter()
            .map(|b| format!("{b:02x}"))
            .collect::<String>();
        std::fs::write(dir.join("policy.onnx"), model).unwrap();
        for name in [
            "manifest.json",
            "deployment-runtime.json",
            "deployment-execution.json",
        ] {
            let path = dir.join(name);
            if path.exists() {
                let mut value: serde_json::Value =
                    serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
                value[if name == "manifest.json" {
                    "onnx_sha256"
                } else {
                    "model_sha256"
                }] = serde_json::json!(digest);
                std::fs::write(path, serde_json::to_vec(&value).unwrap()).unwrap();
            }
        }
    }
    let home =
        duck_control::deployment::Contract::load(&temp.path().join("walk/policy.onnx")).unwrap();
    duck_control::deployment::install(&home).unwrap();
    let mut params = Params::default();
    params.bus.protocol = params::BusProtocol::Feetech;
    let calibration = temp.path().join("calibration.toml");
    let retained = std::fs::read_to_string(
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../packaging/hd1910-calibration.robot.toml"),
    )
    .unwrap();
    std::fs::write(&calibration, retained.replacen("2035", "2137", 1)).unwrap();
    params.bus.feetech_calibration = Some(calibration);
    params.trunk_imu.source = params::TrunkImuSource::Bno08x;
    params.policy.walk = Some(temp.path().join("walk/policy.onnx"));
    params.policy.sitstand = Some(temp.path().join("sitstand/policy.onnx"));
    params.policy.stand = Some("none".into());
    params.policy.ground_pick = Some("none".into());
    params.policy.kick_left = Some("none".into());
    params.policy.kick_right = Some("none".into());
    params.policy.roulade = Some("none".into());
    params.policy.skills = vec![
        toml::from_str(&format!(
            "name='walk'\npath={:?}\nduration=0.2",
            temp.path()
                .join("named-walk/policy.onnx")
                .display()
                .to_string()
        ))
        .unwrap(),
    ];
    params.audio.enabled = false;
    params.pickup.enabled = false;
    params.head_imu.enabled = Some(false);
    params.safety.limp_fall = false;
    params.safety.battery_empty_shutdown = false;
    let config = temp.path().join("robotd.toml");
    let extra = "\n[future_extension]\nopaque = 'retain me'\n";
    std::fs::write(
        &config,
        format!("{}{extra}", toml::to_string(&params).unwrap()),
    )
    .unwrap();
    let retained_calibration =
        std::fs::read(params.bus.feetech_calibration.as_ref().unwrap()).unwrap();
    let mut editor = params::edit::Model::load(&config).unwrap();
    editor
        .edit(
            params::registry::entry_for("policy.action_scale").unwrap(),
            "0.87",
        )
        .unwrap();
    editor.save().unwrap();
    let params = Params::load(&config, true).unwrap();
    assert_eq!(params.policy.action_scale, Some(0.87));
    assert_eq!(
        std::fs::read(params.bus.feetech_calibration.as_ref().unwrap()).unwrap(),
        retained_calibration
    );
    let state = Arc::new(RobotState::new(&params, &config, false, false));
    let intents = Arc::new(Intents::new());
    let control = temp.path().join("feedback.txt");
    std::fs::write(&control, "fresh").unwrap();
    let task = tokio::spawn(control_loop(
        NativeIo {
            inner: FakeIo::at(home.home).frozen(),
            positions: home.home,
            target: home.home,
            torque: false,
            control: control.clone(),
            held: false,
        },
        state.clone(),
        intents.clone(),
        params.clone(),
        config.clone(),
        Duration::from_millis(20),
        Arc::new(|| {}),
    ));
    let socket = temp.path().join("native.sock");
    let server = tokio::spawn(serve(
        state.clone(),
        intents,
        UnixListener::bind(&socket).unwrap(),
        socket.clone(),
    ));
    let directory = temp.path().to_path_buf();
    let output = tokio::task::spawn_blocking(move || {
        std::process::Command::new(python)
            .arg("-I")
            .arg(project.join("software/studio/tests/native_api45_consumers.py"))
            .arg(&socket)
            .arg(&control)
            .arg(&config)
            .arg(directory)
            .output()
            .unwrap()
    })
    .await
    .unwrap();
    state.shutdown.store(true, Ordering::Relaxed);
    task.await.unwrap();
    server.abort();
    println!("{}", String::from_utf8_lossy(&output.stdout));
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let parsed = Params::load(&temp.path().join("robotd.toml"), true).unwrap();
    assert_eq!(parsed.policy.action_scale, Some(0.83));
    assert_eq!(parsed.trunk_imu.source, params::TrunkImuSource::Bno08x);
    assert_eq!(
        std::fs::read(parsed.bus.feetech_calibration.unwrap()).unwrap(),
        retained_calibration
    );
    let document: toml::Value =
        toml::from_str(&std::fs::read_to_string(temp.path().join("robotd.toml")).unwrap()).unwrap();
    assert_eq!(
        document["future_extension"]["opaque"].as_str(),
        Some("retain me")
    );
}
