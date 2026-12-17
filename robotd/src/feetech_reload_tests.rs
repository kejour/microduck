//! Policy repair exercises the real control-loop handoff, with copied exports and fake I/O.
use super::*;
use duck_control::feetech::FeetechControlStatus;
use duck_control::io::{JointTargets, Result, Sensors, SlowSensors};

struct Io {
    inner: FakeIo,
    torque: Arc<AtomicBool>,
    positions: Arc<std::sync::Mutex<[f64; NUM_JOINTS]>>,
    writes: Arc<std::sync::Mutex<Vec<[f64; NUM_JOINTS]>>>,
}

impl RobotIo for Io {
    fn read(&mut self) -> Result<Sensors> {
        let mut sensors = self.inner.read()?;
        sensors.positions = *self.positions.lock().unwrap();
        Ok(sensors)
    }
    fn write(&mut self, targets: &JointTargets) -> Result<()> {
        self.writes.lock().unwrap().push(targets.positions);
        self.inner.write(targets)
    }
    fn set_gain(&mut self, gain: u16) -> Result<()> {
        self.inner.set_gain(gain)
    }
    fn set_torque(&mut self, on: bool) -> Result<()> {
        self.torque.store(on, Ordering::Relaxed);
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
            all_joints_fresh: true,
            imu_mount_verified: true,
            imu_ready: true,
            torque_state_confirmed: Some(self.torque.load(Ordering::Relaxed)),
            joints_held: false,
        })
    }
}

async fn until(what: impl Fn() -> bool) {
    tokio::time::timeout(Duration::from_secs(6), async {
        while !what() {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
    })
    .await
    .expect("policy repair condition timed out");
}

struct Rig {
    temp: tempfile::TempDir,
    params: Params,
    config: PathBuf,
    model: PathBuf,
    state: Arc<RobotState>,
    intents: Arc<Intents>,
    frames: tokio::sync::broadcast::Receiver<Arc<proto::RobotState>>,
    torque: Arc<AtomicBool>,
    task: tokio::task::JoinHandle<()>,
    positions: Arc<std::sync::Mutex<[f64; NUM_JOINTS]>>,
    writes: Arc<std::sync::Mutex<Vec<[f64; NUM_JOINTS]>>>,
}

impl Rig {
    async fn new(bad_model: bool, missing_path: bool, hz: u32) -> Self {
        Self::with_home(bad_model, missing_path, hz, None).await
    }

    async fn with_home(
        bad_model: bool,
        missing_path: bool,
        hz: u32,
        home: Option<[f64; NUM_JOINTS]>,
    ) -> Self {
        let temp = tempfile::tempdir().unwrap();
        let directory = temp.path().join("model");
        std::fs::create_dir(&directory).unwrap();
        let source = Path::new(env!("CARGO_MANIFEST_DIR")).join("../policies/walk");
        for name in [
            "policy.onnx",
            "manifest.json",
            "deployment-contract.json",
            "deployment-runtime.json",
            "deployment-execution.json",
        ] {
            std::fs::copy(source.join(name), directory.join(name)).unwrap();
        }
        let model = directory.join("policy.onnx");
        if let Some(home) = home {
            let path = directory.join("deployment-contract.json");
            let mut contract: serde_json::Value =
                serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
            for joint in contract["model"]["joints"].as_array_mut().unwrap() {
                if let Some(index) = duck_control::JOINT_NAMES
                    .iter()
                    .position(|name| Some(*name) == joint["name"].as_str())
                {
                    joint["home_rad"] = serde_json::json!(home[index]);
                }
            }
            std::fs::write(&path, serde_json::to_vec(&contract).unwrap()).unwrap();
            let contract = duck_control::deployment::Contract::load(&model).unwrap();
            assert_eq!(contract.home, home);
            duck_control::deployment::install(&contract).unwrap();
        }
        if bad_model {
            std::fs::write(&model, b"invalid model snapshot").unwrap();
        }
        let mut params = Params::default();
        params.bus.protocol = params::BusProtocol::Feetech;
        params.control.hz = hz;
        params.policy.walk = (!missing_path).then(|| model.clone());
        params.policy.stand = Some("none".into());
        params.policy.sitstand = Some("none".into());
        params.policy.ground_pick = Some("none".into());
        params.policy.kick_left = Some("none".into());
        params.policy.kick_right = Some("none".into());
        params.policy.roulade = Some("none".into());
        params.policy.skills.clear();
        params.safety.limp_fall = false;
        params.safety.battery_empty_shutdown = false;
        params.audio.enabled = false;
        params.pickup.enabled = false;
        params.head_imu.enabled = Some(false);
        let config = temp.path().join("robotd.toml");
        std::fs::write(&config, toml::to_string(&params).unwrap()).unwrap();
        let state = Arc::new(RobotState::new(&params, &config, false, false));
        let intents = Arc::new(Intents::new());
        let torque = Arc::new(AtomicBool::new(false));
        let frames = state.state_tx.subscribe();
        let positions = Arc::new(std::sync::Mutex::new(duck_control::deployment::home()));
        let writes = Arc::new(std::sync::Mutex::new(Vec::new()));
        let task = tokio::spawn(control_loop(
            Io {
                inner: FakeIo::at(duck_control::deployment::home()).frozen(),
                torque: torque.clone(),
                positions: positions.clone(),
                writes: writes.clone(),
            },
            state.clone(),
            intents.clone(),
            params.clone(),
            config.clone(),
            Duration::from_millis(5),
            Arc::new(|| {}),
        ));
        until(|| state.ticks.load(Ordering::Relaxed) > 2).await;
        Self {
            temp,
            params,
            config,
            model,
            state,
            intents,
            frames,
            torque,
            task,
            positions,
            writes,
        }
    }

    fn call(&self, call: proto::Call) -> proto::IntentResult {
        dispatch(&self.state, &self.intents, proto::Id::Number(1), &call)
            .result_as()
            .unwrap()
    }

    fn reload(&self) {
        let result = self.call(proto::Call::RobotReloadPolicies);
        assert!(result.accepted, "{result:?}");
    }

    fn save(&self) {
        std::fs::write(&self.config, toml::to_string(&self.params).unwrap()).unwrap();
    }

    fn repair_model(&self) {
        std::fs::copy(
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../policies/walk/policy.onnx"),
            &self.model,
        )
        .unwrap();
    }

    async fn enable(&mut self) {
        let result = self.call(proto::Call::RobotInit);
        assert!(result.accepted, "{result:?}");
        until(|| {
            self.state
                .home_start
                .load_full()
                .is_some_and(|report| report.ready)
        })
        .await;
        let result = self.call(proto::Call::RobotEnable(proto::EnableParams {
            on: true,
            toggle: false,
        }));
        assert!(result.accepted, "{result:?}");
        self.walking_frame().await;
    }

    async fn walking_frame(&mut self) {
        tokio::time::timeout(Duration::from_secs(3), async {
            loop {
                match self.frames.recv().await {
                    Ok(frame) if frame.policy == "walk" => break,
                    Ok(_) | Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => {}
                    Err(error) => panic!("state stream closed: {error}"),
                }
            }
        })
        .await
        .expect("validated controller did not drive");
    }

    async fn stop(self) {
        self.state.shutdown.store(true, Ordering::Relaxed);
        self.task.await.unwrap();
    }
}

#[tokio::test]
#[ignore = "requires ONNX Runtime >= 1.23"]
async fn repaired_model_reload_clears_only_the_old_deployment_refusal() {
    let mut rig = Rig::new(true, false, 50).await;
    assert!(rig.state.policy_error.load().is_some());
    assert!(bus_startup_refusal(&rig.state).is_some());
    assert!(!rig.call(proto::Call::RobotInit).accepted);
    assert!(
        !rig.call(proto::Call::RobotEnable(proto::EnableParams {
            on: true,
            toggle: false
        }))
        .accepted
    );
    rig.reload();
    until(|| rig.state.policy_change_error.load().is_some()).await;
    assert!(
        bus_startup_refusal(&rig.state).is_some(),
        "failed reload cleared the startup refusal"
    );
    assert!(!rig.call(proto::Call::RobotInit).accepted);
    assert!(!rig.torque.load(Ordering::Relaxed));
    rig.repair_model();
    rig.reload();
    until(|| {
        rig.state.policy_error.load().is_none() && rig.state.policy_change_error.load().is_none()
    })
    .await;
    assert!(
        bus_startup_refusal(&rig.state).is_none(),
        "validated replacement retained a stale deployment refusal"
    );
    rig.enable().await;
    let missing_skill = rig.call(proto::Call::RobotDo(proto::DoParams {
        skill: "not-configured".into(),
    }));
    assert!(!missing_skill.accepted && !missing_skill.reason.unwrap().contains("部署"));
    rig.stop().await;
}

#[tokio::test]
#[ignore = "requires ONNX Runtime >= 1.23"]
async fn repaired_explicit_model_profile_can_recover_through_reload() {
    let mut rig = Rig::new(false, true, 50).await;
    assert!(
        rig.state
            .deployment_error
            .load_full()
            .unwrap()
            .contains("explicit")
    );
    rig.params.policy.walk = Some(rig.model.clone());
    rig.save();
    rig.reload();
    until(|| rig.state.policy_error.load().is_none()).await;
    assert!(
        bus_startup_refusal(&rig.state).is_none(),
        "revalidated profile retained its startup error"
    );
    assert!(rig.call(proto::Call::RobotInit).accepted);
    rig.stop().await;
}

#[tokio::test]
#[ignore = "requires ONNX Runtime >= 1.23"]
async fn policy_reload_cannot_clear_a_running_control_rate_configuration_error() {
    let mut rig = Rig::new(false, false, 100).await;
    assert!(
        rig.state
            .deployment_error
            .load_full()
            .unwrap()
            .contains("50 Hz")
    );
    rig.params.control.hz = 50;
    rig.save();
    rig.reload();
    until(|| {
        rig.state.policy_error.load().is_none() || rig.state.policy_change_error.load().is_some()
    })
    .await;
    let refusal = rig
        .state
        .policy_change_error
        .load_full()
        .expect("policy-only reload bypassed the running control-rate check");
    assert!(
        refusal.contains("50 Hz") && refusal.contains("restart"),
        "{refusal}"
    );
    assert!(rig.state.policy_error.load().is_some());
    assert!(bus_startup_refusal(&rig.state).is_some());
    assert!(!rig.call(proto::Call::RobotInit).accepted);
    assert!(!rig.torque.load(Ordering::Relaxed));
    rig.stop().await;
}

#[tokio::test]
#[ignore = "requires ONNX Runtime >= 1.23"]
async fn failed_candidate_keeps_the_valid_running_controller_available() {
    let mut rig = Rig::new(false, false, 50).await;
    rig.enable().await;
    let bad = rig.temp.path().join("bad-candidate.onnx");
    std::fs::write(&bad, b"invalid candidate").unwrap();
    rig.params.policy.walk = Some(bad);
    rig.save();
    rig.reload();
    until(|| rig.state.policy_change_error.load().is_some()).await;
    assert!(rig.state.policy_error.load().is_none());
    assert!(rig.state.deployment_error.load().is_none());
    assert!(bus_startup_refusal(&rig.state).is_none());
    assert!(rig.intents.enabled());
    rig.walking_frame().await;
    rig.stop().await;
}

// Deployment uses process-global OnceLocks. Each actual install runs in a fresh copy of the
// test binary, with private paths, so the normal parallel harness never sees this HOME.
fn isolated_home_case(name: &str) -> bool {
    if std::env::var("ROBOTD_NONDEFAULT_HOME_TEST").as_deref() == Ok(name) {
        return true;
    }
    let temp = tempfile::tempdir().unwrap();
    let result = std::process::Command::new(std::env::current_exe().unwrap())
        .args([
            "--exact",
            name,
            "--ignored",
            "--nocapture",
            "--test-threads=1",
        ])
        .env("ROBOTD_NONDEFAULT_HOME_TEST", name)
        .env("DUCK_RUNTIME_DIR", temp.path().join("run"))
        .current_dir(temp.path())
        .output()
        .unwrap();
    assert!(
        result.status.success(),
        "isolated HOME regression failed:\n{}\n{}",
        String::from_utf8_lossy(&result.stdout),
        String::from_utf8_lossy(&result.stderr)
    );
    false
}

fn custom_home() -> [f64; NUM_JOINTS] {
    let mut home = DEFAULT_POSITION;
    home[0] = 0.15;
    home
}

fn displaced_home(rig: &Rig) {
    let mut measured = custom_home();
    measured[0] += 0.04;
    *rig.positions.lock().unwrap() = measured;
}

fn assert_home_commands(writes: &[[f64; NUM_JOINTS]]) {
    let home = custom_home();
    assert!(
        writes.len() > 30,
        "too few actual motor writes: {}",
        writes.len()
    );
    assert!(
        writes.iter().any(|p| p[0] > home[0] + 0.01),
        "ramp was not observed"
    );
    for pose in writes {
        assert!(
            (home[0] - 1e-8..=home[0] + 0.040_001).contains(&pose[0]),
            "ramp left the measured-to-deployment-HOME interval: {}",
            pose[0]
        );
        for index in 1..NUM_JOINTS {
            if index != duck_control::model::MOUTH_INDEX {
                assert!(
                    (pose[index] - home[index]).abs() < 1e-8,
                    "joint {index} left its selected HOME: {}",
                    pose[index]
                );
            }
        }
    }
    for pair in writes.windows(2) {
        assert!(
            (pair[1][0] - pair[0][0]).abs() < 0.003,
            "discontinuous ramp/end/wait command: {} -> {}",
            pair[0][0],
            pair[1][0]
        );
    }
    assert!(
        (writes.last().unwrap()[0] - home[0]).abs() < 1e-8,
        "the final hold was not deployment HOME"
    );
}

#[tokio::test]
#[ignore = "requires ONNX Runtime >= 1.23; installs HOME in an isolated child"]
async fn mode_change_ramps_to_the_installed_feetech_home() {
    if !isolated_home_case("feetech_reload_tests::mode_change_ramps_to_the_installed_feetech_home")
    {
        return;
    }
    let mut rig = Rig::with_home(false, false, 50, Some(custom_home())).await;
    rig.enable().await;
    rig.intents.set_enabled(false);
    let tick = rig.state.ticks.load(Ordering::Relaxed);
    until(|| rig.state.ticks.load(Ordering::Relaxed) > tick + 2).await;
    displaced_home(&rig);
    // Exercise the already-accepted switch inside the control loop. This does not provision
    // the fixed /opt roller bundle: a subsequent failed load must keep the old mode and hold.
    rig.intents.request_mode_switch(mode_code(Mode::Roller));
    until(|| !rig.state.homed.load(Ordering::Relaxed)).await;
    rig.writes.lock().unwrap().clear();
    until(|| rig.state.homed.load(Ordering::Relaxed)).await;
    tokio::time::sleep(Duration::from_millis(40)).await;
    assert_home_commands(&rig.writes.lock().unwrap());
    assert_eq!(
        rig.state.mode.load(Ordering::Relaxed),
        mode_code(Mode::Walk)
    );
    rig.stop().await;
}

async fn reload_home_case(slow: bool) {
    let mut rig = Rig::with_home(false, false, 50, Some(custom_home())).await;
    rig.enable().await;
    let candidate = rig.temp.path().join("candidate");
    std::fs::create_dir(&candidate).unwrap();
    for name in [
        "manifest.json",
        "deployment-contract.json",
        "deployment-runtime.json",
        "deployment-execution.json",
    ] {
        std::fs::copy(rig.model.parent().unwrap().join(name), candidate.join(name)).unwrap();
    }
    let model = candidate.join("policy.onnx");
    let bytes = std::fs::read(&rig.model).unwrap();
    if slow {
        use std::os::unix::ffi::OsStrExt;
        let path = std::ffi::CString::new(model.as_os_str().as_bytes()).unwrap();
        assert_eq!(unsafe { libc::mkfifo(path.as_ptr(), 0o600) }, 0);
    } else {
        std::fs::write(&model, &bytes).unwrap();
    }
    rig.params.policy.walk = Some(model.clone());
    rig.save();
    displaced_home(&rig);
    rig.reload();
    until(|| !rig.state.homed.load(Ordering::Relaxed)).await;
    // Once the driving network has caused a disturbing swap, keep the newly loaded network
    // disabled: all recorded commands then belong to the ramp and its end/wait hold.
    rig.intents.set_enabled(false);
    rig.writes.lock().unwrap().clear();
    let ramp_started = Instant::now();
    if slow {
        tokio::time::sleep(HOME_RAMP + Duration::from_millis(100)).await;
        assert!(
            !rig.state.homed.load(Ordering::Relaxed),
            "FIFO load did not stay pending"
        );
        let writes = rig.writes.lock().unwrap();
        assert_home_commands(&writes);
        assert!(
            writes
                .iter()
                .rev()
                .take(10)
                .all(|p| (p[0] - custom_home()[0]).abs() < 1e-8),
            "pending load did not continuously hold the ramp's endpoint"
        );
        drop(writes);
        // Only this owned writer can release the owned policy loader. No device is opened.
        std::thread::spawn(move || std::fs::write(model, bytes).unwrap());
    }
    until(|| rig.state.homed.load(Ordering::Relaxed)).await;
    if !slow {
        assert!(
            ramp_started.elapsed() < HOME_RAMP + Duration::from_millis(300),
            "this case did not finish loading before the ramp ended"
        );
    }
    until(|| {
        rig.state.policy_slots.load().iter().any(|slot| {
            slot.slot == "walk"
                && slot.path.as_deref() == rig.params.policy.walk.as_deref().and_then(Path::to_str)
        })
    })
    .await;
    tokio::time::sleep(Duration::from_millis(40)).await;
    assert_home_commands(&rig.writes.lock().unwrap());
    assert!(rig.state.policy_error.load().is_none());
    assert!(rig.state.policy_change_error.load().is_none());
    rig.stop().await;
}

#[tokio::test]
#[ignore = "requires ONNX Runtime >= 1.23; installs HOME in an isolated child"]
async fn disturbing_reload_ready_before_ramp_end_keeps_deployment_home() {
    if isolated_home_case(
        "feetech_reload_tests::disturbing_reload_ready_before_ramp_end_keeps_deployment_home",
    ) {
        reload_home_case(false).await;
    }
}

#[tokio::test]
#[ignore = "requires ONNX Runtime >= 1.23; installs HOME in an isolated child"]
async fn disturbing_reload_pending_after_ramp_end_keeps_deployment_home() {
    if isolated_home_case(
        "feetech_reload_tests::disturbing_reload_pending_after_ramp_end_keeps_deployment_home",
    ) {
        reload_home_case(true).await;
    }
}
