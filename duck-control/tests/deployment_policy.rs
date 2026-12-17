//! Real exported weights; execute explicitly in a fresh process with ORT_DYLIB_PATH set.
use duck_control::imu::ImuData;
use duck_control::obs::{ACTION_LEN, Command, Family, Observation};
use duck_control::policy::{Net, Policy, PolicyPaths, validate_and_warm};
use sha2::{Digest, Sha256};
use std::path::PathBuf;

fn model() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../policies/walk/policy.onnx")
}

#[test]
fn contract_validation_uses_supplied_model_snapshot_without_rereading_model_path() {
    let path = model();
    let bytes = std::fs::read(&path).unwrap();
    let absent_path = path.with_file_name("snapshot-only-does-not-exist.onnx");
    assert!(!absent_path.exists());
    let contract = duck_control::deployment::Contract::load_for_model(&absent_path, &bytes)
        .expect("the supplied bytes are the model being validated");
    assert_eq!(contract.slot, "walk");
    let other = std::fs::read(
        path.parent()
            .unwrap()
            .parent()
            .unwrap()
            .join("stand/policy.onnx"),
    )
    .unwrap();
    let error = duck_control::deployment::Contract::load_for_model(&path, &other)
        .expect_err("sidecars for the on-disk model must not validate another byte snapshot");
    assert!(error.contains("checksum or task"), "{error}");
}

#[test]
#[ignore = "requires explicit ONNX Runtime; mandatory migration verification runs --ignored"]
fn exported_walk_identity_contract_and_finite_inference() {
    let path = model();
    validate_and_warm(&path).expect("exported walk must validate and execute");
    let mut policy = Policy::load(
        &PolicyPaths {
            walk: path.clone(),
            ..Default::default()
        },
        0.05,
    )
    .expect("real exported policy must load with the required native runtime");
    let contract = policy
        .contract(Net::Walk)
        .expect("export sidecars must be retained")
        .clone();
    let identity = policy.loaded_model(Net::Walk).unwrap();
    assert_eq!(identity.path, path);
    let digest = Sha256::digest(std::fs::read(&path).unwrap())
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect::<String>();
    assert_eq!(identity.sha256, digest);
    assert_eq!(identity.task.as_deref(), Some(contract.task.as_str()));
    assert_eq!(
        identity.runtime_execution_profile,
        contract.runtime_execution_profile
    );
    assert!(identity.runtime_execution_profile.is_some());
    assert!(policy.loaded_model(Net::Stand).is_none());
    // Official 0.23: the previous action is fed back in joint order, all 15; the legacy layout
    // leaves the mouth's out, exactly as the 14-wide policy order did.
    let mut last = [0.0f32; duck_control::model::NUM_JOINTS];
    for _ in 0..12 {
        let mut obs = Observation::build(
            Family::Legacy,
            &ImuData::default(),
            &contract.home,
            &[0.0; 15],
            &contract.home,
            &last,
            &Command::default(),
        );
        if contract.body_padding {
            obs = obs.with_body_padding();
        }
        let action = policy
            .infer(&obs, Net::Walk)
            .expect("real inference must produce valid actions");
        assert_eq!(action.family(), Family::Legacy);
        assert_eq!(action.as_slice().len(), ACTION_LEN);
        assert!(action.as_slice().iter().all(|a| a.is_finite()));
        let (joints, drives_mouth) = action.joints();
        assert!(!drives_mouth, "a legacy walk never drives the mouth");
        last = joints;
    }
}

#[test]
#[ignore = "requires explicit ONNX Runtime; mandatory migration verification runs --ignored"]
fn contract_free_copy_retains_legacy_inference() {
    let directory = std::env::temp_dir().join(format!(
        "microduck-policy-contract-free-{}",
        std::process::id()
    ));
    std::fs::create_dir_all(&directory).unwrap();
    let path = directory.join("legacy.onnx");
    std::fs::copy(model(), &path).unwrap();
    let mut policy = Policy::load(
        &PolicyPaths {
            walk: path,
            ..Default::default()
        },
        0.05,
    )
    .expect("an ONNX without sidecars remains a supported legacy policy");
    assert!(policy.contract(Net::Walk).is_none());
    assert!(policy.loaded_model(Net::Walk).unwrap().task.is_none());
    let obs = Observation::build(
        Family::Legacy,
        &ImuData::default(),
        &duck_control::model::DEFAULT_POSITION,
        &[0.0; 15],
        &duck_control::model::DEFAULT_POSITION,
        &[0.0; 15],
        &Command::default(),
    );
    for _ in 0..3 {
        assert!(
            policy
                .infer(&obs, Net::Walk)
                .unwrap()
                .as_slice()
                .iter()
                .all(|a| a.is_finite())
        );
    }
    std::fs::remove_file(directory.join("legacy.onnx")).unwrap();
    std::fs::remove_dir(directory).unwrap();
}

#[test]
#[ignore = "requires explicit ONNX Runtime; mandatory migration verification runs --ignored"]
fn policy_rejects_model_hash_wrong_slot_and_mixed_firmware_gains() {
    let source = model().parent().unwrap().parent().unwrap().to_owned();
    let directory = std::env::temp_dir().join(format!(
        "microduck-policy-contract-invalid-{}",
        std::process::id()
    ));
    std::fs::create_dir_all(&directory).unwrap();
    let path = directory.join("policy.onnx");
    for name in [
        "policy.onnx",
        "deployment-contract.json",
        "manifest.json",
        "deployment-runtime.json",
    ] {
        std::fs::copy(source.join("stand").join(name), directory.join(name)).unwrap();
    }
    let load_error = |paths: PolicyPaths| match Policy::load(&paths, 0.05) {
        Err(error) => error.to_string(),
        Ok(_) => panic!("an invalid policy bundle must be rejected"),
    };
    assert!(
        load_error(PolicyPaths {
            walk: path.clone(),
            ..Default::default()
        })
        .contains("wrong task for walk")
    );
    let contract_path = directory.join("deployment-contract.json");
    let mut contract: serde_json::Value =
        serde_json::from_slice(&std::fs::read(&contract_path).unwrap()).unwrap();
    contract["model"]["actuators"][0]["kp_fw"] = serde_json::json!(6);
    std::fs::write(&contract_path, serde_json::to_vec(&contract).unwrap()).unwrap();
    assert!(
        load_error(PolicyPaths {
            walk: model(),
            stand: Some(path.clone()),
            ..Default::default()
        })
        .contains("BAM gains differ")
    );
    assert!(
        load_error(PolicyPaths {
            walk: model(),
            skills: vec![path.clone()],
            ..Default::default()
        })
        .contains("BAM gains differ")
    );
    let manifest_path = directory.join("manifest.json");
    let mut manifest: serde_json::Value =
        serde_json::from_slice(&std::fs::read(&manifest_path).unwrap()).unwrap();
    manifest["onnx_sha256"] = serde_json::json!("0".repeat(64));
    std::fs::write(&manifest_path, serde_json::to_vec(&manifest).unwrap()).unwrap();
    assert!(
        load_error(PolicyPaths {
            walk: model(),
            stand: Some(path),
            ..Default::default()
        })
        .contains("checksum or task")
    );
    std::fs::remove_dir_all(directory).unwrap();
}
