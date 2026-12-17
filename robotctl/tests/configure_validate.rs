//! A pure schema gate for consumers that already captured both configuration texts.
use serde_json::{Value, json};
use std::io::Write;
use std::process::{Command, Stdio};

fn validate(input: &[u8]) -> Value {
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(dir.path().join("robotd.toml"), "unreadable as TOML [").unwrap();
    let original = std::fs::read(dir.path().join("robotd.toml")).unwrap();
    let mut child = Command::new(env!("CARGO_BIN_EXE_robotctl"))
        .args(["configure", "--validate-stdin"])
        .current_dir(dir.path())
        .env("DUCK_RUNTIME_DIR", dir.path().join("no-runtime"))
        .env("HOME", dir.path())
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    // An oversized request may close its input before the whole payload is written.
    let _ = child.stdin.take().unwrap().write_all(input);
    let output = child.wait_with_output().unwrap();
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    assert!(
        output.stderr.is_empty(),
        "validation is JSON only: {:?}",
        output.stderr
    );
    let answer: Value = serde_json::from_slice(&output.stdout).expect("exactly one JSON answer");
    assert_eq!(
        std::fs::read(dir.path().join("robotd.toml")).unwrap(),
        original
    );
    assert_eq!(
        std::fs::read_dir(dir.path()).unwrap().count(),
        1,
        "no files or runtime state created"
    );
    answer
}

#[test]
fn captured_layers_validate_without_reading_or_writing_configuration() {
    for (base, user) in [
        ("", None),
        (
            "[netpad]\nenabled = true\n",
            Some("[netpad]\nenabled = false\n[future]\nx = 3\n"),
        ),
        (
            "[bus]\nprotocol = 'feetech'\n",
            Some("[netpad]\nenabled = true\ntimeout_ms = 350\n"),
        ),
        (
            "[imu_head]\nenabled = true\n",
            Some("[pad_imu_head_control]\ngain = 0.5\n"),
        ),
    ] {
        assert_eq!(
            validate(&serde_json::to_vec(&json!({"base":base,"user":user})).unwrap()),
            json!({"valid":true,"error":null})
        );
    }
}

#[test]
fn invalid_base_and_any_invalid_owner_setting_refuse_the_whole_layer() {
    for (base, user) in [
        ("[control]\nhz = 0\n", None),
        ("[control]\nhz = 0\n", Some("[control]\nhz = 50\n")),
        (
            "[netpad]\nenabled = true\n",
            Some("[control]\nhz = 0\n[netpad]\nenabled = false\n"),
        ),
        ("", Some("[control]\nhz = 'wrong'\n")),
        (
            "[netpad]\nenabled = true\n",
            Some("[safety]\ndeadman_ms = 0\n"),
        ),
        (
            "[bus]\nprotocol = 'feetech'\n",
            Some("[netpad]\nenabled = true\ntimeout_ms = 1000\n"),
        ),
        ("", Some("[control\n")),
    ] {
        let answer = validate(&serde_json::to_vec(&json!({"base":base,"user":user})).unwrap());
        assert_eq!(answer["valid"], false, "{base:?} {user:?}: {answer}");
        assert!(answer["error"].as_str().is_some_and(|s| !s.is_empty()));
    }
}

#[test]
fn malformed_or_oversized_requests_return_a_single_json_refusal() {
    for input in [
        b"not json".to_vec(),
        br#"{"base":3,"user":null}"#.to_vec(),
        br#"{"base":"","user":null,"extra":true}"#.to_vec(),
        vec![b' '; 1_048_577],
    ] {
        assert_eq!(validate(&input)["valid"], false);
    }
}
