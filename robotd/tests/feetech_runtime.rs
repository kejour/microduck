//! Process tests own their sockets and never connect to a robot or a service port.
use std::process::{Child, Command, Stdio};
use std::time::Duration;
use tokio::io::{AsyncBufReadExt, AsyncReadExt, AsyncWriteExt, BufReader};

struct OwnedDaemon(Child);

#[tokio::test]
#[ignore = "requires real ORT; run in the private migration namespace"]
async fn plain_fake_feetech_does_not_authorize_native_consumers() {
    let tmp = tempfile::tempdir().unwrap();
    let socket = tmp.path().join("robotd.sock");
    let config = tmp.path().join("robotd.toml");
    let mut params = robotd_params::Params::default();
    params.bus.protocol = robotd_params::BusProtocol::Feetech;
    params.policy.walk =
        Some(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../policies/walk/policy.onnx"));
    params.policy.stand = Some("none".into());
    params.policy.sitstand = Some("none".into());
    params.policy.ground_pick = Some("none".into());
    params.policy.kick_left = Some("none".into());
    params.policy.kick_right = Some("none".into());
    params.policy.roulade = Some("none".into());
    params.policy.skills.clear();
    params.audio.enabled = false;
    params.pickup.enabled = false;
    params.head_imu.enabled = Some(false);
    std::fs::write(&config, toml::to_string(&params).unwrap()).unwrap();
    let mut daemon = OwnedDaemon(
        Command::new(env!("CARGO_BIN_EXE_robotd"))
            .args(["--fake", "--params"])
            .arg(&config)
            .arg("--socket")
            .arg(&socket)
            .arg("--vetbook")
            .arg(tmp.path().join("vetbook.json"))
            .env("DUCK_RUNTIME_DIR", tmp.path().join("run"))
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .unwrap(),
    );
    tokio::time::timeout(Duration::from_secs(5), async {
        while !socket.exists() {
            assert!(daemon.0.try_wait().unwrap().is_none());
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .unwrap();
    tokio::time::sleep(Duration::from_millis(300)).await;
    for (method, params) in [
        ("robot.busStatus", serde_json::json!({})),
        (
            "robot.enable",
            serde_json::json!({"on":true,"toggle":false}),
        ),
    ] {
        let mut stream = BufReader::new(tokio::net::UnixStream::connect(&socket).await.unwrap());
        let request = serde_json::json!({"jsonrpc":"2.0","id":1,"method":method,"params":params});
        stream
            .get_mut()
            .write_all(format!("{request}\n").as_bytes())
            .await
            .unwrap();
        let result = reply(&mut stream).await;
        if method == "robot.busStatus" {
            assert!(
                result["error"]["message"]
                    .as_str()
                    .unwrap()
                    .contains("native bus report"),
                "{result}"
            );
        } else {
            assert_eq!(result["result"]["accepted"], false, "{result}");
            assert!(
                result["result"]["reason"]
                    .as_str()
                    .unwrap()
                    .contains("HOME"),
                "{result}"
            );
        }
        println!("{method}: {result}");
    }
}
impl Drop for OwnedDaemon {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

async fn reply(reader: &mut BufReader<tokio::net::UnixStream>) -> serde_json::Value {
    let mut line = String::new();
    tokio::time::timeout(Duration::from_secs(3), reader.read_line(&mut line))
        .await
        .unwrap()
        .unwrap();
    serde_json::from_str(&line).unwrap()
}

#[test]
fn read_only_requires_an_explicit_feetech_backend() {
    let tmp = tempfile::tempdir().unwrap();
    let params = tmp.path().join("robotd.toml");
    std::fs::write(&params, "[bus]\nprotocol = 'dynamixel'\n").unwrap();
    let output = Command::new(env!("CARGO_BIN_EXE_robotd"))
        .args(["--read-only", "--params"])
        .arg(&params)
        .arg("--socket")
        .arg(tmp.path().join("robotd.sock"))
        .output()
        .unwrap();
    assert!(!output.status.success());
    assert!(
        String::from_utf8_lossy(&output.stderr).contains("requires bus.protocol=feetech"),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    assert!(!tmp.path().join("robotd.sock").exists());
}

#[test]
fn commissioning_is_an_explicit_cli_mode() {
    let output = Command::new(env!("CARGO_BIN_EXE_robotd"))
        .arg("--help")
        .output()
        .unwrap();
    assert!(output.status.success());
    let help = String::from_utf8(output.stdout).unwrap();
    assert!(help.contains("--commissioning"));
    assert!(help.contains("--read-only"));
    assert!(help.contains("validate-policy"));
}

#[tokio::test]
async fn fake_daemon_serves_replica_api73_legacy_routes_and_binary_raw_on_private_sockets() {
    let tmp = tempfile::tempdir().unwrap();
    let params = tmp.path().join("params.toml");
    std::fs::write(&params, "[audio]\nenabled = false\n").unwrap();
    let socket = tmp.path().join("robotd.sock");
    let mut daemon = OwnedDaemon(
        Command::new(env!("CARGO_BIN_EXE_robotd"))
            .args(["--fake", "--no-policy", "--params"])
            .arg(&params)
            .arg("--socket")
            .arg(&socket)
            .arg("--vetbook")
            .arg(tmp.path().join("vetbook.json"))
            .env("DUCK_RUNTIME_DIR", tmp.path().join("run"))
            .env("RUST_LOG", "warn")
            .stdout(Stdio::null())
            .stderr(Stdio::piped())
            .spawn()
            .unwrap(),
    );
    let stream = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            if let Ok(stream) = tokio::net::UnixStream::connect(&socket).await {
                break stream;
            }
            assert!(
                daemon.0.try_wait().unwrap().is_none(),
                "owned fake daemon exited"
            );
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .unwrap();
    let mut stream = BufReader::new(stream);
    stream.get_mut().write_all(b"{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"hello\",\"params\":{\"api_version\":44}}\n").await.unwrap();
    assert_eq!(reply(&mut stream).await["result"]["api_version"], 73);
    stream
        .get_mut()
        .write_all(b"{\"jsonrpc\":\"2.0\",\"id\":2,\"method\":\"robot.health\"}\n")
        .await
        .unwrap();
    assert!(reply(&mut stream).await["result"]["control_loop"].is_object());
    stream
        .get_mut()
        .write_all(b"{\"jsonrpc\":\"2.0\",\"id\":3,\"method\":\"robot.vetbook\"}\n")
        .await
        .unwrap();
    assert!(reply(&mut stream).await.get("result").is_some());
    stream.get_mut().write_all(b"{\"jsonrpc\":\"2.0\",\"id\":4,\"method\":\"robot.subscribe\",\"params\":{\"hz\":10}}\n").await.unwrap();
    assert!(reply(&mut stream).await.get("result").is_some());
    let frame = reply(&mut stream).await;
    assert_eq!(frame["method"], "robot.state");
    let state = &frame["params"];
    for field in [
        "safety", "loop", "joints", "targets", "policy", "odom", "imu", "frames", "skeleton",
    ] {
        assert!(
            state.get(field).is_some(),
            "missing official field {field}: {state}"
        );
    }
    assert!(state["safety"]["picked_up"].is_boolean());
    let mut raw = BufReader::new(tokio::net::UnixStream::connect(&socket).await.unwrap());
    raw.get_mut().write_all(b"{\"jsonrpc\":\"2.0\",\"id\":5,\"method\":\"robot.rawSubscribe\",\"params\":{\"bad\":1}}\n").await.unwrap();
    assert_eq!(
        reply(&mut raw).await["error"]["code"],
        duck_ipc_proto::code::INVALID_PARAMS
    );
    raw.get_mut()
        .write_all(
            b"{\"jsonrpc\":\"2.0\",\"id\":6,\"method\":\"robot.rawSubscribe\",\"params\":{}}\n",
        )
        .await
        .unwrap();
    assert_eq!(reply(&mut raw).await["result"]["api_version"], 73);
    let length = tokio::time::timeout(Duration::from_secs(3), raw.read_u32_le())
        .await
        .unwrap()
        .unwrap() as usize;
    assert!((1..=8 * 1024 * 1024).contains(&length));
    let mut record = vec![0; length];
    raw.read_exact(&mut record).await.unwrap();
    assert_eq!(record[0], 1, "first raw record contains metadata");
    // This signal targets only the child created by this test.
    assert_eq!(
        unsafe { libc::kill(daemon.0.id() as i32, libc::SIGTERM) },
        0
    );
    let status = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            if let Some(status) = daemon.0.try_wait().unwrap() {
                break status;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .unwrap();
    assert!(status.success());
    assert!(!socket.exists());
    let mut log = String::new();
    std::io::Read::read_to_string(daemon.0.stderr.as_mut().unwrap(), &mut log).unwrap();
    assert!(log.contains("API version skew"), "{log}");
}

#[test]
fn feetech_init_is_an_rpc_even_when_the_daemon_owns_its_lock() {
    use std::io::{BufRead, Write};
    use std::os::fd::AsRawFd;
    let tmp = tempfile::tempdir().unwrap();
    let socket = tmp.path().join("robotd.sock");
    let params = tmp.path().join("params.toml");
    std::fs::write(
        &params,
        "[bus]\nprotocol = 'feetech'\nport = '/nonexistent/no-uart-may-open'\n",
    )
    .unwrap();
    let lock = std::fs::File::create(socket.with_extension("sock.lock")).unwrap();
    assert_eq!(
        unsafe { libc::flock(lock.as_raw_fd(), libc::LOCK_EX | libc::LOCK_NB) },
        0
    );
    let listener = std::os::unix::net::UnixListener::bind(&socket).unwrap();
    listener.set_nonblocking(true).unwrap();
    let server = std::thread::spawn(move || {
        let deadline = std::time::Instant::now() + Duration::from_secs(5);
        let mut peer = loop {
            if let Ok((peer, _)) = listener.accept() {
                break peer;
            }
            assert!(std::time::Instant::now() < deadline);
            std::thread::sleep(Duration::from_millis(10));
        };
        peer.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
        let mut line = String::new();
        std::io::BufReader::new(peer.try_clone().unwrap())
            .read_line(&mut line)
            .unwrap();
        assert_eq!(
            serde_json::from_str::<serde_json::Value>(&line).unwrap()["method"],
            "robot.init"
        );
        peer.write_all(b"{\"jsonrpc\":\"2.0\",\"id\":1,\"result\":{\"accepted\":true}}\n")
            .unwrap();
    });
    let output = Command::new(env!("CARGO_BIN_EXE_robotd"))
        .arg("--params")
        .arg(params)
        .arg("--socket")
        .arg(socket)
        .arg("init")
        .env("DUCK_RUNTIME_DIR", tmp.path().join("run"))
        .output()
        .unwrap();
    server.join().unwrap();
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    assert!(
        !tmp.path().join("run").exists(),
        "RPC client published a daemon identity"
    );
}

#[tokio::test]
async fn invalid_commissioning_calibration_keeps_diagnostic_rpc_alive_without_opening_uart() {
    let tmp = tempfile::tempdir().unwrap();
    let params = tmp.path().join("params.toml");
    let calibration = tmp.path().join("invalid-calibration.toml");
    let port = tmp.path().join("uart-must-not-open");
    let invalid = "this is not valid TOML [";
    std::fs::write(&calibration, invalid).unwrap();
    std::fs::write(
        &params,
        format!(
            "[bus]\nprotocol='feetech'\nport='{}'\nfeetech_calibration='{}'\n",
            port.display(),
            calibration.display()
        ),
    )
    .unwrap();
    let socket = tmp.path().join("robotd.sock");
    let mut daemon = OwnedDaemon(
        Command::new(env!("CARGO_BIN_EXE_robotd"))
            .arg("--commissioning")
            .arg("--params")
            .arg(&params)
            .arg("--socket")
            .arg(&socket)
            .arg("--vetbook")
            .arg(tmp.path().join("vetbook.json"))
            .env("DUCK_RUNTIME_DIR", tmp.path().join("run"))
            .env("RUST_LOG", "error")
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .unwrap(),
    );
    let mut client = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            assert!(
                daemon.0.try_wait().unwrap().is_none(),
                "diagnostic daemon exited on invalid calibration"
            );
            if let Ok(stream) = tokio::net::UnixStream::connect(&socket).await {
                break BufReader::new(stream);
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .unwrap();
    tokio::time::sleep(Duration::from_millis(100)).await;
    assert!(
        daemon.0.try_wait().unwrap().is_none(),
        "diagnostic daemon exited on invalid calibration"
    );
    client
        .get_mut()
        .write_all(b"{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"robot.busStatus\"}\n")
        .await
        .unwrap();
    let status = reply(&mut client).await;
    assert_eq!(status["result"]["phase"], "configuration_error");
    assert!(
        status["result"]["error"]
            .as_str()
            .unwrap()
            .contains("invalid-calibration.toml")
    );
    client
        .get_mut()
        .write_all(b"{\"jsonrpc\":\"2.0\",\"id\":2,\"method\":\"robot.health\"}\n")
        .await
        .unwrap();
    let health = reply(&mut client).await;
    assert_eq!(health["result"]["healthy"], false);
    assert!(
        health["result"]["reason"]
            .as_str()
            .unwrap()
            .contains("invalid-calibration.toml")
    );
    assert_eq!(std::fs::read_to_string(calibration).unwrap(), invalid);
    assert!(!port.exists());
    assert!(daemon.0.try_wait().unwrap().is_none());
}

#[test]
#[ignore = "requires ONNX Runtime >= 1.23"]
fn model_preflight_validates_a_real_export_without_configuration_uart_or_identity() {
    let tmp = tempfile::tempdir().unwrap();
    let model =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("test-data/joint-audit/policy.onnx");
    let output = Command::new(env!("CARGO_BIN_EXE_robotd"))
        .arg("--socket")
        .arg(tmp.path().join("robotd.sock"))
        .arg("--params")
        .arg(tmp.path().join("not-a-configuration.toml"))
        .arg("validate-policy")
        .arg(model)
        .env("DUCK_RUNTIME_DIR", tmp.path().join("run"))
        .output()
        .unwrap();
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    assert_eq!(
        serde_json::from_slice::<serde_json::Value>(&output.stdout).unwrap(),
        serde_json::json!({"valid":true})
    );
    assert_eq!(std::fs::read_dir(tmp.path()).unwrap().count(), 0);
}
