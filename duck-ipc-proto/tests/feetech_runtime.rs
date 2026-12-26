//! Replica extension of the official protocol (0.23.2 base: official v72 + replica = API73;
//! plus the additive servo power meter = API74).
use duck_ipc_proto::{API_VERSION, Request};

#[test]
fn experimental_feetech_runtime_has_an_explicit_api_version() {
    assert_eq!(API_VERSION, 74);
}

#[test]
fn raw_subscription_is_a_typed_route_and_rejects_unknown_parameters() {
    let request: Request = serde_json::from_str(
        r#"{"jsonrpc":"2.0","id":1,"method":"robot.rawSubscribe","params":{}}"#,
    )
    .unwrap();
    assert!(request.as_call().is_ok());
    let malformed: Request = serde_json::from_str(
        r#"{"jsonrpc":"2.0","id":2,"method":"robot.rawSubscribe","params":{"unexpected":1}}"#,
    )
    .unwrap();
    assert_eq!(
        malformed.as_call().unwrap_err().code,
        duck_ipc_proto::code::INVALID_PARAMS
    );
}

#[test]
fn replica_roller_readback_coexists_with_official_soccer_and_autonomy() {
    let mode: duck_ipc_proto::ModeResult = serde_json::from_str(
        r#"{"mode":"roller","roller_action":"crouch","soccer":{"active":true,"autonomous":false},"autonomous":true}"#,
    )
    .unwrap();
    assert_eq!(mode.roller_action.as_deref(), Some("crouch"));
    assert!(mode.soccer.unwrap().active);
    assert!(mode.autonomous);
}
