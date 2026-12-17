//! Migration guards for the native Feetech surface and retained upstream defaults.

use duck_control::feetech::{BusImuBoard, packet, telemetry_ids};
use duck_control::imu::SflpDecoder;
use duck_control::safety::{Safety, SafetyConfig};
use duck_control::{FakeIo, NUM_JOINTS, RobotIo};

#[test]
fn native_feetech_read_packet_keeps_its_wire_checksum() {
    assert_eq!(
        packet(11, 2, &[56, 15]).unwrap(),
        [255, 255, 11, 4, 2, 56, 15, 167]
    );
}

#[test]
fn telemetry_order_matches_each_bus_imu_protocol() {
    assert_eq!(telemetry_ids(BusImuBoard::Ft6, &[11, 12]), [200, 11, 12]);
    assert_eq!(
        telemetry_ids(BusImuBoard::ImuToDxl, &[11, 12]),
        [11, 12, 200]
    );
    assert_eq!(telemetry_ids(BusImuBoard::Dxl2, &[11, 12]), [11, 12]);
}

#[test]
fn beta_keeps_the_upstream_identity_mount() {
    assert_eq!(SflpDecoder::BETA_MOUNT, [1.0, 0.0, 0.0, 0.0]);
}

#[test]
fn fake_io_keeps_optional_backend_evidence_absent() {
    let mut io = FakeIo::new();
    assert_eq!(io.held_joint_positions(), [None; NUM_JOINTS]);
    assert!(io.hardware_errors().unwrap().is_none());
    assert!(io.servo_identity().unwrap().is_none());
    assert!(io.feetech_diagnostics().is_none());
    assert!(io.feetech_control_status().is_none());
    assert!(io.feetech_snapshot().is_none());
    assert!(io.feetech_sync_trace().is_none());
}

#[test]
fn safety_exposes_new_evidence_and_retains_upstream_diagnostics() {
    let mut safety = Safety::new(FakeIo::new(), SafetyConfig::default());
    assert_eq!(safety.held_joint_positions(), [None; NUM_JOINTS]);
    assert!(safety.hardware_errors().unwrap().is_none());
    assert!(safety.servo_identity().unwrap().is_none());
    assert!(safety.feetech_diagnostics().is_none());
    assert!(safety.feetech_control_status().is_none());
    assert!(safety.feetech_snapshot().is_none());
    assert!(safety.feetech_sync_trace().is_none());
}

/// A silent local pseudoterminal makes the real backend report its read error. A
/// wrapper that inherits the optional trait defaults would incorrectly report None.
#[cfg(target_os = "linux")]
#[test]
fn hardware_wrapper_preserves_dynamixel_diagnostic_read_errors() {
    use duck_control::bus::DynamixelIo;
    use duck_control::hardware::HardwareIo;
    use serialport::SerialPort;

    let (_master, slave) = serialport::TTYPort::pair().unwrap();
    let path = slave.name().unwrap();
    drop(slave);
    let mut io = HardwareIo::Dynamixel(DynamixelIo::open(&path, false).unwrap());
    let error = io.hardware_errors().unwrap_err().to_string();
    assert!(error.contains("hardware_error_status sync_read"), "{error}");
    let error = io.servo_identity().unwrap_err().to_string();
    assert!(error.contains("model/firmware sync_read"), "{error}");
}
