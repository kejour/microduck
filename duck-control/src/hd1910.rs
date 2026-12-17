// Modified 2026-10 by fanhao375 (microduck-replica): optional servo P/D/torque-limit file (servo-test-parameters.json); see IMU-MODULE.md at the repository root.
//! HD1910 position payload, model-contract P, RAM D=0 and torque limit=1000.
//! An optional servo-test-parameters.json (hd1910_test) takes a separate arm path: one 4-byte
//! write at 48 (limit, P, D) with readback; relax leaves P restored, D=0 and limit=1000 as here.
//! Without the file nothing below changes.
//! Local joint calibration and FT6/SFLP body frame remain authoritative.
use crate::feetech::{Bus, Calibration};
use crate::io::{IoError, Result, Sensors};
use crate::model::NUM_JOINTS;
use serde::{Serialize, Serializer};
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Instant;

/// HD1910/HLS present-speed contract used by HD1910 runtime a6dc9f98:
/// duck_config.h SERVO_SPEED_UNIT and scs_bus.h applyMotorFb.
/// Register 58..59 is signed magnitude (bit 15), 50 encoder steps/s per count.
/// The wire decoder removes bit 15; the installed joint direction is applied once
/// by FeetechIo. This is a feedback scale, not the goal-speed register's unit.
pub const SPEED_RAD_S_PER_COUNT: f64 = 50.0 * std::f64::consts::TAU / 4096.0;
pub const VELOCITY_SOURCE: &str = "hd1910_native_register_50_steps_per_second";

fn error(s: impl Into<String>) -> IoError {
    IoError::Bus(s.into())
}

#[derive(Clone, Debug, Serialize)]
pub struct RegisterSnapshot {
    pub id: u8,
    pub name: String,
    pub mode: u8,
    pub eeprom_pdi: [u8; 3],
    pub temporary_pdi: [u8; 3],
    pub acceleration_raw: u8,
    pub goal_current_raw: u16,
    pub goal_speed_raw: u16,
}

#[derive(Clone, Debug, Serialize)]
pub struct Diagnostics {
    pub profile: &'static str,
    pub goal_address: u8,
    pub goal_length: u8,
    pub goal_speed_raw: u16,
    pub acceleration_policy: &'static str,
    pub temporary_gains_applied: bool,
    pub restore_pending: bool,
    #[serde(serialize_with = "serialize_register_snapshots")]
    pub registers_before_arm: Arc<[RegisterSnapshot]>,
    /// The loaded servo-test-parameters.json; null without the file.
    pub servo_parameters: Option<crate::hd1910_test::Parameters>,
}

fn serialize_register_snapshots<S: Serializer>(
    snapshots: &[RegisterSnapshot],
    serializer: S,
) -> std::result::Result<S::Ok, S::Error> {
    snapshots.serialize(serializer)
}

#[derive(Default)]
pub struct State {
    // An inspection replaces the whole snapshot. Diagnostics can share it until
    // the next inspection without copying 15 joint names every control tick.
    snapshots: Arc<[RegisterSnapshot]>,
    restore: Option<Vec<(u8, Vec<u8>)>>,
    /// servo-test-parameters.json, loaded once before the bus opens; None = V167 path.
    pub(crate) test_parameters: Option<crate::hd1910_test::Parameters>,
    /// File path only: rows written back at 48 on relax ([E8 03, P before arm, D=0]).
    test_restore: Option<Vec<(u8, Vec<u8>)>>,
    applied: bool,
    velocity_delay: Option<(Instant, [f64; NUM_JOINTS])>,
    /// Replica (control.66): the P [`Self::arm`] wrote and verified at 50 — the walk
    /// contract's, or the servo-parameters file's. What a skill's own P is replaced by again.
    armed_p: Option<u8>,
    /// Replica (control.66): the skill P last written at 50, until the armed P is confirmed back.
    skill_p: Option<u8>,
    /// Replica (control.66): where a skill P in RAM is recorded before it is written, so a
    /// `robotd` that dies with one in the servos puts the pre-arm P back at its next start
    /// ([`Self::recover_skill_p`]). `None` (tests, read-only tools) records nothing.
    pub(crate) skill_p_marker: Option<PathBuf>,
}

/// Replica (control.66): what [`State::skill_p_marker`] holds while a skill P is in the servos.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SkillPMarker {
    /// The skill P written at 50.
    pub skill_p: u8,
    /// The P the servos were armed with — what a running skill hands back to.
    pub armed_p: u8,
    /// Register 50 as it was before this arm, per ID, when this arm captured it (torque was off):
    /// what a relax writes back, and so what a restart after a crash writes back too.
    pub pre_arm: Option<Vec<(u8, u8)>>,
}

impl State {
    pub fn inspect(&mut self, bus: &mut Bus, calibration: &Calibration) -> Result<()> {
        let ids: Vec<_> = calibration.joints.iter().map(|j| j.id).collect();
        // Replica (control.69): read-only, so a Sync Read that misses its own deadline is asked
        // again (bounded); every reply must still be complete.
        let saved = read_again(bus, 21, 3, &ids)?;
        let modes = read_again(bus, 33, 1, &ids)?;
        let temporary = read_again(bus, 50, 3, &ids)?;
        let motion = read_again(bus, 41, 7, &ids)?;
        let mut snapshots = Vec::with_capacity(ids.len());
        for joint in &calibration.joints {
            let id = joint.id;
            let m = &motion[&id];
            snapshots.push(RegisterSnapshot {
                id,
                name: joint.name.clone(),
                mode: modes[&id][0],
                eeprom_pdi: saved[&id]
                    .as_slice()
                    .try_into()
                    .map_err(|_| error("EEPROM snapshot length"))?,
                temporary_pdi: temporary[&id]
                    .as_slice()
                    .try_into()
                    .map_err(|_| error("temporary gain snapshot length"))?,
                acceleration_raw: m[0],
                goal_current_raw: u16::from_le_bytes([m[3], m[4]]),
                goal_speed_raw: u16::from_le_bytes([m[5], m[6]]),
            });
        }
        self.snapshots = snapshots.into();
        Ok(())
    }

    /// Replica (control.69): a torque-off arm that fails part-way — a Sync Read that
    /// missed its deadline, a broadcast lost on the wire — no longer leaves the restore pending
    /// until a relax. What this attempt wrote is put back at once and read back ([`Self::put_back`],
    /// retried on a bad bus), and only then is the pending state cleared and the arm tried once
    /// more. A put-back that cannot be confirmed keeps the pending state, and every later arm is
    /// refused as before, until a relax. With torque already on nothing changes: no restore data
    /// is made up, nothing is rolled back, and the arm is not repeated.
    pub fn arm(&mut self, bus: &mut Bus, calibration: &Calibration) -> Result<()> {
        if self.applied {
            return Ok(());
        }
        if self.restore_pending() {
            return Err(error(PENDING));
        }
        let ids: Vec<_> = calibration.joints.iter().map(|j| j.id).collect();
        let off = torque_all_off(bus, &ids)?;
        let first = match self.arm_once(bus, calibration, &ids, off) {
            Ok(()) => return Ok(()),
            Err(first) if !off => return Err(first),
            Err(first) => first,
        };
        self.put_back(bus).map_err(|e| {
            error(format!(
                "{first}; the pre-arm gains could not be confirmed back ({e}); torque stays off; \
                 {PENDING}"
            ))
        })?;
        // Never a second attempt on servos that are no longer confirmed off: nothing here wrote
        // register 40, so this only fails on a bus that cannot answer at all.
        if !torque_all_off(bus, &ids).unwrap_or(false) {
            return Err(first);
        }
        tracing::warn!(
            error = %first,
            "HD1910 arm failed with torque off; pre-arm gains confirmed back; trying once more"
        );
        match self.arm_once(bus, calibration, &ids, true) {
            Ok(()) => Ok(()),
            Err(second) => match self.put_back(bus) {
                Ok(()) => Err(error(format!(
                    "{second} (second try; first: {first}); torque stays off, nothing is left to restore"
                ))),
                Err(e) => Err(error(format!(
                    "{second} (second try; first: {first}); the pre-arm gains could not be \
                     confirmed back ({e}); torque stays off; {PENDING}"
                ))),
            },
        }
    }

    /// Replica (control.69): restore rows are held (an arm with torque off wrote, or may have
    /// written, temporary gains that are not confirmed back yet).
    fn restore_pending(&self) -> bool {
        self.restore.is_some() || self.test_restore.is_some()
    }

    /// One arm, the control.68 body after the torque check: inspect, then the file path or the
    /// contract-P path. `off` = every servo confirmed torque-off before it.
    fn arm_once(
        &mut self,
        bus: &mut Bus,
        calibration: &Calibration,
        ids: &[u8],
        off: bool,
    ) -> Result<()> {
        self.inspect(bus, calibration)?;
        if let Some(parameters) = self.test_parameters {
            // Returns before write_fixed_settings: the file owns 48..51 on this path.
            return self.arm_with_file(bus, parameters, off);
        }
        let desired: Vec<_> = self
            .snapshots
            .iter()
            .map(|s| (s.id, vec![crate::deployment::firmware_p()]))
            .collect();
        if !off {
            verify_gains(bus, &desired)?;
            write_fixed_settings(bus, ids)?;
            // Existing gains are already correct; do not interrupt torque to
            // reapply them, and do not invent restoration data from another run.
            self.applied = true;
            self.armed_p = Some(crate::deployment::firmware_p());
            tracing::warn!(
                "HD1910 existing P verified; RAM D=0 and limit=1000 written; torque preserved"
            );
            return Ok(());
        }
        let restore: Vec<_> = self
            .snapshots
            .iter()
            .map(|s| (s.id, vec![s.temporary_pdi[0]]))
            .collect();
        // Retain the rollback data BEFORE the first write. A partial write or failed
        // readback cannot discard the information required by the relax path.
        self.restore = Some(restore);
        bus.sync_write(50, &desired)?;
        verify_gains(bus, &desired)?;
        write_fixed_settings(bus, ids)?;
        self.applied = true;
        self.armed_p = Some(crate::deployment::firmware_p());
        tracing::warn!(
            "HD1910 temporary P confirmed from model contract; RAM D=0 and limit=1000 written; acceleration preserved"
        );
        Ok(())
    }

    /// Replica (control.69): write the held restore rows back and read them back — what a relax
    /// does after the torque is off — up to [`PUT_BACK_ATTEMPTS`] times on a bad bus (the same
    /// values each time, with torque off). Each set of rows is forgotten only once its readback
    /// matched; a failure keeps it, so a later relax still has it.
    fn put_back(&mut self, bus: &mut Bus) -> Result<()> {
        if let Some(rows) = self.test_restore.clone() {
            // P before arm, D=0, limit=1000: the state V167 leaves after relax.
            attempts("put back 48", || {
                bus.sync_write(48, &rows)?;
                crate::hd1910_test::verify(bus, &rows)
            })?;
            self.test_restore = None;
        }
        if let Some(rows) = self.restore.clone() {
            attempts("put back 50", || {
                bus.sync_write(50, &rows)?;
                verify_gains(bus, &rows)
            })?;
            self.restore = None;
        }
        Ok(())
    }

    /// servo-test-parameters.json: one 4-byte write at 48 [limit lo, limit hi, P, D] to all
    /// joints, then a 48×4 readback. With torque already on, the file values are only
    /// verified: nothing is written and a mismatch refuses torque-on.
    fn arm_with_file(
        &mut self,
        bus: &mut Bus,
        parameters: crate::hd1910_test::Parameters,
        off: bool,
    ) -> Result<()> {
        let desired = crate::hd1910_test::rows(&self.snapshots, parameters);
        if !off {
            crate::hd1910_test::verify(bus, &desired).map_err(|e| match e {
                IoError::Bus(why) => error(format!("{why}; torque stays on; relax first")),
                other => other,
            })?;
            self.applied = true;
            self.armed_p = Some(parameters.kp);
            tracing::warn!(
                ?parameters,
                "HD1910 servo parameters file verified on all joints; torque preserved"
            );
            return Ok(());
        }
        // Retain the relax rows BEFORE the first write, as on the P-only path.
        self.test_restore = Some(crate::hd1910_test::relax_rows(&self.snapshots));
        bus.sync_write(48, &desired)?;
        crate::hd1910_test::verify(bus, &desired)?;
        self.applied = true;
        self.armed_p = Some(parameters.kp);
        tracing::warn!(
            ?parameters,
            "HD1910 servo parameters file (torque limit, P, D) confirmed on all joints"
        );
        Ok(())
    }

    pub fn disarm(&mut self, bus: &mut Bus) -> Result<()> {
        self.applied = false;
        self.armed_p = None;
        self.velocity_delay = None;
        // Replica (control.69): the same writes and readbacks as before, retried on a bad bus.
        self.put_back(bus)
    }

    /// Replica (control.66): the skill P in the servos now, if one is.
    pub fn skill_p(&self) -> Option<u8> {
        self.skill_p
    }

    /// Replica (control.66): a running skill's own P (`Some`), or the armed P back
    /// (`None`), at register 50 — the RAM copy of P on HD1910 firmware. Register 21 (EEPROM P) is
    /// never touched, so a power cycle always comes back at the servo's own P.
    ///
    /// Written only to armed servos (torque on, P verified by [`Self::arm`]); asked for on a
    /// disarmed robot, `Some` is refused and `None` only forgets (the relax wrote the pre-arm P).
    /// Before the first skill write the marker file records the armed and pre-arm P, so a process
    /// that dies with the skill P in RAM is undone at the next start ([`Self::recover_skill_p`]).
    /// Every write is read back. A failed write or readback leaves [`Self::skill_p`] set, so the
    /// caller's next `None` writes the armed P again rather than believing it already there.
    pub fn set_skill_p(&mut self, bus: &mut Bus, ids: &[u8], p: Option<u8>) -> Result<()> {
        let Some(armed) = self.armed_p.filter(|_| self.applied) else {
            if p.is_some() {
                return Err(error("skill P needs the servos armed (torque on)"));
            }
            self.skill_p = None;
            self.remove_skill_p_marker();
            return Ok(());
        };
        match p {
            Some(p) if !(1..=32).contains(&p) => Err(error(format!(
                "skill P {p} is outside the firmware's 1..=32"
            ))),
            Some(p) if self.skill_p == Some(p) => Ok(()),
            Some(p) => {
                self.write_skill_p_marker(p, armed)?;
                let rows: Vec<_> = ids.iter().map(|id| (*id, vec![p])).collect();
                self.skill_p = Some(p);
                bus.sync_write(50, &rows)?;
                verify_skill_p(bus, &rows)?;
                tracing::warn!(
                    skill_p = p,
                    armed_p = armed,
                    "HD1910 skill P written to RAM (50)"
                );
                Ok(())
            }
            None if self.skill_p.is_none() => Ok(()),
            None => {
                let rows: Vec<_> = ids.iter().map(|id| (*id, vec![armed])).collect();
                bus.sync_write(50, &rows)?;
                verify_skill_p(bus, &rows)?;
                tracing::warn!(armed_p = armed, "HD1910 armed P restored after the skill");
                self.skill_p = None;
                self.remove_skill_p_marker();
                Ok(())
            }
        }
    }

    /// Replica (control.66): before torque goes off, put the armed P back over a skill P, so a
    /// relax of servos that were armed with torque already on (no pre-arm rows to restore) does
    /// not leave the skill P in RAM. The relax's own pre-arm restore runs after this as before.
    pub fn release_skill_p(&mut self, bus: &mut Bus, ids: &[u8]) -> Result<()> {
        if self.skill_p.is_some() {
            self.set_skill_p(bus, ids, None)?;
        }
        Ok(())
    }

    /// Replica (control.66): after a confirmed relax nothing of a skill P is left to undo — the
    /// relax wrote the pre-arm P, or [`Self::release_skill_p`] wrote the armed one.
    pub fn forget_skill_p(&mut self) {
        self.skill_p = None;
        self.remove_skill_p_marker();
    }

    /// Replica (control.66): at startup, with torque confirmed off, undo a skill P that a dead
    /// `robotd` left in RAM: the pre-arm P it recorded (what its relax would have written), or
    /// its armed P when it had none. Best effort — the next arm writes the contract P anyway —
    /// so a failure is a warning and the marker stays for the next start.
    pub fn recover_skill_p(&mut self, bus: &mut Bus, ids: &[u8]) {
        let Some(path) = self.skill_p_marker.clone() else {
            return;
        };
        let marker = match std::fs::read(&path) {
            Ok(bytes) => bytes,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return,
            Err(e) => {
                tracing::warn!(path = %path.display(), error = %e, "skill P marker unreadable");
                return;
            }
        };
        let rows: Vec<(u8, Vec<u8>)> = match serde_json::from_slice::<SkillPMarker>(&marker) {
            Ok(m) => match m.pre_arm {
                Some(pre) => pre.into_iter().map(|(id, p)| (id, vec![p])).collect(),
                None => ids.iter().map(|id| (*id, vec![m.armed_p])).collect(),
            },
            Err(e) => {
                tracing::warn!(path = %path.display(), error = %e, "skill P marker unreadable; removed");
                let _ = std::fs::remove_file(&path);
                return;
            }
        };
        match bus
            .sync_write(50, &rows)
            .and_then(|()| verify_skill_p(bus, &rows))
        {
            Ok(()) => {
                tracing::warn!("a skill P left in the servos by the last run was put back");
                let _ = std::fs::remove_file(&path);
            }
            Err(e) => {
                tracing::warn!(error = %e, "could not put back the skill P the last run left")
            }
        }
    }

    fn write_skill_p_marker(&self, p: u8, armed: u8) -> Result<()> {
        let Some(path) = &self.skill_p_marker else {
            return Ok(());
        };
        let marker = SkillPMarker {
            skill_p: p,
            armed_p: armed,
            pre_arm: self.restore.as_ref().map(|rows| {
                rows.iter()
                    .filter_map(|(id, v)| v.first().map(|p| (*id, *p)))
                    .collect()
            }),
        };
        let bytes =
            serde_json::to_vec(&marker).map_err(|e| error(format!("skill P marker: {e}")))?;
        let tmp = path.with_extension("tmp");
        std::fs::write(&tmp, bytes)
            .and_then(|()| std::fs::rename(&tmp, path))
            .map_err(|e| {
                error(format!(
                    "skill P marker {}: {e}; skill P not written",
                    path.display()
                ))
            })
    }

    fn remove_skill_p_marker(&self) {
        if let Some(path) = &self.skill_p_marker {
            match std::fs::remove_file(path) {
                Ok(()) => {}
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
                Err(e) => {
                    tracing::warn!(path = %path.display(), error = %e, "skill P marker not removed")
                }
            }
        }
    }

    pub fn delay_velocity(
        &mut self,
        now: Instant,
        sensors: &mut Sensors,
        fresh: &[bool; NUM_JOINTS],
    ) {
        let current = sensors.velocities;
        if let Some((previous, velocity)) = self.velocity_delay {
            if now.duration_since(previous).as_secs_f64() <= 0.1 {
                for i in 0..NUM_JOINTS {
                    if fresh[i] {
                        sensors.velocities[i] = velocity[i];
                    }
                }
            }
        }
        self.velocity_delay = Some((now, current));
    }

    pub fn diagnostics(&self) -> Diagnostics {
        Diagnostics {
            profile: "hd1910-selftrained",
            goal_address: 42,
            goal_length: 6,
            goal_speed_raw: 0,
            acceleration_policy: "preserve_register_41_never_written",
            temporary_gains_applied: self.applied,
            restore_pending: self.restore.is_some() || self.test_restore.is_some(),
            registers_before_arm: self.snapshots.clone(),
            servo_parameters: self.test_parameters,
        }
    }
}

/// Replica (control.69): what an arm says while restore rows from an earlier attempt are held.
/// "restoration pending" stays in it: robotd and the tests key on it.
const PENDING: &str = "HD1910 temporary gain restoration pending: the gains an earlier torque-on \
                       wrote are not confirmed back; relax first (pad Select / robot.relax), then Start";

/// Replica (control.69): times one read-only Sync Read is asked during arm / put-back.
const READ_ATTEMPTS: usize = 3;
/// Replica (control.69): times the restore rows are written and read back before giving up.
const PUT_BACK_ATTEMPTS: usize = 3;

/// Replica (control.69): a Sync Read of registers during arm, asked again (each try its own
/// transaction with its own unchanged deadline) when the bus drops it. Only transport failures
/// get here — a reply's values are compared by the caller after it.
fn read_again(
    bus: &mut Bus,
    address: u8,
    length: u8,
    ids: &[u8],
) -> Result<std::collections::BTreeMap<u8, Vec<u8>>> {
    let mut last = None;
    for attempt in 1..=READ_ATTEMPTS {
        match bus.sync_read(address, length, ids) {
            Ok(values) => return Ok(values),
            Err(e) => {
                tracing::warn!(address, length, attempt, error = %e, "HD1910 arm read lost; asking again");
                last = Some(e);
            }
        }
    }
    Err(last.expect("at least one attempt"))
}

/// Replica (control.69): run a write-and-read-back up to [`PUT_BACK_ATTEMPTS`] times.
fn attempts(what: &str, mut once: impl FnMut() -> Result<()>) -> Result<()> {
    let mut last = None;
    for attempt in 1..=PUT_BACK_ATTEMPTS {
        match once() {
            Ok(()) => return Ok(()),
            Err(e) => {
                tracing::warn!(what, attempt, error = %e, "HD1910 restore not confirmed; trying again");
                last = Some(e);
            }
        }
    }
    Err(last.expect("at least one attempt"))
}

/// Replica (control.69): register 40 on every joint, read once more when the bus drops it.
/// `Ok(true)` = all off, `Ok(false)` = all on; a mix, or no answer, refuses the arm (as the
/// control.68 pair of `verify_torque` calls did).
fn torque_all_off(bus: &mut Bus, ids: &[u8]) -> Result<bool> {
    let states = read_again(bus, 40, 1, ids)
        .map_err(|problem| error(format!("torque readback at register 40: {problem}")))?;
    let all = |on: bool| {
        ids.iter()
            .all(|id| states.get(id).map(Vec::as_slice) == Some(&[u8::from(on)][..]))
    };
    if all(false) {
        return Ok(true);
    }
    if all(true) {
        return Ok(false);
    }
    let id = ids
        .iter()
        .find(|id| states.get(*id).map(Vec::as_slice) != Some(&[1u8][..]))
        .copied()
        .unwrap_or_default();
    Err(error(format!("ID {id} torque state true not confirmed")))
}

fn verify_gains(bus: &mut Bus, rows: &[(u8, Vec<u8>)]) -> Result<()> {
    let ids: Vec<_> = rows.iter().map(|(id, _)| *id).collect();
    let values = read_again(bus, 50, 1, &ids)?;
    for (id, expected) in rows {
        if values.get(id) != Some(expected) {
            return Err(error(format!(
                "ID {id}: temporary P readback mismatch; torque-on refused"
            )));
        }
    }
    Ok(())
}

fn verify_skill_p(bus: &mut Bus, rows: &[(u8, Vec<u8>)]) -> Result<()> {
    let ids: Vec<_> = rows.iter().map(|(id, _)| *id).collect();
    let values = bus.sync_read(50, 1, &ids)?;
    for (id, expected) in rows {
        if values.get(id) != Some(expected) {
            return Err(error(format!("ID {id}: skill P readback mismatch at 50")));
        }
    }
    Ok(())
}

fn write_fixed_settings(bus: &mut Bus, ids: &[u8]) -> Result<()> {
    // Separate register widths preserve model P at 50, I at 52 and speed at 46.
    // Use the existing broadcast writer, without adding a read transaction.
    let d = ids.iter().map(|id| (*id, vec![0])).collect::<Vec<_>>();
    let limit = ids
        .iter()
        .map(|id| (*id, 1000u16.to_le_bytes().to_vec()))
        .collect::<Vec<_>>();
    bus.sync_write(51, &d)?;
    bus.sync_write(48, &limit)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    #[test]
    fn native_velocity_uses_one_sample_delay_and_resets_after_long_gap() {
        let mut state = State::default();
        let now = Instant::now();
        let fresh = [true; NUM_JOINTS];
        let mut sensors = Sensors {
            velocities: [1.; NUM_JOINTS],
            ..Sensors::default()
        };
        state.delay_velocity(now, &mut sensors, &fresh);
        assert_eq!(sensors.velocities, [1.; NUM_JOINTS]);
        // Training randomizes zero/one-frame observation delay. Use one prior speed
        // sample on hardware; no legacy exponential smoothing is added.
        sensors.velocities.fill(3.);
        state.delay_velocity(now + Duration::from_millis(20), &mut sensors, &fresh);
        assert_eq!(sensors.velocities, [1.; NUM_JOINTS]);
        sensors.velocities.fill(-2.);
        state.delay_velocity(now + Duration::from_millis(30), &mut sensors, &fresh);
        assert_eq!(sensors.velocities, [3.; NUM_JOINTS]);
        sensors.velocities.fill(5.);
        state.delay_velocity(now + Duration::from_millis(131), &mut sensors, &fresh);
        assert_eq!(sensors.velocities, [5.; NUM_JOINTS]);
    }

    #[test]
    fn missing_speed_is_not_refiltered_and_fresh_speed_resumes_independently() {
        let mut state = State::default();
        let now = Instant::now();
        let mut fresh = [true; NUM_JOINTS];
        let mut sensors = Sensors {
            velocities: [1.; NUM_JOINTS],
            ..Sensors::default()
        };
        state.delay_velocity(now, &mut sensors, &fresh);
        sensors.velocities.fill(3.);
        sensors.velocities[7] = 0.; // expired joint is held by the existing R3 path
        fresh[7] = false;
        state.delay_velocity(now + Duration::from_millis(20), &mut sensors, &fresh);
        assert_eq!(sensors.velocities[7], 0.);
        assert_eq!(sensors.velocities[0], 1.);
        sensors.velocities.fill(3.);
        fresh[7] = true;
        state.delay_velocity(now + Duration::from_millis(40), &mut sensors, &fresh);
        assert_eq!(sensors.velocities[7], 0.);
        assert_eq!(sensors.velocities[0], 3.);
    }
}
