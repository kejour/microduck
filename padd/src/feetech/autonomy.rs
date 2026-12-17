// Added 2026-12 (microduck-replica): the pad's handoff to the duck on its own, after Pollen Robotics
// microduck 0.23.2 `padd/src/main.rs` and `pad-map/src/engage.rs` (Apache-2.0).
//! The pad and the duck on its own (`autod`), as official 0.23.2 `padd` shares the robot.
//!
//! `docs/design/autonomous.md` §3 owns the handoff; `pad_map::engage` is the rule, used here
//! unchanged. What this module adds is the Feetech pad's side of it:
//!
//! - `robotd` names the driver: this process says `hello {client: "padd"}`, so
//!   `robot.state.move.source` reads `padd` while the pad drives, and `autod` steps aside.
//! - While the duck on its own is on (`robot.mode`'s `autonomous`, asked once a second), a pad
//!   that is merely connected sends **nothing** — its heartbeat would otherwise hold
//!   `move.source` at the pad forever. Touching it engages it; `[autonomous] pad_idle_s` after
//!   the last touch it stops the robot once (zero twist, beak closed) and goes quiet again.
//! - A pad that goes away while it was not the one driving does not sit the robot down.
//!
//! With the duck on its own off this is always [`Engage::Drive`], so nothing changes for a duck
//! without a brain. The UDP pad (`[netpad]`) goes through the same rule: it is read by this same
//! process, under the same name, and a program sending centred sticks is no more a driver than a
//! Bluetooth pad lying on the table.

use std::time::Instant;

use duck_ipc_proto as proto;
pub use pad_map::engage::Engage;
use pad_map::engage::Engagement;

/// Anything a person does with the pad this tick — `pad_map::engage::touched` on this program's
/// input. A button going down or up, a control button held, a stick past the deadzone (`sticks`
/// arrive through `control_axis`, so a centred stick is exactly zero), or a trigger past the
/// deadzone. A pad lying on the table with its sticks centred is not touched.
pub fn touched(
    any_edge: bool,
    any_held: bool,
    sticks: [f64; 4],
    triggers: [f64; 2],
    deadzone: f64,
) -> bool {
    any_edge
        || any_held
        || sticks.iter().any(|v| *v != 0.0)
        || triggers.iter().any(|v| v.abs() > deadzone)
}

/// `robot.mode`'s `autonomous`, or `None` for an answer that did not say (an error, or nothing
/// parsable) — the caller then keeps what it had.
pub fn autonomous_of(answer: Option<&proto::Response>) -> Option<bool> {
    answer
        .and_then(|a| a.result_as::<proto::ModeResult>().ok())
        .map(|mode| mode.autonomous)
}

/// Whether the pad drives, and what a pad going away means, while the duck on its own may be on.
#[derive(Debug)]
pub struct Takeover {
    engagement: Engagement,
    on: bool,
    params: robotd_params::AutonomousParams,
}

impl Takeover {
    pub fn new(on: bool, params: robotd_params::AutonomousParams) -> Self {
        Self {
            engagement: Engagement::default(),
            on,
            params,
        }
    }

    /// Whether the duck on its own is on, as `robot.mode` last said.
    #[cfg(test)]
    pub fn on(&self) -> bool {
        self.on
    }

    /// `robot.mode` said this, once a second. Logged on a change, as official `padd` does.
    pub fn set_on(&mut self, on: bool) {
        if on != self.on {
            tracing::warn!(
                on,
                "the duck on its own switched — the pad keeps quiet until touched while it is on"
            );
            self.on = on;
        }
    }

    /// `[autonomous]` from a reloaded configuration: the idle time.
    pub fn set_params(&mut self, params: robotd_params::AutonomousParams) {
        self.params = params;
    }

    /// This tick, with a pad present.
    pub fn tick(&mut self, touched: bool, now: Instant) -> Engage {
        self.engagement.tick(touched, now, self.on, &self.params)
    }

    /// The pad went away. Says whether the pad-loss sit applies: a pad nobody was touching was
    /// not holding the robot — the duck's own brain was — so losing it is no reason to sit the
    /// robot down. With the duck on its own off, every pad is the driver, as before.
    pub fn pad_gone(&mut self) -> bool {
        let was_driving = self.engagement.engaged() || !self.on;
        self.engagement.reset();
        was_driving
    }

    /// Another pad took over the session: it starts silent until touched, like a pad that came
    /// back. No pad-loss consequence — a pad is still there.
    pub fn new_pad(&mut self) {
        self.engagement.reset();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    fn params(idle: f64) -> robotd_params::AutonomousParams {
        robotd_params::AutonomousParams {
            enabled: true,
            pad_idle_s: idle,
        }
    }

    /// A centred, untouched pad is not a touch; any edge, any held button, any live stick, or a
    /// trigger past the deadzone is.
    #[test]
    fn only_a_person_on_the_pad_is_a_touch() {
        let none = [0.0; 4];
        assert!(!touched(false, false, none, [0.0, 0.0], 0.1));
        assert!(
            !touched(false, false, none, [0.05, 0.09], 0.1),
            "inside the deadzone"
        );
        assert!(
            touched(true, false, none, [0.0, 0.0], 0.1),
            "a release is a touch"
        );
        assert!(touched(false, true, none, [0.0, 0.0], 0.1), "a held button");
        assert!(touched(
            false,
            false,
            [0.0, -0.2, 0.0, 0.0],
            [0.0, 0.0],
            0.1
        ));
        assert!(touched(false, false, none, [0.0, 0.5], 0.1), "a trigger");
    }

    /// With the duck on its own off, the pad drives on every tick, forever, and losing it sits the
    /// robot down — exactly the Feetech pad before this module.
    #[test]
    fn with_autonomy_off_nothing_changes() {
        let mut t = Takeover::new(false, params(30.0));
        let t0 = Instant::now();
        assert_eq!(t.tick(false, t0), Engage::Drive);
        assert_eq!(t.tick(false, t0 + Duration::from_secs(3600)), Engage::Drive);
        assert!(
            t.pad_gone(),
            "a pad lost with autonomy off still sits the robot"
        );
    }

    /// With it on: silent until touched, driving while touched, one let-go after the idle time,
    /// then silent; and losing an untouched pad does not sit the robot.
    #[test]
    fn with_autonomy_on_the_pad_drives_only_while_touched() {
        let mut t = Takeover::new(true, params(30.0));
        let t0 = Instant::now();
        let at = |s: u64| t0 + Duration::from_secs(s);
        assert_eq!(t.tick(false, t0), Engage::Silent, "connected, untouched");
        assert!(!t.pad_gone(), "an untouched pad was not driving: no sit");
        assert_eq!(
            t.tick(true, at(1)),
            Engage::Drive,
            "a press engages in its own tick"
        );
        assert_eq!(t.tick(false, at(20)), Engage::Drive);
        assert_eq!(t.tick(false, at(31)), Engage::LetGo, "exactly once");
        assert_eq!(t.tick(false, at(32)), Engage::Silent);
        assert_eq!(t.tick(true, at(40)), Engage::Drive);
        assert!(t.pad_gone(), "an engaged pad was driving: the sit applies");
        assert_eq!(
            t.tick(false, at(41)),
            Engage::Silent,
            "a pad that comes back starts silent"
        );
    }

    /// The switch flips under a connected pad: off → on stops a pad nobody is touching (one
    /// let-go), on → off has it drive again at once.
    #[test]
    fn the_switch_is_followed_both_ways() {
        let mut t = Takeover::new(false, params(30.0));
        let t0 = Instant::now();
        assert_eq!(t.tick(false, t0), Engage::Drive);
        t.set_on(true);
        assert!(t.on());
        assert_eq!(t.tick(false, t0 + Duration::from_millis(20)), Engage::LetGo);
        assert_eq!(
            t.tick(false, t0 + Duration::from_millis(40)),
            Engage::Silent
        );
        t.set_on(false);
        assert_eq!(t.tick(false, t0 + Duration::from_millis(60)), Engage::Drive);
    }

    /// A reloaded `pad_idle_s` is the one the next let-go uses; another pad starts silent.
    #[test]
    fn the_idle_time_reloads_and_a_new_pad_starts_silent() {
        let mut t = Takeover::new(true, params(30.0));
        let t0 = Instant::now();
        assert_eq!(t.tick(true, t0), Engage::Drive);
        t.set_params(params(5.0));
        assert_eq!(t.tick(false, t0 + Duration::from_secs(6)), Engage::LetGo);
        assert_eq!(t.tick(true, t0 + Duration::from_secs(7)), Engage::Drive);
        t.new_pad();
        assert_eq!(t.tick(false, t0 + Duration::from_secs(8)), Engage::Silent);
    }

    /// `robot.mode`'s answer: the field when present, `None` for anything that did not say.
    #[test]
    fn the_switch_is_read_from_robot_mode() {
        let ok = |autonomous: bool| {
            serde_json::from_value::<proto::Response>(serde_json::json!({
                "jsonrpc": "2.0", "id": 1,
                "result": {"mode": "walk", "autonomous": autonomous}
            }))
            .unwrap()
        };
        assert_eq!(autonomous_of(Some(&ok(true))), Some(true));
        assert_eq!(autonomous_of(Some(&ok(false))), Some(false));
        assert_eq!(autonomous_of(None), None);
        let refused = serde_json::from_value::<proto::Response>(serde_json::json!({
            "jsonrpc": "2.0", "id": 1,
            "error": {"code": -32601, "message": "no such method"}
        }))
        .unwrap();
        assert_eq!(autonomous_of(Some(&refused)), None);
    }
}
