// Added 2026-12 (microduck-replica, replica control.66): a skill's own Feetech servo P.
//! Which Feetech P the servos should be at this tick: a running skill's `[policy.skill.params]
//! feetech_p`, or the P they were armed with (`None`).
//!
//! The walk contract's P (`kp_fw`, 5 on the replica's walk) is what `duck_control::hd1910` writes
//! to every joint's RAM P at torque-on. A skill trained at another P — the handstand's run
//! is called `..._kp16_...` — can name its own; this module only decides *when* it applies, and
//! `duck_control::hd1910::State::set_skill_p` does the writing, reading back, and the crash marker.
//!
//! The skill P applies while, and only while:
//!
//! - the policy is driving (torque on, brought up, not in the limp-fall sequence, not powering off)
//!   and the network driving is that skill — so it ends with the skill, its unwind included, on a
//!   stop, a relax, a mode switch or a policy reload that takes the skill away;
//! - the robot has not *fallen during it*. The fall verdict at the skill's start is remembered: a
//!   hop that starts upright and is then down gets the armed P back for the rest of that run, while
//!   the handstand — which starts upside down and so reads as fallen throughout — keeps its own;
//! - the write of it has not failed during this run: the next tick restores instead of retrying.
//!
//! Anything else asks for `None`, which the backend turns into a write only when a skill P is
//! actually in the servos.

/// The skill run the P belongs to, by name. A chained repeat of the same skill is the same run.
#[derive(Debug, Clone, PartialEq)]
struct Run {
    name: String,
    fallen_at_start: bool,
    /// The armed P is back for the rest of this run: it fell, or the write failed.
    dropped: bool,
}

#[derive(Debug, Default)]
pub struct SkillP {
    run: Option<Run>,
    /// Restores that failed in a row, for logging the first and then every 50th (once a second).
    restore_failures: u32,
}

impl SkillP {
    /// What to ask the backend for this tick.
    ///
    /// `driving` is the skill the policy ran this tick, by name, with its `feetech_p` — `None` when
    /// the network is not a skill. `active` is "the policy is driving the robot". `fallen` is the
    /// fall verdict.
    pub fn want(
        &mut self,
        driving: Option<(&str, Option<u8>)>,
        active: bool,
        fallen: bool,
    ) -> Option<u8> {
        let Some((name, Some(p))) = driving.filter(|_| active) else {
            self.run = None;
            return None;
        };
        let run = match &mut self.run {
            Some(run) if run.name == name => run,
            slot => slot.insert(Run {
                name: name.to_owned(),
                fallen_at_start: fallen,
                dropped: false,
            }),
        };
        if !run.dropped && fallen && !run.fallen_at_start {
            run.dropped = true;
            tracing::warn!(
                skill = name,
                "skill fell: the armed servo P is back for the rest of it"
            );
        }
        (!run.dropped).then_some(p)
    }

    /// The backend's answer to [`Self::want`].
    pub fn result(&mut self, wanted: Option<u8>, result: Result<(), String>) {
        match (wanted, result) {
            (_, Ok(())) if wanted.is_none() => self.restore_failures = 0,
            (_, Ok(())) => {}
            (Some(p), Err(error)) => {
                if let Some(run) = &mut self.run {
                    run.dropped = true;
                }
                tracing::warn!(skill_p = p, %error, "skill P not written; the skill runs at the armed P");
            }
            (None, Err(error)) => {
                if self.restore_failures.is_multiple_of(50) {
                    tracing::warn!(
                        %error,
                        failures = self.restore_failures + 1,
                        "armed servo P not confirmed back after a skill; trying again"
                    );
                }
                self.restore_failures = self.restore_failures.saturating_add(1);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_skill_p_follows_the_skill_and_nothing_else() {
        let mut s = SkillP::default();
        assert_eq!(s.want(None, true, false), None);
        assert_eq!(
            s.want(Some(("hop", None)), true, false),
            None,
            "no feetech_p: armed P"
        );
        assert_eq!(s.want(Some(("handstand", Some(16))), true, true), Some(16));
        assert_eq!(
            s.want(Some(("handstand", Some(16))), false, true),
            None,
            "not driving"
        );
        assert_eq!(
            s.want(Some(("handstand", Some(16))), true, true),
            Some(16),
            "a new run"
        );
        assert_eq!(s.want(None, true, true), None, "the skill ended");
    }

    #[test]
    fn a_fall_during_the_skill_restores_for_the_rest_of_the_run_but_not_an_inverted_start() {
        let mut s = SkillP::default();
        // A hop that starts upright and goes down.
        assert_eq!(s.want(Some(("hop", Some(12))), true, false), Some(12));
        assert_eq!(s.want(Some(("hop", Some(12))), true, true), None);
        assert_eq!(
            s.want(Some(("hop", Some(12))), true, false),
            None,
            "latched for the run"
        );
        assert_eq!(s.want(None, true, false), None);
        assert_eq!(
            s.want(Some(("hop", Some(12))), true, false),
            Some(12),
            "next run is fresh"
        );
        // The handstand reads as fallen from its first tick: that is the skill, not a fall.
        assert_eq!(s.want(Some(("handstand", Some(16))), true, true), Some(16));
        assert_eq!(s.want(Some(("handstand", Some(16))), true, true), Some(16));
        // ...and a switch to another skill is another run.
        assert_eq!(s.want(Some(("hop", Some(12))), true, true), Some(12));
    }

    #[test]
    fn a_failed_write_is_not_retried_in_the_same_run() {
        let mut s = SkillP::default();
        assert_eq!(s.want(Some(("handstand", Some(16))), true, true), Some(16));
        s.result(Some(16), Err("readback".into()));
        assert_eq!(s.want(Some(("handstand", Some(16))), true, true), None);
        s.result(None, Err("bus".into()));
        s.result(None, Ok(()));
        assert_eq!(s.restore_failures, 0);
    }
}
