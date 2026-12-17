//! Feetech deployment context, bound to the networks retained by the controller.
use crate::params::{BusProtocol, Params, PolicyParams, ResolvedPolicy};
use duck_control::{
    NUM_JOINTS,
    deployment::Contract,
    policy::{Net, Policy},
};

/// Cheap configuration checks only. Model bytes are opened once by `Policy::load`.
pub fn configure(params: &mut Params, fake: bool) -> Result<(), String> {
    if fake || params.bus.protocol != BusProtocol::Feetech {
        return Ok(());
    }
    validate_policy(&params.policy, params.control.hz)
}

/// A policy reload does not change the running control rate or other startup settings.
pub fn validate_policy(policy: &PolicyParams, running_hz: u32) -> Result<(), String> {
    if !policy.enabled {
        return Ok(());
    }
    if running_hz != 50 {
        return Err(format!(
            "exported Feetech policies require 50 Hz; running control rate is {running_hz} Hz, restart required to change [control].hz"
        ));
    }
    if policy
        .walk
        .as_deref()
        .is_none_or(crate::params::is_none_sentinel)
    {
        return Err(
            "Feetech requires an explicit exported walk model; no stock-model fallback".into(),
        );
    }
    Ok(())
}

pub struct Context {
    installed: Option<([f64; NUM_JOINTS], u8)>,
    install_globals: bool,
}

impl Context {
    /// Simulation validates without changing the process-global hardware context.
    pub fn new(install_globals: bool) -> Self {
        Self {
            installed: None,
            install_globals,
        }
    }

    fn accept_contract(&mut self, contract: &Contract) -> Result<u16, String> {
        if let Some((home, gain)) = self.installed {
            if home != contract.home || gain != contract.firmware_p {
                return Err("loaded model changes the active deployment HOME or firmware gain; restart with the matching bundle".into());
            }
        } else {
            if self.install_globals {
                duck_control::deployment::install(contract)?;
            }
            self.installed = Some((contract.home, contract.firmware_p));
        }
        Ok(u16::from(contract.firmware_p))
    }

    pub fn accept(&mut self, policy: &Policy, _cfg: &ResolvedPolicy) -> Result<u16, String> {
        // Official defaults must never fill an unconfigured Feetech slot, even when those
        // defaults are valid ONNX files. Contracts here belong to retained model snapshots.
        //
        // Replica: only the fixed slots need one. A `[[policy.skill]]` model without a retained
        // contract (the ones Studio's actions page installs: an ONNX alone, its notes kept in a
        // subdirectory) used to fail this check and take the whole set down — walk included —
        // on every start, reload and mode switch. It now loads and runs as it always did on the
        // 0.15.1 line: about the built-in home, at its own `params.action_scale`, under the
        // global target filters and the walk contract's firmware P. A contract-less skill can
        // only be *started* while the deployment HOME is that built-in home
        // (`Controller::start_skill`); otherwise that one skill is refused, never the set.
        let nets = [Net::Walk, Net::Stand, Net::SitStand, Net::GroundPick];
        for net in nets {
            if let Some(model) = policy.loaded_model(net)
                && policy.contract(net).is_none()
            {
                return Err(format!(
                    "{}: Feetech requires a retained deployment contract",
                    model.path.display()
                ));
            }
        }
        let contract = policy
            .contract(Net::Walk)
            .ok_or("Feetech walk model has no retained deployment contract")?;
        self.accept_contract(contract)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn configuration_requires_explicit_models_without_opening_a_model_or_port() {
        let mut params = Params::default();
        params.bus.protocol = BusProtocol::Feetech;
        assert!(
            configure(&mut params, false)
                .unwrap_err()
                .contains("explicit")
        );
        params.policy.walk = Some("/nonexistent/export/policy.onnx".into());
        assert!(configure(&mut params, false).is_ok());
        params.control.hz = 100;
        assert!(configure(&mut params, false).is_err());
        params.policy.enabled = false;
        assert!(configure(&mut params, false).is_ok());
    }

    #[test]
    fn a_reload_cannot_replace_an_installed_home_or_gain() {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../test-data/walk-teacher14000/policy.onnx");
        let contract = Contract::load(&path).unwrap();
        let mut context = Context::new(false);
        assert_eq!(
            context.accept_contract(&contract).unwrap(),
            u16::from(contract.firmware_p)
        );
        assert!(context.accept_contract(&contract).is_ok());
        let mut changed = contract.clone();
        changed.home[0] += 0.1;
        assert!(context.accept_contract(&changed).is_err());
        changed = contract.clone();
        changed.firmware_p += 1;
        assert!(context.accept_contract(&changed).is_err());
        assert!(context.accept_contract(&contract).is_ok());
    }

    /// The official walk's export, copied with its sidecars, so it loads with a retained contract.
    fn contracted_walk(dir: &std::path::Path) -> std::path::PathBuf {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
        for name in [
            "policy.onnx",
            "manifest.json",
            "deployment-contract.json",
            "deployment-runtime.json",
            "deployment-execution.json",
        ] {
            std::fs::copy(root.join("policies/walk").join(name), dir.join(name)).unwrap();
        }
        dir.join("policy.onnx")
    }

    /// A Studio action as the card has it: the ONNX alone, its notes in a subdirectory.
    fn studio_action(dir: &std::path::Path) -> std::path::PathBuf {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
        std::fs::create_dir_all(dir.join("extras")).unwrap();
        std::fs::write(
            dir.join("extras/skill.toml"),
            b"[[policy.skill]]\nname = \"crouch\"\n",
        )
        .unwrap();
        std::fs::copy(
            root.join("duck-control/tests/fixtures/feedforward.onnx"),
            dir.join("policy.onnx"),
        )
        .unwrap();
        dir.join("policy.onnx")
    }

    /// Replica control.63 (2026-12-05): a `[[policy.skill]]` model with no contract
    /// beside it — Studio's crouch / idle_chest, the hop and handstand actions — must not take
    /// the policy set down. The fixed slots still need theirs.
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn a_contractless_skill_loads_but_a_contractless_fixed_slot_does_not() {
        let walk_dir = tempfile::tempdir().unwrap();
        let action_dir = tempfile::tempdir().unwrap();
        let walk = contracted_walk(walk_dir.path());
        let action = studio_action(action_dir.path());
        let mut params = Params::default();
        // Only the action: the official built-ins resolve to files this host does not have.
        for slot in [
            &mut params.policy.roulade,
            &mut params.policy.kick_left,
            &mut params.policy.kick_right,
        ] {
            *slot = Some("none".into());
        }
        params.policy.skills = vec![robotd_params::SkillDef {
            name: "crouch".into(),
            path: Some(action.clone()),
            duration: 3.0,
            command: [1.0, 0.0, 0.0],
            unwind_s: 1.5,
            ..Default::default()
        }];
        let cfg = params.policy.resolved();
        let skills: Vec<_> = cfg
            .skills
            .iter()
            .filter_map(|s| s.resolved_path())
            .collect();
        assert!(
            skills.contains(&action),
            "the action is one of the loaded skills"
        );
        let policy = Policy::load(
            &duck_control::policy::PolicyPaths {
                walk: walk.clone(),
                skills: skills.clone(),
                ..Default::default()
            },
            0.05,
        )
        .unwrap();
        let index = skills.iter().position(|p| p == &action).unwrap();
        assert!(policy.contract(Net::Skill(index)).is_none());
        let expected = policy.contract(Net::Walk).unwrap().firmware_p;
        assert_eq!(
            Context::new(false).accept(&policy, &cfg).unwrap(),
            u16::from(expected),
            "a contract-less skill is accepted; the walk contract still sets the gain"
        );
        // The same contract-less file in a fixed slot is still refused.
        let fixed = Policy::load(
            &duck_control::policy::PolicyPaths {
                walk,
                sitstand: Some(action),
                ..Default::default()
            },
            0.05,
        )
        .unwrap();
        assert!(
            Context::new(false)
                .accept(&fixed, &cfg)
                .unwrap_err()
                .contains("retained deployment contract")
        );
    }

    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn deployment_uses_retained_model_contracts_and_refuses_plain_stock_models() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
        let plain = Policy::load(
            &duck_control::policy::PolicyPaths {
                walk: root.join("duck-control/tests/fixtures/feedforward.onnx"),
                ..Default::default()
            },
            0.05,
        )
        .unwrap();
        let cfg = Params::default().policy.resolved();
        assert!(
            Context::new(false)
                .accept(&plain, &cfg)
                .unwrap_err()
                .contains("retained deployment contract")
        );
        let tmp = tempfile::tempdir().unwrap();
        for name in [
            "policy.onnx",
            "manifest.json",
            "deployment-contract.json",
            "deployment-runtime.json",
            "deployment-execution.json",
        ] {
            std::fs::copy(root.join("policies/walk").join(name), tmp.path().join(name)).unwrap();
        }
        let model = Policy::load(
            &duck_control::policy::PolicyPaths {
                walk: tmp.path().join("policy.onnx"),
                ..Default::default()
            },
            0.05,
        )
        .unwrap();
        let expected = model.contract(Net::Walk).unwrap().firmware_p;
        // A file replacement after loading cannot turn the retained model into an A/B
        // preflight/load pair: deployment facts come from the same validated snapshot.
        std::fs::write(tmp.path().join("policy.onnx"), b"replaced after load").unwrap();
        std::fs::write(tmp.path().join("deployment-contract.json"), b"{}").unwrap();
        assert_eq!(
            Context::new(false).accept(&model, &cfg).unwrap(),
            u16::from(expected)
        );
    }
}
