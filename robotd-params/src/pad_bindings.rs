//! Profile-specific bindings. The official serde schema and registry remain six buttons;
//! deployed Feetech files retain their five-button vocabulary without remapping either client.

use crate::{BusProtocol, PadParams, Params};
use serde::Deserialize;
use std::path::Path;

// Read-only projections after the shared Params gate. Unrelated values are skipped by serde,
// rather than narrowed through toml::Value (which cannot represent every valid schema u64).
#[derive(Deserialize)]
struct PadKeys<T> {
    pad: Option<T>,
}

#[derive(Default, Deserialize)]
struct OfficialKeys {
    a: Option<String>,
    b: Option<String>,
    x: Option<String>,
    y: Option<String>,
    lb: Option<String>,
    rb: Option<String>,
}

#[derive(Default, Deserialize)]
struct FeetechKeys {
    a: Option<String>,
    x: Option<String>,
    lb: Option<String>,
    rb: Option<String>,
    dpad_down: Option<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PadProfile {
    Official,
    Feetech,
}

impl PadProfile {
    /// The legacy single-stage UDP receiver expires before the deadman. Official netpadd has
    /// separate freshness and session deadlines and keeps its own serde/default value.
    pub fn default_netpad_timeout_ms(self) -> u64 {
        match self {
            Self::Feetech => 250,
            Self::Official => crate::NetpadParams::default().timeout_ms,
        }
    }

    pub fn for_protocol(protocol: BusProtocol) -> Self {
        if protocol == BusProtocol::Feetech {
            Self::Feetech
        } else {
            Self::Official
        }
    }

    pub fn buttons(self) -> &'static [&'static str] {
        match self {
            Self::Official => &PadParams::BUTTONS,
            Self::Feetech => &["a", "x", "lb", "rb", "dpad_down"],
        }
    }

    pub fn default_skill(self, button: &str) -> Option<&'static str> {
        match self {
            Self::Official => PadParams::default_skill(button),
            Self::Feetech => Some(match button {
                "dpad_down" => "sit_toggle",
                "a" => "ground_pick",
                "x" => "roulade",
                "lb" => "kick_left",
                "rb" => "kick_right",
                _ => return None,
            }),
        }
    }

    pub fn names(self) -> String {
        self.buttons().join(", ")
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PadBindings {
    pub profile: PadProfile,
    // Named fields retain source compatibility for the official editor's callers.
    pub a: String,
    pub b: String,
    pub x: String,
    pub y: String,
    pub lb: String,
    pub rb: String,
    pub dpad_down: String,
}

impl Default for PadBindings {
    fn default() -> Self {
        Self::defaults(PadProfile::Official)
    }
}

impl PadBindings {
    pub fn defaults(profile: PadProfile) -> Self {
        let value = |button| profile.default_skill(button).unwrap_or_default().to_owned();
        Self {
            profile,
            a: value("a"),
            b: value("b"),
            x: value("x"),
            y: value("y"),
            lb: value("lb"),
            rb: value("rb"),
            dpad_down: value("dpad_down"),
        }
    }

    pub fn skill(&self, button: &str) -> Option<&str> {
        self.profile.default_skill(button)?;
        Some(match button {
            "a" => &self.a,
            "b" => &self.b,
            "x" => &self.x,
            "y" => &self.y,
            "lb" => &self.lb,
            "rb" => &self.rb,
            "dpad_down" => &self.dpad_down,
            _ => return None,
        })
    }

    /// Resolve from raw keys, never from Params.pad, whose default belongs to the official pad.
    /// An explicit profile pins a running client's layout even if the disk config changes bus.
    pub fn from_text(
        path: &Path,
        text: &str,
        expected: Option<PadProfile>,
    ) -> Result<Self, String> {
        let params = Params::from_text(path, text).map_err(|e| e.to_string())?;
        let profile = PadProfile::for_protocol(params.bus.protocol);
        if expected.is_some_and(|expected| expected != profile) {
            return Err(
                "pad profile changed; restart required before using this configuration".to_owned(),
            );
        }
        let values = match profile {
            PadProfile::Official => {
                let keys = toml::from_str::<PadKeys<OfficialKeys>>(text)
                    .map_err(|e| format!("{}: {e}", path.display()))?
                    .pad
                    .unwrap_or_default();
                vec![
                    ("a", keys.a),
                    ("b", keys.b),
                    ("x", keys.x),
                    ("y", keys.y),
                    ("lb", keys.lb),
                    ("rb", keys.rb),
                ]
            }
            PadProfile::Feetech => {
                let keys = toml::from_str::<PadKeys<FeetechKeys>>(text)
                    .map_err(|e| format!("{}: {e}", path.display()))?
                    .pad
                    .unwrap_or_default();
                vec![
                    ("a", keys.a),
                    ("x", keys.x),
                    ("lb", keys.lb),
                    ("rb", keys.rb),
                    ("dpad_down", keys.dpad_down),
                ]
            }
        };
        let mut result = Self::defaults(profile);
        for (button, value) in values {
            if let Some(value) = value {
                match button {
                    "a" => result.a = value,
                    "b" => result.b = value,
                    "x" => result.x = value,
                    "y" => result.y = value,
                    "lb" => result.lb = value,
                    "rb" => result.rb = value,
                    "dpad_down" => result.dpad_down = value,
                    _ => unreachable!(),
                }
            }
        }
        Ok(result)
    }
}

/// An editor-only extension; it deliberately does not enter the official registry.
pub static FEETECH_DOWN: crate::registry::Entry = crate::registry::Entry {
    key: "pad.dpad_down",
    kind: crate::registry::Kind::Text,
    doc: "Feetech D-pad down skill (sit/stand by default).",
    feature: false,
};
