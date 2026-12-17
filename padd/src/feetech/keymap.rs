//! Replica (control.68): the key settings — which key does what, combos with a
//! held modifier, and what each stick axis drives. Studio's 「手柄 → 按键设置」 page edits
//! `/etc/robot/feetech-ft5/pad-keys.json` (beside `pad-settings.json`); this process reads it once a
//! second and acts on it, so the pad works the same with the web page closed.
//!
//! Two keys are never here: Start (enter / leave model takeover — the rule is that nothing
//! else may take the duck out of takeover) and Select (short = torque off, held 2 s = sit and power
//! off). They stay hard-wired in `main.rs`; a file that names them anywhere is refused as a whole.
//!
//! A file that is missing gives today's mapping ([`Config::legacy`]: the five `[pad]` skills of
//! `robotd.toml` plus every fixed key as it always was, and the two replica motions on D-pad
//! left (handstand) and L3 (hop_stable); R3 is free). A file that will not load gives the same,
//! and the reason is published for the page (`/run/padd/pad-keys.json`) — a bad file never leaves
//! the pad dead.
//!
//! Combos: a key listed in `modifiers` (LB / RB / LT / RT) that at least one `"M+K"` entry uses is a
//! modifier. Held, it fires nothing; pressing K meanwhile fires `M+K`; let go without a combo, it
//! fires its own single action then. A modifier no combo uses behaves exactly as before (fires on
//! press). Only one-shot functions may sit on a combo or on a modifier that is in use.
//!
//! Replica control.69: one function may sit on several keys (a converted `[pad]` plus the factory
//! keys can do that, and it is harmless): a file is no longer refused for it, and the held /
//! analogue functions follow every key they are on. The read-back lists `multi_key`.
use serde::Serialize;
use serde_json::{Map, Value, json};
use std::collections::{BTreeMap, BTreeSet};
use std::time::{Duration, Instant};

pub const SCHEMA: &str = "microduck-pad-keys/1";
pub const FILE_NAME: &str = "pad-keys.json";
pub const STATE_NAME: &str = "pad-keys.json";
pub const REQUESTS_NAME: &str = "pad-requests.json";
const MAX_FILE: u64 = 64 * 1024;
const MAX_ENTRIES: usize = 64;

/// The bindable keys, by the role names the mapping and Studio's live view use.
pub const KEYS: [&str; 14] = [
    "south", "east", "west", "north", "lb", "rb", "du", "dd", "dl", "dr", "l3", "r3", "lt", "rt",
];
pub const MODIFIER_KEYS: [&str; 4] = ["lb", "rb", "lt", "rt"];
/// Never bindable, never part of a combo.
pub const LOCKED_KEYS: [&str; 3] = ["start", "select", "home"];
pub const AXES: [&str; 4] = ["lx", "ly", "rx", "ry"];
pub const STICK_USES: [&str; 6] = [
    "walk_x",
    "walk_y",
    "walk_yaw",
    "head_pitch",
    "head_yaw",
    "none",
];
pub const TOGGLES: [&str; 7] = [
    "laser_track",
    "autonomous",
    "chorale",
    "follow",
    "chorale_accept",
    "idle",
    "greet",
];
/// Toggles Studio switches: the ones in `robotd.toml` need root, and whether a chorale is on is
/// only in `robot.state`, which this process does not subscribe to. Written as a request.
pub const STUDIO_TOGGLES: [&str; 5] = ["chorale", "follow", "chorale_accept", "idle", "greet"];

pub const DEFAULT_DEADZONE: f64 = 0.1;
pub const WALK_ROLLER_HOLD: Duration = Duration::from_secs(3);
pub const ROLLER_ACTION_HOLD: Duration = Duration::from_secs(2);
/// A trigger used as a key: down at half travel, up below the sound threshold.
const TRIGGER_DOWN: f64 = 0.5;
const TRIGGER_UP: f64 = 0.3;
/// How much the 慢速档 keeps of the walking speed while held.
pub const SLOW_FACTOR: f64 = 0.5;

pub type Key = usize;

pub fn key_index(name: &str) -> Option<Key> {
    KEYS.iter().position(|k| *k == name)
}

#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub enum Function {
    /// `robot.do` — an action (built-in, imported or a replica motion), or sit ↔ stand.
    Do(String),
    Toggle(String),
    HeadMode,
    BodyMode,
    Reboot,
    RollerStand,
    WalkRoller,
    RollerAction,
    Slow,
    MouthChirp,
    MouthWheee,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// Fires once on the press (on the release for a modifier in use).
    Press,
    /// Fires once after being held long enough.
    Hold,
    /// Acts for as long as the key is down (or as far as a trigger is pulled).
    Level,
}

impl Function {
    pub fn parse(text: &str) -> Result<Self, String> {
        if let Some(skill) = text.strip_prefix("do:") {
            if skill.is_empty()
                || skill.len() > 32
                || !skill
                    .bytes()
                    .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_')
            {
                return Err(format!("动作名不对：{text}"));
            }
            return Ok(Self::Do(skill.to_owned()));
        }
        if let Some(name) = text.strip_prefix("toggle:") {
            if TOGGLES.contains(&name) {
                return Ok(Self::Toggle(name.to_owned()));
            }
            return Err(format!("不认识的开关：{text}"));
        }
        Ok(match text {
            "sys:head_mode" => Self::HeadMode,
            "sys:body_mode" => Self::BodyMode,
            "sys:reboot" => Self::Reboot,
            "sys:roller_stand" => Self::RollerStand,
            "sys:walk_roller" => Self::WalkRoller,
            "sys:roller_action" => Self::RollerAction,
            "sys:slow" => Self::Slow,
            "sys:mouth_chirp" => Self::MouthChirp,
            "sys:mouth_wheee" => Self::MouthWheee,
            _ => return Err(format!("不认识的功能：{text}")),
        })
    }

    pub fn text(&self) -> String {
        match self {
            Self::Do(skill) => format!("do:{skill}"),
            Self::Toggle(name) => format!("toggle:{name}"),
            Self::HeadMode => "sys:head_mode".into(),
            Self::BodyMode => "sys:body_mode".into(),
            Self::Reboot => "sys:reboot".into(),
            Self::RollerStand => "sys:roller_stand".into(),
            Self::WalkRoller => "sys:walk_roller".into(),
            Self::RollerAction => "sys:roller_action".into(),
            Self::Slow => "sys:slow".into(),
            Self::MouthChirp => "sys:mouth_chirp".into(),
            Self::MouthWheee => "sys:mouth_wheee".into(),
        }
    }

    pub fn kind(&self) -> Kind {
        match self {
            Self::WalkRoller | Self::RollerAction => Kind::Hold,
            Self::Slow | Self::MouthChirp | Self::MouthWheee => Kind::Level,
            _ => Kind::Press,
        }
    }
}

/// Where a function sits: a single key, or a modifier held + a key.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct Spec {
    pub modifier: Option<Key>,
    pub key: Key,
}

impl Spec {
    pub fn text(&self) -> String {
        match self.modifier {
            Some(m) => format!("{}+{}", KEYS[m], KEYS[self.key]),
            None => KEYS[self.key].to_owned(),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Stick {
    #[serde(rename = "use")]
    pub use_: String,
    pub invert: bool,
    pub scale: f64,
    pub deadzone: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Config {
    pub modifiers: Vec<Key>,
    pub keys: BTreeMap<Spec, Function>,
    /// lx, ly, rx, ry.
    pub sticks: [Stick; 4],
}

fn stick(use_: &str) -> Stick {
    Stick {
        use_: use_.into(),
        invert: false,
        scale: 1.0,
        deadzone: DEFAULT_DEADZONE,
    }
}

fn single(name: &str) -> Spec {
    Spec {
        modifier: None,
        key: key_index(name).expect("a key name"),
    }
}

impl Config {
    /// The factory settings: today's mapping with the five skill keys at their Feetech defaults,
    /// plus the two replica motions on D-pad left (handstand) and L3 (hop_stable); R3 is free.
    pub fn factory() -> Self {
        Self::with_skills(&[
            ("south", "ground_pick"),
            ("west", "roulade"),
            ("lb", "kick_left"),
            ("rb", "kick_right"),
            ("dd", "sit_toggle"),
        ])
    }

    /// What a card with no key settings file runs: the factory settings, except that the five
    /// `[pad]` skill keys come from `robotd.toml` as they always did (an empty one is off).
    pub fn legacy(bindings: &robotd_params::PadBindings) -> Self {
        let pick = |button: &str, fallback: &'static str| -> String {
            bindings.skill(button).unwrap_or(fallback).to_owned()
        };
        let skills = [
            ("south", pick("a", "ground_pick")),
            ("west", pick("x", "roulade")),
            ("lb", pick("lb", "kick_left")),
            ("rb", pick("rb", "kick_right")),
            ("dd", pick("dpad_down", "sit_toggle")),
        ];
        let refs: Vec<(&str, &str)> = skills.iter().map(|(k, s)| (*k, s.as_str())).collect();
        Self::with_skills(&refs)
    }

    fn with_skills(skills: &[(&str, &str)]) -> Self {
        let mut keys = BTreeMap::new();
        for (key, skill) in skills {
            // An empty skill is a key switched off on purpose; a name that is not a skill name
            // cannot have been sent anyway and is left off rather than guessed at.
            if let Ok(function) = Function::parse(&format!("do:{skill}")) {
                keys.insert(single(key), function);
            }
        }
        for (key, function) in [
            ("north", Function::HeadMode),
            ("east", Function::BodyMode),
            ("du", Function::WalkRoller),
            ("dr", Function::Reboot),
            ("rt", Function::MouthChirp),
            ("lt", Function::MouthWheee),
            ("dl", Function::Do("handstand".into())),
            ("l3", Function::Do("hop_stable".into())),
        ] {
            keys.insert(single(key), function);
        }
        Self {
            modifiers: Vec::new(),
            keys,
            sticks: [
                stick("walk_y"),
                stick("walk_x"),
                stick("walk_yaw"),
                stick("none"),
            ],
        }
    }

    pub fn to_json(&self) -> Value {
        let keys: Map<String, Value> = self
            .keys
            .iter()
            .map(|(spec, f)| (spec.text(), Value::String(f.text())))
            .collect();
        let sticks: Map<String, Value> = AXES
            .iter()
            .zip(self.sticks.iter())
            .map(|(axis, s)| ((*axis).to_owned(), serde_json::to_value(s).unwrap()))
            .collect();
        json!({
            "schema": SCHEMA,
            "modifiers": self.modifiers.iter().map(|m| KEYS[*m]).collect::<Vec<_>>(),
            "keys": keys,
            "sticks": sticks,
        })
    }

    /// Parse and validate a whole file. Everything is checked; the first problem is the answer.
    pub fn from_json(text: &str) -> Result<Self, String> {
        let value: Value =
            serde_json::from_str(text).map_err(|e| format!("不是合法的 JSON：{e}"))?;
        let Value::Object(top) = value else {
            return Err("最外层要是一个对象".into());
        };
        for name in top.keys() {
            if !["schema", "modifiers", "keys", "sticks"].contains(&name.as_str()) {
                return Err(format!("不认识的项：{name}"));
            }
        }
        if top.get("schema").and_then(Value::as_str) != Some(SCHEMA) {
            return Err(format!("schema 要是 {SCHEMA}"));
        }
        let mut modifiers = Vec::new();
        match top.get("modifiers") {
            None => {}
            Some(Value::Array(rows)) => {
                for row in rows {
                    let name = row.as_str().ok_or("修饰键要写键名")?;
                    if LOCKED_KEYS.contains(&name) {
                        return Err(format!("{name} 锁定了，不能当修饰键"));
                    }
                    if !MODIFIER_KEYS.contains(&name) {
                        return Err(format!("只有 LB / RB / LT / RT 能当修饰键：{name}"));
                    }
                    let key = key_index(name).unwrap();
                    if modifiers.contains(&key) {
                        return Err(format!("修饰键重复：{name}"));
                    }
                    modifiers.push(key);
                }
            }
            Some(_) => return Err("modifiers 要是一个列表".into()),
        }
        let Some(Value::Object(entries)) = top.get("keys") else {
            return Err("keys 要是一个对象".into());
        };
        if entries.len() > MAX_ENTRIES {
            return Err("按键设置太多".into());
        }
        let mut keys = BTreeMap::new();
        for (spec_text, function) in entries {
            let spec = parse_spec(spec_text, &modifiers)?;
            let function = Function::parse(function.as_str().ok_or("功能要写成文字")?)?;
            keys.insert(spec, function);
        }
        let Some(Value::Object(rows)) = top.get("sticks") else {
            return Err("sticks 要是一个对象".into());
        };
        if rows.len() != 4 || AXES.iter().any(|a| !rows.contains_key(*a)) {
            return Err("sticks 要正好写 lx / ly / rx / ry 四个轴".into());
        }
        let mut sticks = Vec::new();
        for axis in AXES {
            let Value::Object(row) = &rows[axis] else {
                return Err(format!("{axis} 要是一个对象"));
            };
            for name in row.keys() {
                if !["use", "invert", "scale", "deadzone"].contains(&name.as_str()) {
                    return Err(format!("{axis} 里不认识的项：{name}"));
                }
            }
            let use_ = row.get("use").and_then(Value::as_str).unwrap_or("");
            if !STICK_USES.contains(&use_) {
                return Err(format!("{axis} 的用途不对：{use_}"));
            }
            let invert = row
                .get("invert")
                .and_then(Value::as_bool)
                .ok_or(format!("{axis} 的 invert 要是 true / false"))?;
            let scale = row
                .get("scale")
                .and_then(Value::as_f64)
                .ok_or(format!("{axis} 的 scale 要是数"))?;
            let deadzone = row
                .get("deadzone")
                .and_then(Value::as_f64)
                .ok_or(format!("{axis} 的 deadzone 要是数"))?;
            sticks.push(Stick {
                use_: use_.into(),
                invert,
                scale,
                deadzone,
            });
        }
        let config = Self {
            modifiers,
            keys,
            sticks: sticks.try_into().unwrap(),
        };
        config.validate()?;
        Ok(config)
    }

    /// The rules the page also checks. Called on every file; the factory and legacy settings pass
    /// by construction. One function on several keys is allowed (control.69; control.68 refused
    /// the whole file for it).
    pub fn validate(&self) -> Result<(), String> {
        for (spec, function) in &self.keys {
            if spec.modifier.is_some() && function.kind() != Kind::Press {
                return Err(format!(
                    "组合键 {} 只能放按一下就做的功能（{} 要按住）",
                    spec.text(),
                    function.text()
                ));
            }
        }
        for m in self.modifiers_in_use() {
            if let Some(function) = self.single(m)
                && function.kind() != Kind::Press
            {
                return Err(format!(
                    "{} 当了修饰键，它自己的功能就只能是按一下就做的（{} 要按住）",
                    KEYS[m],
                    function.text()
                ));
            }
        }
        let mut uses = BTreeSet::new();
        for (axis, s) in AXES.iter().zip(self.sticks.iter()) {
            if !STICK_USES.contains(&s.use_.as_str()) {
                return Err(format!("{axis} 的用途不对"));
            }
            if s.use_ != "none" && !uses.insert(s.use_.clone()) {
                return Err(format!("两个摇杆轴都管「{}」", s.use_));
            }
            if !s.scale.is_finite() || !(0.1..=1.0).contains(&s.scale) {
                return Err(format!("{axis} 的最大速度要在 0.1–1.0 之间"));
            }
            if !s.deadzone.is_finite() || !(0.0..=0.5).contains(&s.deadzone) {
                return Err(format!("{axis} 的死区要在 0–0.5 之间"));
            }
        }
        if !uses.contains("walk_x") {
            return Err("至少要有一个摇杆轴管「走路前后」".into());
        }
        Ok(())
    }

    pub fn single(&self, key: Key) -> Option<&Function> {
        self.keys.get(&Spec {
            modifier: None,
            key,
        })
    }

    pub fn combo(&self, modifier: Key, key: Key) -> Option<&Function> {
        self.keys.get(&Spec {
            modifier: Some(modifier),
            key,
        })
    }

    /// Modifiers at least one combo uses: only these change how their own key fires.
    pub fn modifiers_in_use(&self) -> Vec<Key> {
        self.modifiers
            .iter()
            .copied()
            .filter(|m| self.keys.keys().any(|s| s.modifier == Some(*m)))
            .collect()
    }

    /// Every single key `function` is on (control.69: one function may be on several).
    fn keys_of(&self, function: &Function) -> Vec<Key> {
        self.keys
            .iter()
            .filter(|(s, f)| s.modifier.is_none() && *f == function)
            .map(|(s, _)| s.key)
            .collect()
    }
}

fn parse_spec(text: &str, modifiers: &[Key]) -> Result<Spec, String> {
    let parts: Vec<&str> = text.split('+').collect();
    for part in &parts {
        if LOCKED_KEYS.contains(part) {
            return Err(format!(
                "{part} 是锁定的键（Start 进出模型接管、Select 卸力 / 关机），不能设置"
            ));
        }
    }
    match parts.as_slice() {
        [key] => Ok(Spec {
            modifier: None,
            key: key_index(key).ok_or(format!("不认识的键：{key}"))?,
        }),
        [m, key] => {
            let m = key_index(m).ok_or(format!("不认识的键：{m}"))?;
            let key = key_index(key).ok_or(format!("不认识的键：{key}"))?;
            if !modifiers.contains(&m) {
                return Err(format!("{text}：{} 没有设成修饰键", KEYS[m]));
            }
            if m == key {
                return Err(format!("{text}：修饰键不能和自己组合"));
            }
            Ok(Spec {
                modifier: Some(m),
                key,
            })
        }
        _ => Err(format!("组合键只能是「修饰键+键」：{text}")),
    }
}

/// Where the effective settings came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Source {
    /// The file, as written.
    File,
    /// No file: the factory settings with `robotd.toml`'s `[pad]` skills.
    Legacy,
    /// A file that would not load: the same as no file, and `error` says why.
    Fallback,
}

/// Read the key settings file: `(settings, source, error)`. Never fails — see [`Source`].
pub fn load(
    path: &std::path::Path,
    bindings: &robotd_params::PadBindings,
) -> (Config, Source, Option<String>) {
    let text = match std::fs::metadata(path) {
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
            return (Config::legacy(bindings), Source::Legacy, None);
        }
        Err(e) => Err(format!("读不了：{e}")),
        Ok(m) if m.len() > MAX_FILE => Err("文件太大".to_owned()),
        Ok(_) => std::fs::read_to_string(path).map_err(|e| format!("读不了：{e}")),
    };
    match text.and_then(|t| Config::from_json(&t)) {
        Ok(config) => (config, Source::File, None),
        Err(error) => (Config::legacy(bindings), Source::Fallback, Some(error)),
    }
}

/// One fired function, and the key (or combo) that fired it, for the log.
#[derive(Debug, Clone, PartialEq)]
pub struct Fired {
    pub function: Function,
    pub spec: Spec,
}

#[derive(Debug, Default, Clone, PartialEq)]
pub struct Out {
    pub fired: Vec<Fired>,
    /// How far each mouth function is pulled, 0..1.
    pub chirp: f64,
    pub wheee: f64,
    pub slow: bool,
    /// A held key whose `robot.do` should be resent this tick (X's hold-to-chain).
    pub chain: Option<String>,
}

pub struct Tick<'a> {
    pub now: Instant,
    /// Digital key edges this tick, in order (already passed the release gate); true = pressed.
    pub edges: &'a [(Key, bool)],
    /// Digital keys down now (gate applied). The trigger slots are ignored: see `lt` / `rt`.
    pub held: [bool; 14],
    pub lt: f64,
    pub rt: f64,
    /// Holds may complete (a UDP pad read from a backlog is not trusted).
    pub trusted: bool,
    /// The roller A-action hold may run (roller mode, a real pad).
    pub roller_action_ok: bool,
}

/// The key engine: modifier holds, trigger keys, hold timers. One per pad session.
#[derive(Debug, Default)]
pub struct Engine {
    /// A modifier in use is down; `true` once a combo fired during this hold.
    modifiers_down: BTreeMap<Key, bool>,
    /// The two triggers as keys (lt, rt): down, and "waiting for a release first".
    trigger_down: [bool; 2],
    trigger_blocked: [bool; 2],
    holds: BTreeMap<Key, (Option<Instant>, bool)>,
    chain: Option<Key>,
}

const LT: Key = 12;
const RT: Key = 13;

impl Engine {
    /// A new session: nothing is held, and a trigger already pulled waits for its release.
    pub fn reset(&mut self, lt: f64, rt: f64) {
        *self = Self::default();
        self.trigger_down = [lt >= TRIGGER_DOWN, rt >= TRIGGER_DOWN];
        self.trigger_blocked = self.trigger_down;
    }

    pub fn tick(&mut self, config: &Config, t: &Tick<'_>) -> Out {
        let mut out = Out::default();
        let in_use = config.modifiers_in_use();
        // Trigger keys: presses before this tick's buttons, releases after (a modifier pulled in
        // the same tick as the key it modifies is the likelier order).
        let mut trigger_edges = Vec::new();
        for (slot, (key, value)) in [(LT, t.lt), (RT, t.rt)].into_iter().enumerate() {
            let down = if self.trigger_down[slot] {
                value >= TRIGGER_UP
            } else {
                value >= TRIGGER_DOWN
            };
            if down != self.trigger_down[slot] {
                self.trigger_down[slot] = down;
                if self.trigger_blocked[slot] {
                    if !down {
                        self.trigger_blocked[slot] = false;
                    }
                } else {
                    trigger_edges.push((key, down));
                }
            }
        }
        for &(key, down) in trigger_edges.iter().filter(|(_, d)| *d) {
            self.edge(config, &in_use, key, down, &mut out);
        }
        for &(key, down) in t.edges {
            if key != LT && key != RT {
                self.edge(config, &in_use, key, down, &mut out);
            }
        }
        for &(key, down) in trigger_edges.iter().filter(|(_, d)| !*d) {
            self.edge(config, &in_use, key, down, &mut out);
        }

        let triggers = [
            self.trigger_down[0] && !self.trigger_blocked[0],
            self.trigger_down[1] && !self.trigger_blocked[1],
        ];
        let level = |key: Key| -> bool {
            match key {
                LT => triggers[0],
                RT => triggers[1],
                k => t.held[k],
            }
        };
        // Mouth: a trigger is analogue (and, as always, not gated); any other key is open or shut.
        let pull = |key: Key| -> f64 {
            match key {
                LT => t.lt,
                RT => t.rt,
                k => f64::from(u8::from(t.held[k])),
            }
        };
        // On several keys, the furthest pull / any key down.
        for key in config.keys_of(&Function::MouthChirp) {
            out.chirp = out.chirp.max(pull(key));
        }
        for key in config.keys_of(&Function::MouthWheee) {
            out.wheee = out.wheee.max(pull(key));
        }
        for key in config.keys_of(&Function::Slow) {
            out.slow |= level(key);
        }
        // A hold on several keys: each key keeps its own timer (`holds` is per key).
        let hold_keys: Vec<(Function, Duration, Key)> = [
            (Function::WalkRoller, WALK_ROLLER_HOLD),
            (Function::RollerAction, ROLLER_ACTION_HOLD),
        ]
        .into_iter()
        .flat_map(|(f, threshold)| {
            config
                .keys_of(&f)
                .into_iter()
                .map(move |key| (f.clone(), threshold, key))
        })
        .collect();
        for (function, threshold, key) in hold_keys {
            let pressed = level(key) && (function != Function::RollerAction || t.roller_action_ok);
            let (since, sent) = self.holds.entry(key).or_insert((None, false));
            if pressed {
                let held = *since.get_or_insert(t.now);
                if t.trusted && t.now.duration_since(held) >= threshold && !*sent {
                    *sent = true;
                    out.fired.push(Fired {
                        function,
                        spec: Spec {
                            modifier: None,
                            key,
                        },
                    });
                }
            } else {
                *since = None;
                *sent = false;
            }
        }
        if let Some(key) = self.chain {
            let fired_now = out.fired.iter().any(|f| f.spec.key == key);
            let down = level(key);
            match config.single(key) {
                Some(Function::Do(skill)) if down && t.trusted && !fired_now => {
                    out.chain = Some(skill.clone())
                }
                _ if !down => self.chain = None,
                _ => {}
            }
        }
        out
    }

    fn edge(&mut self, config: &Config, in_use: &[Key], key: Key, down: bool, out: &mut Out) {
        if down {
            let is_modifier = in_use.contains(&key);
            for m in in_use {
                if *m != key
                    && self.modifiers_down.contains_key(m)
                    && let Some(function) = config.combo(*m, key)
                {
                    out.fired.push(Fired {
                        function: function.clone(),
                        spec: Spec {
                            modifier: Some(*m),
                            key,
                        },
                    });
                    self.modifiers_down.insert(*m, true);
                    if is_modifier {
                        self.modifiers_down.insert(key, true);
                    }
                    return;
                }
            }
            if is_modifier {
                self.modifiers_down.insert(key, false);
                return;
            }
            self.fire_single(config, key, out);
        } else {
            if let Some(combo_happened) = self.modifiers_down.remove(&key)
                && !combo_happened
            {
                self.fire_single(config, key, out);
            }
            if self.chain == Some(key) {
                self.chain = None;
            }
        }
    }

    fn fire_single(&mut self, config: &Config, key: Key, out: &mut Out) {
        let Some(function) = config.single(key) else {
            return;
        };
        if function.kind() != Kind::Press {
            return;
        }
        // X held keeps a chaining skill going, as before; and the roulade does wherever it is.
        if let Function::Do(skill) = function
            && (KEYS[key] == "west" || skill == "roulade")
        {
            self.chain = Some(key);
        }
        out.fired.push(Fired {
            function: function.clone(),
            spec: Spec {
                modifier: None,
                key,
            },
        });
    }
}

/// A stick axis after its deadzone. `calibrated`: a custom controller mapping already applied
/// one, so only a deadzone the user raised above the default is applied again.
pub fn deadzoned(value: f64, deadzone: f64, calibrated: bool) -> f64 {
    let dz = if calibrated {
        if deadzone > DEFAULT_DEADZONE {
            deadzone
        } else {
            0.0
        }
    } else {
        deadzone
    };
    if value.abs() < dz { 0.0 } else { value }
}

/// What the four drive-mode stick assignments ask for, each already inverted and scaled: forward,
/// left-right, turn, head pitch, head yaw (in stick units, -1..1 times the scale).
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct Drive {
    pub walk_x: f64,
    pub walk_y: f64,
    pub walk_yaw: f64,
    pub head_pitch: Option<f64>,
    pub head_yaw: Option<f64>,
}

pub fn drive(config: &Config, axes: [f64; 4]) -> Drive {
    let mut d = Drive::default();
    for (s, value) in config.sticks.iter().zip(axes) {
        let v = if s.invert { -value } else { value } * s.scale;
        match s.use_.as_str() {
            "walk_x" => d.walk_x = v,
            "walk_y" => d.walk_y = v,
            "walk_yaw" => d.walk_yaw = v,
            "head_pitch" => d.head_pitch = Some(v),
            "head_yaw" => d.head_yaw = Some(v),
            _ => {}
        }
    }
    d
}

/// The read-back beside the tap socket (`/run/padd/pad-keys.json`), for Studio's page.
pub fn state_json(
    path: &std::path::Path,
    config: &Config,
    source: Source,
    error: Option<&str>,
    key_test: bool,
) -> Value {
    json!({
        "schema": "microduck-pad-keys-state/1",
        "pid": std::process::id(),
        "path": path,
        "source": source,
        "error": error,
        "key_test": key_test,
        "config": config.to_json(),
        "features": ["keys", "combos", "toggles", "sticks", "key_test", "slow", "multi_key"],
    })
}

/// Write `value` to `path` whole (temp file + rename), world-readable: Studio reads it.
pub fn write_atomic(path: &std::path::Path, value: &Value) -> std::io::Result<()> {
    let temp = path.with_extension("json.tmp");
    std::fs::write(&temp, value.to_string())?;
    std::fs::rename(&temp, path)
}

/// The toggles that need root go to Studio as numbered requests (`/run/padd/pad-requests.json`);
/// Studio switches them through its helper and beeps. The last few are kept so a request is not
/// lost if two land between two of Studio's looks.
#[derive(Debug, Default)]
pub struct Requests {
    seq: u64,
    rows: Vec<Value>,
}

impl Requests {
    pub fn push(&mut self, path: &std::path::Path, toggle: &str) -> std::io::Result<u64> {
        self.seq += 1;
        let at_ms = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_millis() as u64)
            .unwrap_or(0);
        self.rows
            .push(json!({"seq": self.seq, "toggle": toggle, "at_ms": at_ms}));
        if self.rows.len() > 8 {
            self.rows.remove(0);
        }
        write_atomic(
            path,
            &json!({"schema": "microduck-pad-requests/1", "pid": std::process::id(), "requests": self.rows}),
        )?;
        Ok(self.seq)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg(text: Value) -> Result<Config, String> {
        Config::from_json(&text.to_string())
    }

    fn base() -> Value {
        Config::factory().to_json()
    }

    fn k(name: &str) -> Key {
        key_index(name).unwrap()
    }

    fn run(engine: &mut Engine, c: &Config, at: Instant, edges: &[(&str, bool)]) -> Out {
        run_with(engine, c, at, edges, 0.0, 0.0)
    }

    fn run_with(
        engine: &mut Engine,
        c: &Config,
        at: Instant,
        edges: &[(&str, bool)],
        lt: f64,
        rt: f64,
    ) -> Out {
        let edges: Vec<(Key, bool)> = edges.iter().map(|(n, d)| (k(n), *d)).collect();
        let mut held = [false; 14];
        // The level follows the last edge of each key (enough for these tests).
        for (key, down) in &edges {
            held[*key] = *down;
        }
        engine.tick(
            c,
            &Tick {
                now: at,
                edges: &edges,
                held,
                lt,
                rt,
                trusted: true,
                roller_action_ok: false,
            },
        )
    }

    fn fired(out: &Out) -> Vec<String> {
        out.fired.iter().map(|f| f.function.text()).collect()
    }

    #[test]
    fn factory_settings_are_todays_mapping_plus_the_two_replica_motions() {
        let c = Config::factory();
        assert!(c.validate().is_ok());
        let text = |n: &str| c.single(k(n)).map(Function::text);
        assert_eq!(text("south").as_deref(), Some("do:ground_pick"));
        assert_eq!(text("west").as_deref(), Some("do:roulade"));
        assert_eq!(text("lb").as_deref(), Some("do:kick_left"));
        assert_eq!(text("rb").as_deref(), Some("do:kick_right"));
        assert_eq!(text("dd").as_deref(), Some("do:sit_toggle"));
        assert_eq!(text("north").as_deref(), Some("sys:head_mode"));
        assert_eq!(text("east").as_deref(), Some("sys:body_mode"));
        assert_eq!(text("du").as_deref(), Some("sys:walk_roller"));
        assert_eq!(text("dr").as_deref(), Some("sys:reboot"));
        assert_eq!(text("rt").as_deref(), Some("sys:mouth_chirp"));
        assert_eq!(text("lt").as_deref(), Some("sys:mouth_wheee"));
        assert_eq!(text("dl").as_deref(), Some("do:handstand"));
        assert_eq!(text("l3").as_deref(), Some("do:hop_stable"));
        assert_eq!(text("r3"), None, "R3 is free by default");
        let uses: Vec<&str> = c.sticks.iter().map(|s| s.use_.as_str()).collect();
        assert_eq!(uses, ["walk_y", "walk_x", "walk_yaw", "none"]);
        // Round trip through the file format.
        assert_eq!(Config::from_json(&c.to_json().to_string()).unwrap(), c);
    }

    #[test]
    fn legacy_takes_the_five_skill_keys_from_robotd_toml() {
        let mut b = robotd_params::PadBindings::defaults(robotd_params::PadProfile::Feetech);
        b.a = "yes".into();
        b.lb = String::new();
        let c = Config::legacy(&b);
        assert_eq!(c.single(k("south")), Some(&Function::Do("yes".into())));
        assert_eq!(c.single(k("lb")), None, "an empty [pad] key is off");
        assert_eq!(c.single(k("rb")), Some(&Function::Do("kick_right".into())));
        assert_eq!(c.single(k("dl")), Some(&Function::Do("handstand".into())));
    }

    #[test]
    fn locked_keys_are_refused_anywhere_even_hand_written() {
        for bad in [
            json!({"start": "do:yes"}),
            json!({"select": "sys:reboot"}),
            json!({"home": "do:yes"}),
            json!({"lb+start": "do:yes"}),
            json!({"select+south": "do:yes"}),
        ] {
            let mut v = base();
            for (key, f) in bad.as_object().unwrap() {
                v["keys"][key] = f.clone();
            }
            v["modifiers"] = json!(["lb"]);
            let err = cfg(v).unwrap_err();
            assert!(err.contains("锁定"), "{bad}: {err}");
        }
        let mut v = base();
        v["modifiers"] = json!(["select"]);
        assert!(cfg(v).unwrap_err().contains("锁定"));
        let mut v = base();
        v["modifiers"] = json!(["south"]);
        assert!(cfg(v).is_err());
    }

    #[test]
    fn bad_files_are_refused_with_a_reason() {
        // control.69: one function on two keys is a valid file, and both keys fire it.
        let mut v = base();
        v["keys"]["south"] = json!("do:kick_left");
        let c = cfg(v).unwrap();
        let mut engine = Engine::default();
        let at = Instant::now();
        for key in ["south", "lb"] {
            let out = run(&mut engine, &c, at, &[(key, true), (key, false)]);
            assert_eq!(fired(&out), ["do:kick_left"], "{key}");
        }
        let mut v = base();
        v["keys"]["lb+south"] = json!("do:yes");
        assert!(cfg(v).unwrap_err().contains("修饰键"), "LB not a modifier");
        let mut v = base();
        v["modifiers"] = json!(["rb"]);
        v["keys"]["rb+south"] = json!("sys:slow");
        assert!(cfg(v).unwrap_err().contains("组合键"));
        // A modifier in use whose own function is held / analogue.
        let mut v = base();
        v["modifiers"] = json!(["lt"]);
        v["keys"]["lt+south"] = json!("do:yes");
        assert!(cfg(v).unwrap_err().contains("修饰键"));
        // … is fine when its own function is a press, or it is listed but unused.
        let mut v = base();
        v["modifiers"] = json!(["lt"]);
        assert!(cfg(v).is_ok());
        let mut v = base();
        v["keys"]["lt"] = json!("do:yes");
        v["keys"].as_object_mut().unwrap().remove("south");
        v["modifiers"] = json!(["lt"]);
        v["keys"]["lt+south"] = json!("do:ground_pick");
        assert!(cfg(v).is_ok());
        let mut v = base();
        v["keys"]["south"] = json!("do:Bad Name");
        assert!(cfg(v).is_err());
        let mut v = base();
        v["keys"]["south"] = json!("toggle:nuke");
        assert!(cfg(v).is_err());
        let mut v = base();
        v["surprise"] = json!(1);
        assert!(cfg(v).is_err());
        let mut v = base();
        v["schema"] = json!("microduck-pad-keys/2");
        assert!(cfg(v).is_err());
        assert!(Config::from_json("{not json").is_err());
    }

    #[test]
    fn sticks_must_drive_walking_and_stay_in_range() {
        let mut v = base();
        v["sticks"]["ly"]["use"] = json!("head_pitch");
        assert!(cfg(v).unwrap_err().contains("走路前后"));
        let mut v = base();
        v["sticks"]["ry"]["use"] = json!("walk_x");
        assert!(cfg(v).unwrap_err().contains("两个摇杆轴"));
        for (field, value) in [
            ("scale", json!(0.0)),
            ("scale", json!(1.5)),
            ("deadzone", json!(0.6)),
            ("deadzone", json!(-0.1)),
            ("invert", json!("yes")),
            ("use", json!("fly")),
        ] {
            let mut v = base();
            v["sticks"]["lx"][field] = value.clone();
            assert!(cfg(v).is_err(), "{field}={value}");
        }
        let mut v = base();
        v["sticks"].as_object_mut().unwrap().remove("ry");
        assert!(cfg(v).is_err());
        // Swapped sticks: right stick drives, left stick turns.
        let mut v = base();
        v["sticks"]["ly"]["use"] = json!("none");
        v["sticks"]["ry"]["use"] = json!("walk_x");
        v["sticks"]["ry"]["invert"] = json!(true);
        v["sticks"]["ry"]["scale"] = json!(0.5);
        let c = cfg(v).unwrap();
        let d = drive(&c, [0.0, 1.0, 0.0, 0.8]);
        assert_eq!(d.walk_x, -0.4);
    }

    #[test]
    fn a_missing_or_bad_file_falls_back_and_says_why() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join(FILE_NAME);
        let b = robotd_params::PadBindings::defaults(robotd_params::PadProfile::Feetech);
        let (c, source, error) = load(&path, &b);
        assert_eq!((source, error), (Source::Legacy, None));
        assert_eq!(c, Config::legacy(&b));
        std::fs::write(
            &path,
            r#"{"schema":"microduck-pad-keys/1","keys":{"start":"do:yes"},"sticks":{}}"#,
        )
        .unwrap();
        let (c, source, error) = load(&path, &b);
        assert_eq!(source, Source::Fallback);
        assert!(error.unwrap().contains("锁定"));
        assert_eq!(c, Config::legacy(&b));
        let mut good = Config::factory();
        good.keys
            .insert(single("north"), Function::Toggle("laser_track".into()));
        good.keys.remove(&single("east"));
        std::fs::write(&path, good.to_json().to_string()).unwrap();
        assert_eq!(load(&path, &b), (good.clone(), Source::File, None));
        std::fs::write(&path, vec![b' '; 70 * 1024]).unwrap();
        assert_eq!(load(&path, &b).1, Source::Fallback);
    }

    #[test]
    fn single_keys_fire_on_press_like_before() {
        let c = Config::factory();
        let mut e = Engine::default();
        let t = Instant::now();
        let out = run(&mut e, &c, t, &[("south", true)]);
        assert_eq!(fired(&out), ["do:ground_pick"]);
        assert_eq!(
            fired(&run(&mut e, &c, t, &[("south", false)])),
            Vec::<String>::new()
        );
        // LB with no combo anywhere is still a press, even when listed as a modifier.
        let mut listed = Config::factory();
        listed.modifiers = vec![k("lb")];
        let mut e = Engine::default();
        assert_eq!(
            fired(&run(&mut e, &listed, t, &[("lb", true)])),
            ["do:kick_left"]
        );
        assert!(run(&mut e, &listed, t, &[("lb", false)]).fired.is_empty());
    }

    fn with_combo() -> Config {
        let mut v = base();
        v["modifiers"] = json!(["lb", "rb"]);
        v["keys"]["lb+south"] = json!("do:yes");
        v["keys"]["lb+rb"] = json!("toggle:laser_track");
        cfg(v).unwrap()
    }

    #[test]
    fn a_combo_fires_and_swallows_the_modifiers_own_action() {
        let c = with_combo();
        let mut e = Engine::default();
        let t = Instant::now();
        assert!(run(&mut e, &c, t, &[("lb", true)]).fired.is_empty());
        let out = run(&mut e, &c, t, &[("south", true)]);
        assert_eq!(fired(&out), ["do:yes"]);
        assert_eq!(out.fired[0].spec.text(), "lb+south");
        assert!(run(&mut e, &c, t, &[("south", false)]).fired.is_empty());
        assert!(
            run(&mut e, &c, t, &[("lb", false)]).fired.is_empty(),
            "combo happened"
        );
        // A plain tap of the modifier fires its own action on the release.
        assert!(run(&mut e, &c, t, &[("lb", true)]).fired.is_empty());
        assert_eq!(
            fired(&run(&mut e, &c, t, &[("lb", false)])),
            ["do:kick_left"]
        );
        // Press and release inside one tick: the same, at once.
        assert_eq!(
            fired(&run(&mut e, &c, t, &[("lb", true), ("lb", false)])),
            ["do:kick_left"]
        );
        // A key with no combo pressed during the hold fires its own; LB still fires on release.
        assert!(run(&mut e, &c, t, &[("lb", true)]).fired.is_empty());
        assert_eq!(
            fired(&run(&mut e, &c, t, &[("west", true)])),
            ["do:roulade"]
        );
        assert_eq!(
            fired(&run(&mut e, &c, t, &[("lb", false)])),
            ["do:kick_left"]
        );
    }

    #[test]
    fn two_modifiers_combine_without_firing_either_on_release() {
        let c = with_combo();
        let mut e = Engine::default();
        let t = Instant::now();
        assert!(run(&mut e, &c, t, &[("lb", true)]).fired.is_empty());
        assert_eq!(
            fired(&run(&mut e, &c, t, &[("rb", true)])),
            ["toggle:laser_track"]
        );
        assert!(run(&mut e, &c, t, &[("rb", false)]).fired.is_empty());
        assert!(run(&mut e, &c, t, &[("lb", false)]).fired.is_empty());
        // RB alone (it is a modifier in use too: nothing uses it as a prefix … but lb+rb names
        // rb as the second key only, so RB is not in use as a modifier and fires on press).
        assert_eq!(
            fired(&run(&mut e, &c, t, &[("rb", true)])),
            ["do:kick_right"]
        );
    }

    #[test]
    fn a_trigger_can_be_a_modifier_and_waits_for_release_after_a_reset() {
        let mut v = base();
        v["keys"]["lt"] = json!("do:excited");
        v["keys"].as_object_mut().unwrap().remove("rt");
        v["modifiers"] = json!(["lt"]);
        v["keys"]["lt+south"] = json!("do:yes");
        let c = cfg(v).unwrap();
        let mut e = Engine::default();
        let t = Instant::now();
        assert!(run_with(&mut e, &c, t, &[], 0.9, 0.0).fired.is_empty());
        assert_eq!(
            fired(&run_with(&mut e, &c, t, &[("south", true)], 0.9, 0.0)),
            ["do:yes"]
        );
        assert!(
            run_with(&mut e, &c, t, &[("south", false)], 0.0, 0.0)
                .fired
                .is_empty()
        );
        assert!(run_with(&mut e, &c, t, &[], 0.9, 0.0).fired.is_empty());
        assert_eq!(
            fired(&run_with(&mut e, &c, t, &[], 0.1, 0.0)),
            ["do:excited"]
        );
        // Between thresholds nothing changes (hysteresis).
        assert!(run_with(&mut e, &c, t, &[], 0.4, 0.0).fired.is_empty());
        // Pulled at the start of a session: no press until it was let go.
        e.reset(0.9, 0.0);
        assert!(run_with(&mut e, &c, t, &[], 0.9, 0.0).fired.is_empty());
        assert!(run_with(&mut e, &c, t, &[], 0.0, 0.0).fired.is_empty());
        assert!(run_with(&mut e, &c, t, &[], 0.9, 0.0).fired.is_empty());
        assert_eq!(
            fired(&run_with(&mut e, &c, t, &[], 0.0, 0.0)),
            ["do:excited"]
        );
    }

    #[test]
    fn mouths_follow_their_keys_and_triggers_stay_analogue() {
        let c = Config::factory();
        let mut e = Engine::default();
        let out = run_with(&mut e, &c, Instant::now(), &[], 0.4, 0.7);
        assert_eq!((out.chirp, out.wheee), (0.7, 0.4));
        let mut moved = Config::factory();
        moved.keys.remove(&single("rt"));
        moved.keys.insert(single("rt"), Function::Do("yes".into()));
        moved.keys.remove(&single("east"));
        moved.keys.insert(single("east"), Function::MouthChirp);
        let mut e = Engine::default();
        let out = run_with(&mut e, &moved, Instant::now(), &[("east", true)], 0.0, 0.9);
        assert_eq!(out.chirp, 1.0);
        assert_eq!(fired(&out), ["do:yes"]);
    }

    #[test]
    fn holds_wait_and_fire_once_and_slow_is_a_level() {
        let mut c = Config::factory();
        c.keys.insert(single("r3"), Function::Slow);
        let mut e = Engine::default();
        let t = Instant::now();
        let mut held = [false; 14];
        held[k("du")] = true;
        held[k("r3")] = true;
        let tick = |e: &mut Engine, at: Instant| {
            e.tick(
                &c,
                &Tick {
                    now: at,
                    edges: &[],
                    held,
                    lt: 0.0,
                    rt: 0.0,
                    trusted: true,
                    roller_action_ok: false,
                },
            )
        };
        let out = tick(&mut e, t);
        assert!(out.slow);
        assert!(out.fired.is_empty());
        assert!(
            tick(&mut e, t + Duration::from_millis(2900))
                .fired
                .is_empty()
        );
        assert_eq!(
            fired(&tick(&mut e, t + Duration::from_secs(3))),
            ["sys:walk_roller"]
        );
        assert!(tick(&mut e, t + Duration::from_secs(9)).fired.is_empty());
    }

    #[test]
    fn west_held_keeps_resending_its_skill_but_not_on_the_press_tick() {
        let c = Config::factory();
        let mut e = Engine::default();
        let t = Instant::now();
        let out = run(&mut e, &c, t, &[("west", true)]);
        assert_eq!(out.chain, None);
        let mut held = [false; 14];
        held[k("west")] = true;
        let out = e.tick(
            &c,
            &Tick {
                now: t,
                edges: &[],
                held,
                lt: 0.0,
                rt: 0.0,
                trusted: true,
                roller_action_ok: false,
            },
        );
        assert_eq!(out.chain.as_deref(), Some("roulade"));
        let out = run(&mut e, &c, t, &[("west", false)]);
        assert_eq!(out.chain, None);
    }

    #[test]
    fn deadzones_apply_once() {
        assert_eq!(deadzoned(0.05, 0.1, false), 0.0);
        assert_eq!(deadzoned(0.15, 0.1, false), 0.15);
        assert_eq!(
            deadzoned(0.05, 0.1, true),
            0.05,
            "calibrated pads keep theirs"
        );
        assert_eq!(deadzoned(0.15, 0.2, true), 0.0, "unless raised");
    }

    /// control.69: a converted `[pad]` RB = hop_stable plus the factory L3 = hop_stable loads as
    /// a file, and a held or analogue function on two keys follows both.
    #[test]
    fn one_function_on_several_keys_loads_and_every_key_works() {
        let mut v = base();
        v["keys"]["rb"] = json!("do:hop_stable");
        v["keys"]["r3"] = json!("sys:slow");
        v["keys"]["dl"] = json!("sys:slow");
        v["keys"]["dd"] = json!("sys:walk_roller");
        let c = cfg(v).unwrap();
        assert_eq!(Config::from_json(&c.to_json().to_string()).unwrap(), c);
        let t = Instant::now();
        let mut e = Engine::default();
        for key in ["rb", "l3"] {
            let out = run(&mut e, &c, t, &[(key, true), (key, false)]);
            assert_eq!(fired(&out), ["do:hop_stable"], "{key}");
        }
        for key in ["r3", "dl"] {
            let mut e = Engine::default();
            assert!(run(&mut e, &c, t, &[(key, true)]).slow, "{key}");
        }
        for key in ["du", "dd"] {
            let mut e = Engine::default();
            let mut held = [false; 14];
            held[k(key)] = true;
            let mut tick = |at: Instant| {
                e.tick(
                    &c,
                    &Tick {
                        now: at,
                        edges: &[],
                        held,
                        lt: 0.0,
                        rt: 0.0,
                        trusted: true,
                        roller_action_ok: false,
                    },
                )
            };
            assert!(tick(t).fired.is_empty());
            let out = tick(t + WALK_ROLLER_HOLD);
            assert_eq!(fired(&out), ["sys:walk_roller"], "{key}");
            assert_eq!(out.fired[0].spec.key, k(key));
        }
        // The read-back tells Studio this padd takes such a file.
        let state = state_json(std::path::Path::new("x"), &c, Source::File, None, false);
        assert!(
            state["features"]
                .as_array()
                .unwrap()
                .contains(&json!("multi_key"))
        );
    }
}
