// Preserved FT source: 0791fcd44f71c705dc8bb0fbcde405593b52d19b, microduck-hd1910/firmware/padd/src/main.rs; see docs/project/feetech-pad-profile.md.
// Modified 2026-10 by fanhao375 (microduck-replica): UDP pad ([netpad]) and pad-loss sit, after Pollen Robotics microduck 0.17.1 (Apache-2.0); see IMU-MODULE.md at the repository root.
//! `padd-feetech` — the preserved Feetech gamepad intent client.
//!
//! Port provenance and future image ownership: `docs/project/feetech-pad-profile.md`.
//!
//! It has no privileged access to the robot. It reads a pad, turns sticks and buttons into
//! intents, and sends them over `robotd`'s socket like any other client.
//!
//! That is the point of it being a separate process rather than a thread inside `robotd`.
//! The intent API is the path the app, the SDK and any remote client will use, and here it
//! gets exercised every day by whoever is working on the robot — so it cannot quietly rot
//! the way an API only the phone app uses inevitably would. The cost is a socket hop: tens
//! of microseconds against a 20 ms tick.
//!
//! ## The mapping is the prototype's, and now it is config
//!
//! Muscle memory carries over from `microduck_runtime`, and the five one-shot buttons are
//! `[pad]` in `robotd.toml` — so a robot that has learned a new skill can put it on a button
//! without a release. The defaults are exactly the mapping below, so a robot with no `[pad]`
//! section behaves as it always has.
//!
//! Only those five. `Start`, the two mode toggles, held `Select` and held `D-pad up` are not
//! `robot.do` calls, and the button that powers a robot off is the one binding worth not being
//! able to lose to a config edit.
//!
//! **Replica (control.68):** every key but Start and Select is now the user's
//! `pad-keys.json` (Studio's 「按键设置」), with combos and stick assignments — `src/keymap.rs`. With
//! no such file the mapping is the one above, `[pad]` included, plus the two replica motions on
//! D-pad left (handstand) and L3 (hop_stable); R3 is free. Start and Select stay hard-wired here
//! whatever the file says.
//!
//! This daemon still knows nothing about what a skill *is*. It reads which button went down,
//! looks up the name beside it, and sends that name; `robotd` decides whether the robot has such
//! a thing and answers with the list it does have when it does not.
//!
//! ```text
//! Start        toggle the policy
//! Y (North)    head mode — sticks pose the head
//! B (East)     body-pose mode — sticks lean and crouch the standing robot
//! A (South)    ground pick
//! LB / RB      left / right kick
//! DPad-Down    sit ↔ stand
//! RT / LT      mouth (either trigger; the max wins) · RT quacks · LT rides the wheee
//! Select       torque off, on release — the emergency stop
//! Select, 2 s  sit down, torque off, then power off — the release does nothing more
//! ```
//!
//! Head and body-pose mode both zero the velocity while active, as the prototype does — a
//! robot that keeps walking because you started posing its head is a bad surprise.
//!
//! Smoothing lives in `robotd` (`[control] cmd_alpha` / `head_alpha`), not here: this
//! process sends raw targets, so every client gets the same feel.
//!
//! ## Roller mode
//!
//! At startup this asks `robot.mode`. On a roller robot the stick mapping becomes the
//! prototype's roller preset — asymmetric forward/brake (0.6 / 0.5), no strafe, ±0.3 rad/s
//! heading — and A triggers the crouch that lives in the ground-pick slot. The other
//! skills ride along on wheels, as the rebased roller line has them.
//!
//! ## On the robot, this runs itself
//!
//! `padd.service` starts at boot and stays up whether or not a pad is present, so driving takes one
//! step and it is a pairing step: `sudo robotctl pad pair`, with the pad in pairing mode. The
//! pad is bonded *and trusted*, so it reconnects by itself afterwards, and this process picks it up
//! within a tick.
//!
//! Waiting with no pad is deliberately cheap and deliberately silent — nothing is sent, and
//! `robotd`'s deadman holds the robot on its own. Inventing a zero command instead would mask a
//! disconnected pad as someone's decision to stop.
//!
//! Pairing is **not** done here: bonding a device needs root and BlueZ, and a `padd` holding
//! either would stop being the unprivileged client whose whole value is having no special
//! access. It lives in `configd`, next to wifi.
//!
//! ## It also hands out the pad's raw input
//!
//! One socket, read-only, for `pad.input` and nothing else — `src/tap.rs`, and it does not make this
//! a privileged process. It exists because `padd` is the reason a stalled radio is invisible: the
//! sticks are *polled*, so the last known value keeps being sent — at the full rate, since a stick
//! reading anything but centre is never held back — whether or not the pad is still talking, and
//! every surface downstream then shows a robot with a live driver. The event
//! stream one layer below has the evidence, so it is passed out unaltered rather than summarised.
//! `robotctl monitor` draws it; `docs/robot/pair-a-gamepad.md` says how to read it.
//!
//! ## Or a pad over UDP
//!
//! With `[netpad] enabled` the pad is read from a UDP port instead — the official `duckctl
//! udp-pad <robot IP>` (Pollen microduck 0.17) on a laptop with any pad plugged in. Same mapping,
//! same holds and gates: `src/udp.rs` turns datagrams into the edges and axes below.
//!
//! ## A pad that goes away
//!
//! A pad that was driving and stays gone a second sits the robot down (`sit_toggle`, D-pad down's
//! default) after a questioning quack, and greets the pad when it comes back — `src/loss.rs`.
//!
//! ## The duck on its own
//!
//! With `autod` running and the duck on its own switched on (`robot.mode`'s `autonomous`, asked once
//! a second), a connected pad keeps quiet until somebody touches it, and lets go
//! `[autonomous] pad_idle_s` after the last touch — official 0.23.2 `padd`'s handoff, in
//! `src/autonomy.rs`. This process names itself `padd` to `robotd`, which is how `autod` sees the pad
//! driving.
//!
//! For development against a board: `ssh -L /tmp/robotd.sock:/run/robotd.sock duck`, then
//! point `--socket` at the forwarded path. Pad on your laptop, robot on the bench, no code.
//! `systemctl stop padd` first, or two processes fight over the sticks. Run that way, `--tap-socket`
//! wants a path you can write — `/run/padd/` belongs to the unit — and on a Mac there is no tap at
//! all, since it reads evdev.

use std::io::{BufRead, BufReader, Write};
use std::os::unix::net::UnixStream;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use clap::Parser;
use duck_ipc_proto as proto;
use gilrs::{Axis, Button, Gilrs};
mod autonomy;
mod input_settings;
mod keymap;
mod loss;
mod mapping;
mod mapping_control;
mod roller_test;
mod udp;

use autonomy::{Engage, Takeover};
use loss::{PadLoss, PadLossAction};
use udp::PadEdge;

#[cfg(test)]
mod roller_click_tests {
    use super::*;
    #[test]
    fn inherited_l3_waits_for_release_before_a_new_test_press() {
        let mut gate = ReleaseGate::baseline(|button| button == Button::LeftThumb);
        assert!(!gate.allows(Button::LeftThumb));
        assert!(!gate.release(Button::LeftThumb));
        assert!(gate.allows(Button::LeftThumb));
    }
}

#[cfg(target_os = "linux")]
#[path = "../tap.rs"]
mod tap;

/// The raw tap, on a platform with no evdev to read.
///
/// A `padd` on a Mac still drives a pad — that is the bench setup in the crate docs above, and it
/// would be a poor trade to lose it over a debug facility. It serves no tap, and `robotctl monitor`
/// finds no socket and says so, which is the truth rather than an empty stream.
#[cfg(not(target_os = "linux"))]
mod tap {
    pub struct Tap;

    impl Tap {
        pub fn serve(_socket: &std::path::Path) -> std::io::Result<Self> {
            Err(std::io::Error::other(
                "the raw pad tap reads evdev, which only Linux has",
            ))
        }

        pub fn watch(&self, _pad: &gilrs::Gamepad<'_>) {}

        pub fn idle(&self) {}

        pub fn imu_control(&self, _on: bool) {}

        pub fn has_imu(&self) -> bool {
            false
        }

        pub fn attitude(&self) -> Option<[f32; 4]> {
            None
        }
    }
}

#[derive(Parser, Debug)]
#[command(
    name = "padd-feetech",
    about = "Drive the Feetech profile from a gamepad",
    version
)]
struct Args {
    /// `robotd`'s socket.
    #[arg(long, default_value = "/run/robotd.sock")]
    socket: PathBuf,

    /// Where the button bindings are read from — the same file everything else is configured in.
    #[arg(long, default_value = robotd_params::DEFAULT_PATH)]
    config: PathBuf,

    /// How often to read the pad, 1–1000 Hz. Matching the control rate exactly buys nothing —
    /// the loop reads the latest value once per tick — but staying at or above it keeps the
    /// added latency under one tick.
    ///
    /// Not quite how often intents are *sent*: a frame identical to the last one and asking
    /// for no motion is held back, down to [`HEARTBEAT`]. See [`Continuous`].
    // Bounded both ways, and refused rather than clamped so the flag says what it did.
    // Zero reaches `1.0 / 0.0` and `Duration::from_secs_f64` panics on infinity. The ceiling
    // is the other half of the same line: a rate this loop cannot keep gives a period of 0 ns,
    // `checked_sub` never has anything left to sleep on, and the pad spins on robotd's socket —
    // the same busy loop `robotctl monitor` clamps for, and the range `control.hz` already
    // rejects outside.
    #[arg(long, default_value_t = 50, value_parser = clap::value_parser!(u32).range(1..=1000))]
    hz: u32,

    /// Deflection below this counts as centre. Analogue sticks rarely rest at exactly zero,
    /// and without this the robot creeps. The prototype's value.
    #[arg(long, default_value_t = 0.1)]
    deadzone: f64,

    /// Full-deflection forward/strafe speed, m/s. The prototype's alpha default.
    #[arg(long, default_value_t = 0.3)]
    max_linear: f64,

    /// Full-deflection backward speed, m/s — the prototype caps reverse separately.
    #[arg(long, default_value_t = 0.3)]
    max_linear_backward: f64,

    /// Full-deflection turn rate, rad/s.
    #[arg(long, default_value_t = 1.5)]
    max_angular: f64,

    /// Full-deflection head travel, radians. The head command feeds the policy's
    /// observation rather than a servo directly, so this is the prototype's generous 2.5 —
    /// the network itself decides how far the head actually goes.
    #[arg(long, default_value_t = 2.5)]
    max_head: f64,

    /// R17 optional persisted mouth/head limits, reloaded without restarting padd.
    #[arg(long)]
    input_settings: Option<PathBuf>,

    /// Where to serve the raw input tap: the pad's own event stream, for `robotctl monitor`.
    ///
    /// Read-only, and nothing on the driving path depends on it — if the socket cannot be created
    /// `padd` says so once and drives anyway.
    #[arg(long, default_value = proto::socket::PAD)]
    tap_socket: PathBuf,

    /// Private physical-controller mapping capability (one request/response per connection).
    #[arg(long, default_value = "/run/padd/mapping.sock")]
    mapping_socket: PathBuf,

    /// Persisted physical-controller mapping profiles.
    #[arg(long, default_value = "/var/lib/padd")]
    mapping_state_dir: PathBuf,
}

/// How long to wait between checks when there is no pad.
///
/// Longer than a control tick on purpose. This process now runs from boot on every robot, and most
/// of the time there is no pad connected at all — spinning at the control rate to discover that
/// again is a wakeup every 20 ms, forever, for nothing. Half a second is imperceptible when someone
/// switches a pad on and is not a background load.
const IDLE_POLL: Duration = Duration::from_millis(500);

/// The longest a Bluetooth/web-pad loop sleeps with no pad: the mapping socket's requests are
/// answered between ticks, and Studio's `pad_mapping.py` and the bundle's `mapping_status` wait
/// 0.8 s for a reply. The 1104 `padd` (`pause.min(100 ms)`) had exactly this bound.
const MAPPING_IDLE_POLL: Duration = Duration::from_millis(100);

/// Select held this long sits the robot down and powers it off.
const SHUTDOWN_HOLD: Duration = Duration::from_secs(2);

/// The Select button, which does one of two things depending on how long it was held — and so
/// has to wait for the release to know which.
///
/// A short press is the emergency stop: `robot.relax`, torque off, the robot drops. Held for
/// [`SHUTDOWN_HOLD`] it is the shutdown sequence instead: sit down, torque off, power off. The two
/// cannot both fire — a robot that has already gone limp cannot sit — so the stop is sent **on
/// release**, and only if the hold never reached the shutdown. The cost is that the stop lands
/// when the thumb comes off rather than when it goes down, which for a button somebody presses
/// and lets go of is the same instant.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
struct SelectButton {
    /// When the current hold began. `None` between presses.
    held_since: Option<Instant>,
    /// The shutdown was sent for this hold, so its release is not a stop.
    shutdown_sent: bool,
}

/// What Select asks for this tick.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SelectAction {
    Nothing,
    /// Held long enough: sit, torque off, power off. Once per hold.
    Shutdown,
    /// Let go before that: torque off now.
    Relax,
}

impl SelectButton {
    /// One tick: is the button down now, and did it come up since the last tick.
    ///
    /// `released` is the edge from the event queue, because a press and release inside one tick
    /// leaves `pressed` false on both sides and would otherwise be a stop nobody saw.
    fn tick(&mut self, pressed: bool, released: bool, now: Instant) -> SelectAction {
        if pressed && released {
            // Let go and pressed again since the last tick — inside 20 ms by hand, or merged from
            // a backlog after the loop was held up. The release came first: it is the stop it
            // always is, and the press after it is a new hold timed from now, not a continuation
            // of the old one (which would make two short presses a shutdown).
            let was_shutdown = self.shutdown_sent;
            self.held_since = Some(now);
            self.shutdown_sent = false;
            return if was_shutdown {
                SelectAction::Nothing
            } else {
                SelectAction::Relax
            };
        }
        if pressed {
            let since = *self.held_since.get_or_insert(now);
            if now.duration_since(since) >= SHUTDOWN_HOLD && !self.shutdown_sent {
                self.shutdown_sent = true;
                return SelectAction::Shutdown;
            }
            return SelectAction::Nothing;
        }
        let was_shutdown = self.shutdown_sent;
        self.held_since = None;
        self.shutdown_sent = false;
        if released && !was_shutdown {
            return SelectAction::Relax;
        }
        // A release after the shutdown, or a tick with nothing to say.
        SelectAction::Nothing
    }

    /// Forget a hold in flight. Called when the pad goes away: the hold's start was measured
    /// against *that* pad's button, and carrying it onto the next pad would turn a Select
    /// still held across a long dropout into a shutdown on the first tick back.
    ///
    /// `shutdown_sent` survives, because it is a fact about the robot rather than about the
    /// pad: the shutdown went out, the robot is sitting down, and the release that follows
    /// must stay silent whether or not the pad blinked in between. Clearing it here would
    /// hand that release back to the stop and drop a robot mid-sit.
    fn reset(&mut self) {
        self.held_since = None;
    }
}

/// D-pad up held this long switches drive mode, walk ⇄ roller.
///
/// Three seconds, longer than the shutdown hold, and the prototype's number. D-pad up is a
/// direction anybody might lean on for a moment while driving; the mode switch takes the robot
/// home and reloads its policies, so it has to be a hold nobody performs by accident.
/// (control.68: the holds run in `keymap` — `WALK_ROLLER_HOLD` / `ROLLER_ACTION_HOLD`, the
/// same numbers; these stay for the tests of `held_once`.)
#[cfg_attr(not(test), allow(dead_code))]
const MODE_HOLD: Duration = Duration::from_secs(3);
#[cfg_attr(not(test), allow(dead_code))]
const ROLLER_ACTION_HOLD: Duration = Duration::from_secs(2);

/// One deliberate hold, never inherited across release or a pad session reset.
#[cfg_attr(not(test), allow(dead_code))]
fn held_once(
    pressed: bool,
    trusted: bool,
    since: &mut Option<Instant>,
    sent: &mut bool,
    now: Instant,
    threshold: Duration,
) -> bool {
    if pressed {
        let held = since.get_or_insert(now);
        if trusted && now.duration_since(*held) >= threshold && !*sent {
            *sent = true;
            return true;
        }
    } else {
        *since = None;
        *sent = false;
    }
    false
}

/// Body-pose stick ranges, from the training env via the prototype: z is asymmetric
/// (little headroom up at the standing height, more crouch down), angles capped at ~15°.
const BODY_MAX_Z_UP: f64 = 0.010;
const BODY_MAX_Z_DOWN: f64 = 0.025;
const BODY_MAX_ANGLE: f64 = 0.2618;

/// The prototype's roller-mode stick shaping: push and brake are asymmetric, there is no
/// strafe, and heading is capped at 0.3 rad/s regardless of the walking limits — the
/// roller launch line's `--max-angular-vel 0.3`, unchanged across both of its eras.
const ROLLER_PUSH: f64 = 0.6;
const ROLLER_BRAKE: f64 = 0.5;
const ROLLER_YAW: f64 = 0.3;

/// What the sticks drive. Head and body-pose are modal because two sticks cannot express
/// nine degrees of freedom; the toggles are the prototype's Y and B buttons.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Mode {
    Drive,
    Head,
    BodyPose,
}

/// The bridge grabs this exact raw device and emits its mapped Xbox device. Reading the
/// grabbed node as well leaves gilrs with a connected controller that receives no input.
fn pad_priority(name: &str) -> Option<u8> {
    match name {
        "GameSir-Nova 2 Lite" => None,
        "Xbox 360 Controller (GameSir Nova 2 Lite)" => Some(2),
        "Microduck R17 Web Xbox" => Some(0),
        _ => Some(1),
    }
}

fn preferred_pad<I: Copy>(pads: impl Iterator<Item = (I, Option<u8>)>) -> Option<I> {
    let mut selected = None;
    let mut priority = None;
    for (id, rank) in pads {
        if let Some(rank) = rank
            && priority.is_none_or(|best| rank > best)
        {
            selected = Some(id);
            priority = Some(rank);
        }
    }
    selected
}

/// The key settings' name of a digital button (`keymap::KEYS` index). The triggers are read as
/// values (`keymap::Engine` turns them into keys); Start, Select and Home are never bindable.
fn key_of_button(button: Button) -> Option<keymap::Key> {
    keymap::key_index(match button {
        Button::South => "south",
        Button::East => "east",
        Button::West => "west",
        Button::North => "north",
        Button::LeftTrigger => "lb",
        Button::RightTrigger => "rb",
        Button::DPadUp => "du",
        Button::DPadDown => "dd",
        Button::DPadLeft => "dl",
        Button::DPadRight => "dr",
        Button::LeftThumb => "l3",
        Button::RightThumb => "r3",
        _ => return None,
    })
}

const KEY_BUTTONS: [Button; 12] = [
    Button::South,
    Button::East,
    Button::West,
    Button::North,
    Button::LeftTrigger,
    Button::RightTrigger,
    Button::DPadUp,
    Button::DPadDown,
    Button::DPadLeft,
    Button::DPadRight,
    Button::LeftThumb,
    Button::RightThumb,
];

#[cfg_attr(not(test), allow(dead_code))]
fn skill_button(button: Button) -> Option<&'static str> {
    match button {
        Button::South => Some("a"),
        Button::West => Some("x"),
        Button::LeftTrigger => Some("lb"),
        Button::RightTrigger => Some("rb"),
        Button::DPadDown => Some("dpad_down"),
        _ => None,
    }
}

#[cfg_attr(not(test), allow(dead_code))]
fn skill_call(bindings: &robotd_params::PadBindings, button: &str) -> Option<proto::Call> {
    let skill = bindings.skill(button)?;
    (!skill.is_empty()).then(|| {
        proto::Call::RobotDo(proto::DoParams {
            skill: skill.to_owned(),
        })
    })
}

/// How often to look for a rewritten config. See the loop.
const BINDINGS_POLL: Duration = Duration::from_secs(1);

/// Where the pad's IMU stands in relation to the head. See `[pad_imu_head_control]` in `robotd-params`.
#[derive(Debug, Clone, Copy, PartialEq)]
enum PadImuHead {
    /// Y means what it always did.
    Off,
    /// The head follows the pad's attitude relative to `reference`, the attitude at the press
    /// that started this. The sticks keep driving.
    Following { reference: [f32; 4] },
    /// The head stays where the last pose left it; nothing is sent for it. The sticks drive.
    Holding,
}

const CONTROL_BUTTONS: [Button; 14] = [
    Button::Start,
    Button::Select,
    Button::West,
    Button::DPadUp,
    Button::DPadLeft,
    Button::North,
    Button::East,
    Button::South,
    Button::LeftTrigger,
    Button::RightTrigger,
    Button::DPadDown,
    Button::DPadRight,
    Button::LeftThumb,
    Button::RightThumb,
];

fn button_mask(button: Button) -> u16 {
    match button {
        Button::Start => 1 << 0,
        Button::Select => 1 << 1,
        Button::West => 1 << 2,
        Button::DPadUp => 1 << 3,
        Button::DPadLeft => 1 << 11,
        Button::North => 1 << 4,
        Button::East => 1 << 5,
        Button::South => 1 << 6,
        Button::LeftTrigger => 1 << 7,
        Button::RightTrigger => 1 << 8,
        Button::DPadDown => 1 << 9,
        Button::DPadRight => 1 << 10,
        Button::LeftThumb => 1 << 12,
        Button::RightThumb => 1 << 13,
        _ => 0,
    }
}

#[derive(Default)]
struct ReleaseGate {
    blocked: u16,
}

impl ReleaseGate {
    fn baseline(mut held: impl FnMut(Button) -> bool) -> Self {
        let mut blocked = 0;
        for button in CONTROL_BUTTONS {
            if held(button) {
                blocked |= button_mask(button);
            }
        }
        Self { blocked }
    }

    fn allows(&self, button: Button) -> bool {
        self.blocked & button_mask(button) == 0
    }

    /// The release of a button inherited from another session only arms it; in
    /// particular it must not become Select's emergency-stop release.
    fn release(&mut self, button: Button) -> bool {
        let allowed = self.allows(button);
        self.blocked &= !button_mask(button);
        allowed
    }
}

#[cfg(target_os = "linux")]
fn button_baseline(pad: &gilrs::Gamepad<'_>) -> ReleaseGate {
    use gilrs::LinuxGamepadExt;
    // gilrs starts with an empty button cache on Linux. One kernel snapshot on
    // connection covers already-held buttons without another periodic reader.
    let snapshot = (|| -> std::io::Result<_> {
        let device = evdev::raw_stream::RawDevice::open(pad.devpath())?;
        Ok((device.get_key_state()?, device.get_abs_state()?))
    })();
    match snapshot {
        Ok((keys, axes)) => ReleaseGate::baseline(|button| {
            if pad.is_pressed(button) {
                return true;
            }
            if let Some(code) = pad.button_code(button).map(|code| code.into_u32())
                && code >> 16 == 1
            {
                return keys.contains(evdev::KeyCode((code & 0xffff) as u16));
            }
            let hat_x = axes[evdev::AbsoluteAxisCode::ABS_HAT0X.0 as usize].value;
            let hat_y = axes[evdev::AbsoluteAxisCode::ABS_HAT0Y.0 as usize].value;
            match button {
                Button::DPadUp => hat_y < 0,
                Button::DPadDown => hat_y > 0,
                Button::DPadRight => hat_x > 0,
                Button::DPadLeft => hat_x < 0,
                _ => false,
            }
        }),
        Err(error) => {
            tracing::warn!(%error, "cannot read pad button baseline; release controls once to arm them");
            ReleaseGate::baseline(|_| true)
        }
    }
}

#[cfg(not(target_os = "linux"))]
fn button_baseline(pad: &gilrs::Gamepad<'_>) -> ReleaseGate {
    ReleaseGate::baseline(|button| pad.is_pressed(button))
}

struct PadInput {
    mode: Mode,
    imu_head: PadImuHead,
    select: SelectButton,
    dpad_up_held_since: Option<Instant>,
    mode_switch_sent: bool,
    dpad_left_held_since: Option<Instant>,
    roller_action_switch_sent: bool,
    prev_rt: f64,
    prev_lt: f64,
    up: bool,
    pose_reset_pending: bool,
    buttons: ReleaseGate,
    /// The key settings' engine (modifier holds, trigger keys, hold timers) and whether it still
    /// has to take this session's trigger baseline.
    keys: keymap::Engine,
    keys_fresh: bool,
}

impl Default for PadInput {
    fn default() -> Self {
        Self {
            mode: Mode::Drive,
            imu_head: PadImuHead::Off,
            select: SelectButton::default(),
            dpad_up_held_since: None,
            mode_switch_sent: false,
            dpad_left_held_since: None,
            roller_action_switch_sent: false,
            prev_rt: 0.0,
            prev_lt: 0.0,
            up: false,
            pose_reset_pending: false,
            buttons: ReleaseGate::default(),
            keys: keymap::Engine::default(),
            keys_fresh: true,
        }
    }
}

impl PadInput {
    fn reset(&mut self) {
        // A reconnect is a new input session. Head/body modes must not silently keep
        // zeroing the sticks, and the next explicit Start must be HOME again.
        self.pose_reset_pending |= self.mode == Mode::BodyPose;
        self.mode = Mode::Drive;
        self.imu_head = PadImuHead::Off;
        self.select.reset();
        self.dpad_up_held_since = None;
        self.mode_switch_sent = false;
        self.dpad_left_held_since = None;
        self.roller_action_switch_sent = false;
        self.prev_rt = 0.0;
        self.prev_lt = 0.0;
        self.up = false;
        self.keys = keymap::Engine::default();
        self.keys_fresh = true;
    }
}

impl PadImuHead {
    /// Y was pressed with an IMU pad and the feature on. Off or holding → follow **from here**,
    /// which is what beats the gyro's yaw drift: every re-entry makes the pad's current attitude
    /// the new centre. Following → hold.
    fn on_y(self, attitude: [f32; 4]) -> Self {
        match self {
            Self::Off | Self::Holding => Self::Following {
                reference: attitude,
            },
            Self::Following { .. } => Self::Holding,
        }
    }
}

/// The head pose for a pad attitude relative to its reference.
///
/// `relative` is body → world of the pad now, in the frame of the reference — [`pad_imu::relative`].
/// Its pitch, roll and yaw become the head's, scaled by `gain` and clamped to `max_head`. The signs
/// are the ones that made the head copy the pad on the robot (2026-09-09): pad nose-up is a
/// positive `head_pitch`, pad yaw to the left a positive `head_yaw`, and the pad rolling right
/// (left side up) a negative `head_roll`. Pitch and roll came out opposite to the stick mapping's
/// guess, which is worth knowing: the sticks' signs describe "stick up looks up", not the joint
/// axes, and the pad frame is the joints'. The neck stays at zero: one pitch joint is enough to
/// follow a wrist.
fn head_from_pad(relative: [f32; 4], gain: f64, max_head: f64) -> proto::HeadParams {
    let [pitch, roll, yaw] = pad_imu::euler_deg(relative);
    let angle = |degrees: f32| (f64::from(degrees).to_radians() * gain).clamp(-max_head, max_head);
    proto::HeadParams {
        neck_pitch: 0.0,
        head_pitch: angle(pitch),
        head_yaw: angle(yaw),
        head_roll: -angle(roll),
        alpha: None,
    }
}

/// The preserved stick mapping, shared by Gilrs and UDP input and tested at the intent boundary:
/// the factory key settings' sticks, which are today's.
#[cfg_attr(not(test), allow(dead_code))]
fn stick_frame(
    frame: &mut Vec<proto::Call>,
    mode: Mode,
    roller: bool,
    args: &Args,
    limits: input_settings::Settings,
    axes: [f64; 4],
) {
    stick_frame_keys(
        frame,
        mode,
        roller,
        args,
        limits,
        axes,
        &keymap::Config::factory(),
        false,
    );
}

/// The sticks under the key settings (control.68). In drive mode each axis does what its
/// assignment says (inverted and scaled as set; the 慢速档 halves the walk); head and body-pose
/// mode keep their fixed layout on the physical axes, as before.
#[allow(clippy::too_many_arguments)]
fn stick_frame_keys(
    frame: &mut Vec<proto::Call>,
    mode: Mode,
    roller: bool,
    args: &Args,
    limits: input_settings::Settings,
    axes: [f64; 4],
    keys: &keymap::Config,
    slow: bool,
) {
    let [left_x, left_y, right_x, right_y] = axes;
    let d = keymap::drive(keys, axes);
    let walk = if slow { keymap::SLOW_FACTOR } else { 1.0 };
    frame.clear();
    match mode {
        Mode::Drive if roller => frame.push(proto::Call::RobotMove(proto::MoveParams {
            // The prototype's roller shaping: push harder than you can brake, no
            // strafe, heading capped independently of the walking limits.
            vx: d.walk_x
                * if d.walk_x >= 0.0 {
                    ROLLER_PUSH
                } else {
                    ROLLER_BRAKE
                }
                * walk,
            vy: 0.0,
            vyaw: -d.walk_yaw * ROLLER_YAW * walk,
        })),
        Mode::Drive => frame.push(proto::Call::RobotMove(proto::MoveParams {
            vx: d.walk_x
                * if d.walk_x >= 0.0 {
                    args.max_linear
                } else {
                    args.max_linear_backward
                }
                * walk,
            // `vy` is positive to the left; stick-left reads negative on every pad
            // gilrs normalises.
            vy: -d.walk_y * args.max_linear * walk,
            vyaw: -d.walk_yaw * args.max_angular * walk,
        })),
        Mode::Head => {
            // The body must not keep its last velocity while the sticks are posing the
            // head. The deadman would catch it eventually; a robot that keeps walking
            // because you started moving its head is a bad enough surprise to be
            // explicit about.
            //
            // In the same frame as the head rather than a notification of its own: the
            // two describe one instant, and sending them separately was two `write_all`
            // and two `flush` syscalls a tick to say so.
            frame.push(proto::Call::RobotMove(proto::MoveParams::default()));
            // The prototype's alpha mapping, signs included (its head_pitch/head_yaw
            // joint axes are inverted relative to stick direction — verified on
            // hardware there, kept verbatim here).
            frame.push(proto::Call::RobotHead(proto::HeadParams {
                neck_pitch: right_y * limits.head_rad,
                head_pitch: -left_y * limits.head_rad,
                head_yaw: -left_x * limits.head_rad,
                head_roll: right_x * limits.head_rad,
                alpha: None,
            }));
        }
        Mode::BodyPose => {
            frame.push(proto::Call::RobotMove(proto::MoveParams::default()));
            frame.push(proto::Call::RobotPose(proto::PoseParams {
                z: left_y
                    * if left_y >= 0.0 {
                        BODY_MAX_Z_UP
                    } else {
                        BODY_MAX_Z_DOWN
                    },
                pitch: right_y * BODY_MAX_ANGLE,
                roll: right_x * BODY_MAX_ANGLE,
                active: true,
            }));
        }
    }
    // An axis set to drive the head while walking: the head follows it, the same signs as head mode.
    if mode == Mode::Drive && (d.head_pitch.is_some() || d.head_yaw.is_some()) {
        frame.push(proto::Call::RobotHead(proto::HeadParams {
            neck_pitch: 0.0,
            head_pitch: -d.head_pitch.unwrap_or(0.0) * limits.head_rad,
            head_yaw: -d.head_yaw.unwrap_or(0.0) * limits.head_rad,
            head_roll: 0.0,
            alpha: None,
        }));
    }
}

/// Where the pad comes from: a gamepad through gilrs (Bluetooth, USB, the web pad's evdev device),
/// or datagrams on a UDP port (`[netpad] enabled`, see `src/udp.rs`). Exactly one, chosen at start.
enum Source {
    Gilrs(Gilrs),
    Udp(udp::Link),
}

/// The pad driving this tick, read the same way whichever source it came from — the mapping below
/// is written once, against this.
enum PadNow<'a> {
    Gilrs(gilrs::Gamepad<'a>),
    Mapped(gilrs::Gamepad<'a>, mapping::Mapped),
    Udp(&'a udp::receiver::Frame),
}
fn control_axis(value: f32, deadzone: f64, calibrated: bool) -> f64 {
    let value = f64::from(value);
    if !calibrated && value.abs() < deadzone {
        0.0
    } else {
        value
    }
}
#[cfg(test)]
mod mapped_control_tests {
    use super::*;
    #[test]
    fn custom_axis_calibration_is_not_dead_zoned_a_second_time() {
        assert!(control_axis(0.05, 0.1, true) > 0.0);
        assert_eq!(control_axis(0.05, 0.1, false), 0.0);
    }
}

impl PadNow<'_> {
    fn name(&self) -> String {
        match self {
            Self::Gilrs(pad) | Self::Mapped(pad, _) => pad.name().to_owned(),
            Self::Udp(frame) => frame.name(),
        }
    }

    fn is_pressed(&self, button: Button) -> bool {
        match self {
            Self::Gilrs(pad) => pad.is_pressed(button),
            Self::Mapped(_, mapped) => mapped.is_pressed(button),
            Self::Udp(frame) => frame.is_pressed(button),
        }
    }

    fn value(&self, axis: Axis) -> f32 {
        match self {
            Self::Gilrs(pad) => pad.value(axis),
            Self::Mapped(_, mapped) => mapped.value(axis),
            Self::Udp(frame) => frame.value(axis),
        }
    }

    /// The sticks read as centred because what they came from had queued for an unknown time —
    /// a UDP pad read after the loop was held up. Never for a gilrs pad.
    fn unverified(&self) -> bool {
        matches!(self, Self::Udp(frame) if frame.unverified)
    }

    /// An analog trigger, 0..1.
    fn trigger(&self, button: Button) -> f64 {
        match self {
            Self::Gilrs(pad) => pad.button_data(button).map(|d| d.value()).unwrap_or(0.0) as f64,
            Self::Mapped(_, mapped) => mapped.trigger(button),
            Self::Udp(frame) => frame.trigger(button),
        }
    }
}

type Configuration = (
    robotd_params::PadBindings,
    robotd_params::PadImuHeadControlParams,
    robotd_params::NetpadParams,
    robotd_params::AutonomousParams,
);

/// One validated snapshot before any input device, identity publication or socket is opened.
/// The profile is pinned to FT; a hot reload may update its bindings, never select another layout.
fn read_configuration(path: &Path) -> Result<Configuration, String> {
    let text = std::fs::read_to_string(path)
        .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    let params = robotd_params::Params::from_text(path, &text).map_err(|e| e.to_string())?;
    let bindings = robotd_params::PadBindings::from_text(
        path,
        &text,
        Some(robotd_params::PadProfile::Feetech),
    )?;
    let imu_head = params.pad_imu_head_control;
    tracing::info!(
        a = %bindings.a, x = %bindings.x, lb = %bindings.lb, rb = %bindings.rb,
        dpad_down = %bindings.dpad_down,
        pad_imu_head_control = imu_head.enabled, pad_imu_head_gain = imu_head.gain,
        "Feetech button bindings"
    );
    Ok((bindings, imu_head, params.netpad, params.autonomous))
}

/// What `padd-feetech` starts on. As the 1104 `padd`: a file that cannot be read or will not
/// parse is never a reason to leave somebody without a pad. The Feetech defaults are a working
/// robot, the reason is logged, the UDP pad counts as off, and the once-a-second reload takes
/// the file as soon as it is whole.
fn startup_configuration(path: &Path) -> Configuration {
    read_configuration(path).unwrap_or_else(|error| {
        tracing::warn!(
            %error,
            path = %path.display(),
            "cannot use the pad configuration; starting on the Feetech default bindings, UDP pad off"
        );
        (
            robotd_params::PadBindings::defaults(robotd_params::PadProfile::Feetech),
            robotd_params::PadImuHeadControlParams::default(),
            robotd_params::NetpadParams::default(),
            robotd_params::AutonomousParams::default(),
        )
    })
}

fn reload_bindings(
    path: &Path,
    bindings: &mut robotd_params::PadBindings,
    imu_head: &mut robotd_params::PadImuHeadControlParams,
    autonomous: &mut robotd_params::AutonomousParams,
) -> bool {
    match read_configuration(path) {
        Ok((new_bindings, new_imu, _, new_autonomous)) => {
            *bindings = new_bindings;
            *imu_head = new_imu;
            *autonomous = new_autonomous;
            true
        }
        Err(error) => {
            tracing::warn!(%error, "keeping the last valid Feetech input configuration");
            false
        }
    }
}

/// `--input-settings` (the card's `pad-settings.json`) and its read-back beside the tap socket,
/// `/run/padd/input-settings.json`, which Studio reads to see the limits padd really uses.
fn live_input_limits(args: &Args) -> input_settings::Live {
    input_settings::Live::new(
        args.input_settings.clone(),
        args.tap_socket.with_file_name("input-settings.json"),
        args.max_head,
    )
}

/// When the config was last written, for spotting a change. `None` for a file that is not there,
/// which is a real state and compares equal to itself.
fn config_mtime(path: &Path) -> Option<std::time::SystemTime> {
    std::fs::metadata(path).ok()?.modified().ok()
}

fn main() -> std::process::ExitCode {
    let args = Args::parse();
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info")),
        )
        .with_writer(std::io::stderr)
        .init();

    let (mut bindings, mut imu_head_cfg, netpad, mut autonomous_cfg) =
        startup_configuration(&args.config);

    // After the FT configuration is settled, before the gamepad subsystem: `padd` was the
    // one daemon whose journal could not say which build was running, which came up while chasing
    // exactly that question across all five.
    duck_ipc_proto::log_startup_identity!("padd");

    let mut source = if netpad.enabled {
        match udp::Link::bind(
            netpad.port,
            Duration::from_millis(netpad.timeout_ms),
            &args.socket,
        ) {
            Ok(link) => {
                tracing::warn!(
                    port = netpad.port,
                    timeout_ms = netpad.timeout_ms,
                    "netpad on — reading the pad from UDP (duckctl udp-pad <this robot's IP>); \
                     the Bluetooth and web pads are not read until [netpad] enabled = false"
                );
                Source::Udp(link)
            }
            Err(e) => {
                // Exit rather than fall back to Bluetooth: someone switched UDP on and is
                // waiting at a laptop. systemd retries, and this line says why.
                tracing::error!(error = %e, port = netpad.port, "cannot bind the UDP pad port");
                return std::process::ExitCode::FAILURE;
            }
        }
    } else {
        match Gilrs::new() {
            Ok(gilrs) => Source::Gilrs(gilrs),
            Err(e) => {
                tracing::error!(error = %e, "no gamepad subsystem");
                return std::process::ExitCode::FAILURE;
            }
        }
    };

    // Before robotd's socket on purpose: a `padd` that cannot reach `robotd` exits and is retried
    // by systemd, and the tap is the one thing here that could have told someone why the pad looked
    // dead. Its own failure is logged and stepped over — see `--tap-socket`.
    let tap = match tap::Tap::serve(&args.tap_socket) {
        Ok(tap) => Some(tap),
        Err(e) => {
            tracing::warn!(
                error = %e, socket = %args.tap_socket.display(),
                "no raw pad tap — `robotctl monitor` cannot show the pad's own event stream"
            );
            None
        }
    };

    #[cfg(target_os = "linux")]
    let mut remapping =
        match mapping::Runtime::serve(&args.mapping_socket, args.mapping_state_dir.clone()) {
            Ok(runtime) => runtime,
            Err(error) => {
                tracing::error!(%error,"cannot initialize physical controller mappings");
                return std::process::ExitCode::FAILURE;
            }
        };
    #[cfg(target_os = "linux")]
    let mut mapping_generation = remapping.engine.generation;

    let mut stream = match connect_robot(&args.socket) {
        Ok(stream) => stream,
        Err(e) => {
            tracing::error!(error = %e, socket = %args.socket.display(), "cannot reach robotd");
            return std::process::ExitCode::FAILURE;
        }
    };

    let mut next_id = 1u64;

    // Named, so `robot.state.move.source` says when the pad is the one driving — which is how the
    // autonomous brain knows to step aside (`docs/design/autonomous.md` §3). Official `padd`'s
    // name, because `autod` yields to exactly that one. A robot too old to take the name refuses
    // the hello; that is logged and changes nothing about driving.
    let hello = proto::Call::Hello(proto::HelloParams {
        api_version: proto::API_VERSION,
        client: Some("padd".to_owned()),
    });
    if let Err(e) = request(&mut stream, &mut next_id, &hello) {
        tracing::error!(error = %e, "cannot reach robotd");
        return std::process::ExitCode::FAILURE;
    }

    // Which robot is this? A roller duck wants the roller stick shaping. Asked once at startup,
    // then kept in step by the D-pad-up switch below — which is this process asking for the
    // change, so it knows the answer without asking again. The duck on its own is asked again
    // once a second (below), as official `padd` does, so an NFC tag or `robotctl autonomous` is
    // heard within a second.
    let (mut roller, mut roller_spin, autonomous_on) =
        match request(&mut stream, &mut next_id, &proto::Call::RobotMode) {
            Ok(Some(answer)) => match answer.result_as::<proto::ModeResult>() {
                Ok(mode) => (
                    mode.mode == "roller",
                    mode.roller_action.as_deref() == Some("spin"),
                    mode.autonomous,
                ),
                Err(_) => (false, false, false),
            },
            Ok(None) => (false, false, false),
            Err(e) => {
                tracing::error!(error = %e, "cannot read robot mode");
                return std::process::ExitCode::FAILURE;
            }
        };
    // With the duck on its own on, whether the pad is the one driving — see `autonomy`.
    let mut takeover = Takeover::new(autonomous_on, autonomous_cfg.clone());
    tracing::warn!(
        socket = %args.socket.display(),
        hz = args.hz,
        roller,
        "driving — Start once stands up, Start again toggles the policy, Y head mode, B body pose, \
         A ground pick, LB/RB kicks, DPad-Down sit, triggers mouth, DPad-Right reboot servos, \
         DPad-Up (3s) walk/roller, roller DPad-Left (2s) crouch/spin, Select (release) torque off, Select (2s) sit and shutdown"
    );

    let period = Duration::from_secs_f64(1.0 / args.hz as f64);
    // Validated before opening either input source. Reload failures retain this last valid
    // snapshot, so a partial write or profile change cannot reinterpret a held control.
    // When the file was last written, so a change is picked up without a restart. `padd` holds
    // no motor control and no session state — the whole of it is this table — so re-reading is a
    // swap between two ticks rather than anything to sequence.
    let mut bindings_at = config_mtime(&args.config);
    let mut bindings_checked = Instant::now();

    let mut input = PadInput::default();
    // Kept separately from the robot state: replacing the pad must also end a mode/hold
    // even if the old disconnect and the new connect land inside one control tick.
    let mut active_pad = None;
    let mut driving = false;
    // The continuous intents, and the buffer this tick's are built in. Both live across
    // ticks so a steady state neither allocates nor re-sends — see [`Continuous`].
    let mut continuous = Continuous::default();
    let mut frame: Vec<proto::Call> = Vec::with_capacity(2);
    // A pad that was driving and went away — see `loss`.
    let mut pad_loss = PadLoss::default();
    // This tick's button edges, from whichever source. Kept across ticks for its buffer.
    let mut edges: Vec<PadEdge> = Vec::new();

    let mut input_limits = live_input_limits(&args);

    // The key settings (control.68), beside `pad-settings.json`, with their read-back and
    // Studio's toggle requests beside the tap socket (`/run/padd/`). A missing or bad file is
    // today's mapping; the read-back says which.
    let keys_path = key_settings_path(&args);
    let keys_state_path = args.tap_socket.with_file_name(keymap::STATE_NAME);
    let requests_path = args.tap_socket.with_file_name(keymap::REQUESTS_NAME);
    let (mut keys_cfg, mut keys_source, mut keys_error) = keymap::load(&keys_path, &bindings);
    let mut keys_at = config_mtime(&keys_path);
    let mut keys_force = false;
    let mut key_test_on = false;
    #[allow(unused_mut)]
    let mut key_test_until: Option<Instant> = None;
    let mut requests = keymap::Requests::default();
    let mut beeps: Vec<Instant> = Vec::new();
    log_keys(&keys_path, keys_source, keys_error.as_deref());
    publish_keys(
        &keys_state_path,
        &keys_path,
        &keys_cfg,
        keys_source,
        keys_error.as_deref(),
        false,
    );
    loop {
        let tick = Instant::now();
        input_limits.poll(tick);

        // Once a second, not every tick: a `stat` at 50 Hz to catch a file somebody edits by
        // hand a few times a week is work for nothing, and a second is faster than typing the
        // next command.
        if tick.duration_since(bindings_checked) >= BINDINGS_POLL {
            bindings_checked = tick;
            let now = config_mtime(&args.config);
            if now != bindings_at {
                bindings_at = now;
                if reload_bindings(
                    &args.config,
                    &mut bindings,
                    &mut imu_head_cfg,
                    &mut autonomous_cfg,
                ) {
                    takeover.set_params(autonomous_cfg.clone());
                    tracing::warn!("button bindings reloaded");
                    // With no key settings file the five skill keys follow `[pad]`.
                    keys_force = true;
                }
            }
            let now = config_mtime(&keys_path);
            if now != keys_at || keys_force {
                keys_at = now;
                keys_force = false;
                let (cfg, source, error) = keymap::load(&keys_path, &bindings);
                if (&cfg, source, &error) != (&keys_cfg, keys_source, &keys_error) {
                    keys_cfg = cfg;
                    keys_source = source;
                    keys_error = error;
                    // A new table: nothing held carries over into it.
                    input.keys = keymap::Engine::default();
                    input.keys_fresh = true;
                    log_keys(&keys_path, keys_source, keys_error.as_deref());
                    publish_keys(
                        &keys_state_path,
                        &keys_path,
                        &keys_cfg,
                        keys_source,
                        keys_error.as_deref(),
                        key_test_on,
                    );
                }
            }
            // The duck on its own: while it is on, the pad keeps quiet until touched.
            match request(&mut stream, &mut next_id, &proto::Call::RobotMode) {
                Ok(answer) => {
                    if let Some(on) = autonomy::autonomous_of(answer.as_ref()) {
                        takeover.set_on(on);
                    }
                }
                Err(e) => {
                    tracing::error!(error = %e, "mode request failed");
                    return std::process::ExitCode::FAILURE;
                }
            }
        }

        // Drain the queue so axis polling below sees present state, and catch button
        // *edges* — a held Start must toggle once, not fifty times a second.
        //
        // Only the selected pad's events may act: with two pads
        // connected, a Start or Select from the *other* one would otherwise steer a robot
        // whose sticks belong to somebody else.
        let mut pad_disconnected = false;
        let mut udp_frame = None;
        edges.clear();
        let pad_id = match &mut source {
            Source::Gilrs(gilrs) => {
                let pad_id = preferred_pad(
                    gilrs
                        .gamepads()
                        .map(|(id, pad)| (id, pad_priority(pad.name()))),
                );
                if active_pad != pad_id {
                    if active_pad.is_some() {
                        input.reset();
                        continuous.at = None;
                        driving = false;
                        // Another pad: silent until touched, like one that came back.
                        takeover.new_pad();
                    }
                    if let Some(pad) = pad_id.and_then(|id| gilrs.connected_gamepad(id)) {
                        // Before tap.watch: the web device is born neutral and waits for that
                        // acknowledgement before sending its first real Start press.
                        input.buttons = button_baseline(&pad);
                    }
                }
                active_pad = pad_id;
                while let Some(event) = gilrs.next_event() {
                    if Some(event.id) != pad_id {
                        continue;
                    }
                    match event.event {
                        gilrs::EventType::Disconnected => pad_disconnected = true,
                        gilrs::EventType::ButtonReleased(button, _) => {
                            edges.push(PadEdge::Released(button))
                        }
                        gilrs::EventType::ButtonPressed(button, _) => {
                            edges.push(PadEdge::Pressed(button))
                        }
                        _ => {}
                    }
                }
                pad_id
            }
            Source::Udp(link) => {
                match link.step(tick) {
                    udp::Step::Driving(frame) => {
                        if frame.new_session {
                            // A client's first datagram, as a Bluetooth pad's connection: what it
                            // held *then* was pressed before it was seen, and waits for its
                            // release — including a release that already landed before this take.
                            input.buttons =
                                ReleaseGate::baseline(|button| frame.was_pressed(button));
                        }
                        edges.extend(frame.pad_edges());
                        udp_frame = Some(frame);
                    }
                    udp::Step::Gone => pad_disconnected = true,
                    udp::Step::Absent => {}
                }
                None
            }
        };
        // Re-read the pad by id after the drain: a `Disconnected` dequeued above may have
        // taken it, and asking for the first pad again would silently hand the robot the
        // *other* pad's sticks. One tick of "pad gone" beats that.
        let pad = match &source {
            Source::Gilrs(gilrs) => pad_id
                .filter(|_| !pad_disconnected)
                .and_then(|id| gilrs.connected_gamepad(id))
                .map(PadNow::Gilrs),
            Source::Udp(_) => udp_frame.as_ref().map(PadNow::Udp),
        };
        #[cfg(target_os = "linux")]
        let pad = {
            remapping.watch(
                pad.as_ref().and_then(|pad| match pad {
                    PadNow::Gilrs(gamepad) => Some(gamepad),
                    _ => None,
                }),
                tick,
            );
            if let Some(pad) = pad.as_ref() {
                remapping.engine.refresh_default(pad);
            }
            remapping.engine.tick(tick);
            let result = (|| -> std::io::Result<bool> {
                let mut sync_gate = |runtime: &mut mapping::Runtime| -> std::io::Result<bool> {
                    let changed = mapping_generation != runtime.engine.generation;
                    if changed {
                        edges.clear();
                        runtime.edges.clear();
                    }
                    let blocked = mapping_control::sync(
                        &mut input,
                        &mut continuous,
                        &mut stream,
                        changed,
                        runtime.engine.blocked(),
                        || runtime.publish(),
                    )?;
                    mapping_generation = runtime.engine.generation;
                    Ok(blocked)
                };
                sync_gate(&mut remapping)?;
                // Status/renew polls are cheap; only one eligible begin may spend the
                // bounded 300 ms robot-proof budget in this tick.
                let mut proved = false;
                for _ in 0..8 {
                    let Some(pending) = remapping.next() else {
                        break;
                    };
                    // 按键测试's lease (control.68) rides on the same private socket.
                    if pending.request.get("op").and_then(|v| v.as_str()) == Some("key_test") {
                        let _ = pending.reply.try_send(key_test_request(
                            &pending.request,
                            &mut key_test_until,
                            Instant::now(),
                        ));
                        continue;
                    }
                    let candidate = remapping.engine.requires_stopped_proof(&pending.request);
                    if candidate && proved {
                        let _=pending.reply.try_send(serde_json::json!({"ok":false,"version":1,"code":"busy","error":"robot stopped proof is busy; retry"}));
                        continue;
                    }
                    let stopped = if candidate {
                        proved = true;
                        mapping::prove_stopped(&args.socket)
                    } else {
                        false
                    };
                    let response =
                        remapping
                            .engine
                            .command(pending.request, stopped, Instant::now());
                    sync_gate(&mut remapping)?;
                    let _ = pending.reply.try_send(response);
                }
                sync_gate(&mut remapping)
            })();
            match result {
                Err(error) => {
                    tracing::error!(%error,"controller mapping gate failed");
                    return std::process::ExitCode::FAILURE;
                }
                Ok(true) => {
                    // Suspension is not a radio loss: it must never run the automatic sit path.
                    driving = false;
                    pad_loss = PadLoss::default();
                    edges.clear();
                    if let Some(remaining) = period.checked_sub(tick.elapsed()) {
                        std::thread::sleep(remaining);
                    }
                    continue;
                }
                Ok(false) => {}
            }
            match (pad, remapping.engine.custom()) {
                (Some(PadNow::Gilrs(gamepad)), Some(mapped)) => {
                    edges.clear();
                    edges.extend_from_slice(&remapping.edges);
                    Some(PadNow::Mapped(gamepad, mapped))
                }
                (pad, _) => pad,
            }
        };
        let mut toggle_enable = false;
        let mut toggle_head = false;
        let mut toggle_body = false;
        // Which `robot.do` skills the key settings fired this tick, in order.
        let mut pressed: Vec<String> = Vec::new();
        let mut relax = false;
        let mut select_released = false;
        let mut reboot_motors = false;
        let mut roller_stand_test = false;
        // Edges of the bindable keys that passed the release gate, for the key settings' engine.
        let mut key_edges: Vec<(keymap::Key, bool)> = Vec::new();
        for &edge in &edges {
            // Select is the one button read on its release: a short press stops, a long hold shuts
            // down, and which it was is only known when the thumb comes off.
            if let PadEdge::Released(button) = edge {
                let allowed = input.buttons.release(button);
                if button == Button::Select && allowed {
                    select_released = true;
                } else if allowed && let Some(key) = key_of_button(button) {
                    key_edges.push((key, false));
                }
            }
            if let PadEdge::Pressed(button) = edge
                && input.buttons.allows(button)
            {
                match button {
                    // Start and Select are locked (control.68): never in the key settings.
                    Button::Start => toggle_enable = true,
                    // Select is handled on release — see `SelectButton`.
                    Button::Select => {}
                    // Everything else is the key settings' (`keymap`): which function each key,
                    // or modifier + key, runs.
                    //
                    // gilrs names the *bumpers* `LeftTrigger`/`RightTrigger`; the analog
                    // triggers are `LeftTrigger2`/`RightTrigger2`. Getting that backwards binds
                    // a skill to a control nobody presses.
                    _ => {
                        if let Some(key) = key_of_button(button) {
                            key_edges.push((key, true));
                        }
                    }
                }
            }
        }

        let Some(pad) = pad else {
            // No pad. Send nothing: `robotd`'s deadman stops the robot on its own, which is
            // exactly the wanted behaviour, and inventing a zero command here would mask a
            // disconnected pad as a deliberate stop.
            //
            // Logged once per transition, at `warn` so it survives `RUST_LOG=warn` on a board.
            // "The pad went away" is the single most useful line in the journal when the robot
            // stops responding mid-drive, and one line per tick would bury it.
            if driving {
                tracing::warn!(
                    "pad gone — robotd's deadman stops the walking; sitting down in {:?} if it stays gone",
                    loss::PAD_LOST_SIT
                );
                driving = false;
                // A pad nobody was touching was not holding the robot — the duck's own brain was.
                // Losing it is no reason to sit the robot down.
                if takeover.pad_gone() {
                    pad_loss.lost(tick);
                }
            }
            // Heard, because whoever lost the pad is looking at the robot, not the journal — but
            // only once the loss has lasted to the sit: a blip is not worth a quack.
            if pad_loss.ask(tick) {
                sound(&mut stream, proto::SoundTag::Inquire);
            }
            match pad_loss.tick(tick) {
                PadLossAction::Nothing => {}
                PadLossAction::Sit => match sit_if_standing(&mut stream, &mut next_id) {
                    Ok(true) => pad_loss.settle(),
                    // Refused — mid-move, typically. Asked again on the next poll.
                    Ok(false) => {}
                    Err(e) => {
                        tracing::error!(error = %e, "sit request failed");
                        return std::process::ExitCode::FAILURE;
                    }
                },
                PadLossAction::GiveUp => {
                    tracing::warn!(
                        "pad gone: the robot would not sit after {:?} of asking — leaving it as it is",
                        loss::PAD_LOST_SIT_TRIES
                    );
                    pad_loss.settle();
                }
            }
            // A hold in flight was measured against the pad that just left: drop it, or a
            // Select (or D-pad up) still down when the pad returns lands its full hold time
            // at once — a shutdown or a mode switch nobody asked for.
            input.reset();
            active_pad = None;
            continuous.at = None;
            if let Some(tap) = tap.as_ref() {
                tap.idle();
            }
            let pause = if pad_loss.pending() {
                loss::PAD_LOST_POLL
            } else {
                IDLE_POLL
            };
            match &mut source {
                // Wakes for the first datagram of a client rather than leaving it half a second.
                Source::Udp(link) => link.wait(tick + pause, true),
                // As the 1104 padd: capped, because the mapping socket above is only served
                // between these sleeps and its clients give up after 0.8 s.
                Source::Gilrs(_) => std::thread::sleep(pause.min(MAPPING_IDLE_POLL)),
            }
            continue;
        };

        if !driving {
            tracing::warn!(pad = %pad.name(), "pad connected — driving");
            driving = true;
            if pad_loss.found() {
                sound(&mut stream, proto::SoundTag::Greet);
            }
        }

        // 按键测试 (control.68): Studio's page holds a lease on the mapping socket while it
        // shows what each key would do. The duck does nothing meanwhile — every key is only shown —
        // except Select, which stays the emergency stop. Entering clears every latch once, as the
        // mapping pause does; leaving waits for every key still held to be let go first.
        let holds_trusted = !pad.unverified();
        let key_test = key_test_until.is_some_and(|until| tick < until);
        if key_test != key_test_on {
            key_test_on = key_test;
            if key_test {
                tracing::warn!("按键测试 on — keys are shown, not acted on (Select still stops)");
                if let Err(e) =
                    mapping_control::pause(&mut input, &mut continuous, &mut stream, true, true)
                {
                    tracing::error!(error = %e, "key test pause failed");
                    return std::process::ExitCode::FAILURE;
                }
            } else {
                tracing::warn!("按键测试 off — keys act again once let go");
                input.reset();
                continuous.at = None;
            }
            input.buttons = ReleaseGate::baseline(|button| pad.is_pressed(button));
            publish_keys(
                &keys_state_path,
                &keys_path,
                &keys_cfg,
                keys_source,
                keys_error.as_deref(),
                key_test_on,
            );
        }
        if key_test_on {
            let select = if holds_trusted || select_released {
                input.select.tick(
                    input.buttons.allows(Button::Select) && pad.is_pressed(Button::Select),
                    select_released,
                    tick,
                )
            } else {
                SelectAction::Nothing
            };
            let call = match select {
                SelectAction::Nothing => None,
                SelectAction::Relax => Some(proto::Call::RobotRelax),
                SelectAction::Shutdown => Some(proto::Call::RobotShutdown),
            };
            if let Some(call) = call {
                input.up = false;
                tracing::warn!(call = call.method(), "Select during the key test");
                if let Err(e) = request(&mut stream, &mut next_id, &call) {
                    tracing::error!(error = %e, "select request failed");
                    return std::process::ExitCode::FAILURE;
                }
            }
            frame.clear();
            frame.push(proto::Call::RobotMove(proto::MoveParams::default()));
            if let Err(e) = continuous.send(&mut stream, &frame, tick) {
                tracing::error!(error = %e, "send failed");
                return std::process::ExitCode::FAILURE;
            }
            pace(&mut source, tick, period);
            continue;
        }

        // With the duck on its own on, the pad says nothing until somebody touches it, and lets go
        // `pad_idle_s` after the last touch (`autonomy`). A press is a touch, so it engages the pad
        // in the same tick it is mapped below.
        let touch = {
            let mapped = matches!(&pad, PadNow::Mapped(..));
            let stick = |axis: Axis| control_axis(pad.value(axis), args.deadzone, mapped);
            autonomy::touched(
                !edges.is_empty(),
                CONTROL_BUTTONS.iter().any(|b| pad.is_pressed(*b)),
                [
                    stick(Axis::LeftStickX),
                    stick(Axis::LeftStickY),
                    stick(Axis::RightStickX),
                    stick(Axis::RightStickY),
                ],
                [
                    pad.trigger(Button::LeftTrigger2),
                    pad.trigger(Button::RightTrigger2),
                ],
                args.deadzone,
            )
        };
        match takeover.tick(touch, tick) {
            Engage::Drive => {}
            Engage::LetGo => {
                // Stop on the pad's word rather than the deadman, and close the beak, as official
                // `padd`; then the next engagement goes out on its first tick rather than waiting
                // out a heartbeat. Holds and modes in flight end, as for a pad that went away —
                // and a body pose this pad latched is released, because the brain cannot know it
                // is there and would walk the robot leaning. `up` is kept: the robot is still up.
                let up = input.up;
                input.reset();
                input.up = up;
                let release_pose = std::mem::take(&mut input.pose_reset_pending);
                continuous.at = None;
                let mut calls = vec![
                    proto::Call::RobotMove(proto::MoveParams::default()),
                    proto::Call::RobotMouth(proto::MouthParams { open: 0.0 }),
                ];
                if release_pose {
                    calls.push(proto::Call::RobotPose(proto::PoseParams {
                        active: false,
                        ..Default::default()
                    }));
                }
                for call in calls {
                    if let Err(e) = notify(&mut stream, &call) {
                        tracing::error!(error = %e, call = call.method(), "send failed");
                        return std::process::ExitCode::FAILURE;
                    }
                }
                pace(&mut source, tick, period);
                continue;
            }
            Engage::Silent => {
                pace(&mut source, tick, period);
                continue;
            }
        }

        if input.pose_reset_pending {
            // Release this pad's old body-pose latch once; never HOME or enable merely
            // because the radio returned. No extra polling or per-tick request is needed.
            if let Err(e) = notify(
                &mut stream,
                &proto::Call::RobotPose(proto::PoseParams {
                    active: false,
                    ..Default::default()
                }),
            ) {
                tracing::error!(error = %e, "body pose reset failed");
                return std::process::ExitCode::FAILURE;
            }
            input.pose_reset_pending = false;
        }

        // Every tick rather than on the transition above: a pad that drops and comes back between
        // two ticks never clears `driving`, and it comes back as a different event node often
        // enough that a tap following the old one would report the rest of the session as silence.
        if let Some(tap) = tap.as_ref() {
            match &pad {
                PadNow::Gilrs(gamepad) | PadNow::Mapped(gamepad, _) => {
                    tap.watch(gamepad);
                    // Every tick, like the bindings: switching the feature on in the config has to
                    // start the IMU reader without a restart, and off has to let it go.
                    tap.imu_control(imu_head_cfg.enabled);
                }
                // The tap reads evdev; a UDP pad has none, and no IMU.
                PadNow::Udp(_) => tap.idle(),
            }
        }

        // The pad's attitude this tick, when the feature is on and the pad has an IMU that has
        // said something believable. `None` is every other case, and Y then means the sticks.
        let attitude =
            if imu_head_cfg.enabled && matches!(pad, PadNow::Gilrs(_) | PadNow::Mapped(..)) {
                tap.as_ref().and_then(|tap| tap.attitude())
            } else {
                None
            };
        if attitude.is_none() && input.imu_head != PadImuHead::Off {
            // The feature went off, or the IMU went away under us. Not silent: a head that stops
            // following mid-turn wants a line in the journal saying why.
            tracing::info!("IMU head control off — no attitude to follow");
            input.imu_head = PadImuHead::Off;
        }

        // The key settings: which function each key (or modifier + key) runs this tick.
        let lt_now = pad.trigger(Button::LeftTrigger2);
        let rt_now = pad.trigger(Button::RightTrigger2);
        if input.keys_fresh {
            input.keys.reset(lt_now, rt_now);
            input.keys_fresh = false;
        }
        let mut held_keys = [false; 14];
        for button in KEY_BUTTONS {
            if let Some(key) = key_of_button(button) {
                held_keys[key] = input.buttons.allows(button) && pad.is_pressed(button);
            }
        }
        let keys_out = input.keys.tick(
            &keys_cfg,
            &keymap::Tick {
                now: tick,
                edges: &key_edges,
                held: held_keys,
                lt: lt_now,
                rt: rt_now,
                trusted: holds_trusted,
                roller_action_ok: roller && pad.name() != "Microduck R17 Web Xbox",
            },
        );
        let mut walk_roller = false;
        let mut roller_action = false;
        let mut toggles: Vec<String> = Vec::new();
        for fired in &keys_out.fired {
            tracing::info!(key = %fired.spec.text(), function = %fired.function.text(), "key");
            match &fired.function {
                keymap::Function::Do(skill) => pressed.push(skill.clone()),
                keymap::Function::Toggle(name) => toggles.push(name.clone()),
                keymap::Function::HeadMode => toggle_head = true,
                keymap::Function::BodyMode => toggle_body = true,
                keymap::Function::Reboot => reboot_motors = true,
                keymap::Function::RollerStand => roller_stand_test = true,
                keymap::Function::WalkRoller => walk_roller = true,
                keymap::Function::RollerAction => roller_action = true,
                keymap::Function::Slow
                | keymap::Function::MouthChirp
                | keymap::Function::MouthWheee => {}
            }
        }
        // Beeps owed by an earlier toggle (off = two quacks, the second a moment later).
        beeps.retain(|at| {
            if *at <= tick {
                sound(&mut stream, proto::SoundTag::Chirp);
                false
            } else {
                true
            }
        });

        if toggle_head {
            match attitude {
                Some(attitude) => {
                    // Y is the IMU's. The sticks never pose the head while this is possible: two
                    // sources for one joint set is a head that shakes.
                    if input.mode == Mode::Head {
                        input.mode = Mode::Drive;
                    }
                    input.imu_head = input.imu_head.on_y(attitude);
                    match input.imu_head {
                        PadImuHead::Following { .. } => tracing::info!(
                            "IMU head control: following the pad from here — sticks keep driving"
                        ),
                        PadImuHead::Holding => {
                            tracing::info!("IMU head control: holding the head where it is")
                        }
                        PadImuHead::Off => {}
                    }
                }
                None => {
                    if imu_head_cfg.enabled && tap.as_ref().is_some_and(|tap| tap.has_imu()) {
                        // The IMU is there and has not spoken yet — a second after connecting,
                        // typically. Saying so beats silently doing the other thing.
                        tracing::warn!(
                            "the pad's IMU has no attitude yet; Y is stick head mode this once"
                        );
                    }
                    input.mode = if input.mode == Mode::Head {
                        Mode::Drive
                    } else {
                        Mode::Head
                    };
                    tracing::info!(mode = ?input.mode, "mode");
                }
            }
        }
        if toggle_body {
            let leaving = input.mode == Mode::BodyPose;
            input.mode = if leaving { Mode::Drive } else { Mode::BodyPose };
            tracing::info!(mode = ?input.mode, "mode");
            if leaving {
                // The prototype's B-button exit snaps the body back to nominal at once.
                if let Err(e) = notify(
                    &mut stream,
                    &proto::Call::RobotPose(proto::PoseParams {
                        active: false,
                        ..Default::default()
                    }),
                ) {
                    tracing::error!(error = %e, "send failed");
                    return std::process::ExitCode::FAILURE;
                }
            }
        }

        if toggle_enable && !input.up {
            tracing::warn!("Start — robot.init: standing up. Press Start again to drive");
            match request(&mut stream, &mut next_id, &proto::Call::RobotInit) {
                Err(e) => {
                    tracing::error!(error = %e, "init failed");
                    return std::process::ExitCode::FAILURE;
                }
                Ok(answer) => input.up = intent_accepted(answer.as_ref()),
            }
        } else if toggle_enable {
            // The robot owns the toggle. A local on/off belief here drifts from the
            // robot's the moment anything else moves it — robot.relax, the shutdown
            // sequence, either side restarting — and a stale belief turns Start into a
            // button that does nothing every other press. `toggle` flips the robot's own
            // state; turning OFF returns it to the home pose (the prototype's "returning
            // to default pose"), so turning on always starts the policy from home.
            let call = proto::Call::RobotEnable(proto::EnableParams {
                on: false,
                toggle: true,
            });
            match request(&mut stream, &mut next_id, &call) {
                Err(e) => {
                    tracing::error!(error = %e, "enable failed");
                    return std::process::ExitCode::FAILURE;
                }
                Ok(response) => {
                    // The robot names the state it ended in; that is the log, since padd
                    // no longer has a belief of its own to report.
                    let outcome = response
                        .and_then(|r| r.result_as::<proto::IntentResult>().ok())
                        .and_then(|r| r.reason)
                        .unwrap_or_else(|| "toggled".to_owned());
                    tracing::warn!(%outcome, "policy");
                }
            }
        }

        // This unbound click is a manual test only. Its short-lived reader exists
        // only for the press; idle input adds no state polling or recovery loop.
        if roller_stand_test
            && !toggle_enable
            && !select_released
            && !relax
            && !pad.is_pressed(Button::Select)
            && pressed.is_empty()
            && !reboot_motors
        {
            match roller_test::run(&args.socket) {
                Ok(()) => tracing::warn!("L3 滑轮起身测试已接受；最多 5 秒，Start 可取消"),
                Err(reason) => tracing::warn!(%reason, "L3 滑轮起身测试未执行"),
            }
        }

        // One-shot skills. Answered, because "refused, and here is why" is a real outcome — a
        // skill this robot does not have, one mid-flight, or the policy not driving.
        //
        // The name comes from config and is sent as it was written. `padd` does not check it
        // against anything: which skills exist is the robot's to know, and it answers an unknown
        // one with the list it does have, which is a better error than this side could give.
        for skill in &pressed {
            let call = proto::Call::RobotDo(proto::DoParams {
                skill: skill.clone(),
            });
            if let Err(e) = request(&mut stream, &mut next_id, &call) {
                tracing::error!(error = %e, "skill request failed");
                return std::process::ExitCode::FAILURE;
            }
        }

        // The toggles a key fired (追激光 / 自主 here; the rest through Studio). Heard: one quack
        // for on, two for off, a questioning one when it did not happen.
        for name in &toggles {
            if let Err(e) = run_toggle(
                &mut stream,
                &mut next_id,
                name,
                &mut requests,
                &requests_path,
                &mut beeps,
                tick,
            ) {
                tracing::error!(error = %e, "toggle request failed");
                return std::process::ExitCode::FAILURE;
            }
        }

        // A held key keeps a chaining skill going (X, as before, and the roulade wherever it is).
        // The robot starts another when a request lands near the end of the current one, so
        // "held" is spelled "resent every tick" — as a notification, because fifty answered
        // requests a second would spend their time waiting on replies, and the press above
        // already got the real answer. A skill that does not chain simply refuses the resend.
        //
        // A UDP pad read from a hold-up's queue (`src/udp.rs`) may say a button is *held* from
        // before its client left: then the holds — this resend, Select's shutdown, the D-pad mode
        // holds — keep their time but fire only once the pad is heard live (`holds_trusted`).
        if let Some(held) = &keys_out.chain
            && let Err(e) = notify(
                &mut stream,
                &proto::Call::RobotDo(proto::DoParams {
                    skill: held.clone(),
                }),
            )
        {
            tracing::error!(error = %e, "send failed");
            return std::process::ExitCode::FAILURE;
        }

        // Select: a short press is the emergency stop, on release; held two seconds it is the
        // shutdown sequence — sit down, torque off, power off — sent once per hold, and the
        // release after it does nothing. The robot owns the sequence from there.
        let select = if holds_trusted || select_released {
            input.select.tick(
                input.buttons.allows(Button::Select) && pad.is_pressed(Button::Select),
                select_released,
                tick,
            )
        } else {
            // Skipped rather than ticked as "not pressed": that would clear a shutdown already
            // sent, and the real release that follows would become a stop that drops a robot
            // mid-sit. The hold keeps its start and resumes when the pad is heard live.
            SelectAction::Nothing
        };
        match select {
            SelectAction::Nothing => {}
            SelectAction::Relax => relax = true,
            SelectAction::Shutdown => {
                input.up = false;
                tracing::warn!("Select held — asking the robot to sit, torque off and power off");
                if let Err(e) = request(&mut stream, &mut next_id, &proto::Call::RobotShutdown) {
                    tracing::error!(error = %e, "shutdown request failed");
                    return std::process::ExitCode::FAILURE;
                }
            }
        }

        if relax {
            tracing::warn!("Select released — robot.relax: torque off");
            // Torque off leaves the robot limp, so the next Start stands it up again rather
            // than toggling the policy on a robot that is lying on the floor.
            input.up = false;
            if let Err(e) = request(&mut stream, &mut next_id, &proto::Call::RobotRelax) {
                tracing::error!(error = %e, "relax request failed");
                return std::process::ExitCode::FAILURE;
            }
        }

        if reboot_motors {
            tracing::warn!(
                "DPad-Right — asking the robot to reboot its servos (robot.rebootMotors)"
            );
            // The reboot leaves the robot limp, so the next Start has to stand it up again
            // rather than toggle the policy on a robot that is lying down.
            input.up = false;
            let call = proto::Call::RobotRebootMotors(proto::RebootMotorsParams::default());
            if let Err(e) = request(&mut stream, &mut next_id, &call) {
                tracing::error!(error = %e, "reboot request failed");
                return std::process::ExitCode::FAILURE;
            }
        }

        // D-pad up held three seconds: switch drive mode, which is what somebody who has just
        // put wheels on the duck (or taken them off) wants. Sent once per hold, and the target is
        // named rather than toggled — so a request that crosses a switch from somewhere else asks
        // for a mode rather than for "the other one", which could be either by the time it lands.
        if walk_roller {
            let target = if roller { "walk" } else { "roller" };
            tracing::warn!(
                target,
                "DPad-Up held — asking the robot to switch drive mode"
            );
            let call = proto::Call::RobotSetMode(proto::SetModeParams {
                mode: target.to_owned(),
            });
            match request(&mut stream, &mut next_id, &call) {
                Ok(Some(answer)) => match answer.result_as::<proto::IntentResult>() {
                    // The stick shaping follows the robot, and only when it agreed: a refused
                    // switch that changed the mapping here would leave the pad driving a
                    // walking duck with roller curves.
                    Ok(result) if result.accepted => {
                        roller = target == "roller";
                        roller_spin = false;
                        tracing::warn!(roller, "drive mode switched");
                    }
                    Ok(result) => tracing::warn!(
                        reason = result.reason.as_deref().unwrap_or("no reason given"),
                        "the robot refused the mode switch"
                    ),
                    Err(e) => tracing::error!(error = %e, "unreadable answer to the switch"),
                },
                Ok(None) => tracing::warn!("no answer to the mode switch"),
                Err(e) => {
                    tracing::error!(error = %e, "mode switch request failed");
                    return std::process::ExitCode::FAILURE;
                }
            }
        }

        // V160: only the real pad can switch roller A crouch/spin. This leaves
        // ordinary walk and all other buttons untouched. The native robotd mode
        // request refuses a change while moving, sitting or mid-skill.
        if roller_action {
            let requested = if roller_spin {
                "roller_crouch"
            } else {
                "roller_spin"
            };
            match request(
                &mut stream,
                &mut next_id,
                &proto::Call::RobotSetMode(proto::SetModeParams {
                    mode: requested.to_owned(),
                }),
            ) {
                Ok(Some(answer)) => match answer.result_as::<proto::IntentResult>() {
                    Ok(result) if result.accepted => {
                        roller_spin = !roller_spin;
                        tracing::warn!(
                            action = if roller_spin { "spin" } else { "crouch" },
                            "roller A action switching"
                        );
                    }
                    Ok(result) => {
                        tracing::warn!(reason = ?result.reason, "roller action change refused")
                    }
                    Err(error) => tracing::warn!(%error, "invalid roller action response"),
                },
                Ok(None) => tracing::warn!("no answer from robotd on roller action change"),
                Err(error) => {
                    tracing::error!(%error,"roller action switch RPC failure");
                    return std::process::ExitCode::FAILURE;
                }
            }
        }

        // Each axis with its own deadzone from the key settings (0.1 unless changed, as before).
        let calibrated = matches!(&pad, PadNow::Mapped(..));
        let axis = |i: usize, a: Axis| {
            keymap::deadzoned(
                f64::from(pad.value(a)),
                keys_cfg.sticks[i].deadzone,
                calibrated,
            )
        };
        let left_x = axis(0, Axis::LeftStickX);
        let left_y = axis(1, Axis::LeftStickY);
        let right_x = axis(2, Axis::RightStickX);
        let right_y = axis(3, Axis::RightStickY);

        // Either mouth key opens the mouth; the max wins, as in the prototype — where RT
        // also chirps and LT rides the wheee (the key settings' defaults).
        let rt = keys_out.chirp;
        let lt = keys_out.wheee;
        let mouth = input_limits.settings.mouth(rt, lt);
        if let Err(e) = notify(
            &mut stream,
            &proto::Call::RobotMouth(proto::MouthParams { open: mouth }),
        ) {
            tracing::error!(error = %e, "send failed");
            return std::process::ExitCode::FAILURE;
        }

        // Chirp on the right trigger's rising edge; the robot cuts off a still-playing
        // sound, so rapid pulses quack rapidly. The wheee rides the left trigger: start on
        // press, then a hold notification per tick — the robot treats the hold as a level
        // that decays, so a padd that dies mid-ride leaves a ride that lands. Release cuts
        // it instantly, as the prototype does.
        const SOUND_THRESHOLD: f64 = 0.3;
        let mut sound_calls: Vec<proto::SoundParams> = Vec::new();
        if input.prev_rt < SOUND_THRESHOLD && rt >= SOUND_THRESHOLD {
            sound_calls.push(proto::SoundParams {
                tag: proto::SoundTag::Chirp,
                hold: None,
            });
        }
        if lt >= SOUND_THRESHOLD {
            sound_calls.push(proto::SoundParams {
                tag: proto::SoundTag::Wheee,
                hold: Some(true),
            });
        } else if input.prev_lt >= SOUND_THRESHOLD {
            sound_calls.push(proto::SoundParams {
                tag: proto::SoundTag::Wheee,
                hold: Some(false),
            });
        }
        input.prev_rt = rt;
        input.prev_lt = lt;
        for params in sound_calls {
            if let Err(e) = notify(&mut stream, &proto::Call::RobotSound(params)) {
                tracing::error!(error = %e, "send failed");
                return std::process::ExitCode::FAILURE;
            }
        }

        // This tick's continuous intents, as one frame. Reused rather than built fresh:
        // a `Vec` per tick is an allocation fifty times a second to say what the sticks
        // were doing, which is the shape of thing this loop is meant not to do.
        stick_frame_keys(
            &mut frame,
            input.mode,
            roller,
            &args,
            input_limits.settings,
            [left_x, left_y, right_x, right_y],
            &keys_cfg,
            keys_out.slow,
        );

        // IMU head control rides in the same frame as the drive: the pad's tilt and the sticks
        // describe one instant. Only while driving — body-pose mode owns the whole robot for as
        // long as it lasts, and stick head mode cannot coexist with this (see the Y handling).
        if input.mode == Mode::Drive
            && let (PadImuHead::Following { reference }, Some(now)) = (input.imu_head, attitude)
        {
            // The pad's tilt owns the head while it follows: a stick set to the head stands down.
            frame.retain(|call| !matches!(call, proto::Call::RobotHead(_)));
            frame.push(proto::Call::RobotHead(head_from_pad(
                pad_imu::relative(reference, now),
                imu_head_cfg.gain,
                input_limits.settings.head_rad,
            )));
        }

        // Centred sticks stop a walk, but in head and body-pose mode they pose the head or body to
        // centre: while the sticks are not trusted, the only continuous intent is the stop.
        if pad.unverified() && input.mode != Mode::Drive {
            frame.clear();
            frame.push(proto::Call::RobotMove(proto::MoveParams::default()));
        }

        if let Err(e) = continuous.send(&mut stream, &frame, tick) {
            tracing::error!(error = %e, "send failed");
            return std::process::ExitCode::FAILURE;
        }

        pace(&mut source, tick, period);
    }
}

/// How long one `key_test` request keeps the key test on; the page renews it every second.
const KEY_TEST_LEASE: Duration = Duration::from_secs(3);

/// `{"op":"key_test","on":true|false}` on the mapping socket.
fn key_test_request(
    request: &serde_json::Value,
    until: &mut Option<Instant>,
    now: Instant,
) -> serde_json::Value {
    let fields_ok = request
        .as_object()
        .is_some_and(|o| o.keys().all(|k| k == "op" || k == "on"));
    match request.get("on").and_then(|v| v.as_bool()) {
        Some(on) if fields_ok => {
            *until = on.then(|| now + KEY_TEST_LEASE);
            serde_json::json!({"ok": true, "version": 1, "key_test": on, "lease_s": KEY_TEST_LEASE.as_secs()})
        }
        _ => {
            serde_json::json!({"ok": false, "version": 1, "code": "invalid", "error": "key_test wants {\"on\": true|false}"})
        }
    }
}

/// `pad-keys.json` beside `pad-settings.json` (the card's `--input-settings`), else beside the config.
fn key_settings_path(args: &Args) -> PathBuf {
    args.input_settings
        .as_deref()
        .unwrap_or(&args.config)
        .with_file_name(keymap::FILE_NAME)
}

fn log_keys(path: &Path, source: keymap::Source, error: Option<&str>) {
    match (source, error) {
        (keymap::Source::File, _) => {
            tracing::warn!(path = %path.display(), "key settings loaded")
        }
        (keymap::Source::Legacy, _) => {
            tracing::info!(path = %path.display(), "no key settings file — the usual mapping")
        }
        (_, error) => tracing::warn!(
            path = %path.display(),
            error = error.unwrap_or(""),
            "key settings refused — the usual mapping until the file is fixed"
        ),
    }
}

fn publish_keys(
    state: &Path,
    path: &Path,
    cfg: &keymap::Config,
    source: keymap::Source,
    error: Option<&str>,
    key_test: bool,
) {
    if let Err(error) = keymap::write_atomic(
        state,
        &keymap::state_json(path, cfg, source, error, key_test),
    ) {
        tracing::warn!(%error, "key settings read-back not written");
    }
}

/// A toggle a key fired. 追激光 and 自主 are robotd's and switched here from `robot.mode`'s answer;
/// the others go to Studio as a request (it beeps for those).
fn run_toggle(
    stream: &mut UnixStream,
    next_id: &mut u64,
    name: &str,
    requests: &mut keymap::Requests,
    requests_path: &Path,
    beeps: &mut Vec<Instant>,
    now: Instant,
) -> std::io::Result<()> {
    if keymap::STUDIO_TOGGLES.contains(&name) {
        match requests.push(requests_path, name) {
            Ok(seq) => tracing::info!(toggle = name, seq, "toggle handed to Studio"),
            Err(error) => {
                tracing::warn!(%error, toggle = name, "cannot hand the toggle to Studio");
                sound(stream, proto::SoundTag::Inquire);
            }
        }
        return Ok(());
    }
    let mode = request(stream, next_id, &proto::Call::RobotMode)?
        .and_then(|answer| answer.result_as::<proto::ModeResult>().ok());
    let Some(mode) = mode else {
        sound(stream, proto::SoundTag::Inquire);
        return Ok(());
    };
    let (call, on) = match name {
        "laser_track" => (
            proto::Call::RobotLaserTrack(proto::LaserTrackParams {
                active: !mode.laser,
            }),
            !mode.laser,
        ),
        "autonomous" => (
            proto::Call::RobotAutonomous(proto::AutonomyParams {
                active: !mode.autonomous,
            }),
            !mode.autonomous,
        ),
        _ => return Ok(()),
    };
    let answer = request(stream, next_id, &call)?;
    if toggle_accepted(answer.as_ref()) {
        tracing::warn!(toggle = name, on, "toggled from the pad");
        beeps.push(now);
        if !on {
            beeps.push(now + Duration::from_millis(350));
        }
    } else {
        sound(stream, proto::SoundTag::Inquire);
    }
    Ok(())
}

/// No error and not `accepted: false`.
fn toggle_accepted(answer: Option<&proto::Response>) -> bool {
    answer.is_some_and(|a| {
        a.error.is_none()
            && a.result
                .as_ref()
                .and_then(|r| r.get("accepted"))
                .and_then(|v| v.as_bool())
                != Some(false)
    })
}

/// The rest of a tick with a pad present: the same tick rate as a Bluetooth pad, but on UDP every
/// datagram in between is read and answered as it lands, so the sender's round trip is the
/// network's, not this loop's.
fn pace(source: &mut Source, tick: Instant, period: Duration) {
    match source {
        Source::Udp(link) => {
            link.report(Instant::now());
            link.wait(tick + period, false);
        }
        Source::Gilrs(_) => {
            if let Some(remaining) = period.checked_sub(tick.elapsed()) {
                std::thread::sleep(remaining);
            }
        }
    }
}

/// Play one of the robot's sounds, best effort: a cue, not something worth stopping for.
fn sound(stream: &mut UnixStream, tag: proto::SoundTag) {
    if let Err(e) = notify(stream, &loss::sound(tag)) {
        tracing::debug!(error = %e, "sound not sent");
    }
}

/// Sit the robot down unless it is sitting already. `Ok(true)` when there is nothing left to do,
/// `Ok(false)` when the robot refused for a reason that passes — `loss` reads the answers.
///
/// Its refusals are not the pad's: nobody pressed anything, so they stay out of the UDP report.
fn sit_if_standing(stream: &mut UnixStream, next_id: &mut u64) -> std::io::Result<bool> {
    let policies = request_as(stream, next_id, &proto::Call::RobotPolicies, false)?;
    if loss::already_sitting(policies.as_ref()) {
        return Ok(true);
    }
    let answer = request_as(stream, next_id, &loss::sit_call(), false)?;
    Ok(loss::sit_settled(answer.as_ref()))
}

/// Bound socket stalls without adding another input or recovery loop.
const ROBOT_IO_TIMEOUT: Duration = Duration::from_secs(3);

fn connect_robot(socket: &Path) -> std::io::Result<UnixStream> {
    let stream = UnixStream::connect(socket)?;
    set_robot_timeouts(&stream)?;
    Ok(stream)
}

fn set_robot_timeouts(stream: &UnixStream) -> std::io::Result<()> {
    // An accepted connection is not proof that the restarted daemon is answering. A
    // stalled request must let systemd recover padd rather than freeze its input loop.
    stream.set_read_timeout(Some(ROBOT_IO_TIMEOUT))?;
    stream.set_write_timeout(Some(ROBOT_IO_TIMEOUT))?;
    Ok(())
}

fn intent_accepted(answer: Option<&proto::Response>) -> bool {
    answer
        .filter(|answer| answer.error.is_none())
        .and_then(|answer| answer.result_as::<proto::IntentResult>().ok())
        .is_some_and(|result| result.accepted)
}

/// Send a continuous intent: no `id`, no reply, nothing to wait for.
fn notify(stream: &mut UnixStream, call: &proto::Call) -> std::io::Result<()> {
    let mut line = serde_json::to_vec(&proto::Request::notify(call))?;
    line.push(b'\n');
    stream.write_all(&line)?;
    stream.flush()
}

/// How long an unchanged frame may go unsent while the robot is being asked to stand still.
///
/// The sticks are *polled*, so an untouched pad re-sent the same three zeros fifty times a
/// second — a `serde_json` encode, a `write_all`, a `flush`, and a `serde_json` parse on
/// `robotd`'s side, a hundred messages a second in the modes that send two, to say nothing
/// changed. Ten a second says it as well.
///
/// **Nothing about the robot's safety rests on this number**, which is why it can be picked
/// for legibility rather than argued against `[safety] deadman_ms` — a value this daemon
/// cannot read and does not know. A frame is only ever held back when it is byte-identical
/// to the last one sent *and* asks for no motion ([`Continuous::may_hold`]); a stick that is
/// doing anything goes out on every tick as it always did. What the heartbeat buys is the
/// report: without it `robotd`'s twist would age past the deadman while a pad sat connected
/// and idle, and `robot.state` would carry `limited_by: ["deadman"]` for a robot that is
/// stationary because it was asked to be.
const HEARTBEAT: Duration = Duration::from_millis(100);

/// The continuous intents, encoded once a tick and sent when they say something new.
#[derive(Default)]
struct Continuous {
    /// This tick's frame. Kept across ticks so the encode reuses its buffer.
    line: Vec<u8>,
    /// The bytes last put on the socket, to compare this tick's against.
    last: Vec<u8>,
    /// When that was. `None` until the first send, which therefore always happens.
    at: Option<Instant>,
}

impl Continuous {
    /// Put this tick's intents on the socket, unless they are the ones already there.
    ///
    /// One write for the whole frame: the calls describe a single instant, and a peer that
    /// read half of one would be acting on a head pose without the velocity that came with
    /// it. `robotd` splits the buffer back into lines on its own read.
    fn send(
        &mut self,
        stream: &mut UnixStream,
        calls: &[proto::Call],
        now: Instant,
    ) -> std::io::Result<()> {
        self.line.clear();
        for call in calls {
            serde_json::to_writer(&mut self.line, &proto::Request::notify(call))?;
            self.line.push(b'\n');
        }

        if self.line == self.last && self.may_hold(calls, now) {
            return Ok(());
        }

        stream.write_all(&self.line)?;
        stream.flush()?;
        // Swapped rather than cloned: the buffer this displaces becomes next tick's
        // scratch, so a steady state allocates nothing at all.
        std::mem::swap(&mut self.last, &mut self.line);
        self.at = Some(now);
        Ok(())
    }

    /// Whether an unchanged frame may be left unsent this tick.
    ///
    /// Only while it asks for no velocity. The deadman zeroes the twist and nothing else, so
    /// on a frame that already commands zero, letting it fire changes nothing about what the
    /// robot does — and on a frame that commands motion it would stop a robot whose stick is
    /// still held. That is the whole of the argument, and it holds whatever `deadman_ms` is
    /// set to.
    ///
    /// A held stick therefore keeps sending at the full rate. That is the case where the
    /// robot is walking and the daemon has something to say; this is about the one where it
    /// is not and does not.
    fn may_hold(&self, calls: &[proto::Call], now: Instant) -> bool {
        let asks_for_motion = calls.iter().any(|call| match call {
            proto::Call::RobotMove(p) => p.vx != 0.0 || p.vy != 0.0 || p.vyaw != 0.0,
            _ => false,
        });
        !asks_for_motion && self.at.is_some_and(|at| now.duration_since(at) < HEARTBEAT)
    }
}

/// Send a discrete intent and read its answer.
///
/// Answered, unlike the continuous ones, because "refused, and here is why" is a real
/// outcome — a skill with no policy loaded, a sound with no bank — and a client that
/// ignored it would leave the operator wondering why nothing happened.
fn request(
    stream: &mut UnixStream,
    next_id: &mut u64,
    call: &proto::Call,
) -> std::io::Result<Option<proto::Response>> {
    request_as(stream, next_id, call, true)
}

/// [`request`], saying whether a refusal is one the pad asked for and so belongs in the UDP pad's
/// report (`udp::note_refusal`).
fn request_as(
    stream: &mut UnixStream,
    next_id: &mut u64,
    call: &proto::Call,
    from_the_pad: bool,
) -> std::io::Result<Option<proto::Response>> {
    let id = proto::Id::Number(*next_id);
    *next_id += 1;
    let mut line = serde_json::to_vec(&proto::Request::call(id.clone(), call))?;
    line.push(b'\n');
    stream.write_all(&line)?;
    stream.flush()?;

    // One line per request, in order, on a connection nothing else uses.
    let mut reader = BufReader::new(stream.try_clone()?);
    let mut answer = String::new();
    if reader.read_line(&mut answer)? == 0 {
        return Err(std::io::Error::new(
            std::io::ErrorKind::UnexpectedEof,
            "robotd closed the intent socket",
        ));
    }

    match serde_json::from_str::<proto::Response>(&answer) {
        Ok(response) => {
            if response.id.as_ref() != Some(&id) {
                return Err(std::io::Error::new(
                    std::io::ErrorKind::InvalidData,
                    "robotd answered a different intent request",
                ));
            }
            if let Some(error) = &response.error {
                tracing::warn!(code = error.code, message = %error.message, "refused");
                if from_the_pad {
                    udp::note_refusal(call.method(), error.message.clone());
                }
            } else if let Ok(result) = response.result_as::<proto::IntentResult>()
                && !result.accepted
            {
                tracing::warn!(reason = ?result.reason, "not accepted");
                if from_the_pad {
                    udp::note_refusal(
                        call.method(),
                        result.reason.unwrap_or_else(|| "not accepted".to_owned()),
                    );
                }
            }
            Ok(Some(response))
        }
        Err(e) => {
            tracing::warn!(error = %e, raw = %answer.trim(), "unparsable answer");
            Err(std::io::Error::new(std::io::ErrorKind::InvalidData, e))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Read;

    /// The 1104 card's `ExecStart=` as written in `padd.service.d/zzzz-replica-padd.conf`.
    const CARD_1104_ARGV: [&str; 9] = [
        "/opt/robot/feetech-ft5-r5/padd",
        "--socket",
        "/run/robotd.sock",
        "--config",
        "/etc/robot/feetech-ft5/robotd.toml",
        "--max-head",
        "2.5",
        "--input-settings",
        "/etc/robot/feetech-ft5/pad-settings.json",
    ];

    /// The card's own files, copied byte for byte into `test-data/card-1104/`.
    fn card_1104(name: &str) -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../test-data/card-1104")
            .join(name)
    }

    const CARD_1104_PAD: [(&str, Button, &str); 5] = [
        ("a", Button::South, "ground_pick"),
        ("x", Button::West, "roulade"),
        ("lb", Button::LeftTrigger, "kick_left"),
        ("rb", Button::RightTrigger, "kick_right"),
        ("dpad_down", Button::DPadDown, "sit_toggle"),
    ];

    #[test]
    fn the_1104_card_start_command_parses_verbatim() {
        let args = Args::try_parse_from(CARD_1104_ARGV).expect("the card's ExecStart");
        assert_eq!(args.socket, Path::new("/run/robotd.sock"));
        assert_eq!(args.config, Path::new("/etc/robot/feetech-ft5/robotd.toml"));
        assert_eq!(args.max_head, 2.5);
        assert_eq!(
            args.input_settings.as_deref(),
            Some(Path::new("/etc/robot/feetech-ft5/pad-settings.json"))
        );
        // Left at their defaults on the card, and read there by Studio, duck-echo and the
        // controller bundle's health check.
        assert_eq!(args.tap_socket, Path::new("/run/padd/pad.sock"));
        assert_eq!(args.mapping_socket, Path::new("/run/padd/mapping.sock"));
        assert_eq!(args.mapping_state_dir, Path::new("/var/lib/padd"));
        assert_eq!(
            args.tap_socket.with_file_name("input-settings.json"),
            Path::new("/run/padd/input-settings.json")
        );
        assert_eq!(
            (
                args.hz,
                args.deadzone,
                args.max_linear,
                args.max_linear_backward,
                args.max_angular
            ),
            (50, 0.1, 0.3, 0.3, 1.5)
        );
    }

    #[test]
    fn the_1104_card_files_load_through_the_startup_path() {
        let dir = tempfile::tempdir().unwrap();
        let settings = card_1104("pad-settings.json");
        // The card's command with only its two files pointed at the copies here, and the tap
        // somewhere writable so the read-back lands beside it as it does in /run/padd.
        let mut argv: Vec<std::ffi::OsString> = CARD_1104_ARGV.iter().map(Into::into).collect();
        argv[4] = card_1104("robotd.toml").into();
        argv[8] = settings.clone().into();
        argv.extend(["--tap-socket".into(), dir.path().join("pad.sock").into()]);
        let args = Args::try_parse_from(argv).unwrap();

        let (bindings, imu_head, netpad, autonomous) =
            read_configuration(&args.config).expect("the card's robotd.toml starts padd-feetech");
        // The card has no `[autonomous]`: the duck on its own is off, and the pad's idle time
        // is the official default.
        assert_eq!(autonomous, robotd_params::AutonomousParams::default());
        assert_eq!(bindings.profile, robotd_params::PadProfile::Feetech);
        for (key, button, skill) in CARD_1104_PAD {
            assert_eq!(bindings.skill(key), Some(skill), "{key}");
            assert_eq!(skill_button(button), Some(key));
            let Some(proto::Call::RobotDo(call)) = skill_call(&bindings, key) else {
                panic!("{key} is a skill intent")
            };
            assert_eq!(call.skill, skill);
        }
        assert!(!imu_head.enabled);
        assert_eq!(
            (netpad.enabled, netpad.port, netpad.timeout_ms),
            (false, 4210, 250)
        );

        let mut limits = live_input_limits(&args);
        limits.poll(Instant::now());
        assert_eq!(
            limits.settings,
            input_settings::Settings {
                mouth_percent: 100.0,
                head_rad: 2.5
            }
        );
        let ack: serde_json::Value = serde_json::from_str(
            &std::fs::read_to_string(dir.path().join("input-settings.json")).unwrap(),
        )
        .unwrap();
        assert_eq!(ack["pid"], std::process::id());
        assert_eq!(ack["path"], settings.to_str().unwrap());
        assert_eq!(
            ack["settings"],
            serde_json::json!({"mouth_percent": 100.0, "head_rad": 2.5})
        );

        // The once-a-second reload of the unchanged file is the same five.
        let mut reloaded =
            robotd_params::PadBindings::defaults(robotd_params::PadProfile::Official);
        let mut imu = imu_head;
        assert!(reload_bindings(
            &args.config,
            &mut reloaded,
            &mut imu,
            &mut robotd_params::AutonomousParams::default()
        ));
        assert_eq!(reloaded, bindings);
    }

    /// The card's five equal the Feetech defaults, so prove the quoted `["pad"]` table is what is
    /// read: the same file with every value renamed must come back renamed.
    #[test]
    fn the_1104_card_pad_table_is_read_not_defaulted() {
        let text = std::fs::read_to_string(card_1104("robotd.toml")).unwrap();
        let mut edited = text.clone();
        for (key, _, skill) in CARD_1104_PAD {
            let line = format!("\"{key}\" = \"{skill}\"");
            assert_eq!(text.matches(&line).count(), 1, "{line}");
            edited = edited.replace(&line, &format!("\"{key}\" = \"card_{key}\""));
        }
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("robotd.toml");
        std::fs::write(&path, edited).unwrap();
        let (bindings, _, _, _) = read_configuration(&path).unwrap();
        for (key, button, _) in CARD_1104_PAD {
            let expected = format!("card_{key}");
            assert_eq!(bindings.skill(key), Some(expected.as_str()));
            let Some(proto::Call::RobotDo(call)) =
                skill_call(&bindings, skill_button(button).unwrap())
            else {
                panic!("{key} is a skill intent")
            };
            assert_eq!(call.skill, expected);
        }
    }

    /// With no pad the loop still answers the mapping socket between sleeps. Even a begin that
    /// spends the 300 ms robot proof must answer inside the 0.8 s Studio and the bundle wait.
    #[test]
    fn no_pad_wait_keeps_the_mapping_socket_inside_its_client_deadline() {
        for pause in [IDLE_POLL, loss::PAD_LOST_POLL] {
            assert!(pause.min(MAPPING_IDLE_POLL) <= Duration::from_millis(100));
        }
        assert!(
            MAPPING_IDLE_POLL + Duration::from_millis(300) < Duration::from_millis(800),
            "wait + robot proof"
        );
    }

    /// A missing, invalid or non-Feetech file is still an error to the reader — a reload keeps
    /// the last valid bindings on it — but at start, as on the 1104 `padd`, it is not a reason
    /// to run without a pad: the Feetech defaults, the IMU head switch off, the UDP pad off.
    #[test]
    fn startup_falls_back_to_feetech_defaults_on_a_missing_or_invalid_config() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("robotd.toml");
        let defaults = (
            robotd_params::PadBindings::defaults(robotd_params::PadProfile::Feetech),
            robotd_params::PadImuHeadControlParams::default(),
            robotd_params::NetpadParams::default(),
            robotd_params::AutonomousParams::default(),
        );
        assert!(!defaults.2.enabled, "the fallback never opens the UDP pad");
        assert!(read_configuration(&path).is_err());
        assert_eq!(startup_configuration(&path), defaults);
        for text in [
            "",
            "[bus]\nprotocol = \"dynamixel\"\n",
            "[bus]\nprotocol = \"feetech\"\n[pad]\na = 7\n",
        ] {
            std::fs::write(&path, text).unwrap();
            assert!(read_configuration(&path).is_err(), "{text}");
            assert_eq!(startup_configuration(&path), defaults, "{text}");
        }

        // A valid file is used as written, not replaced by the defaults.
        std::fs::write(
            &path,
            "[bus]\nprotocol = \"feetech\"\n[pad]\nx = \"custom\"\n",
        )
        .unwrap();
        let (bindings, _, _, _) = startup_configuration(&path);
        assert_eq!(bindings.skill("x"), Some("custom"));
        assert_ne!(bindings, defaults.0);
    }

    #[test]
    fn bad_or_changed_profile_reload_keeps_bindings_and_the_held_release_gate() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("robotd.toml");
        std::fs::write(
            &path,
            "[bus]\nprotocol = \"feetech\"\n[pad]\nx = \"custom\"\n",
        )
        .unwrap();
        let (mut bindings, mut imu, netpad, mut autonomous) = read_configuration(&path).unwrap();
        assert_eq!(netpad.timeout_ms, 250);
        let previous = bindings.clone();
        let mut input = PadInput {
            buttons: ReleaseGate::baseline(|b| b == Button::West),
            ..Default::default()
        };
        for text in [
            "[bus]\nprotocol = \"dynamixel\"\n",
            "[bus]\nprotocol = \"feetech\"\n[pad]\nx = 7\n",
        ] {
            std::fs::write(&path, text).unwrap();
            assert!(!reload_bindings(
                &path,
                &mut bindings,
                &mut imu,
                &mut autonomous
            ));
            assert_eq!(bindings, previous);
            assert!(!input.buttons.allows(Button::West));
        }
        std::fs::write(&path, "[bus]\nprotocol = \"feetech\"\n[pad]\na = \"\"\nx = \"new\"\ndpad_down = \"sit_toggle\"\n").unwrap();
        assert!(reload_bindings(
            &path,
            &mut bindings,
            &mut imu,
            &mut autonomous
        ));
        assert_eq!(bindings.a, "");
        assert_eq!(bindings.x, "new");
        assert_eq!(bindings.skill("b"), None);
        assert!(!input.buttons.allows(Button::West));
        assert!(!input.buttons.release(Button::West));
        assert!(input.buttons.allows(Button::West));
    }

    #[test]
    fn a_home_error_reply_cannot_latch_up_even_if_it_also_carries_a_result() {
        for ambiguous in [false, true] {
            let (mut ours, mut theirs) = UnixStream::pair().unwrap();
            set_robot_timeouts(&ours).unwrap();
            let peer = std::thread::spawn(move || {
                let mut line = String::new();
                BufReader::new(theirs.try_clone().unwrap())
                    .read_line(&mut line)
                    .unwrap();
                let request: proto::Request = serde_json::from_str(&line).unwrap();
                let mut response = proto::Response::err(
                    request.id,
                    proto::Error::new(proto::code::PERMISSION_DENIED, "HOME refused"),
                );
                if ambiguous {
                    response.result = Some(serde_json::json!({"accepted":true}));
                }
                writeln!(theirs, "{}", serde_json::to_string(&response).unwrap()).unwrap();
            });
            let answer = request(&mut ours, &mut 1, &proto::Call::RobotInit).unwrap();
            let mut input = PadInput::default();
            input.up = intent_accepted(answer.as_ref());
            peer.join().unwrap();
            assert!(
                !input.up,
                "an RPC error must never turn the next Start into policy-enable"
            );
        }
    }

    #[test]
    fn only_the_five_legacy_skill_buttons_create_do_intents() {
        let bindings = robotd_params::PadBindings::defaults(robotd_params::PadProfile::Feetech);
        for (button, expected) in [
            (Button::South, "ground_pick"),
            (Button::West, "roulade"),
            (Button::LeftTrigger, "kick_left"),
            (Button::RightTrigger, "kick_right"),
            (Button::DPadDown, "sit_toggle"),
        ] {
            let key = skill_button(button).unwrap();
            let proto::Call::RobotDo(call) = skill_call(&bindings, key).unwrap() else {
                panic!("skill intent")
            };
            assert_eq!(call.skill, expected);
        }
        for reserved in [
            Button::North,
            Button::East,
            Button::Start,
            Button::Select,
            Button::DPadUp,
            Button::DPadLeft,
            Button::DPadRight,
            Button::LeftThumb,
            Button::LeftTrigger2,
            Button::RightTrigger2,
        ] {
            assert!(skill_button(reserved).is_none(), "{reserved:?}");
        }
        let mut off = bindings;
        off.a.clear();
        assert!(skill_call(&off, "a").is_none());
        assert!(skill_call(&off, "b").is_none());
    }

    #[test]
    fn legacy_cli_limits_and_shared_imu_defaults_are_explicit() {
        let args = Args::try_parse_from(["padd-feetech"]).unwrap();
        assert_eq!((args.hz, args.deadzone), (50, 0.1));
        assert_eq!(
            (
                args.max_linear,
                args.max_linear_backward,
                args.max_angular,
                args.max_head
            ),
            (0.3, 0.3, 1.5, 2.5)
        );
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("robotd.toml");
        std::fs::write(&path, "[bus]\nprotocol = \"feetech\"\n").unwrap();
        let (_, imu, _, _) = read_configuration(&path).unwrap();
        assert!(!imu.enabled);
        assert_eq!(imu.gain, 1.0);
        for section in ["imu_head", "pad_imu_head_control"] {
            std::fs::write(
                &path,
                format!("[bus]\nprotocol = \"feetech\"\n[{section}]\nenabled = true\ngain = 0.5\n"),
            )
            .unwrap();
            let (_, imu, _, _) = read_configuration(&path).unwrap();
            assert!(imu.enabled);
            assert_eq!(imu.gain, 0.5);
        }
        let live = input_settings::Live::new(None, dir.path().join("readback.json"), args.max_head);
        assert_eq!(live.settings.mouth_percent, 100.0);
        assert_eq!(live.settings.head_rad, 2.5);
    }

    #[test]
    fn walk_and_roller_sticks_keep_the_legacy_speeds_and_signs() {
        let args = Args::try_parse_from(["padd-feetech"]).unwrap();
        let limits = input_settings::Settings {
            mouth_percent: 100.0,
            head_rad: 2.5,
        };
        let mut frame = Vec::new();
        for (roller, axes, expected) in [
            (false, [1.0, -1.0, 1.0, 0.0], [-0.3, -0.3, -1.5]),
            (true, [1.0, 1.0, 1.0, 0.0], [0.6, 0.0, -0.3]),
            (true, [0.0, -1.0, -1.0, 0.0], [-0.5, 0.0, 0.3]),
        ] {
            stick_frame(&mut frame, Mode::Drive, roller, &args, limits, axes);
            assert_eq!(frame.len(), 1);
            let proto::Call::RobotMove(call) = &frame[0] else {
                panic!("drive intent")
            };
            assert_eq!([call.vx, call.vy, call.vyaw], expected);
        }
    }

    #[test]
    fn head_and_body_pose_stop_walking_and_keep_the_source_axes() {
        let args = Args::try_parse_from(["padd-feetech"]).unwrap();
        let limits = input_settings::Settings {
            mouth_percent: 20.0,
            head_rad: 0.5,
        };
        let mut frame = Vec::new();
        stick_frame(&mut frame, Mode::Head, false, &args, limits, [0.5; 4]);
        let proto::Call::RobotMove(stop) = &frame[0] else {
            panic!("stop intent")
        };
        assert_eq!([stop.vx, stop.vy, stop.vyaw], [0.0; 3]);
        let proto::Call::RobotHead(head) = &frame[1] else {
            panic!("head intent")
        };
        assert_eq!(
            [
                head.neck_pitch,
                head.head_pitch,
                head.head_yaw,
                head.head_roll
            ],
            [0.25, -0.25, -0.25, 0.25]
        );
        stick_frame(
            &mut frame,
            Mode::BodyPose,
            false,
            &args,
            limits,
            [0.9, -1.0, 0.5, -0.5],
        );
        assert_eq!(frame.len(), 2);
        let proto::Call::RobotMove(stop) = &frame[0] else {
            panic!("stop intent")
        };
        assert_eq!([stop.vx, stop.vy, stop.vyaw], [0.0; 3]);
        let proto::Call::RobotPose(body) = &frame[1] else {
            panic!("body intent")
        };
        assert_eq!([body.z, body.pitch, body.roll], [-0.025, -0.1309, 0.1309]);
        assert!(body.active);
        stick_frame(
            &mut frame,
            Mode::BodyPose,
            false,
            &args,
            limits,
            [0.0, 1.0, 0.0, 0.0],
        );
        let proto::Call::RobotPose(body) = &frame[1] else {
            panic!("body intent")
        };
        assert_eq!(body.z, 0.010);
    }

    #[test]
    fn up_and_left_holds_wait_three_and_two_seconds_and_fire_once() {
        assert_eq!(MODE_HOLD, Duration::from_secs(3));
        assert_eq!(ROLLER_ACTION_HOLD, Duration::from_secs(2));
        for threshold in [MODE_HOLD, ROLLER_ACTION_HOLD] {
            let (mut since, mut sent) = (None, false);
            let now = Instant::now();
            assert!(!held_once(
                true, true, &mut since, &mut sent, now, threshold
            ));
            assert!(!held_once(
                true,
                true,
                &mut since,
                &mut sent,
                now + threshold - Duration::from_millis(1),
                threshold
            ));
            assert!(!held_once(
                true,
                false,
                &mut since,
                &mut sent,
                now + threshold,
                threshold
            ));
            assert!(held_once(
                true,
                true,
                &mut since,
                &mut sent,
                now + threshold,
                threshold
            ));
            assert!(!held_once(
                true,
                true,
                &mut since,
                &mut sent,
                now + Duration::from_secs(10),
                threshold
            ));
            assert!(!held_once(
                false,
                true,
                &mut since,
                &mut sent,
                now + Duration::from_secs(11),
                threshold
            ));
            assert!(since.is_none() && !sent);
            assert!(!held_once(
                true,
                true,
                &mut since,
                &mut sent,
                now + Duration::from_secs(12),
                threshold
            ));
        }
    }

    /// A socket pair standing in for `robotd`, and what came out of it.
    ///
    /// Non-blocking on the reading end so a test can assert that *nothing* was sent, which
    /// is the assertion most of these are making.
    fn socket() -> (UnixStream, UnixStream) {
        let (ours, theirs) = UnixStream::pair().expect("a socket pair");
        theirs.set_nonblocking(true).expect("non-blocking");
        (ours, theirs)
    }

    fn drain(stream: &mut UnixStream) -> String {
        let mut buffer = Vec::new();
        let mut chunk = [0u8; 4096];
        while let Ok(n) = stream.read(&mut chunk) {
            if n == 0 {
                break;
            }
            buffer.extend_from_slice(&chunk[..n]);
        }
        String::from_utf8(buffer).expect("utf-8")
    }

    fn moving() -> Vec<proto::Call> {
        vec![proto::Call::RobotMove(proto::MoveParams {
            vx: 0.2,
            vy: 0.0,
            vyaw: 0.0,
        })]
    }

    fn still() -> Vec<proto::Call> {
        vec![proto::Call::RobotMove(proto::MoveParams::default())]
    }

    #[test]
    fn grabbed_gamesir_raw_node_cannot_hide_the_mapped_xbox() {
        let pads = [
            (0, "GameSir-Nova 2 Lite"),
            (1, "Microduck R17 Web Xbox"),
            (2, "Xbox 360 Controller (GameSir Nova 2 Lite)"),
        ];
        assert_eq!(
            preferred_pad(pads.into_iter().map(|(id, name)| (id, pad_priority(name)))),
            Some(2)
        );
        assert_eq!(
            preferred_pad([(0, pad_priority("GameSir-Nova 2 Lite"))].into_iter()),
            None,
            "a bridge not ready yet must not give control to its grabbed source"
        );
        // Only the precise bridged model is excluded. Native pads keep their original
        // enumeration order; a different GameSir still works without this bridge.
        let native = ["Xbox Wireless Controller", "GameSir Other", "DualSense"];
        assert_eq!(
            preferred_pad(
                native
                    .into_iter()
                    .enumerate()
                    .map(|(id, name)| (id, pad_priority(name)))
            ),
            Some(0)
        );
        assert_eq!(pad_priority("GameSir Other"), Some(1));
    }

    /// The UDP pad's reconnect, as the loop wires it: Select held in the datagram that starts the
    /// session and let go before the first take must not reach Select's emergency stop — the same
    /// rule the Bluetooth pad's baseline enforces.
    #[test]
    fn a_udp_select_released_before_the_first_take_does_not_relax() {
        use udp::receiver::Receiver;
        use udp::wire::{Buttons, Packet};
        let mut rx = Receiver::new(Duration::from_millis(250));
        let (t, peer) = (Instant::now(), "10.0.0.2:5000".parse().unwrap());
        let datagram = |seq, held| Packet::from_axes(seq, 0, [0.0; 4], [0.0; 2], held).encode();
        rx.on_datagram(t, peer, &datagram(1, Buttons::SELECT));
        rx.on_datagram(
            t + Duration::from_millis(100),
            peer,
            &datagram(2, Buttons::NONE),
        );
        let frame = rx.take().unwrap();
        assert!(frame.new_session);
        let mut gate = ReleaseGate::baseline(|button| frame.was_pressed(button));
        let mut select_released = false;
        for edge in frame.pad_edges() {
            if let PadEdge::Released(button) = edge
                && gate.release(button)
                && button == Button::Select
            {
                select_released = true;
            }
        }
        assert!(
            !select_released,
            "an inherited Select release is not a stop"
        );
        assert!(gate.allows(Button::Select), "and the next press is armed");
    }

    #[test]
    fn radio_reconnect_cannot_keep_head_or_body_mode_or_skip_explicit_home() {
        let now = Instant::now();
        for mode in [Mode::Head, Mode::BodyPose] {
            let mut input = PadInput {
                mode,
                imu_head: PadImuHead::Following {
                    reference: [1.0, 0.0, 0.0, 0.0],
                },
                dpad_up_held_since: Some(now),
                mode_switch_sent: true,
                dpad_left_held_since: Some(now),
                roller_action_switch_sent: true,
                prev_rt: 0.9,
                prev_lt: 0.9,
                up: true,
                ..Default::default()
            };
            input.select.tick(true, false, now);
            input.reset();
            assert_eq!(
                input.mode,
                Mode::Drive,
                "the sticks must drive after reconnect"
            );
            assert_eq!(input.imu_head, PadImuHead::Off);
            assert!(!input.up, "the next Start must explicitly request HOME");
            assert!(input.dpad_up_held_since.is_none());
            assert!(!input.mode_switch_sent);
            assert!(input.dpad_left_held_since.is_none());
            assert!(!input.roller_action_switch_sent);
            assert_eq!((input.prev_rt, input.prev_lt), (0.0, 0.0));
            assert_eq!(input.pose_reset_pending, mode == Mode::BodyPose);
            assert_eq!(
                input
                    .select
                    .tick(true, false, now + SHUTDOWN_HOLD + Duration::from_secs(1)),
                SelectAction::Nothing,
                "a new session must not inherit an old shutdown hold"
            );
            // Resetting again while no device is present must preserve the one pending
            // body-pose release until there is a new connection to send it on.
            input.reset();
            assert_eq!(input.pose_reset_pending, mode == Mode::BodyPose);
        }
    }

    #[test]
    fn inherited_buttons_wait_for_release_and_select_release_does_not_relax() {
        let mut input = PadInput {
            buttons: ReleaseGate::baseline(|button| {
                matches!(
                    button,
                    Button::Start | Button::Select | Button::DPadUp | Button::West
                )
            }),
            ..Default::default()
        };
        let at = Instant::now();
        // These are the same gates used by the event dispatch and the three held
        // paths. Waiting indefinitely must never restart a shutdown/mode/skill.
        for elapsed in [0, 2, 3, 60] {
            assert!(!input.buttons.allows(Button::Start));
            assert!(!input.buttons.allows(Button::DPadUp));
            assert!(!input.buttons.allows(Button::West));
            let select_pressed = input.buttons.allows(Button::Select);
            assert_eq!(
                input
                    .select
                    .tick(select_pressed, false, at + Duration::from_secs(elapsed)),
                SelectAction::Nothing
            );
        }
        let released = input.buttons.release(Button::Select);
        assert!(!released, "the baseline release only arms Select");
        assert_eq!(
            input
                .select
                .tick(false, released, at + Duration::from_secs(61)),
            SelectAction::Nothing
        );
        for button in [Button::Start, Button::DPadUp, Button::West] {
            assert!(!input.buttons.release(button));
            assert!(
                input.buttons.allows(button),
                "a new deliberate press is now armed"
            );
        }
        assert_eq!(
            input.select.tick(true, false, at + Duration::from_secs(62)),
            SelectAction::Nothing
        );
        let released = input.buttons.release(Button::Select);
        assert!(released);
        assert_eq!(
            input
                .select
                .tick(false, released, at + Duration::from_secs(62)),
            SelectAction::Relax
        );
    }

    #[test]
    fn neutral_web_attachment_preserves_the_first_deliberate_start_press() {
        // webpad.py creates a neutral Xbox and delays its pending first input until
        // tap.watch acknowledges it. The baseline precedes that acknowledgement.
        let buttons = ReleaseGate::baseline(|_| false);
        assert!(
            buttons.allows(Button::Start),
            "the first web Start must reach robot.init"
        );
        assert!(buttons.allows(Button::Select));
        assert!(buttons.allows(Button::West));
        assert!(buttons.allows(Button::DPadUp));
    }

    #[test]
    fn refused_home_does_not_make_the_next_start_enable_the_policy() {
        let (mut ours, mut theirs) = UnixStream::pair().unwrap();
        let server = std::thread::spawn(move || {
            let mut reader = BufReader::new(theirs.try_clone().unwrap());
            for result in [
                proto::IntentResult::refused("first sensor frame pending"),
                proto::IntentResult::accepted(),
            ] {
                let mut line = String::new();
                reader.read_line(&mut line).unwrap();
                let call: proto::Request = serde_json::from_str(&line).unwrap();
                assert_eq!(call.method, proto::method::ROBOT_INIT);
                let response = proto::Response::ok(call.id, &result);
                writeln!(theirs, "{}", serde_json::to_string(&response).unwrap()).unwrap();
            }
        });
        let mut next_id = 1;
        let mut input = PadInput::default();
        for expected in [false, true] {
            assert!(
                !input.up,
                "a refused HOME must leave the next Start on robot.init"
            );
            let answer = request(&mut ours, &mut next_id, &proto::Call::RobotInit).unwrap();
            input.up = intent_accepted(answer.as_ref());
            assert_eq!(input.up, expected);
        }
        assert!(!intent_accepted(None));
        server.join().unwrap();
    }

    #[test]
    fn key_settings_live_beside_pad_settings_and_report_in_run_padd() {
        let args = Args::try_parse_from(CARD_1104_ARGV).unwrap();
        assert_eq!(
            key_settings_path(&args),
            Path::new("/etc/robot/feetech-ft5/pad-keys.json")
        );
        assert_eq!(
            args.tap_socket.with_file_name(keymap::STATE_NAME),
            Path::new("/run/padd/pad-keys.json")
        );
        assert_eq!(
            args.tap_socket.with_file_name(keymap::REQUESTS_NAME),
            Path::new("/run/padd/pad-requests.json")
        );
        // The card's robotd.toml with no key settings file: the five keys as before.
        let text = std::fs::read_to_string(card_1104("robotd.toml")).unwrap();
        let bindings = robotd_params::PadBindings::from_text(
            &card_1104("robotd.toml"),
            &text,
            Some(robotd_params::PadProfile::Feetech),
        )
        .unwrap();
        let dir = tempfile::tempdir().unwrap();
        let (cfg, source, error) = keymap::load(&dir.path().join("pad-keys.json"), &bindings);
        assert_eq!((source, error), (keymap::Source::Legacy, None));
        for (key, button, skill) in CARD_1104_PAD {
            let k = key_of_button(button).unwrap();
            assert_eq!(
                cfg.single(k),
                Some(&keymap::Function::Do(skill.into())),
                "{key}"
            );
        }
        // Start and Select are no key settings' key, whatever a file says.
        assert_eq!(key_of_button(Button::Start), None);
        assert_eq!(key_of_button(Button::Select), None);
        assert_eq!(key_of_button(Button::Mode), None);
        assert_eq!(key_of_button(Button::RightThumb), keymap::key_index("r3"));
        assert!(CONTROL_BUTTONS.contains(&Button::RightThumb));
    }

    #[test]
    fn key_test_lease_is_strict_and_expires() {
        let now = Instant::now();
        let mut until = None;
        let r = key_test_request(
            &serde_json::json!({"op":"key_test","on":true}),
            &mut until,
            now,
        );
        assert_eq!(r["ok"], true);
        assert_eq!(until, Some(now + KEY_TEST_LEASE));
        let r = key_test_request(
            &serde_json::json!({"op":"key_test","on":false}),
            &mut until,
            now,
        );
        assert_eq!((r["ok"].as_bool(), until), (Some(true), None));
        for bad in [
            serde_json::json!({"op":"key_test"}),
            serde_json::json!({"op":"key_test","on":"yes"}),
            serde_json::json!({"op":"key_test","on":true,"extra":1}),
        ] {
            let mut until = None;
            assert_eq!(
                key_test_request(&bad, &mut until, now)["ok"],
                false,
                "{bad}"
            );
            assert_eq!(until, None);
        }
    }

    #[test]
    fn slow_halves_the_walk_and_a_head_axis_rides_along_while_driving() {
        let args = Args::try_parse_from(["padd-feetech"]).unwrap();
        let limits = input_settings::Settings {
            mouth_percent: 100.0,
            head_rad: 2.5,
        };
        let mut cfg = keymap::Config::factory();
        cfg.sticks[3].use_ = "head_pitch".into();
        let mut frame = Vec::new();
        stick_frame_keys(
            &mut frame,
            Mode::Drive,
            false,
            &args,
            limits,
            [0.0, 1.0, 0.5, 0.4],
            &cfg,
            true,
        );
        let proto::Call::RobotMove(m) = &frame[0] else {
            panic!("move first")
        };
        assert!((m.vx - 0.15).abs() < 1e-9 && (m.vyaw + 0.375).abs() < 1e-9);
        let proto::Call::RobotHead(h) = &frame[1] else {
            panic!("then the head")
        };
        assert!((h.head_pitch + 1.0).abs() < 1e-9);
        // The factory sticks send no head while walking (as before).
        stick_frame(
            &mut frame,
            Mode::Drive,
            false,
            &args,
            limits,
            [0.0, 1.0, 0.0, 0.4],
        );
        assert_eq!(frame.len(), 1);
    }

    #[test]
    fn a_studio_toggle_becomes_a_numbered_request_and_a_laser_toggle_beeps() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("pad-requests.json");
        let (mut ours, mut theirs) = UnixStream::pair().unwrap();
        let server = std::thread::spawn(move || {
            let mut reader = BufReader::new(theirs.try_clone().unwrap());
            let mut seen = Vec::new();
            for answer in [
                serde_json::json!({"mode":"walk","laser":true}),
                serde_json::json!({"accepted":true}),
                serde_json::json!({"mode":"walk"}),
                serde_json::json!({"accepted":false,"reason":"no camera"}),
            ] {
                let mut line = String::new();
                reader.read_line(&mut line).unwrap();
                let call: proto::Request = serde_json::from_str(&line).unwrap();
                seen.push((call.method.clone(), call.params.clone()));
                let response = proto::Response::ok(call.id, &answer);
                writeln!(theirs, "{}", serde_json::to_string(&response).unwrap()).unwrap();
            }
            // the questioning sound of the refusal, a notification
            let mut line = String::new();
            reader.read_line(&mut line).unwrap();
            seen.push((line.contains("inquire").to_string(), None));
            seen
        });
        let mut next_id = 1;
        let mut requests = keymap::Requests::default();
        let mut beeps = Vec::new();
        let now = Instant::now();
        for name in ["follow", "chorale"] {
            run_toggle(
                &mut ours,
                &mut next_id,
                name,
                &mut requests,
                &path,
                &mut beeps,
                now,
            )
            .unwrap();
        }
        let written: serde_json::Value =
            serde_json::from_str(&std::fs::read_to_string(&path).unwrap()).unwrap();
        assert_eq!(written["requests"][1]["toggle"], "chorale");
        assert_eq!(written["requests"][1]["seq"], 2);
        assert_eq!(written["pid"], std::process::id());
        assert!(beeps.is_empty(), "Studio beeps for its own toggles");
        // Laser on → off: accepted, two beeps.
        run_toggle(
            &mut ours,
            &mut next_id,
            "laser_track",
            &mut requests,
            &path,
            &mut beeps,
            now,
        )
        .unwrap();
        assert_eq!(beeps.len(), 2);
        // Laser off → on refused: no beep, a questioning quack.
        run_toggle(
            &mut ours,
            &mut next_id,
            "laser_track",
            &mut requests,
            &path,
            &mut beeps,
            now,
        )
        .unwrap();
        assert_eq!(beeps.len(), 2);
        let seen = server.join().unwrap();
        assert_eq!(seen[1].0, proto::method::ROBOT_LASER_TRACK);
        assert_eq!(seen[1].1.as_ref().unwrap()["active"], false);
        assert_eq!(seen[3].1.as_ref().unwrap()["active"], true);
        assert_eq!(seen[4].0, "true");
    }

    #[test]
    fn restart_closing_the_socket_is_an_error_instead_of_successful_home() {
        let (mut ours, theirs) = UnixStream::pair().unwrap();
        let server = std::thread::spawn(move || {
            let mut line = String::new();
            BufReader::new(theirs).read_line(&mut line).unwrap();
            // The peer exits after receiving the request, before answering it.
        });
        let error = request(&mut ours, &mut 1, &proto::Call::RobotInit).unwrap_err();
        assert_eq!(error.kind(), std::io::ErrorKind::UnexpectedEof);
        server.join().unwrap();
    }

    #[test]
    fn stalled_robotd_is_bounded_without_a_background_poll() {
        assert_eq!(ROBOT_IO_TIMEOUT, Duration::from_secs(3));
        let (mut ours, _peer) = UnixStream::pair().unwrap();
        set_robot_timeouts(&ours).unwrap();
        assert_eq!(ours.read_timeout().unwrap(), Some(ROBOT_IO_TIMEOUT));
        assert_eq!(ours.write_timeout().unwrap(), Some(ROBOT_IO_TIMEOUT));
        ours.set_read_timeout(Some(Duration::from_millis(30)))
            .unwrap();
        let before = Instant::now();
        let error = request(&mut ours, &mut 1, &proto::Call::RobotInit).unwrap_err();
        assert!(matches!(
            error.kind(),
            std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
        ));
        assert!(before.elapsed() < Duration::from_secs(1));
    }

    #[test]
    fn malformed_or_wrong_id_reply_cannot_latch_home() {
        for reply in [
            "not-json\n",
            "{\"jsonrpc\":\"2.0\",\"id\":9,\"result\":{\"accepted\":true}}\n",
        ] {
            let (mut ours, mut theirs) = UnixStream::pair().unwrap();
            let server = std::thread::spawn(move || {
                let mut line = String::new();
                BufReader::new(theirs.try_clone().unwrap())
                    .read_line(&mut line)
                    .unwrap();
                theirs.write_all(reply.as_bytes()).unwrap();
            });
            let error = request(&mut ours, &mut 1, &proto::Call::RobotInit).unwrap_err();
            assert_eq!(error.kind(), std::io::ErrorKind::InvalidData);
            server.join().unwrap();
        }
    }

    /// The sticks are polled, so an untouched pad produces the same frame fifty times a
    /// second. Sending it fifty times is what this stops.
    #[test]
    fn an_unchanged_stationary_frame_is_not_resent() {
        let (mut ours, mut theirs) = socket();
        let mut continuous = Continuous::default();
        let at = Instant::now();

        continuous.send(&mut ours, &still(), at).expect("first");
        let first = drain(&mut theirs);
        assert!(first.contains("robot.move"), "the first frame must go out");

        for tick in 1..5 {
            let now = at + Duration::from_millis(20 * tick);
            continuous.send(&mut ours, &still(), now).expect("held");
        }
        assert_eq!(drain(&mut theirs), "", "an idle pad must say nothing");
    }

    /// **The safety property, and the reason the heartbeat needs no argument about
    /// `deadman_ms`.** A stick that is asking the robot to walk is re-sent every tick
    /// whatever the clock says, because a deadman that fires on a held stick stops a robot
    /// somebody is driving.
    #[test]
    fn a_frame_that_asks_for_motion_is_always_sent() {
        let (mut ours, mut theirs) = socket();
        let mut continuous = Continuous::default();
        let at = Instant::now();

        continuous.send(&mut ours, &moving(), at).expect("first");
        drain(&mut theirs);

        // The same bytes, one tick later — well inside the heartbeat.
        continuous
            .send(&mut ours, &moving(), at + Duration::from_millis(20))
            .expect("second");
        assert!(
            drain(&mut theirs).contains("robot.move"),
            "a held stick must keep being sent"
        );
    }

    /// The heartbeat is what keeps `robotd` from reporting a deadman on a robot that is
    /// standing still because it was asked to.
    #[test]
    fn a_stationary_frame_goes_out_again_on_the_heartbeat() {
        let (mut ours, mut theirs) = socket();
        let mut continuous = Continuous::default();
        let at = Instant::now();

        continuous.send(&mut ours, &still(), at).expect("first");
        drain(&mut theirs);

        continuous
            .send(
                &mut ours,
                &still(),
                at + HEARTBEAT - Duration::from_millis(1),
            )
            .expect("held");
        assert_eq!(drain(&mut theirs), "", "not due yet");

        continuous
            .send(&mut ours, &still(), at + HEARTBEAT)
            .expect("heartbeat");
        assert!(drain(&mut theirs).contains("robot.move"), "due");
    }

    /// A stick that moves is heard on the tick it moved, not on the next heartbeat.
    #[test]
    fn a_changed_frame_is_sent_at_once() {
        let (mut ours, mut theirs) = socket();
        let mut continuous = Continuous::default();
        let at = Instant::now();

        continuous.send(&mut ours, &still(), at).expect("first");
        drain(&mut theirs);

        continuous
            .send(&mut ours, &moving(), at + Duration::from_millis(20))
            .expect("changed");
        assert!(
            drain(&mut theirs).contains("robot.move"),
            "a stick that moved must not wait for a heartbeat"
        );
    }

    /// Head mode's two intents describe one instant and go out in one write. Split across
    /// two, a reader could act on a head pose without the velocity that came with it.
    #[test]
    fn a_two_call_frame_is_one_write_and_two_lines() {
        let (mut ours, mut theirs) = socket();
        let mut continuous = Continuous::default();
        let calls = vec![
            proto::Call::RobotMove(proto::MoveParams::default()),
            proto::Call::RobotHead(proto::HeadParams {
                neck_pitch: 0.1,
                head_pitch: 0.0,
                head_yaw: 0.0,
                head_roll: 0.0,
                alpha: None,
            }),
        ];

        continuous
            .send(&mut ours, &calls, Instant::now())
            .expect("sent");

        let sent = drain(&mut theirs);
        let lines: Vec<&str> = sent.lines().collect();
        assert_eq!(lines.len(), 2, "two intents, two lines: {sent:?}");
        assert!(lines[0].contains("robot.move"));
        assert!(lines[1].contains("robot.head"));
        assert!(sent.ends_with('\n'), "every line must be terminated");
    }

    /// A head frame carries a zero velocity, so an untouched pad in head mode holds too —
    /// which is the mode that was sending a hundred messages a second.
    #[test]
    fn an_untouched_pad_in_head_mode_holds_both_intents() {
        let (mut ours, mut theirs) = socket();
        let mut continuous = Continuous::default();
        let at = Instant::now();
        let calls = vec![
            proto::Call::RobotMove(proto::MoveParams::default()),
            proto::Call::RobotHead(proto::HeadParams::default()),
        ];

        continuous.send(&mut ours, &calls, at).expect("first");
        drain(&mut theirs);

        continuous
            .send(&mut ours, &calls, at + Duration::from_millis(20))
            .expect("held");
        assert_eq!(drain(&mut theirs), "");
    }

    /// The bug this catches: `--hz 0` used to reach `Duration::from_secs_f64(1.0 / 0.0)`, and
    /// that panics on infinity rather than giving a very long period. So a typo killed the
    /// daemon at startup with a panic instead of saying which flag was wrong.
    ///
    /// The ceiling is the same line's other half, and the worse failure of the two: a period
    /// that rounds to 0 ns leaves `checked_sub` nothing to sleep on, so the loop stops being
    /// paced and spins on robotd's socket. A panic is at least loud.
    #[test]
    fn a_rate_this_loop_cannot_run_at_is_refused_rather_than_divided_by() {
        assert!(Args::try_parse_from(["padd", "--hz", "0"]).is_err());
        assert!(Args::try_parse_from(["padd", "--hz", "1"]).is_ok());
        assert!(Args::try_parse_from(["padd", "--hz", "1000"]).is_ok());
        assert!(Args::try_parse_from(["padd", "--hz", "1001"]).is_err());
        assert!(
            Args::try_parse_from(["padd", "--hz", "4294967295"]).is_err(),
            "the top of a u32 is a 0 ns period, which is a spin loop"
        );
        assert!(
            Args::try_parse_from(["padd"]).is_ok(),
            "the default still parses"
        );
    }

    /// Y, with an IMU pad: the first press follows from where the pad is, the second holds, the
    /// third follows again **from where the pad is now** — the new reference is what beats the
    /// gyro's yaw drift, so a re-entry after a minute of drift starts the head at centre.
    #[test]
    fn y_cycles_follow_hold_follow_and_re_centres_each_time() {
        let level = [1.0, 0.0, 0.0, 0.0];
        // Yawed 30° by the time of the third press — drift, or a turn; the pad cannot tell.
        let yawed = [
            (15.0f32.to_radians()).cos(),
            0.0,
            0.0,
            (15.0f32.to_radians()).sin(),
        ];

        let following = PadImuHead::Off.on_y(level);
        assert_eq!(following, PadImuHead::Following { reference: level });
        let holding = following.on_y(yawed);
        assert_eq!(
            holding,
            PadImuHead::Holding,
            "the second press holds, whatever the pad did"
        );
        let again = holding.on_y(yawed);
        assert_eq!(
            again,
            PadImuHead::Following { reference: yawed },
            "the third follows from the pad's attitude now, not the first one"
        );
        // And that reference reads as centre.
        let head = head_from_pad(pad_imu::relative(yawed, yawed), 1.0, 2.5);
        assert!(
            head.head_yaw.abs() < 1e-4 && head.head_pitch.abs() < 1e-4,
            "{head:?}"
        );
    }

    /// The pad's tilt becomes the head's pose with the signs verified on the robot: nose up is a
    /// positive head_pitch, yaw left a positive head_yaw, rolled right a negative head_roll. Gain
    /// scales, the travel limit clamps, the neck stays put.
    #[test]
    fn the_head_follows_the_pad_with_the_sticks_signs_gain_and_limit() {
        let half = 15.0f32.to_radians();
        // 30° nose up: a rotation about +Y.
        let nose_up = [half.cos(), 0.0, half.sin(), 0.0];
        let head = head_from_pad(nose_up, 1.0, 2.5);
        assert!(
            (head.head_pitch - 30.0f64.to_radians()).abs() < 0.01,
            "{head:?}"
        );
        assert!(
            head.head_yaw.abs() < 0.01 && head.head_roll.abs() < 0.01,
            "{head:?}"
        );
        assert_eq!(head.neck_pitch, 0.0);

        // 30° rolled right (left side up): about +X. The head rolls the other sign.
        let rolled = [half.cos(), half.sin(), 0.0, 0.0];
        let head = head_from_pad(rolled, 1.0, 2.5);
        assert!(
            (head.head_roll - (-30.0f64.to_radians())).abs() < 0.01,
            "{head:?}"
        );

        // 30° yaw left: about +Z.
        let left = [half.cos(), 0.0, 0.0, half.sin()];
        let head = head_from_pad(left, 1.0, 2.5);
        assert!(
            (head.head_yaw - 30.0f64.to_radians()).abs() < 0.01,
            "{head:?}"
        );

        // Gain 2 doubles it; a limit of 0.5 rad clamps it.
        let head = head_from_pad(left, 2.0, 2.5);
        assert!(
            (head.head_yaw - 60.0f64.to_radians()).abs() < 0.01,
            "{head:?}"
        );
        let head = head_from_pad(left, 2.0, 0.5);
        assert!((head.head_yaw - 0.5).abs() < 1e-6, "{head:?}");
    }

    /// Let go and pressed again inside one tick: the release is still the stop, and the press
    /// after it is a new hold from now — two short presses are never a shutdown.
    #[test]
    fn a_release_and_re_press_inside_one_tick_is_a_stop_then_a_new_hold() {
        let t0 = Instant::now();
        let at = |ms: u64| t0 + Duration::from_millis(ms);
        let mut select = SelectButton::default();
        assert_eq!(select.tick(true, false, at(0)), SelectAction::Nothing);
        assert_eq!(select.tick(true, false, at(1_000)), SelectAction::Nothing);
        assert_eq!(select.tick(true, true, at(1_100)), SelectAction::Relax);
        for ms in (1_120..3_100).step_by(20) {
            assert_eq!(
                select.tick(true, false, at(ms)),
                SelectAction::Nothing,
                "{ms} ms: the new hold is not two seconds old"
            );
        }
        assert_eq!(select.tick(true, false, at(3_100)), SelectAction::Shutdown);

        // After a shutdown, a re-press inside one tick is not a stop: the robot is sitting down.
        assert_eq!(select.tick(true, true, at(3_200)), SelectAction::Nothing);
    }

    /// Select is read on release. A short press is the stop, on the release; a hold reaching two
    /// seconds is the shutdown, once, and the release after it is not a stop as well — the robot
    /// is sitting down and must not be dropped mid-way.
    #[test]
    fn select_stops_on_a_short_release_and_shuts_down_on_a_long_hold() {
        let t0 = Instant::now();
        let at = |ms: u64| t0 + Duration::from_millis(ms);
        let mut select = SelectButton::default();

        // Short press: down for 300 ms, then up.
        assert_eq!(select.tick(true, false, at(0)), SelectAction::Nothing);
        assert_eq!(select.tick(true, false, at(300)), SelectAction::Nothing);
        assert_eq!(select.tick(false, true, at(320)), SelectAction::Relax);
        assert_eq!(select.tick(false, false, at(340)), SelectAction::Nothing);

        // Press and release inside one tick: the state never read as down, the edge did.
        assert_eq!(select.tick(false, true, at(1_000)), SelectAction::Relax);

        // Long hold: the shutdown fires at two seconds, once, and the release is silent.
        assert_eq!(select.tick(true, false, at(2_000)), SelectAction::Nothing);
        assert_eq!(select.tick(true, false, at(3_990)), SelectAction::Nothing);
        assert_eq!(select.tick(true, false, at(4_000)), SelectAction::Shutdown);
        assert_eq!(select.tick(true, false, at(4_020)), SelectAction::Nothing);
        assert_eq!(select.tick(false, true, at(5_000)), SelectAction::Nothing);

        // And the next short press is a stop again.
        assert_eq!(select.tick(true, false, at(6_000)), SelectAction::Nothing);
        assert_eq!(select.tick(false, true, at(6_100)), SelectAction::Relax);
    }

    /// Select held when the pad drops, back three seconds later with Select still down: that
    /// is a reconnection, not a two-second hold — the hold was measured against the pad that
    /// left. Pinned both ways, because the `tick` arithmetic alone would call it a shutdown.
    #[test]
    fn a_hold_does_not_survive_the_pad_going_away() {
        let t0 = Instant::now();
        let mut select = SelectButton::default();
        assert_eq!(select.tick(true, false, t0), SelectAction::Nothing);

        select.reset();
        assert_eq!(
            select.tick(true, false, t0 + SHUTDOWN_HOLD + Duration::from_secs(1)),
            SelectAction::Nothing,
            "a hold older than the pad's absence is not a shutdown"
        );

        // Without the reset that same tick is the shutdown — the arithmetic is why the
        // reset exists.
        let mut stale = SelectButton::default();
        assert_eq!(stale.tick(true, false, t0), SelectAction::Nothing);
        assert_eq!(
            stale.tick(true, false, t0 + SHUTDOWN_HOLD + Duration::from_secs(1)),
            SelectAction::Shutdown
        );
    }

    /// The pad dropping after the shutdown does not hand the release back to the stop. The
    /// robot is already sitting down; a `Relax` here would cut torque mid-motion, which is
    /// the pairing the two actions are written to keep apart.
    #[test]
    fn a_pad_dropout_after_the_shutdown_does_not_revive_the_stop() {
        let t0 = Instant::now();
        let mut select = SelectButton::default();
        assert_eq!(select.tick(true, false, t0), SelectAction::Nothing);
        assert_eq!(
            select.tick(true, false, t0 + SHUTDOWN_HOLD),
            SelectAction::Shutdown
        );

        // Pad gone, pad back, thumb comes off.
        select.reset();
        assert_eq!(
            select.tick(false, true, t0 + SHUTDOWN_HOLD + Duration::from_secs(3)),
            SelectAction::Nothing,
            "the release after a shutdown stays silent across a dropout"
        );

        // And once that release has been seen, Select is an ordinary stop again.
        let t1 = t0 + SHUTDOWN_HOLD + Duration::from_secs(4);
        assert_eq!(select.tick(true, false, t1), SelectAction::Nothing);
        assert_eq!(
            select.tick(false, true, t1 + Duration::from_millis(100)),
            SelectAction::Relax
        );
    }
}
