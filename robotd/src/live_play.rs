//! Replica (control.66): the two 玩法 settings that 0.23.2 reads once at startup, re-read
//! live — `[chorale] accept` (may this duck sing with others) and `[idle]` (the look-around).
//!
//! The owner's requirement, 2026-12-05: a setting changed on Studio's 玩法 page takes effect at
//! once, as `[follow]` and `[laser]` already do. Those two re-read the file from their own reader
//! threads; these two belong to the control loop, which must never parse a file or wait on a disk,
//! so a small thread does the reading the same way (`follow::reload`: look at the file's stamp once
//! a second, load the whole config only when it changed, keep what is running when it will not
//! load) and the loop picks the result up with one atomic load per tick.
//!
//! What the loop does with a change is in `main.rs`: the chorale is built the first time it is
//! allowed and switched off (its beacon withdrawn) when it is no longer; the look-around is
//! retuned in place and, switched off, fades out the way it does when the robot moves.
//!
//! `[audio] greet` is not here and cannot be: it is the hello the duck says as `robotd` comes up,
//! so a change to it is heard at the next start, whatever reads it.

use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

use arc_swap::ArcSwap;
use robotd_params::{IdleParams, Params};

/// How often the file's stamp is looked at — `follow.rs`'s `RELOAD`.
const RELOAD: Duration = Duration::from_secs(1);

/// The live part of the config.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Play {
    pub chorale_accept: bool,
    pub idle: IdleParams,
}

impl Play {
    pub fn of(params: &Params) -> Self {
        Self {
            chorale_accept: params.chorale.accept,
            idle: params.idle,
        }
    }
}

/// The settings as the file last said, shared with the reader thread.
pub struct LivePlay {
    shared: Arc<ArcSwap<Play>>,
}

impl LivePlay {
    /// Start from `initial` (what startup loaded) and follow the file at `config`.
    pub fn spawn(initial: Play, config: PathBuf) -> Self {
        let live = Self::fixed(initial);
        let shared = live.shared.clone();
        if std::thread::Builder::new()
            .name("play-reader".into())
            .spawn(move || read(&shared, &config))
            .is_err()
        {
            tracing::warn!(
                "cannot spawn the 玩法 settings reader; [chorale] accept and [idle] stay as started"
            );
        }
        live
    }

    /// No reader behind it. For the tests, and anything that runs without a file.
    pub fn fixed(initial: Play) -> Self {
        Self {
            shared: Arc::new(ArcSwap::from_pointee(initial)),
        }
    }

    /// What is in force now. One atomic load; cheap enough for every tick.
    pub fn get(&self) -> Play {
        **self.shared.load()
    }

    #[cfg(test)]
    fn set(&self, play: Play) {
        self.shared.store(Arc::new(play));
    }
}

fn read(shared: &ArcSwap<Play>, config: &std::path::Path) {
    let mut stamp = robotd_params::config_stamp(config);
    loop {
        std::thread::sleep(RELOAD);
        let now = robotd_params::config_stamp(config);
        if now == stamp {
            continue;
        }
        stamp = now;
        if let Some(next) = reload(shared, config) {
            shared.store(Arc::new(next));
        }
    }
}

/// The file's live settings when they differ from what is in force; `None` when they do not, or
/// when the file will not load (then what is running stays, and the reason is logged).
fn reload(shared: &ArcSwap<Play>, config: &std::path::Path) -> Option<Play> {
    match Params::load(config, false) {
        Ok(params) => {
            let next = Play::of(&params);
            let was = **shared.load();
            if next == was {
                return None;
            }
            if next.chorale_accept != was.chorale_accept {
                tracing::warn!(
                    accept = next.chorale_accept,
                    "玩法: [chorale] accept changed, applying"
                );
            }
            if next.idle != was.idle {
                tracing::warn!(idle = ?next.idle, "玩法: [idle] changed, applying");
            }
            Some(next)
        }
        Err(error) => {
            tracing::warn!(error = %error, "玩法: the config will not load; keeping the running [chorale] / [idle]");
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scratch(body: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "live-play-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("robotd.toml");
        std::fs::write(&path, body).unwrap();
        path
    }

    fn initial(path: &std::path::Path) -> Play {
        Play::of(&Params::load(path, false).unwrap())
    }

    #[test]
    fn a_changed_file_is_picked_up_and_an_unchanged_one_is_not() {
        let path = scratch("[chorale]\naccept = false\n");
        let start = initial(&path);
        assert!(!start.chorale_accept);
        let live = LivePlay::fixed(start);
        assert_eq!(reload(&live.shared, &path), None, "nothing changed");

        std::fs::write(
            &path,
            "[chorale]\naccept = true\n\n[idle]\nenabled = true\nafter_s = 5.0\n",
        )
        .unwrap();
        let next = reload(&live.shared, &path).expect("a change");
        assert!(next.chorale_accept);
        assert_eq!(next.idle.enabled, Some(true));
        assert!((next.idle.after_s - 5.0).abs() < 1e-9);
        live.set(next);
        assert_eq!(live.get(), next);

        // Back to the defaults: the section removed is what Studio's 玩法 page writes for "off".
        std::fs::write(&path, "").unwrap();
        let back = reload(&live.shared, &path).expect("a change back");
        assert!(!back.chorale_accept);
        assert_eq!(back.idle, start.idle);
        let _ = std::fs::remove_dir_all(path.parent().unwrap());
    }

    #[test]
    fn a_file_that_will_not_load_keeps_what_is_running() {
        let path = scratch("[chorale]\naccept = true\n");
        let live = LivePlay::fixed(initial(&path));
        std::fs::write(&path, "[chorale]\naccept = \"maybe\"\n").unwrap();
        assert_eq!(reload(&live.shared, &path), None);
        assert!(live.get().chorale_accept);
        // An [idle] the schema refuses is the same: kept.
        std::fs::write(&path, "[idle]\nafter_s = -1.0\n").unwrap();
        assert_eq!(reload(&live.shared, &path), None);
        let _ = std::fs::remove_dir_all(path.parent().unwrap());
    }

    /// The reader thread itself: a write lands within a couple of seconds, with nothing calling it.
    #[test]
    fn the_reader_thread_follows_the_file() {
        let path = scratch("");
        let live = LivePlay::spawn(initial(&path), path.clone());
        assert!(!live.get().chorale_accept);
        // A stamp is a modification time; make sure the edit lands on a later one.
        std::thread::sleep(Duration::from_millis(1100));
        std::fs::write(&path, "[chorale]\naccept = true\n").unwrap();
        let deadline = std::time::Instant::now() + Duration::from_secs(6);
        while !live.get().chorale_accept && std::time::Instant::now() < deadline {
            std::thread::sleep(Duration::from_millis(100));
        }
        assert!(live.get().chorale_accept, "picked up without a restart");
        let _ = std::fs::remove_dir_all(path.parent().unwrap());
    }
}
