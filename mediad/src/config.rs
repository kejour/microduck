//! What this daemon streams and what it looks for, out of the config file `robotd` already reads.
//!
//! `[media]` in `robotd.toml` — both layers, `/var/lib/robot` over `/etc/robot` — camera or test pattern, frame size, rate, bitrate — and
//! `[duck_detector]` beside it, which is this daemon's too because the frames are on this daemon's tee.
//! The schema, the defaults and the validation are `robotd_params`'s, which is the point: the crate
//! read here is the one `robotctl configure` writes through, so the editor cannot offer a value
//! this daemon would not understand.
//!
//! Its own module rather than four lines in `main`, for one reason: `main` is Linux-only, so
//! anything living there is not compiled — let alone tested — on the machine it is written on.

use std::path::{Path, PathBuf};

use robotd_params::Params;

/// The file, when `--config` said nothing.
pub fn default_path() -> PathBuf {
    PathBuf::from(robotd_params::DEFAULT_PATH)
}

/// Read the file, or fall back to the built-in defaults.
///
/// **A file this daemon cannot read is not a reason to have no video.** `robotd` refuses to start
/// on a broken params file — that is the loud signal, and it is the daemon whose control loop the
/// file configures. A robot in that state is already down, and its camera is how somebody looks at
/// it. So this warns, names the file, and streams the defaults rather than joining the outage.
///
/// A *missing* file is not even a warning at the default path: an unprovisioned board has none and
/// streams its camera at 720p30 like every other. A path named on the command line must exist,
/// which is `Params::load`'s own rule and the reason `explicit` is passed through.
pub fn load(path: &Path, explicit: bool) -> Params {
    match Params::load(path, explicit) {
        Ok(params) => params,
        Err(e) => {
            tracing::warn!(
                error = %e,
                path = %path.display(),
                "unusable params file; streaming the built-in defaults"
            );
            Params::default()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use robotd_params::{MediaParams, MediaSource};

    fn write(dir: &Path, text: &str) -> PathBuf {
        let path = dir.join("robotd.toml");
        std::fs::write(&path, text).expect("writes");
        path
    }

    /// The section is read, and one key set does not disturb the rest.
    #[test]
    fn a_quality_in_the_file_is_what_gets_streamed() {
        let dir = tempfile::tempdir().unwrap();
        let path = write(dir.path(), "[media]\nquality = \"360p30\"\n");
        let media = load(&path, true).media;
        assert_eq!(media.quality.size(), (640, 360));
        assert_eq!(media.quality.fps(), 30);
        assert_eq!(media.bitrate_resolved(), media.quality.default_bitrate());
        assert_eq!(
            media.source,
            MediaSource::Camera,
            "untouched keys keep their defaults"
        );
    }

    /// A robot with no file at the default path streams its camera, and says nothing about it.
    #[test]
    fn a_missing_file_streams_the_defaults() {
        let dir = tempfile::tempdir().unwrap();
        let media = load(&dir.path().join("absent.toml"), false).media;
        assert_eq!(media.quality, MediaParams::default().quality);
        assert_eq!(media.source, MediaSource::Camera);
    }

    /// The claim the doc comment makes, pinned: a params file `robotd` will not start on still
    /// leaves a camera to look at the robot with.
    #[test]
    fn a_broken_file_still_streams() {
        let dir = tempfile::tempdir().unwrap();
        let path = write(dir.path(), "[media\nquality = ");
        let media = load(&path, true).media;
        assert_eq!(media.quality, MediaParams::default().quality);
        assert_eq!(media.source, MediaSource::Camera);
    }

    /// A `[media]` section from a build that had a key this one does not is ignored key by key,
    /// not section by section — the same rule that stopped a `[chorale]` from a branch keeping a
    /// robot down. What this build *does* understand still applies.
    #[test]
    fn a_key_from_another_build_does_not_cost_the_ones_this_build_has() {
        let dir = tempfile::tempdir().unwrap();
        let path = write(
            dir.path(),
            "[media]\nquality = \"720p15\"\nchroma_subsampling = \"4:4:4\"\n",
        );
        let media = load(&path, true).media;
        assert_eq!(media.quality.fps(), 15);
    }

    /// `/etc/robot/robotd.toml` exactly as a 1104 replica card carries it: the old daemon's whole
    /// commented template, with `[media] source = "test"` the one live media key.
    fn card_1104() -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/card-1104-etc-robot-robotd.toml")
    }

    /// **The card's file is read, not replaced by the defaults.** `load` falls back to the defaults
    /// on a file it cannot use — and the default source is the camera, which on a card with no
    /// camera is a `mediad` that will not start. So `source = "test"` coming through is the proof
    /// that the old file parsed and validated, not just that something streamed.
    #[test]
    fn the_1104_card_file_is_read_as_written() {
        let path = card_1104();
        let text = std::fs::read_to_string(&path).expect("the fixture");
        let (_, ignored) = Params::parse(&text).expect("the card's file parses");
        eprintln!("keys this build ignores in the card's file: {ignored:?}");

        let params = load(&path, true);
        assert_eq!(
            params.media.source,
            MediaSource::Test,
            "the card's own source"
        );
        assert_eq!(params.media.quality, MediaParams::default().quality);
        assert_eq!(params.media.sensor, robotd_params::MediaSensor::Board);
        assert!(
            params.media.intrinsics.is_none(),
            "no [media.intrinsics] on the card"
        );
        assert!(
            params
                .duck_detector
                .models(robotd_params::detector_kind(Some("duck")).expect("duck"))
                .is_empty(),
            "[duck_detector] stays off, as on the card"
        );

        // No `[board]` on the card: read as the Zero 3W, whose camera is an IMX219 mounted a
        // quarter turn off — which is what `main` builds the sensor check and `--rotate` from.
        let board = params.board.version;
        assert_eq!(board, robotd_params::board::Board::Zero3);
        assert_eq!(robotd_params::board::Board::declared(&path), None);
        assert_eq!(board.camera_mount_degrees(), 90);
        let expected = crate::sensor::Expected::new(params.media.sensor, board, false);
        assert_eq!(expected.sensor, robotd_params::CameraSensor::Imx219);
    }

    /// The owner's layer (`/var/lib/robot/robotd.toml`) over the card's file, the way `Params::load`
    /// layers them at the default path: what Studio's camera switch writes wins, the rest is the
    /// card's.
    #[test]
    fn a_user_layer_over_the_1104_card_file_wins() {
        let dir = tempfile::tempdir().unwrap();
        let user = dir.path().join("robotd.toml");
        std::fs::write(&user, "[media]\nsource = \"camera\"\n").unwrap();
        let params = Params::load_layered(&card_1104(), &user, true).expect("layers");
        assert_eq!(params.user_layer_rejected, None);
        assert_eq!(params.media.source, MediaSource::Camera);

        // And no user layer is the card's file alone.
        let params =
            Params::load_layered(&card_1104(), &dir.path().join("absent.toml"), true).unwrap();
        assert_eq!(params.media.source, MediaSource::Test);
    }
}
