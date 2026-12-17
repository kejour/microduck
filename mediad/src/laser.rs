//! Finding a laser dot in the frames already on the tee, without touching the picture.
//!
//! The prototype runtime did this with a 2 ms manual shutter, which makes a dot the only bright
//! thing in a black frame — and makes the video useless. Here the stream keeps its own
//! auto-exposure and this module only *reads* frames the tee hands out on request, so watching the
//! camera and following a laser are not alternatives.
//!
//! **What a dot looks like at normal exposure.** Not a red pixel: a red pixel is a jumper, a
//! book spine, packaging, the colour fringe a lens puts along a white shelf's edge — every one of
//! which the first version of this, "the reddest bright sample, if a few of its neighbours are red
//! too", chased (#633). A dot is a **saturated core** — the laser clips the sensor to white —
//! with a **red halo** around it, a few pixels wide and often *darker* than the floor it is on.
//! So a dot here is a core of `core_min`–`core_max` sampled pixels whose halo is:
//!
//! - **red on all four sides** of it — the test that does most of the work: a fringe is red on
//!   one side of something white, print is red beside a highlight, and no decoy in the frames
//!   this was tuned on had red all the way round;
//! - **mostly red** — at least `min_red` of the halo; and
//! - **redder than the ring beyond it**, by `min_contrast` in median V — a glint on a red object
//!   is red all round, but so is everything near it, while a dot's red stays close.
//!
//! Every answer carries the halo's colour, red share and contrast for the dot or the best
//! candidate, passed or not, because those numbers are the whole of tuning it.
//!
//! **Green** (replica control.66; `color = "green"` or `"any"`). The same three tests
//! with a green halo: a sample is green at V ≤ `green_v_max` and U ≤ `green_u_max`. Measured on
//! the owner's green dots: right around the core the halo is cyan-green (U 124–155, V 42–53, where
//! a red halo is V ≥ 160) and the core only reaches luma 230–242 (`green_core_y`), and the glow
//! spreads far wider than a red dot's — so the contrast is median (U − V) of the halo against the
//! ring beyond, not V, which the wider glow makes *lower* beyond. With `color = "red"` (the default)
//! nothing here changes.
//!
//! **Features, not frames** (`architecture.md` §2.4): what leaves this module is a *direction* — a
//! ray in the upright camera's cv2 frame, with the lens's intrinsics and the board's mount (a
//! quarter turn on the Zero 3W, none on the beta boards) already undone. `robotd` turns that into a place on the floor with the head FK and odometry it
//! already has, and needs to know nothing about pixels.
//!
//! **Cost.** A look is one frame copied out of the tee (the rendezvous in
//! [`crate::pipeline::Frames`] — read in place, never cloned again) and one scan of every other row
//! and column of it: about 230 k samples at 720p, a couple of milliseconds on the board. The
//! saturated regions are then walked once each, and only the small ones have a halo measured. Paced at
//! `search_hz` until something is seen and `track_hz` while it is — so a tracker left on all day
//! costs a few looks a second.

use duck_ipc_proto::{LaserColor, LaserDetectParams, LaserDot};
use uyvy::Turn;

/// Every other row and every other pixel. A dot at any distance worth walking to covers more than
/// a 2×2 block, and halving both axes is a quarter of the work.
const STEP: usize = 2;

/// How far around the core the halo reaches, in samples (so twice that in pixels): where a dot's
/// red is. Wider takes in floor and dilutes the red share; narrower misses a halo the chroma
/// subsampling has smeared.
const HALO: usize = 3;

/// The ring the halo is compared against: samples this far from the core and beyond
/// `HALO + 2`, so a halo fading out is in neither.
const BEYOND: usize = 8;

/// The most candidate cores whose halo is measured in one look — a backstop, not a budget. Only
/// cores with red near them are measured ([`red_near`]): about one a frame in the frames this was
/// tuned on, of up to 145 small saturated specks. Past this many the look reports what it has.
const MAX_CANDIDATES: usize = 1024;

/// How long after the last sighting the detector stays at its tracking rate. Long enough to ride
/// over a dot that blinks out for a frame or two, short enough that a laser put away stops costing.
pub const TRACK_HOLD: std::time::Duration = std::time::Duration::from_secs(1);

/// What turns a pixel of the frame the camera delivered into a direction.
#[derive(Debug, Clone, PartialEq)]
pub struct Geometry {
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    /// OpenCV's `k1 k2 p1 p2 k3`, or empty.
    pub distortion: Vec<f64>,
    /// How far the picture has to turn to be upright — the same turn the duck detector and the
    /// JPEG streamer use. `None` when the pipeline already flipped it.
    pub turn: Turn,
}

impl Geometry {
    pub fn from_intrinsics(intrinsics: &crate::camera::Intrinsics, turn: Turn) -> Self {
        Self {
            fx: intrinsics.fx,
            fy: intrinsics.fy,
            cx: intrinsics.cx,
            cy: intrinsics.cy,
            distortion: intrinsics.distortion.clone(),
            turn,
        }
    }

    /// The ray `[x, y]` (of `[x, y, 1]`) for a pixel of the delivered frame, in the upright
    /// camera's cv2 axes: +x right, +y down.
    pub fn ray(&self, u: f64, v: f64) -> [f64; 2] {
        let (x, y) = self.undistort((u - self.cx) / self.fx, (v - self.cy) / self.fy);
        // The turn that makes the picture upright, applied to a direction. `uyvy::Turn` maps an
        // upright pixel back to the source one; this is the forward map — a quarter turn clockwise
        // sends source (x, y) to upright (-y, x) about the centre.
        match self.turn {
            Turn::None => [x, y],
            Turn::Right => [-y, x],
            Turn::Half => [-x, -y],
            Turn::Left => [y, -x],
        }
    }

    /// The ray for a pixel of the *upright* picture — where a detector's boxes are — given the
    /// delivered frame's size: [`Geometry::ray`] after undoing [`Geometry::upright_px`].
    pub fn ray_upright(&self, ux: f64, uy: f64, width: usize, height: usize) -> [f64; 2] {
        let (w, h) = (width as f64 - 1.0, height as f64 - 1.0);
        let (u, v) = match self.turn {
            Turn::None => (ux, uy),
            Turn::Right => (uy, h - ux),
            Turn::Half => (w - ux, h - uy),
            Turn::Left => (w - uy, ux),
        };
        self.ray(u, v)
    }

    /// Where a pixel of the delivered frame lands in the upright picture, for a readout.
    pub fn upright_px(&self, u: f64, v: f64, width: usize, height: usize) -> [f64; 2] {
        let (w, h) = (width as f64 - 1.0, height as f64 - 1.0);
        match self.turn {
            Turn::None => [u, v],
            Turn::Right => [h - v, u],
            Turn::Half => [w - u, h - v],
            Turn::Left => [v, w - u],
        }
    }

    /// Normalised distorted coordinates back to undistorted ones, by fixed-point iteration —
    /// what OpenCV's `undistortPoints` does. A handful of rounds is plenty at this lens's
    /// distortion, and the answer feeds a tracker, not a map.
    fn undistort(&self, xd: f64, yd: f64) -> (f64, f64) {
        let d = &self.distortion;
        if d.len() < 4 {
            return (xd, yd);
        }
        let (k1, k2, p1, p2) = (d[0], d[1], d[2], d[3]);
        let k3 = d.get(4).copied().unwrap_or(0.0);
        let (mut x, mut y) = (xd, yd);
        for _ in 0..8 {
            let r2 = x * x + y * y;
            let radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3));
            let dx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
            let dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
            x = (xd - dx) / radial;
            y = (yd - dy) / radial;
        }
        (x, y)
    }
}

/// One scan's answer, in the delivered frame's pixels.
#[derive(Debug, Clone, PartialEq)]
pub struct Found {
    /// The dot's centre — its core's — when one passed.
    pub at: Option<[f64; 2]>,
    /// The best rejected candidate's centre, when no dot passed.
    pub candidate: Option<[f64; 2]>,
    /// Sampled pixels in the dot's core (or the candidate's).
    pub pixels: u32,
    /// The measurements of the dot or the best candidate.
    pub halo: Option<Halo>,
    pub rejected: Option<&'static str>,
}

/// The colour a halo is judged as — replica (control.66). Red is the official detector.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Hue {
    Red,
    Green,
}

impl Hue {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Red => "red",
            Self::Green => "green",
        }
    }

    /// Whether one halo sample is this colour.
    #[inline]
    fn is(self, u: u8, v: u8, p: &LaserDetectParams) -> bool {
        match self {
            Self::Red => v >= p.v_min && u <= p.u_max,
            Self::Green => v <= p.green_v_max && u <= p.green_u_max,
        }
    }

    /// Luma this colour's core must reach.
    fn core_y(self, p: &LaserDetectParams) -> u8 {
        match self {
            Self::Red => p.core_y,
            Self::Green => p.green_core_y,
        }
    }

    fn min_contrast(self, p: &LaserDetectParams) -> u8 {
        match self {
            Self::Red => p.min_contrast,
            Self::Green => p.green_min_contrast,
        }
    }
}

/// The colours `color` asks for, red first.
fn hues(color: LaserColor) -> impl Iterator<Item = Hue> {
    [(color.red(), Hue::Red), (color.green(), Hue::Green)]
        .into_iter()
        .filter_map(|(on, hue)| on.then_some(hue))
}

/// Luma a sample must reach to be part of a core: the lower of the asked colours' (with red only,
/// exactly `core_y`, as before).
fn mark_y(p: &LaserDetectParams) -> u8 {
    hues(p.color)
        .map(|hue| hue.core_y(p))
        .min()
        .unwrap_or(p.core_y)
}

/// What a candidate core's surroundings measured.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Halo {
    /// Median `[Y, U, V]` of the halo.
    pub yuv: [u8; 3],
    /// Share of the halo in the colour it was judged as (the wire's `red`).
    pub red: f64,
    /// Red: median V of the halo minus median V of the ring beyond it. Green: the same with
    /// U − V in place of V.
    pub contrast: i32,
    /// Quadrants around the core with any of that colour in them, 0–4.
    pub sides: u32,
    /// The colour it was judged as.
    pub hue: Hue,
}

impl Halo {
    fn verdict(&self, p: &LaserDetectParams) -> Option<&'static str> {
        // Sides before contrast: it is the test that is not a knob, so a near miss it rejects
        // reads as what it is rather than as a threshold to lower.
        let green = self.hue == Hue::Green;
        if self.red < p.min_red {
            Some(if green {
                "not green enough"
            } else {
                "not red enough"
            })
        } else if self.sides < 4 {
            Some(match (green, self.sides) {
                (false, 0) => "red on no side",
                (false, 1) => "red on 1 side",
                (false, 2) => "red on 2 sides",
                (false, _) => "red on 3 sides",
                (true, 0) => "green on no side",
                (true, 1) => "green on 1 side",
                (true, 2) => "green on 2 sides",
                (true, _) => "green on 3 sides",
            })
        } else if self.contrast < i32::from(self.hue.min_contrast(p)) {
            Some("no contrast")
        } else {
            None
        }
    }
}

/// One sample of a `UYVY` frame: the brighter of the macropixel's two lumas, and its shared chroma.
#[inline]
fn sample(row: &[u8], macro_px: usize) -> (u8, u8, u8) {
    let i = macro_px * 4;
    // U Y0 V Y1
    (row[i + 1].max(row[i + 3]), row[i], row[i + 2])
}

/// The sample grid a look works on: every other row, one sample per macropixel.
struct Grid<'a> {
    data: &'a [u8],
    stride: usize,
    /// Samples across and down.
    w: usize,
    h: usize,
}

impl Grid<'_> {
    #[inline]
    fn at(&self, gx: usize, gy: usize) -> (u8, u8, u8) {
        let row = gy * STEP * self.stride;
        sample(&self.data[row..row + self.stride], gx)
    }
}

/// A connected saturated region, in grid samples.
struct Core {
    count: u32,
    /// Inclusive bounds.
    x0: usize,
    x1: usize,
    y0: usize,
    y1: usize,
    sum_x: u64,
    sum_y: u64,
    /// Its brightest sample's luma — which colours' cores it is bright enough for (replica).
    peak: u8,
    /// Its samples — kept only while it is small enough to be a dot.
    cells: Vec<u32>,
}

/// Find the dot in one `UYVY` frame, `width × height`, tightly packed.
///
/// Three steps. Mark the saturated samples. Walk each connected region of them once (8-connected),
/// keeping the ones of `core_min`–`core_max` samples. For each of those, measure a halo of
/// [`HALO`] samples around it and a ring out to [`BEYOND`], leaving out anything saturated, and
/// judge it ([`Halo::verdict`]). The passing core with the reddest halo is the dot; with none, the
/// reddest rejected one is reported as the near miss.
pub fn find(data: &[u8], width: usize, height: usize, p: &LaserDetectParams) -> Found {
    let stride = width * 2;
    let none = Found {
        at: None,
        candidate: None,
        pixels: 0,
        halo: None,
        rejected: None,
    };
    if width < 2 || height == 0 || data.len() < stride * height {
        return none;
    }
    let grid = Grid {
        data,
        stride,
        w: width / 2,
        h: height.div_ceil(STEP),
    };
    let n = grid.w * grid.h;
    let core_y = mark_y(p);

    // 0 not saturated, 1 saturated and not yet walked, 2 walked.
    let mut mark = vec![0u8; n];
    for (gy, marks) in mark.chunks_exact_mut(grid.w).enumerate() {
        let row = gy * STEP * stride;
        // U Y0 V Y1 per macropixel: a dot's core clips either luma.
        for (m, &[_, y0, _, y1]) in marks
            .iter_mut()
            .zip(data[row..row + stride].as_chunks::<4>().0)
        {
            if y0.max(y1) >= core_y {
                *m = 1;
            }
        }
    }

    let mut best: Option<(Halo, f64, f64, u32)> = None; // passing
    let mut near: Option<(Halo, f64, f64, u32, &'static str)> = None; // rejected
    let mut stack: Vec<u32> = Vec::new();
    let mut measured = 0;
    for start in 0..n {
        if mark[start] != 1 {
            continue;
        }
        let core = walk(&mut mark, &grid, start, p.core_max as usize, &mut stack);
        if core.count < p.core_min || core.count > p.core_max || !red_near(&grid, &mark, &core, p) {
            continue;
        }
        if measured == MAX_CANDIDATES {
            break;
        }
        measured += 1;
        // The macropixel's centre is between its two pixels; the row is the sampled row.
        let cx = core.sum_x as f64 / f64::from(core.count) * 2.0 + 0.5;
        let cy = core.sum_y as f64 / f64::from(core.count) * STEP as f64;
        // One halo per asked colour the core is bright enough for (red only: exactly one).
        for halo in measure(&grid, &mark, &core, p) {
            match halo.verdict(p) {
                None => {
                    if best.is_none_or(|(b, ..)| halo.red > b.red) {
                        best = Some((halo, cx, cy, core.count));
                    }
                }
                Some(why) => {
                    if near.is_none_or(|(b, ..)| halo.red > b.red) {
                        near = Some((halo, cx, cy, core.count, why));
                    }
                }
            }
        }
    }

    if let Some((halo, cx, cy, count)) = best {
        Found {
            at: Some([cx, cy]),
            candidate: None,
            pixels: count,
            halo: Some(halo),
            rejected: None,
        }
    } else if let Some((halo, cx, cy, count, why)) = near {
        Found {
            at: None,
            candidate: Some([cx, cy]),
            pixels: count,
            halo: Some(halo),
            rejected: Some(why),
        }
    } else {
        none
    }
}

/// Walk the saturated region holding `start`, marking it walked. Its samples are kept up to
/// `keep`; past that only the count and bounds grow, since it is already too big to be a dot.
fn walk(mark: &mut [u8], grid: &Grid, start: usize, keep: usize, stack: &mut Vec<u32>) -> Core {
    let mut core = Core {
        count: 0,
        x0: usize::MAX,
        x1: 0,
        y0: usize::MAX,
        y1: 0,
        sum_x: 0,
        sum_y: 0,
        peak: 0,
        cells: Vec::new(),
    };
    stack.clear();
    stack.push(start as u32);
    mark[start] = 2;
    while let Some(i) = stack.pop() {
        let (x, y) = (i as usize % grid.w, i as usize / grid.w);
        core.count += 1;
        core.x0 = core.x0.min(x);
        core.x1 = core.x1.max(x);
        core.y0 = core.y0.min(y);
        core.y1 = core.y1.max(y);
        core.sum_x += x as u64;
        core.sum_y += y as u64;
        core.peak = core.peak.max(grid.at(x, y).0);
        if core.cells.len() <= keep {
            core.cells.push(i);
        }
        for ny in y.saturating_sub(1)..=(y + 1).min(grid.h - 1) {
            for nx in x.saturating_sub(1)..=(x + 1).min(grid.w - 1) {
                let j = ny * grid.w + nx;
                if mark[j] == 1 {
                    mark[j] = 2;
                    stack.push(j as u32);
                }
            }
        }
    }
    core
}

/// Whether any red sample lies within [`HALO`] of the core's bounding box — a superset of its
/// halo, so a core with none would only be rejected as "not red enough" at a red share of 0.
///
/// This is what keeps a look cheap. A lit room holds dozens of small saturated specks — 48 in a
/// typical frame of the ones this was tuned on — and about one of them has any red near it.
/// Measuring every speck's halo was half of a look; this test costs a few samples each.
fn red_near(grid: &Grid, mark: &[u8], core: &Core, p: &LaserDetectParams) -> bool {
    let (x0, x1) = (
        core.x0.saturating_sub(HALO),
        (core.x1 + HALO).min(grid.w - 1),
    );
    let (y0, y1) = (
        core.y0.saturating_sub(HALO),
        (core.y1 + HALO).min(grid.h - 1),
    );
    (y0..=y1).any(|gy| {
        (x0..=x1).any(|gx| {
            if mark[gy * grid.w + gx] != 0 {
                return false;
            }
            let (_, u, v) = grid.at(gx, gy);
            // Replica: any asked colour (red only: exactly the official test).
            hues(p.color).any(|hue| hue.is(u, v, p))
        })
    })
}

/// The halo and the ring beyond it, for one small core.
///
/// Distances are Chebyshev, in samples, to the nearest sample of the core — so the halo follows
/// the core's shape: a dot smeared into a streak by a moving hand still has its red right along
/// it, which a ring drawn around the bounding box would mostly miss.
fn measure(grid: &Grid, mark: &[u8], core: &Core, p: &LaserDetectParams) -> Vec<Halo> {
    let x0 = core.x0.saturating_sub(BEYOND);
    let y0 = core.y0.saturating_sub(BEYOND);
    let x1 = (core.x1 + BEYOND).min(grid.w - 1);
    let y1 = (core.y1 + BEYOND).min(grid.h - 1);
    let (lw, lh) = (x1 - x0 + 1, y1 - y0 + 1);

    // A two-pass distance transform over the window: exact for Chebyshev distance, since every
    // step to one of the eight neighbours costs one.
    let far = u8::MAX;
    let mut dist = vec![far; lw * lh];
    for &i in &core.cells {
        let (x, y) = (i as usize % grid.w, i as usize / grid.w);
        dist[(y - y0) * lw + (x - x0)] = 0;
    }
    for y in 0..lh {
        for x in 0..lw {
            let mut d = dist[y * lw + x];
            if y > 0 {
                for nx in x.saturating_sub(1)..=(x + 1).min(lw - 1) {
                    d = d.min(dist[(y - 1) * lw + nx].saturating_add(1));
                }
            }
            if x > 0 {
                d = d.min(dist[y * lw + x - 1].saturating_add(1));
            }
            dist[y * lw + x] = d;
        }
    }
    for y in (0..lh).rev() {
        for x in (0..lw).rev() {
            let mut d = dist[y * lw + x];
            if y + 1 < lh {
                for nx in x.saturating_sub(1)..=(x + 1).min(lw - 1) {
                    d = d.min(dist[(y + 1) * lw + nx].saturating_add(1));
                }
            }
            if x + 1 < lw {
                d = d.min(dist[y * lw + x + 1].saturating_add(1));
            }
            dist[y * lw + x] = d;
        }
    }

    // Quadrants about the core's bounding-box centre, doubled to stay in integers.
    let (cx2, cy2) = (core.x0 + core.x1, core.y0 + core.y1);
    let (mut hy, mut hu, mut hv, mut out_v) = ([0u32; 256], [0u32; 256], [0u32; 256], [0u32; 256]);
    let (mut halo_n, mut red_n, mut sides) = (0u32, 0u32, 0u8);
    // Replica (control.66): the same for green, with U − V (offset by 255) for the contrast.
    let (mut halo_g, mut out_g) = (vec![0u32; 511], vec![0u32; 511]);
    let (mut green_n, mut green_sides) = (0u32, 0u8);
    let green = p.color.green() && core.peak >= p.green_core_y;
    let red = p.color.red() && core.peak >= p.core_y;
    for ly in 0..lh {
        for lx in 0..lw {
            let d = usize::from(dist[ly * lw + lx]);
            let (gx, gy) = (x0 + lx, y0 + ly);
            // Anything saturated is core — this one's or another's — and has no colour to read.
            if d == 0 || mark[gy * grid.w + gx] != 0 {
                continue;
            }
            let (y, u, v) = grid.at(gx, gy);
            if d <= HALO {
                halo_n += 1;
                hy[usize::from(y)] += 1;
                hu[usize::from(u)] += 1;
                hv[usize::from(v)] += 1;
                let q = usize::from(2 * gy < cy2) * 2 + usize::from(2 * gx < cx2);
                if Hue::Red.is(u, v, p) {
                    red_n += 1;
                    sides |= 1 << q;
                }
                if green {
                    halo_g[usize::from(u) + 255 - usize::from(v)] += 1;
                    if Hue::Green.is(u, v, p) {
                        green_n += 1;
                        green_sides |= 1 << q;
                    }
                }
            } else if d > HALO + 2 && d <= BEYOND {
                out_v[usize::from(v)] += 1;
                if green {
                    out_g[usize::from(u) + 255 - usize::from(v)] += 1;
                }
            }
        }
    }
    let median = |h: &[u32]| -> Option<usize> {
        let total: u32 = h.iter().sum();
        if total == 0 {
            return None;
        }
        let mut seen = 0;
        h.iter().position(|&c| {
            seen += c;
            seen * 2 >= total
        })
    };
    let share = |n: u32| {
        if halo_n == 0 {
            0.0
        } else {
            f64::from(n) / f64::from(halo_n)
        }
    };
    let halo_v = median(&hv).unwrap_or(128);
    let yuv = [
        median(&hy).unwrap_or(0) as u8,
        median(&hu).unwrap_or(128) as u8,
        halo_v as u8,
    ];
    let mut halos = Vec::with_capacity(2);
    if red {
        halos.push(Halo {
            yuv,
            red: share(red_n),
            // A core with nothing beyond it in the frame has no surroundings to stand out from.
            contrast: median(&out_v).map_or(0, |o| halo_v as i32 - o as i32),
            sides: sides.count_ones(),
            hue: Hue::Red,
        });
    }
    if green {
        halos.push(Halo {
            yuv,
            red: share(green_n),
            contrast: match (median(&halo_g), median(&out_g)) {
                (Some(h), Some(o)) => h as i32 - o as i32,
                _ => 0,
            },
            sides: green_sides.count_ones(),
            hue: Hue::Green,
        });
    }
    halos
}

/// [`find`]'s answer, as the wire carries it.
pub fn dot(
    found: &Found,
    geometry: &Geometry,
    width: usize,
    height: usize,
    hz: f64,
    took_ms: f64,
) -> LaserDot {
    LaserDot {
        seen: found.at.is_some(),
        ray: found.at.map(|[u, v]| geometry.ray(u, v)),
        px: found
            .at
            .map(|[u, v]| geometry.upright_px(u, v, width, height)),
        frame: Some({
            let (w, h) = geometry.turn.upright(width, height);
            [w as u32, h as u32]
        }),
        candidate_px: found
            .candidate
            .map(|[u, v]| geometry.upright_px(u, v, width, height)),
        pixels: found.pixels,
        peak_yuv: found.halo.map(|h| h.yuv),
        red: found.halo.map(|h| (h.red * 100.0).round() / 100.0),
        contrast: found.halo.map(|h| h.contrast),
        rejected: found.rejected.map(str::to_owned),
        // Only for green: a red dot's answer stays the bytes it always was (absent means red).
        color: found
            .halo
            .filter(|h| h.hue == Hue::Green)
            .map(|h| h.hue.as_str().to_owned()),
        hz,
        took_ms,
    }
}

/// Where the detectors' answers are shared, beyond the subscriber that asked for them.
///
/// The geometry `main` fills in once the intrinsics are known, and a broadcast of every look —
/// the laser's and the ball's — so a console watching the video can draw what the detector is
/// seeing. A look is only ever taken for a subscriber — `robotd` while tracking is on — so with
/// tracking off these carry nothing, and a console with nobody to listen costs the detector a
/// failed `send`.
pub struct Hub {
    pub geometry: std::sync::OnceLock<Geometry>,
    pub dots: tokio::sync::broadcast::Sender<std::sync::Arc<LaserDot>>,
    pub balls: tokio::sync::broadcast::Sender<std::sync::Arc<duck_ipc_proto::BallSeen>>,
    /// `media.detect`'s looks, and what it may run — set by `main` from the config.
    pub objects: tokio::sync::broadcast::Sender<std::sync::Arc<duck_ipc_proto::ObjectsSeen>>,
    #[cfg(any(target_os = "linux", feature = "gstreamer"))]
    pub catalog: std::sync::OnceLock<crate::detect::Catalog>,
}

impl Default for Hub {
    fn default() -> Self {
        Self {
            geometry: std::sync::OnceLock::new(),
            // A handful: a console that falls behind wants the newest dot, not a queue of old ones.
            dots: tokio::sync::broadcast::channel(4).0,
            balls: tokio::sync::broadcast::channel(4).0,
            objects: tokio::sync::broadcast::channel(4).0,
            #[cfg(any(target_os = "linux", feature = "gstreamer"))]
            catalog: std::sync::OnceLock::new(),
        }
    }
}

/// One look as the console reads it, a JSON-RPC notification with no id — the same shape
/// `media.detections` already has on that channel.
pub fn notification(dot: &LaserDot) -> String {
    serde_json::json!({
        "jsonrpc": "2.0",
        "method": duck_ipc_proto::method::MEDIA_LASER_DOT,
        "params": dot,
    })
    .to_string()
}

/// The local subscription: answer, then one [`duck_ipc_proto::method::MEDIA_LASER_DOT`] per look
/// until the subscriber hangs up. [`serve_looks`] is how.
#[cfg(any(target_os = "linux", feature = "gstreamer"))]
pub async fn serve<R>(
    reader: R,
    write: tokio::net::unix::OwnedWriteHalf,
    frames: crate::pipeline::Frames,
    geometry: Geometry,
    params: LaserDetectParams,
    watchers: tokio::sync::broadcast::Sender<std::sync::Arc<LaserDot>>,
) -> anyhow::Result<()>
where
    R: tokio::io::AsyncRead + Unpin,
{
    tracing::info!(?params, "laser: looking");
    let looks = Looks {
        name: "laser",
        search_hz: params.search_hz,
        track_hz: params.track_hz,
        seen: |d: &LaserDot| d.seen,
        notification,
    };
    serve_looks(
        reader,
        write,
        frames,
        looks,
        watchers,
        move |data, w, h, hz| {
            let started = std::time::Instant::now();
            let found = find(data, w, h, &params);
            let took_ms = started.elapsed().as_secs_f64() * 1e3;
            dot(&found, &geometry, w, h, hz, took_ms)
        },
    )
    .await
}

/// What [`serve_looks`] needs to know about one detector beyond the scan itself.
#[cfg(any(target_os = "linux", feature = "gstreamer"))]
pub(crate) struct Looks<T> {
    /// For the thread's name and the journal.
    pub name: &'static str,
    pub search_hz: f64,
    pub track_hz: f64,
    /// Whether a look found its thing — which is what moves the rate to `track_hz`.
    pub seen: fn(&T) -> bool,
    /// The look as a line for the subscriber.
    pub notification: fn(&T) -> String,
}

/// A detector's subscription: one scan per look, paced, until the subscriber hangs up.
///
/// The looking runs on a thread of its own — waiting for a capture blocks, and the scan is
/// milliseconds of arithmetic that has no business on the runtime that serves WebRTC signalling —
/// and stops on the first answer it cannot hand over, which is what a closed connection becomes.
/// It looks at `search_hz` until something is seen and at `track_hz` for [`TRACK_HOLD`] after.
#[cfg(any(target_os = "linux", feature = "gstreamer"))]
pub(crate) async fn serve_looks<R, T, F>(
    mut reader: R,
    mut write: tokio::net::unix::OwnedWriteHalf,
    frames: crate::pipeline::Frames,
    looks: Looks<T>,
    watchers: tokio::sync::broadcast::Sender<std::sync::Arc<T>>,
    mut scan: F,
) -> anyhow::Result<()>
where
    R: tokio::io::AsyncRead + Unpin,
    T: Clone + Send + Sync + 'static,
    F: FnMut(&[u8], usize, usize, f64) -> T + Send + 'static,
{
    use std::time::{Duration, Instant};
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    let Looks {
        name,
        search_hz,
        track_hz,
        seen,
        notification,
    } = looks;
    let (tx, mut rx) = tokio::sync::mpsc::channel::<T>(4);
    std::thread::Builder::new()
        .name(name.into())
        .spawn(move || {
            // The camera sleeps while nobody needs it (`crate::capture`), and a look only reads
            // frames that are already flowing — so the subscription itself keeps it awake, for as
            // long as this thread runs, which is as long as the subscriber stays.
            let _awake = frames.hold();
            let mut last_seen: Option<Instant> = None;
            let mut next = Instant::now();
            loop {
                let tracking = last_seen.is_some_and(|at| at.elapsed() < TRACK_HOLD);
                let hz = if tracking { track_hz } else { search_hz };
                let now = Instant::now();
                if next > now {
                    std::thread::sleep(next - now);
                }
                // From the deadline, so a slow look eats its own slot — but never queued up
                // behind a stall: a camera that went quiet for a second does not owe ten looks.
                next = (next + Duration::from_secs_f64(1.0 / hz.max(0.1))).max(Instant::now());

                // A camera that would not wake is not waited on for ever: the subscriber's own
                // staleness check is what lets go, as with a frame that does not arrive.
                if !frames.awake() {
                    if tx.is_closed() {
                        return;
                    }
                    continue;
                }
                let looked = frames.inspect_next(|frame| {
                    if frame.format != crate::pipeline::CAPTURE_FORMAT {
                        return None;
                    }
                    let (w, h) = (frame.width as usize, frame.height as usize);
                    Some(scan(&frame.data, w, h, hz))
                });
                let Some(Some(look)) = looked else {
                    // No frame in the capture timeout, or a format this does not know: say
                    // nothing, so the subscriber's own staleness check is what lets go.
                    if tx.is_closed() {
                        return;
                    }
                    continue;
                };
                if seen(&look) {
                    last_seen = Some(Instant::now());
                }
                // Nobody watching is the ordinary case, and not an error.
                let _ = watchers.send(std::sync::Arc::new(look.clone()));
                if tx.blocking_send(look).is_err() {
                    tracing::info!(detector = name, "subscriber gone, stopping");
                    return;
                }
            }
        })?;

    let mut scratch = [0u8; 256];
    loop {
        tokio::select! {
            look = rx.recv() => {
                let Some(look) = look else { return Ok(()) };
                let mut line = notification(&look);
                line.push('\n');
                write.write_all(line.as_bytes()).await?;
            }
            // Anything the subscriber sends is ignored; end of stream is it hanging up.
            read = reader.read(&mut scratch) => {
                if read? == 0 {
                    return Ok(());
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A floor: wood, faintly red already, as the one this was tuned on.
    const FLOOR: [u8; 3] = [145, 116, 140];
    /// A dot's core, clipped to white.
    const CORE: [u8; 3] = [255, 128, 128];
    /// A dot's halo at a metre: red, and darker than the floor.
    const HALO_RED: [u8; 3] = [125, 115, 180];

    /// A floor, `w × h`, as UYVY.
    fn floor(w: usize, h: usize) -> Vec<u8> {
        let mut data = vec![0u8; w * h * 2];
        let [y, u, v] = FLOOR;
        for px in data.as_chunks_mut::<4>().0 {
            *px = [u, y, v, y];
        }
        data
    }

    /// A laser dot: a white core `size` pixels across, in a red ring `ring` pixels wide.
    fn dot_at(data: &mut [u8], w: usize, cx: usize, cy: usize, size: usize, ring: usize) {
        paint(data, w, cx, cy, size + 2 * ring, HALO_RED);
        paint(data, w, cx, cy, size, CORE);
    }

    /// A box's corner, given in the upright picture, gets the ray of the delivered pixel it came
    /// from — for every mount. A wrong case here sends a follower the wrong way with no error.
    #[test]
    fn a_ray_from_the_upright_picture_is_the_delivered_pixels_ray() {
        let (w, h) = (1280usize, 720usize);
        for turn in [Turn::None, Turn::Right, Turn::Half, Turn::Left] {
            let geometry = Geometry {
                fx: 600.0,
                fy: 610.0,
                cx: 640.0,
                cy: 360.0,
                distortion: vec![-0.2, 0.05, 0.001, -0.001, 0.0],
                turn,
            };
            for (u, v) in [(10.0, 20.0), (1000.0, 700.0), (640.0, 360.0)] {
                let [ux, uy] = geometry.upright_px(u, v, w, h);
                let [ax, ay] = geometry.ray_upright(ux, uy, w, h);
                let [bx, by] = geometry.ray(u, v);
                assert!(
                    (ax - bx).abs() < 1e-9 && (ay - by).abs() < 1e-9,
                    "{turn:?} ({u},{v})"
                );
            }
        }
    }

    /// **The ordinary case**, at a metre: a white core in a red halo darker than the floor —
    /// which a "bright and red" pixel test does not see at all — is found at the core's centre.
    #[test]
    fn a_white_core_in_a_red_halo_is_a_dot() {
        let (w, h) = (320, 240);
        let mut frame = floor(w, h);
        dot_at(&mut frame, w, 200, 60, 8, 4);
        let found = find(&frame, w, h, &LaserDetectParams::default());
        let [x, y] = found.at.expect("the dot");
        assert!((x - 200.0).abs() < 2.0 && (y - 60.0).abs() < 2.0, "{x},{y}");
        let halo = found.halo.expect("measured");
        assert_eq!(halo.sides, 4);
        assert!(halo.red > 0.5 && halo.contrast > 20, "{halo:?}");

        // And as the console gets it: in the upright picture, with that picture's size, so the
        // overlay needs to know nothing about the mount.
        let dot = dot(&found, &geometry(Turn::Right), w, h, 15.0, 1.0);
        assert_eq!(dot.frame, Some([240, 320]));
        let [ux, uy] = dot.px.expect("upright");
        assert!(
            (ux - (239.0 - 60.0)).abs() < 2.0 && (uy - 200.0).abs() < 2.0,
            "{ux},{uy}"
        );
        assert_eq!(
            dot.candidate_px, None,
            "a dot that passed is not a near miss"
        );
        assert_eq!(dot.peak_yuv, Some(HALO_RED));
    }

    /// Red with nothing saturated in it is a red object, however bright and however small.
    #[test]
    fn red_without_a_core_is_not_a_dot() {
        let (w, h) = (320, 240);
        let mut frame = floor(w, h);
        paint(&mut frame, w, 100, 100, 8, [230, 110, 200]);
        paint(&mut frame, w, 220, 160, 60, [200, 110, 200]);
        let found = find(&frame, w, h, &LaserDetectParams::default());
        assert_eq!(found.at, None);
        assert_eq!(found.candidate, None, "nothing saturated, nothing to judge");
    }

    /// A white glint with no red near it is not a candidate at all: there is nothing to report,
    /// and a lit room has dozens of them.
    #[test]
    fn a_white_glint_is_not_a_candidate() {
        let (w, h) = (320, 240);
        let mut frame = floor(w, h);
        paint(&mut frame, w, 100, 100, 8, CORE);
        let found = find(&frame, w, h, &LaserDetectParams::default());
        assert_eq!(found.at, None);
        assert_eq!(found.candidate, None);
    }

    /// A core with a little red near it that is not a dot is rejected — and still reported, with
    /// what its halo measured, because that is the tuning readout.
    #[test]
    fn a_near_miss_says_why() {
        let (w, h) = (320, 240);
        let mut frame = floor(w, h);
        paint(&mut frame, w, 104, 100, 4, HALO_RED);
        paint(&mut frame, w, 100, 100, 8, CORE);
        let found = find(&frame, w, h, &LaserDetectParams::default());
        assert_eq!(found.at, None);
        assert_eq!(found.rejected, Some("not red enough"));
        let [cx, cy] = found.candidate.expect("a near miss");
        assert!(
            (cx - 100.0).abs() < 2.0 && (cy - 100.0).abs() < 2.0,
            "{cx},{cy}"
        );
        assert_eq!(found.halo.expect("measured").yuv, FLOOR);
    }

    /// **The decoy of #633**: a colour fringe along a white edge is red on one side of it only.
    #[test]
    fn red_along_one_side_of_white_is_not_a_dot() {
        let (w, h) = (320, 240);
        let mut frame = floor(w, h);
        paint(&mut frame, w, 160, 106, 24, HALO_RED);
        paint(&mut frame, w, 160, 100, 24, CORE);
        let found = find(&frame, w, h, &LaserDetectParams::default());
        assert_eq!(found.at, None);
        assert!(
            found.rejected.is_some_and(|why| why.starts_with("red on")),
            "{found:?}"
        );
    }

    /// A glint on something red is red all round, but so is everything near it: no contrast.
    #[test]
    fn a_glint_on_a_red_object_is_not_a_dot() {
        let (w, h) = (320, 240);
        let mut frame = floor(w, h);
        paint(&mut frame, w, 160, 120, 80, HALO_RED);
        paint(&mut frame, w, 160, 120, 8, CORE);
        let found = find(&frame, w, h, &LaserDetectParams::default());
        assert_eq!(found.at, None);
        assert_eq!(found.rejected, Some("no contrast"));
    }

    /// A lamp is a core far too big to be a dot, red rim or not; a speck is too small.
    #[test]
    fn cores_out_of_size_are_not_judged() {
        let (w, h) = (320, 240);
        let mut frame = floor(w, h);
        dot_at(&mut frame, w, 160, 120, 60, 6);
        dot_at(&mut frame, w, 40, 40, 2, 4);
        let found = find(&frame, w, h, &LaserDetectParams::default());
        assert_eq!(found.at, None);
        assert_eq!(found.candidate, None);
    }

    /// The dot wins over a near miss elsewhere in the frame, wherever each is in the scan.
    #[test]
    fn a_decoy_elsewhere_does_not_take_the_dot() {
        let (w, h) = (320, 240);
        let mut frame = floor(w, h);
        // The fringe first in scan order, and redder than the dot's halo.
        paint(&mut frame, w, 260, 26, 24, [180, 110, 210]);
        paint(&mut frame, w, 260, 20, 24, CORE);
        dot_at(&mut frame, w, 60, 200, 6, 4);
        let [x, y] = find(&frame, w, h, &LaserDetectParams::default())
            .at
            .expect("the dot");
        assert!((x - 60.0).abs() < 2.0 && (y - 200.0).abs() < 2.0, "{x},{y}");
    }

    /// A dot smeared into a diagonal streak by a moving hand still has its red right along it:
    /// the halo follows the core, not its bounding box.
    #[test]
    fn a_streaked_dot_is_still_a_dot() {
        let (w, h) = (320, 240);
        let mut frame = floor(w, h);
        for i in 0..12 {
            paint(&mut frame, w, 120 + 4 * i, 80 + 2 * i, 12, HALO_RED);
        }
        for i in 0..12 {
            paint(&mut frame, w, 120 + 4 * i, 80 + 2 * i, 4, CORE);
        }
        let found = find(&frame, w, h, &LaserDetectParams::default());
        assert!(found.at.is_some(), "{found:?}");
    }

    // ---- Replica (control.66): green ---------------------------------------------------------

    /// A green dot as the owner's frames show one, scaled down: a core that only reaches luma
    /// ~240 (it is cyan-white, not clipped), a halo that is cyan-green — V far below grey, U a bit
    /// above it — and a floor beyond.
    const GREEN_CORE: [u8; 3] = [240, 135, 70];
    const HALO_GREEN: [u8; 3] = [195, 142, 46];

    fn green(color: LaserColor) -> LaserDetectParams {
        LaserDetectParams {
            color,
            ..LaserDetectParams::default()
        }
    }

    fn green_dot_at(data: &mut [u8], w: usize, cx: usize, cy: usize, size: usize, ring: usize) {
        paint(data, w, cx, cy, size + 2 * ring, HALO_GREEN);
        paint(data, w, cx, cy, size, GREEN_CORE);
    }

    #[test]
    fn a_green_dot_is_a_dot_when_green_is_asked_for() {
        let (w, h) = (320, 240);
        let mut frame = floor(w, h);
        green_dot_at(&mut frame, w, 200, 60, 8, 4);
        for color in [LaserColor::Green, LaserColor::Any] {
            let found = find(&frame, w, h, &green(color));
            let [x, y] = found.at.expect("the green dot");
            assert!((x - 200.0).abs() < 2.0 && (y - 60.0).abs() < 2.0, "{x},{y}");
            let halo = found.halo.unwrap();
            assert_eq!((halo.hue, halo.sides), (Hue::Green, 4), "{color:?}");
            assert!(halo.red > 0.5 && halo.contrast > 20, "{halo:?}");
            let dot = dot(&found, &geometry(Turn::Right), w, h, 15.0, 1.0);
            assert_eq!(dot.color.as_deref(), Some("green"));
        }
        // Red, the default, does not see it at all — not even as a near miss.
        let found = find(&frame, w, h, &LaserDetectParams::default());
        assert_eq!((found.at, found.candidate), (None, None));
    }

    /// Red keeps working the way it did under `green` = no and `any` = yes, and a red dot's answer
    /// carries no colour (absent means red, as from an older `mediad`).
    #[test]
    fn a_red_dot_under_each_colour() {
        let (w, h) = (320, 240);
        let mut frame = floor(w, h);
        dot_at(&mut frame, w, 200, 60, 8, 4);
        let red = find(&frame, w, h, &LaserDetectParams::default());
        let any = find(&frame, w, h, &green(LaserColor::Any));
        assert_eq!(red.at, any.at);
        assert_eq!(red.halo, any.halo);
        assert_eq!(
            dot(&any, &geometry(Turn::Right), w, h, 15.0, 1.0).color,
            None
        );
        let only_green = find(&frame, w, h, &green(LaserColor::Green));
        assert_eq!(only_green.at, None);
        // Both in one frame under `any`: both pass; the one with the larger share is the dot.
        green_dot_at(&mut frame, w, 80, 180, 8, 4);
        assert!(find(&frame, w, h, &green(LaserColor::Any)).at.is_some());
    }

    /// A glint on a green object: green all round, but so is everything beyond — no contrast.
    #[test]
    fn a_glint_on_a_green_object_is_not_a_dot() {
        let (w, h) = (320, 240);
        let mut frame = floor(w, h);
        paint(&mut frame, w, 160, 120, 80, [150, 100, 60]);
        paint(&mut frame, w, 160, 120, 8, CORE);
        let found = find(&frame, w, h, &green(LaserColor::Green));
        assert_eq!(found.at, None);
        assert_eq!(found.rejected, Some("no contrast"));
    }

    /// A green fringe along one side of something white — a green object's edge next to a white
    /// one, or a lens fringe — is green on one side only.
    #[test]
    fn green_along_one_side_of_white_is_not_a_dot() {
        let (w, h) = (320, 240);
        let mut frame = floor(w, h);
        paint(&mut frame, w, 160, 106, 24, HALO_GREEN);
        paint(&mut frame, w, 160, 100, 24, CORE);
        let found = find(&frame, w, h, &green(LaserColor::Any));
        assert_eq!(found.at, None);
        assert!(
            found
                .rejected
                .is_some_and(|why| why.starts_with("green on")),
            "{found:?}"
        );
    }

    /// A core that is not bright enough for green is not a candidate; the default `green_core_y`
    /// is what lets a real green dot's 230–242 core in.
    #[test]
    fn a_dim_green_core_is_not_judged() {
        let (w, h) = (320, 240);
        let mut frame = floor(w, h);
        paint(&mut frame, w, 200, 60, 16, HALO_GREEN);
        paint(&mut frame, w, 200, 60, 8, [220, 135, 70]);
        assert_eq!(
            find(&frame, w, h, &green(LaserColor::Green)).candidate,
            None
        );
    }

    /// The wire: a red request is the bytes an older `mediad` takes (no `color`, no green keys),
    /// a green one names its colour, and an older `robotd`'s request (no `color`) is red.
    #[test]
    fn the_request_stays_compatible() {
        let red = serde_json::to_value(LaserDetectParams::default()).unwrap();
        for key in [
            "color",
            "green_core_y",
            "green_v_max",
            "green_u_max",
            "green_min_contrast",
        ] {
            assert!(red.get(key).is_none(), "{key} in {red}");
        }
        let request = serde_json::to_value(green(LaserColor::Green)).unwrap();
        assert_eq!(request["color"], "green");
        let old: LaserDetectParams = serde_json::from_value(red).unwrap();
        assert_eq!(old.color, LaserColor::Red);
        let any: LaserDetectParams =
            serde_json::from_str(r#"{"color":"any","green_v_max":90}"#).unwrap();
        assert_eq!((any.color, any.green_v_max), (LaserColor::Any, 90));
        assert!(serde_json::from_str::<LaserDetectParams>(r#"{"color":"blue"}"#).is_err());
    }

    /// **The tuning harness.** Runs the detector over raw frames saved by `robotctl frame`
    /// (1280×720 UYVY, as a face-board delivers them) and prints each verdict — so a threshold can
    /// be tried against a room's worth of captures, dots and decoys, in a second:
    ///
    /// `LASER_FRAMES=dir cargo test -p mediad laser_frames -- --ignored --nocapture`
    #[test]
    #[ignore = "needs LASER_FRAMES, a directory of raw frames"]
    fn laser_frames() {
        let dir = std::env::var("LASER_FRAMES").expect("LASER_FRAMES=<dir of .uyvy>");
        let (w, h) = (1280, 720);
        let mut paths: Vec<_> = std::fs::read_dir(dir)
            .unwrap()
            .filter_map(|e| e.ok().map(|e| e.path()))
            .filter(|p| p.extension().is_some_and(|e| e == "uyvy"))
            .collect();
        paths.sort();
        for path in paths {
            let data = std::fs::read(&path).unwrap();
            let started = std::time::Instant::now();
            // `LASER_COLOR=green|any` tries the replica green detector over the same frames.
            let color = match std::env::var("LASER_COLOR").as_deref() {
                Ok("green") => LaserColor::Green,
                Ok("any") => LaserColor::Any,
                _ => LaserColor::Red,
            };
            let found = find(
                &data,
                w,
                h,
                &LaserDetectParams {
                    color,
                    // `LASER_V_MIN=0` replays the red-mode hotfix tried on duck-3369 (2026-12-05).
                    v_min: std::env::var("LASER_V_MIN")
                        .ok()
                        .and_then(|v| v.parse().ok())
                        .unwrap_or(LaserDetectParams::default().v_min),
                    ..LaserDetectParams::default()
                },
            );
            let ms = started.elapsed().as_secs_f64() * 1e3;
            let name = path.file_stem().unwrap().to_string_lossy();
            let at = found.at.or(found.candidate).unwrap_or_default();
            let halo = found
                .halo
                .map(|h| {
                    format!(
                        "{}={:.2} {:+3} sides={} yuv={:?}",
                        h.hue.as_str(),
                        h.red,
                        h.contrast,
                        h.sides,
                        h.yuv
                    )
                })
                .unwrap_or_default();
            let verdict = if found.at.is_some() {
                "DOT"
            } else {
                found.rejected.unwrap_or("--")
            };
            println!(
                "{name:12} {verdict:16} n={:<4} ({:4.0},{:4.0}) {halo} {ms:.1}ms",
                found.pixels, at[0], at[1]
            );
        }
    }

    /// Paint a square of one colour, `size` pixels across, centred on (cx, cy).
    fn paint(data: &mut [u8], w: usize, cx: usize, cy: usize, size: usize, yuv: [u8; 3]) {
        let [y, u, v] = yuv;
        for py in cy - size / 2..cy + size / 2 {
            for m in (cx - size / 2) / 2..(cx + size / 2) / 2 {
                let i = py * w * 2 + m * 4;
                data[i..i + 4].copy_from_slice(&[u, y, v, y]);
            }
        }
    }

    fn geometry(turn: Turn) -> Geometry {
        Geometry {
            fx: 100.0,
            fy: 100.0,
            cx: 160.0,
            cy: 120.0,
            distortion: Vec::new(),
            turn,
        }
    }

    /// **The orientation, which is what the old runtime got wrong per variant.** On a camera
    /// mounted a quarter turn clockwise, a dot to the *right* of the delivered frame's centre is
    /// *below* centre once upright — so the ray must point down (+y), and its pixel must agree
    /// with where `uyvy::Turn` puts that same pixel.
    #[test]
    fn the_ray_is_in_the_upright_camera_frame() {
        let g = geometry(Turn::Right);
        let ray = g.ray(260.0, 120.0); // 100 px right of centre in the raw frame
        assert!(
            (ray[0]).abs() < 1e-9 && (ray[1] - 1.0).abs() < 1e-9,
            "{ray:?}"
        );
        // A dot above centre in the raw frame is to the right once upright.
        let ray = g.ray(160.0, 20.0);
        assert!(
            (ray[0] - 1.0).abs() < 1e-9 && ray[1].abs() < 1e-9,
            "{ray:?}"
        );

        // The pixel readout and the ray agree on which way is which.
        let [ux, uy] = g.upright_px(260.0, 120.0, 320, 240);
        let (uw, uh) = Turn::Right.upright(320, 240);
        assert!(uy > uh as f64 / 2.0 + 50.0, "below centre: {uy}");
        assert!((ux - (uw as f64 - 1.0) / 2.0).abs() < 1.0, "centred: {ux}");

        // Unturned is the identity.
        assert_eq!(geometry(Turn::None).ray(260.0, 120.0), [1.0, 0.0]);
    }

    /// Undistortion inverts the model it undoes.
    #[test]
    fn undistortion_inverts_the_distortion_model() {
        let mut g = geometry(Turn::None);
        g.distortion = vec![-0.3, 0.1, 0.001, -0.002, 0.0];
        let (x, y) = (0.4f64, -0.25f64);
        let r2 = x * x + y * y;
        let radial = 1.0 + r2 * (-0.3 + r2 * 0.1);
        let xd = x * radial + 2.0 * 0.001 * x * y + -0.002 * (r2 + 2.0 * x * x);
        let yd = y * radial + 0.001 * (r2 + 2.0 * y * y) + 2.0 * -0.002 * x * y;
        let [ux, uy] = g.ray(xd * 100.0 + 160.0, yd * 100.0 + 120.0);
        assert!((ux - x).abs() < 1e-4 && (uy - y).abs() < 1e-4, "{ux},{uy}");
    }
}
