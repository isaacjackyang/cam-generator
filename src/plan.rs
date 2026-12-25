//! From the parameters to all dimensions: chooses what is automatic, checks what can be made and examines the motion.

use crate::barrel::{apart, sparse, Step, Track};
use crate::forces::Loads;
use crate::geom::*;
use crate::kinematics::{Drive, Guide, Slide, State};
use crate::spatial::{Body, Way};
use crate::tracks;
use crate::motion::{Course, Jet, Piece};
use crate::params::*;
use crate::solids::{Path, Seg, FIT};
use crate::bspline::{dist_point_segment, BSpline};
use std::cell::RefCell;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::ops::RangeInclusive;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

thread_local! {
    /// Tells the plans of this thread that nobody waits for them any more.
    static STOP: RefCell<Option<Arc<AtomicBool>>> = const { RefCell::new(None) };
}

/// Runs `f`. Plans that it makes give up soon after `stop` has become true.
pub fn unless_stopped<T>(stop: &Arc<AtomicBool>, f: impl FnOnce() -> T) -> T {
    let before = STOP.replace(Some(stop.clone()));
    let result = f();
    STOP.set(before);
    result
}

fn stopped() -> bool {
    STOP.with_borrow(|s| s.as_ref().is_some_and(|s| s.load(Ordering::Relaxed)))
}

/// Hints for the user.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Messages {
    /// What the program has chosen or what is good to know.
    pub notes: Vec<String>,
    /// Problems to solve.
    pub warnings: Vec<String>,
}

fn in_range(zh: &str, en: &str, v: f64, range: RangeInclusive<f64>) -> Result<(), String> {
    if range.contains(&v) {
        return Ok(());
    }
    let [lo, hi] = [range.start(), range.end()].map(|v| plain(*v, 3));
    Err(format!("{zh}必須在 {lo} ~ {hi} 之間，目前是 {v} ({en} must be between {lo} and {hi})"))
}

/// A length that is entered, or 0 if it is automatic.
pub(crate) fn length_or_auto(zh: &str, en: &str, v: f64) -> Result<(), String> {
    if v == 0.0 { Ok(()) } else { in_range(zh, en, v, limits::MIN_STEP..=limits::MAX_LENGTH).map_err(|e| format!("{e}；0 = 自動 (0 = automatic)")) }
}

/// Rounded up to a number that is easy to measure.
pub(crate) fn tidy(v: f64) -> f64 {
    let steps = if v < 10.0 { 10.0 } else { 2.0 };
    (v * steps - 1e-6).ceil() / steps
}

/// Rounded up to three decimals, for limits in messages.
pub(crate) fn up(v: f64) -> String {
    plain((v * 1000.0 - 1e-6).ceil() / 1000.0, 3)
}

/// Rounded down to three decimals.
pub(crate) fn down(v: f64) -> String {
    plain((v * 1000.0 + 1e-6).floor() / 1000.0, 3)
}

// ---------------------------------------------------------------------------
// bore and holes

/// Bore diameters up to which a key is used, its width and the depth of the keyway in the hub: DIN 6885-1, JIS B 1301.
const KEYS: [(f64, f64, f64); 16] = [
    (8.0, 2.0, 1.0),
    (10.0, 3.0, 1.4),
    (12.0, 4.0, 1.8),
    (17.0, 5.0, 2.3),
    (22.0, 6.0, 2.8),
    (30.0, 8.0, 3.3),
    (38.0, 10.0, 3.3),
    (44.0, 12.0, 3.3),
    (50.0, 14.0, 3.8),
    (58.0, 16.0, 4.3),
    (65.0, 18.0, 4.4),
    (75.0, 20.0, 4.9),
    (85.0, 22.0, 5.4),
    (95.0, 25.0, 5.4),
    (110.0, 28.0, 6.4),
    (130.0, 32.0, 7.4),
];

/// Width and depth of the keyway for a bore.
pub fn standard_key(bore: f64) -> (f64, f64) {
    let (d, b, t) = KEYS.into_iter().find(|k| bore <= k.0).unwrap_or(KEYS[KEYS.len() - 1]);
    // outside of the table the key grows or shrinks with the bore
    let k = if bore < 6.0 { bore / 6.0 } else if bore > d { bore / d } else { 1.0 };
    let tenth = |v: f64| (v * k * 10.0).round() / 10.0;
    (tenth(b), tenth(t))
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BoreShapeOf {
    Round,
    /// Half of the width of the keyway and the distance of its bottom from the axis.
    Keyway { half: f64, top: f64 },
    Polygon { corners: usize },
}

/// Bore of the cam.
#[derive(Clone, Copy, Debug)]
pub struct BoreGeo {
    pub shape: BoreShapeOf,
    /// Radius, or half of the distance between flats.
    pub r: f64,
    /// Direction of the keyway or a flat in the frame of the cam [rad].
    pub angle: f64,
}

impl BoreGeo {
    fn new(b: &Bore) -> Result<Option<BoreGeo>, String> {
        if !b.enabled {
            return Ok(None);
        }
        in_range("軸孔尺寸", "bore.size", b.size, limits::MIN_STEP..=limits::MAX_LENGTH)?;
        in_range("軸孔方向角", "bore.angle", b.angle, -360.0..=360.0)?;
        let r = 0.5 * b.size;
        let shape = match b.shape {
            BoreShape::Round => BoreShapeOf::Round,
            BoreShape::Square => BoreShapeOf::Polygon { corners: 4 },
            BoreShape::Hex => BoreShapeOf::Polygon { corners: 6 },
            BoreShape::Keyway => {
                length_or_auto("鍵槽寬度", "bore.key_width", b.key_width)?;
                length_or_auto("鍵槽深度", "bore.key_depth", b.key_depth)?;
                let (width, depth) = standard_key(b.size);
                let width = if b.key_width > 0.0 { b.key_width } else { width };
                let depth = if b.key_depth > 0.0 { b.key_depth } else { depth };
                if width > 0.8 * b.size {
                    let max = down(0.8 * b.size);
                    return Err(format!("鍵槽太寬，這個軸孔最多 {max} mm (bore.key_width at most {max})"));
                }
                BoreShapeOf::Keyway { half: 0.5 * width, top: r + depth }
            }
        };
        Ok(Some(BoreGeo { shape, r, angle: FRAC_PI_2 + b.angle.to_radians() }))
    }

    /// Radius of the circle around it.
    pub fn reach(&self) -> f64 {
        match self.shape {
            BoreShapeOf::Round => self.r,
            BoreShapeOf::Keyway { half, top } => top.hypot(half),
            BoreShapeOf::Polygon { corners } => self.r / (PI / corners as f64).cos(),
        }
    }

    pub fn path(&self) -> Path {
        let path = match self.shape {
            BoreShapeOf::Round => Path::circle(V3::ZERO, self.r),
            BoreShapeOf::Keyway { half, top } => {
                let a = (half / self.r).asin();
                let x = self.r * a.cos();
                Path(vec![
                    Seg::Arc { c: V3::ZERO, r: self.r, from: a, to: TAU - a },
                    Seg::Line { a: v2(x, -half), b: v2(top, -half) },
                    Seg::Line { a: v2(top, -half), b: v2(top, half) },
                    Seg::Line { a: v2(top, half), b: v2(x, half) },
                ])
            }
            BoreShapeOf::Polygon { corners } => {
                let rc = self.reach();
                let at = |k: usize| TAU * (k as f64 - 0.5) / corners as f64;
                Path::polygon(&(0..corners).map(|k| v2(at(k).cos(), at(k).sin()) * rc).collect::<Vec<_>>())
            }
        };
        path.rotated(self.angle)
    }
}

/// Bolt holes on a circle.
#[derive(Clone, Copy, Debug)]
pub struct HoleCircle {
    pub count: u32,
    /// Radius of the holes and of their circle.
    pub hole: f64,
    pub circle: f64,
    first: f64,
    /// Holes in a line instead: X of the first one, their distance, and Y.
    row: Option<[f64; 3]>,
}

impl HoleCircle {
    pub fn centers(&self) -> impl Iterator<Item = V3> + '_ {
        (0..self.count).map(|k| match self.row {
            Some([x, apart, y]) => v2(x + apart * k as f64, y),
            None => V3::X.rot_z(self.first + TAU * k as f64 / self.count as f64) * self.circle,
        })
    }

    pub fn paths(&self) -> impl Iterator<Item = Path> + '_ {
        self.centers().map(|c| Path::circle(c, self.hole))
    }
}

// ---------------------------------------------------------------------------
// the plan

/// Groove of a face cam.
#[derive(Clone, Copy, Debug)]
pub struct Groove {
    pub depth: f64,
    /// Half of its width.
    pub half: f64,
    /// Radius of the disc.
    pub outer: f64,
    /// Lower part of the groove of a conjugate cam.
    pub step: Option<Step>,
}

/// Second cam of a conjugate cam. It lies behind the first one, and both are one piece.
#[derive(Clone, Copy, Debug)]
pub struct Second {
    pub drive: Drive,
    /// Distance of its edge from the way of its roller.
    pub half: f64,
    /// Distance between the cams, and radius of the cylinder that connects them.
    pub gap: f64,
    pub neck: f64,
    /// Distance between the rollers [mm] or angle between the arms [rad].
    pub spacing: f64,
}

/// Ridge of a face cam, between two rollers. The first roller touches its outer side and lifts the follower.
#[derive(Clone, Copy, Debug)]
pub struct Ridge {
    pub height: f64,
    /// Radius of the disc.
    pub outer: f64,
    /// Second roller, inside of the ridge, and the distance of the side it touches from its middle.
    pub drive: Drive,
    pub half: f64,
    /// Distance between the rollers [mm] or angle between their arms [rad].
    pub spacing: f64,
}

#[derive(Clone, Debug)]
pub enum Form {
    /// Plate cam, or face cam if it has a groove or a ridge, or conjugate cam if it has a second cam.
    Disc { drive: Drive, groove: Option<Groove>, ridge: Option<Ridge>, second: Option<Second>, thickness: f64 },
    Barrel(Track),
}

/// The cam and its follower at one angle.
#[derive(Clone, Copy, Debug)]
pub struct Sample {
    /// Cam angle [rad].
    pub angle: f64,
    /// Position [mm or rad] and its derivatives by the cam angle in radians.
    pub jet: Jet,
    /// [rad]
    pub pressure_angle: f64,
    /// Radius of curvature of the cam where the follower touches it [mm]: negative where the cam is hollow, infinite where it is
    /// straight. For barrel cams that of the unrolled groove, without a sign.
    pub radius: f64,
    /// Middle of the roller and point where it touches the cam, in the frame of the cam. Barrel cams: arc length around the
    /// cylinder and height, unrolled.
    pub middle: V3,
    pub touch: V3,
    /// Pressure angle, radius of curvature, middle and touching point of the second roller, if there are two.
    pub second: Option<(f64, f64, V3, V3)>,
}

/// Dimensions, all in mm. What a cam does not have is 0.
#[derive(Clone, Copy, Debug, Default)]
pub struct Dims {
    /// Radius of the base circle.
    pub base: f64,
    /// Distance from the axis to the lowest position of the middle of the roller.
    pub prime: f64,
    /// Radius of the roller.
    pub roller: f64,
    pub roller_width: f64,
    /// Distance to the pivot of the arm.
    pub pivot: f64,
    /// Smallest and largest radius of the profile (groove: of its inner and outer side; ridge: what the second roller leaves free around
    /// the axis, and of the outer side).
    pub smallest: f64,
    pub largest: f64,
    /// Length along the axis without hubs.
    pub length: f64,
    /// Radius that a flat follower needs.
    pub face: f64,
    /// Bottom of the roller above the bottom of the groove.
    pub gap: f64,
    /// Smallest thickness of a ridge.
    pub ridge: f64,
    /// Way of a linear cam while the motion runs once.
    pub travel: f64,
    /// Distance between the two faces or rollers that a cam of constant breadth or diameter touches.
    pub twin: f64,
    /// Where an oscillating flat face touches the cam: smallest and largest distance along the face from the pivot.
    pub shoe: [f64; 2],
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Peaks {
    /// Largest pressure angle [rad] and the one wanted.
    pub pressure_angle: f64,
    pub wanted: f64,
    /// Smallest convex and hollow radius of curvature of the cam; infinite if there is none.
    pub convex: f64,
    pub hollow: f64,
    /// Largest velocity, acceleration and jerk per second [mm or rad].
    pub velocity: f64,
    pub acceleration: f64,
    pub jerk: f64,
}

/// A checked cam.
#[derive(Clone, Debug)]
pub struct Plan {
    pub spec: CamSpec,
    pub course: Course,
    pub form: Form,
    pub dims: Dims,
    pub bore: Option<BoreGeo>,
    /// Radius and length of the hubs on the left and on the right.
    pub hubs: [Option<(f64, f64)>; 2],
    pub bolts: Option<HoleCircle>,
    pub samples: Vec<Sample>,
    pub peaks: Peaks,
    pub loads: Loads,
    pub msg: Messages,
}

/// Step between samples [rad].
pub(crate) const STEP: f64 = 0.5 * PI / 180.0;

/// Room between the roller or a flat face and what is beside it, as a share of the size.
const MARGIN: f64 = 0.1;

/// What the shape of the cam has to respect.
#[derive(Clone, Copy)]
struct Needs {
    /// Distance from the middle of the roller to the cam.
    half: f64,
    groove: bool,
    /// The roller touches the cam from inside.
    inside: bool,
    /// How much further away the outer side of a groove is.
    relief: f64,
    /// Curvature radius that is wanted [mm], and the least one that can be made.
    radius: f64,
    /// Radius around the axis for the bore and the hubs.
    core: f64,
}

/// How well a disc cam turns out.
struct Verdict {
    pressure: f64,
    /// Smallest radius of curvature where the roller could undercut.
    radius: f64,
    smallest: f64,
}

/// Curvature radius of the edge of the cam where the middle of the roller runs with the curvature `k` at the distance `half`.
fn edge_radius(k: f64, half: f64) -> f64 {
    if k.abs() < 1e-12 { f64::INFINITY } else { 1.0 / k - half }
}

/// The curvature radius that decides whether the follower undercuts: of the side of the groove or the edge on which the way of the
/// roller is bent more tightly.
fn critical_radius(k: f64, needs: &Needs, flat: bool) -> f64 {
    if flat {
        1.0 / k
    } else if k > 1e-12 && !needs.inside {
        1.0 / k - needs.half
    } else if (needs.groove || needs.inside) && k < -1e-12 {
        -1.0 / k - needs.half - needs.relief
    } else {
        f64::INFINITY
    }
}

fn judge(drive: &Drive, course: &Course, needs: &Needs, step: f64) -> Verdict {
    let flat = drive.guide.is_flat();
    let mut v = Verdict { pressure: 0.0, radius: f64::INFINITY, smallest: f64::INFINITY };
    for (piece, angle) in course.samples(step) {
        let s = drive.state(piece.jet(angle));
        v.pressure = v.pressure.max(s.pressure_angle());
        v.smallest = v.smallest.min(if needs.inside { s.p.norm() - needs.half } else { (s.p - s.normal * needs.half).norm() });
    }
    // a flat face undercuts where the radius is negative; a short, steep motion has its smallest radius for a moment only
    v.radius = least_of(course, step, &|piece, angle| critical_radius(drive.state(piece.jet(angle)).curvature, needs, flat));
    v
}

/// Smallest value of a function of the motion over the whole turn.
pub(crate) fn least_of(course: &Course, step: f64, f: &dyn Fn(&Piece, f64) -> f64) -> f64 {
    let mut best = f64::INFINITY;
    for piece in &course.pieces {
        let f = |angle: f64| f(piece, angle);
        let angles: Vec<f64> = piece.samples(step).collect();
        let values: Vec<f64> = angles.iter().map(|a| f(*a)).collect();
        best = values.iter().copied().fold(best, f64::min);
        for i in 1..angles.len() - 1 {
            if !piece.dwell && values[i] <= values[i - 1] && values[i] <= values[i + 1] && values[i].is_finite() {
                best = best.min(least_between(&f, angles[i - 1], angles[i + 1]));
            }
        }
    }
    best
}

/// Smallest value of a function with one minimum between `a` and `b`.
fn least_between(f: &impl Fn(f64) -> f64, mut a: f64, mut b: f64) -> f64 {
    const K: f64 = 0.618_033_988_749_895;
    let (mut c, mut d) = (b - K * (b - a), a + K * (b - a));
    let (mut fc, mut fd) = (f(c), f(d));
    for _ in 0..24 {
        if fc < fd {
            (b, d, fd) = (d, c, fc);
            c = b - K * (b - a);
            fc = f(c);
        } else {
            (a, c, fc) = (c, d, fd);
            d = a + K * (b - a);
            fd = f(d);
        }
    }
    fc.min(fd)
}

/// The smallest size, starting at `from`, that `fits`, rounded up.
pub(crate) fn smallest_size(from: f64, fits: impl Fn(f64) -> bool) -> Option<f64> {
    size_between(from, limits::MAX_LENGTH, fits)
}

/// The same for sizes that are not larger than `most`.
pub(crate) fn size_between(from: f64, most: f64, fits: impl Fn(f64) -> bool) -> Option<f64> {
    let (mut below, mut size) = (from, from);
    while !fits(size) {
        if stopped() {
            return None;
        }
        below = size;
        size = size * 1.03 + 0.05;
        if size > most {
            return None;
        }
    }
    for _ in 0..24 {
        let middle = 0.5 * (below + size);
        if fits(middle) { size = middle } else { below = middle }
    }
    // diameters are rounded, and more of a size need not be better for arms
    (0..6).map(|i| tidy(2.0 * size) / 2.0 + 0.25 * i as f64).find(|r| fits(*r)).or(Some(size))
}

/// Distance to the pivot at which the arm is at a right angle to the line to the axis in the middle of its way.
fn good_pivot(prime: f64, arm: f64, lift: f64) -> f64 {
    tidy((prime + 0.5 * arm * lift).hypot(arm))
}

const CROSSING: &str = "滾子在別的位置會切到凸輪輪廓，請加大基圓或縮小滾子 (the roller cuts into another part of the cam: use a larger base circle or a smaller roller)";

pub(crate) const CLOSE: &str = "兩個滾子太近，中間的凸脊太薄；請加大滾子中心距，或填 0 自動決定 (the ridge is too thin: use a larger follower.roller_spacing, 0 = automatic)";

const NARROW: &str = "升降太急，中間的凸脊會太薄；請拉長升程、回程的角度，或加大基圓 (the motion is too steep for a ridge: use longer segments or a larger base circle)";

impl Plan {
    pub fn new(spec: &CamSpec) -> Result<Plan, String> {
        let mut automatic = None;
        let first = Plan::with_base(spec, 1.0, &mut automatic);
        if spec.cam.is_spatial() || spec.body.base_diameter != 0.0 || !matches!(&first, Err(e) if e == CROSSING || e == NARROW) {
            return first;
        }
        // narrow valleys of the motion become wider on a larger cam
        (1..=16).filter(|_| !stopped()).find_map(|k| Plan::with_base(spec, 1.12f64.powi(k), &mut automatic).ok()).map_or(first, Ok)
    }

    /// `larger`: how much larger than necessary for pressure angle, curvature and bore the automatic base circle is. `automatic`: the
    /// radius of the latter, once it is known.
    fn with_base(spec: &CamSpec, larger: f64, automatic: &mut Option<f64>) -> Result<Plan, String> {
        if stopped() {
            return Err("計算已停止 (stopped)".into());
        }
        let spec = spec.clone();
        let (f, m, b) = (&spec.follower, &spec.motion, &spec.body);
        let oscillating = spec.oscillating();
        let mut msg = Messages::default();

        // ---- what goes together
        if spec.cam == CamKind::Linear {
            return Plan::linear(spec, larger, automatic);
        }
        let twin = spec.cam == CamKind::Constant;
        if twin && f.tip == Tip::Knife {
            return Err("等寬等徑凸輪只能使用平底（等寬）或滾子（等徑） (cam constant needs follower.tip flat or roller)".into());
        }
        if twin && f.tip == Tip::Roller && f.offset != 0.0 {
            return Err("等徑凸輪的兩個滾子必須對準凸輪軸，偏置量請設為 0 (follower.offset must be 0 for cam constant)".into());
        }
        if spec.cam != CamKind::Plate && !twin && f.tip != Tip::Roller {
            return Err(format!("{}只能使用滾子從動件 (this kind of cam needs follower.tip roller)", spec.cam.label_zh()));
        }
        if f.movement == Movement::Oscillating {
            if spec.cam == CamKind::Cone {
                return Err("圓錐凸輪只支援直動從動件 (cone cams need follower.movement translating)".into());
            }
            if twin {
                return Err("等寬等徑凸輪只支援直動從動件 (cam constant needs follower.movement translating)".into());
            }
        }
        let mut course = Course::of(m, if oscillating { 1f64.to_radians() } else { 1.0 }, spec.cam.cycle())?;
        let index = spec.cam == CamKind::Index;
        if index {
            course = one_station(&spec, course, &mut msg)?;
        } else {
            msg.notes.extend(moved_down(&spec, &course));
        }
        if spec.cam == CamKind::Cone {
            in_range("錐角", "body.cone_angle", b.cone_angle, limits::CONE)?;
        }
        let lift = course.range[1];
        if oscillating && !index && lift > 90f64.to_radians() {
            return Err("擺動角度最多 90° (motion.segments[].to at most 90 for an oscillating follower)".into());
        }
        in_range("轉速", "motion.rpm", m.rpm, limits::RPM)?;
        spec.load.check()?;
        spec.machining.check()?;
        if m.max_pressure_angle != 0.0 {
            in_range("容許壓力角", "motion.max_pressure_angle", m.max_pressure_angle, limits::PRESSURE_ANGLE)?;
        }
        let wanted = wanted_angle(&spec);
        let turn = if m.direction == Turn::Ccw { 1.0 } else { -1.0 };

        // ---- bore, hubs, bolt holes
        let bore = BoreGeo::new(&spec.bore)?;
        let wall = bore.map_or(0.5, |b| (0.1 * b.r).clamp(0.5, 4.0));
        let mut hubs = [None; 2];
        for (i, hub) in [&spec.hub_left, &spec.hub_right].into_iter().enumerate() {
            if !hub.enabled {
                continue;
            }
            let (zh, en) = [("背面輪轂", "hub_left"), ("正面輪轂", "hub_right")][i];
            in_range(&format!("{zh}直徑"), &format!("{en}.diameter"), hub.diameter, limits::MIN_STEP..=limits::MAX_LENGTH)?;
            in_range(&format!("{zh}長度"), &format!("{en}.length"), hub.length, limits::MIN_STEP..=limits::MAX_LENGTH)?;
            if let Some(b) = bore {
                let min = 2.0 * (b.reach() + wall);
                if hub.diameter < min - 1e-6 {
                    let min = up(min);
                    return Err(format!("{zh}直徑太小，軸孔需要至少 {min} mm ({en}.diameter must be at least {min} around the bore)"));
                }
            }
            hubs[i] = Some((0.5 * hub.diameter, hub.length));
        }
        let hub_radius = hubs.iter().flatten().map(|h| h.0).fold(0.0, f64::max);
        let bore_reach = bore.map_or(0.0, |b| b.reach() + wall);
        // inside of the bolt holes
        let inside = hub_radius.max(bore_reach);
        let with_bolts = spec.bolts.enabled && (!spec.cam.is_spatial() || spec.cam == CamKind::End);
        // the edge of a hub must not touch that of the cam
        let mut core = bore_reach.max(if hub_radius > 0.0 { hub_radius + 0.5 } else { 0.0 });
        if spec.bolts.enabled {
            let h = &spec.bolts;
            if !limits::BOLTS.contains(&h.count) {
                return Err(format!("螺絲孔數量必須是 1 ~ {} (bolts.count)", limits::BOLTS.end()));
            }
            in_range("螺絲孔直徑", "bolts.diameter", h.diameter, limits::MIN_STEP..=limits::MAX_LENGTH)?;
            length_or_auto("螺絲孔節圓直徑", "bolts.circle_diameter", h.circle_diameter)?;
            in_range("螺絲孔方向角", "bolts.angle", h.angle, -360.0..=360.0)?;
            if with_bolts {
                let least = bolt_circle(h, inside, wall);
                core = core.max(if h.circle_diameter > 0.0 { 0.5 * h.circle_diameter } else { least } + 0.5 * h.diameter + wall);
            } else {
                msg.notes.push(format!("{}沒有螺絲孔，已忽略這項設定 (bolts are not used for this kind of cam)", spec.cam.label_zh()));
            }
        }

        // the cylinder between conjugate cams is a bit smaller than both of them
        if spec.cam == CamKind::Conjugate {
            core = (core + 0.5).max(core / NECK);
        }
        // sizes that are chosen automatically leave a stronger wall around the bore
        let roomy = core.max(bore.map_or(0.0, |b| b.reach() + 0.5 * b.r));

        // ---- roller and groove
        // an end cam is one wall of a groove, the ridge of an indexing cam lies between grooves
        let grooved = spec.cam.is_grooved() || spec.cam.is_spatial();
        let end = spec.cam == CamKind::End;
        let conjugate = spec.cam == CamKind::Conjugate;
        let (stepped, ridged) = (spec.stepped(), spec.ridged());
        let mut dims = Dims::default();
        if f.tip == Tip::Roller {
            in_range("滾子直徑", "follower.roller_diameter", f.roller_diameter, limits::MIN_STEP..=limits::MAX_LENGTH)?;
            length_or_auto("滾子寬度", "follower.roller_width", f.roller_width)?;
            dims.roller = 0.5 * f.roller_diameter;
        }
        let mut clearance = 0.0;
        if grooved {
            in_range("溝槽間隙", "body.clearance", b.clearance, limits::CLEARANCE)?;
            length_or_auto("溝槽深度", "body.groove_depth", b.groove_depth)?;
            length_or_auto("外徑", "body.outer_diameter", b.outer_diameter)?;
            clearance = if end { 0.0 } else { b.clearance };
            if end {
                // a spring holds the roller
            } else if index {
                if clearance == 0.0 {
                    msg.notes.push("滾子兩側都剛好貼著凸脊，沒有間隙；實際組裝請調整轉盤與凸輪的距離 (the rollers touch both sides without play)".into());
                }
            } else if ridged {
                msg.notes.push(
                    "凸脊夾持：滾子 A 在凸脊外側（圓柱凸輪是上側）推動從動件，滾子 B 從另一側夾住；預壓請用偏心軸銷調整 (a ridge between two rollers)".into(),
                );
            } else if stepped {
                msg.notes.push(
                    "共軛溝槽：大滾子只接觸把從動件推高的一側，下方的小滾子只接觸另一側，沒有背隙；預壓請用偏心軸銷調整 (two rollers, each on one side of the groove)".into(),
                );
            } else if clearance == 0.0 {
                msg.notes.push("溝槽間隙是 0，滾子會同時摩擦兩側；實際加工請留一點間隙 (a roller needs some clearance to turn)".into());
            }
        }
        if twin {
            in_range("間隙", "body.clearance", b.clearance, limits::CLEARANCE)?;
            if b.clearance == 0.0 {
                msg.notes.push("從動件兩側都剛好貼著凸輪，沒有間隙；實際加工請留一點間隙 (the follower touches both sides without play)".into());
            }
        }
        if conjugate {
            in_range("滾子間隙", "body.clearance", b.clearance, limits::CLEARANCE)?;
            length_or_auto("兩片凸輪的間距", "body.gap", b.gap)?;
        }
        if conjugate || ridged {
            let (range, zh) = if oscillating { (1.0..=350.0, "兩支搖臂的夾角") } else { (limits::MIN_STEP..=limits::MAX_LENGTH, "兩個滾子的中心距") };
            if f.roller_spacing != 0.0 {
                in_range(zh, "follower.roller_spacing", f.roller_spacing, range).map_err(|e| format!("{e}；0 = 自動 (0 = automatic)"))?;
            }
            if conjugate && b.clearance == 0.0 {
                msg.notes.push("兩個滾子都剛好貼著凸輪，沒有間隙；實際組裝請用偏心軸銷調整，或設定滾子間隙 (both rollers touch without play)".into());
            }
        }
        if !spec.cam.is_spatial() || end {
            in_range(if end { "底板厚度" } else { "凸輪厚度" }, "body.thickness", b.thickness, limits::MIN_STEP..=limits::MAX_LENGTH)?;
        }
        if !spec.cam.is_spatial() {
            length_or_auto("基圓直徑", "body.base_diameter", b.base_diameter)?;
        } else if oscillating && spec.cam != CamKind::Sphere {
            let lengths = [("搖臂長度", "follower.arm_length", f.arm_length), ("樞軸距離", "follower.pivot_distance", f.pivot_distance)];
            for (zh, en, v) in lengths {
                length_or_auto(if index { "轉盤半徑" } else { zh }, en, v)?;
            }
            if !index && f.arm_length == 0.0 {
                return Err("請輸入搖臂長度 (follower.arm_length must not be 0)".into());
            }
            if !index {
                room_for_pivot(f.arm_length, dims.roller)?;
            }
        }
        // one side of a ridge touches the first roller, all of the play is on the other one
        let half = dims.roller + if ridged || index { 0.0 } else { 0.5 * clearance };
        let second_half = dims.roller + b.clearance;
        // the rollers of a conjugate groove share its depth
        let rollers = if stepped { 2.0 } else { 1.0 };
        dims.gap = if grooved && !end { (0.03 * f.roller_diameter).clamp(0.1, 1.0) + tracks::hollow(&spec) } else { 0.0 };
        let depth = if !grooved {
            0.0
        } else if b.groove_depth > 0.0 {
            b.groove_depth
        } else if f.roller_width > 0.0 {
            rollers * (f.roller_width + dims.gap)
        } else {
            let usual = tidy(if stepped { 1.0 } else { 0.6 } * f.roller_diameter);
            if spec.cam == CamKind::Groove { usual.min(0.7 * b.thickness) } else { usual }
        };
        let share = depth / rollers;
        dims.roller_width = if f.roller_width > 0.0 { f.roller_width } else if grooved { share - dims.gap } else { b.thickness };
        if grooved && !end && dims.roller_width > share - dims.gap + 1e-9 {
            // only where the user has entered both
            dims.gap = share - dims.roller_width;
            if dims.gap < 0.0 {
                return Err(format!(
                    "滾子寬度 {} mm 太大，溝槽深度 {} mm 放不下{} (follower.roller_width must not exceed {})",
                    plain(dims.roller_width, 3),
                    plain(depth, 3),
                    if stepped { "兩個滾子" } else { "" },
                    down(share)
                ));
            }
        }
        if dims.roller_width <= 0.0 && f.tip == Tip::Roller {
            return Err("溝槽太淺，放不下滾子 (body.groove_depth is too small for a roller)".into());
        }
        let step = if stepped {
            let d = f.roller_diameter;
            let relief = (0.03 * d).clamp(0.2, 1.0).min(0.1 * d);
            // the lower part of the groove has to be narrower, or no cutter gets to it from above
            let max = d - 2.0 * relief - (0.05 * d).min(0.1);
            length_or_auto("小滾子直徑", "follower.second_roller_diameter", f.second_roller_diameter)?;
            let small = if f.second_roller_diameter > 0.0 { f.second_roller_diameter } else { tidy(0.75 * d).min(max) };
            if small > max {
                let max = down(max);
                return Err(format!("小滾子直徑最多 {max} mm，下層溝槽才能比上層窄 (follower.second_roller_diameter at most {max})"));
            }
            Some(Step { depth: dims.roller_width + 0.5 * dims.gap, roller: 0.5 * small, half: 0.5 * (small + clearance), relief })
        } else {
            None
        };
        let relief = step.map_or(0.0, |s| s.relief);
        if spec.cam == CamKind::Groove && depth > b.thickness - 0.5 {
            let max = down(b.thickness - 0.5);
            return Err(format!("溝槽深度太大，厚度 {} mm 的凸輪最多 {max} mm (body.groove_depth at most {max})", plain(b.thickness, 3)));
        }

        let gap = if !conjugate { 0.0 } else if b.gap > 0.0 { b.gap } else { tidy((0.3 * b.thickness).max(2.0)) };
        if conjugate && dims.roller_width > b.thickness + gap {
            let max = down(b.thickness + gap);
            return Err(format!("滾子太寬，會碰到另一片凸輪，最多 {max} mm (follower.roller_width at most {max}, or a larger body.gap)"));
        }

        // ---- the size of the cam
        let edge = (0.4 * f.roller_diameter).max(3.0);
        let form = if spec.cam.is_spatial() {
            let given = tracks::Given { spec: &spec, course: &course, turn, roller: dims.roller, half, second_half, step, depth, edge, core, roomy, wanted };
            let t = given.find()?;
            dims.length = t.length;
            if t.rib.is_some() {
                dims.ridge = t.thickness(2.0 * STEP);
            }
            if let Way::Swing { pivot, .. } = t.ride.way {
                dims.pivot = pivot.xy_norm();
            }
            Form::Barrel(t)
        } else {
            let needs = Needs {
                half,
                groove: grooved && !ridged,
                inside: false,
                relief,
                radius: match f.tip {
                    Tip::Roller => (0.25 * dims.roller).max(0.5),
                    Tip::Flat => (0.1 * lift).max(1.0),
                    Tip::Knife => 1.0,
                },
                core,
            };
            if f.tip != Tip::Flat || oscillating {
                in_range(if oscillating { "平底到樞軸的距離" } else { "偏置量" }, "follower.offset", f.offset, -limits::MAX_LENGTH..=limits::MAX_LENGTH)?;
            }
            if oscillating {
                in_range("搖臂長度", "follower.arm_length", f.arm_length, limits::MIN_STEP..=limits::MAX_LENGTH)?;
                length_or_auto("樞軸距離", "follower.pivot_distance", f.pivot_distance)?;
                if f.tip == Tip::Flat && f.offset.abs() > 0.5 * f.arm_length {
                    return Err("平底離樞軸太遠，最多是搖臂長度的一半 (follower.offset at most half of follower.arm_length for an oscillating flat face)".into());
                }
                // the pins of the roller and of the pivot need some material between them
                room_for_pivot(f.arm_length, dims.roller)?;
            }
            let guide = |base: f64| -> Option<Guide> {
                let prime = base + half;
                if f.tip == Tip::Flat && oscillating {
                    let (sense, height) = (if f.pivot_side == HandSide::Left { 1.0 } else { -1.0 }, base + f.offset);
                    let across = if f.pivot_distance > 0.0 { (f.pivot_distance.powi(2) - height * height).max(0.0).sqrt() } else { f.arm_length };
                    (across > 0.0).then(|| Guide::Tilt { pivot: v2(-sense * across, height), offset: f.offset, sense })
                } else if f.tip == Tip::Flat {
                    Some(Guide::Face { y0: base })
                } else if oscillating {
                    let distance = if f.pivot_distance > 0.0 { f.pivot_distance } else { good_pivot(prime, f.arm_length, lift) };
                    let guide = Guide::arm(prime, f.arm_length, distance, f.pivot_side)?;
                    // the arm must not reach the straight position
                    let cos = (distance * distance + f.arm_length * f.arm_length - prime * prime) / (2.0 * distance * f.arm_length);
                    (cos.acos() + lift < 0.95 * PI).then_some(guide)
                } else {
                    (f.offset.abs() < 0.95 * prime).then(|| Guide::Line { x: f.offset, y0: (prime * prime - f.offset * f.offset).sqrt() })
                }
            };
            let second = |guide: Guide| {
                let back = |spacing: f64| {
                    let (guide, spacing) = guide.opposite(lift, spacing);
                    // the second roller of a ridge moves the same way as the first one, but the cam is on its other side
                    (Drive { guide, turn, back: conjugate, slide: None }, spacing)
                };
                let entered = if oscillating { f.roller_spacing.to_radians() } else { f.roller_spacing };
                if !ridged || entered > 0.0 {
                    return back(entered);
                }
                let first = Drive::new(guide, turn);
                let steepest = course.samples(4.0 * STEP).map(|(p, a)| first.state(p.jet(a)).pressure_angle()).fold(0.0, f64::max);
                let turned = |c: f64| if oscillating { tidy((2.0 * (0.5 * c / f.arm_length).min(0.9).asin()).to_degrees()).to_radians() } else { c };
                back(turned(roller_distance(f.roller_diameter, steepest, 1.0, |c| ridge_thickness(&first, half, &back(turned(c)).0, second_half, &course, 4.0 * STEP))))
            };
            // whether the second roller is on the same side of the axis as the first one
            let beside = |d: &Drive, piece: &Piece, angle: f64| {
                let p = d.state(piece.jet(angle)).p;
                match d.guide {
                    Guide::Arm { pivot, sense, .. } => sense * (-pivot).normalized().cross((p - pivot).normalized()).z >= 0.0,
                    _ => p.y >= 0.0,
                }
            };
            // both cams of a conjugate cam, or both sides of a ridge
            let judge_all = |guide: Guide, needs: &Needs, step: f64| {
                let v = judge(&Drive::new(guide, turn), &course, needs, step);
                if !conjugate && !ridged {
                    return v;
                }
                let (other, _) = second(guide);
                let w = judge(&other, &course, &Needs { half: second_half, inside: ridged, ..*needs }, step);
                if ridged && !course.samples(8.0 * STEP).all(|(p, a)| beside(&other, p, a)) {
                    return Verdict { smallest: 0.0, ..v };
                }
                Verdict { pressure: v.pressure.max(w.pressure), radius: v.radius.min(w.radius), smallest: v.smallest.min(w.smallest) }
            };
            let entered_needs = needs;
            let needs = Needs { core: roomy, ..needs };
            let least = roomy.max(1.0);
            let auto = |strict: bool| {
                smallest_size(least, |base| {
                    guide(base).is_some_and(|guide| {
                        let v = judge_all(guide, &needs, 4.0 * STEP);
                        v.radius >= needs.radius && v.smallest >= needs.core && (!strict || v.pressure <= wanted)
                    })
                })
            };
            let entered = b.base_diameter > 0.0;
            // a face that turns by more than half of the angle of the cam finds no point to touch
            let fastest = || course.samples(4.0 * STEP).map(|(p, a)| p.jet(a)[1].abs()).fold(0.0, f64::max);
            let base = if entered {
                0.5 * b.base_diameter
            } else {
                let size = automatic.or_else(|| auto(true)).or_else(|| auto(false));
                size.ok_or_else(|| if oscillating && f.tip == Tip::Flat && fastest() > 0.45 { TOO_FAST.to_string() } else { NO_SIZE.to_string() })?
            };
            *automatic = Some(base);
            let base = if larger > 1.0 { 0.5 * tidy(2.0 * base * larger) } else { base };
            let Some(guide) = guide(base) else {
                return Err(if oscillating {
                    "搖臂長度、樞軸距離與基圓無法組成機構，請調整其中一個 (arm_length, pivot_distance and base_diameter do not fit together)".into()
                } else {
                    "偏置量太大，必須小於基圓半徑加滾子半徑 (follower.offset is too large for this base circle)".into()
                });
            };
            let drive = Drive::new(guide, turn);
            let v = judge_all(guide, &entered_needs, STEP);
            if v.radius < 0.02 {
                return Err(undercut("基圓直徑", "body.base_diameter", auto(false)));
            }
            if conjugate {
                // the second roller has to stay on the other side of the axis
                let (d, _) = second(guide);
                let crossed = course.samples(8.0 * STEP).any(|(p, a)| beside(&d, p, a));
                if crossed {
                    return Err("兩個滾子的距離太小，必須分別在凸輪軸的兩側；填 0 可自動決定 (follower.roller_spacing is too small, 0 = automatic)".into());
                }
            }
            if ridged && v.smallest == 0.0 {
                return Err("內側滾子會越過凸輪軸，請加大基圓或縮小兩個滾子的距離 (the inner roller crosses the axis: use a larger body.base_diameter or a smaller follower.roller_spacing)".into());
            }
            if v.smallest < core - 1e-6 {
                let min = up(2.0 * (base + core - v.smallest));
                return Err(format!(
                    "凸輪放不下軸孔、輪轂與螺絲孔，基圓直徑至少需要 {min} mm (no room for bore, hubs and bolts: body.base_diameter at least {min})"
                ));
            }
            (dims.base, dims.prime) = (base, base + half);
            dims.length = if conjugate { 2.0 * b.thickness + gap } else { b.thickness };
            if let Guide::Arm { pivot, .. } | Guide::Tilt { pivot, .. } = guide {
                dims.pivot = pivot.norm();
            }
            if twin {
                dims.twin = 2.0 * dims.prime + lift + b.clearance;
            }
            let largest = course
                .samples(STEP)
                .map(|(p, a)| drive.state(p.jet(a)))
                .map(|s| (s.p + s.normal * if grooved && !ridged { half + relief } else { -half }).norm())
                .fold(0.0, f64::max);
            let second_of = second;
            let second = conjugate.then(|| {
                let (drive, spacing) = second_of(guide);
                Second { drive, half: second_half, gap, neck: v.smallest - (0.5f64).max((1.0 - NECK) * v.smallest), spacing }
            });
            let largest = second.iter().flat_map(|c| course.samples(STEP).map(|(p, a)| c.drive.on_cam(p, a, -c.half).norm())).fold(largest, f64::max);
            let mut ridge = None;
            let groove = if grooved {
                let outer = if b.outer_diameter > 0.0 { 0.5 * b.outer_diameter } else { 0.5 * tidy(2.0 * (largest + edge)) };
                if outer < largest + 0.5 {
                    let min = up(2.0 * largest + 1.0);
                    return Err(format!("外徑太小，溝槽外側至少需要 {min} mm (body.outer_diameter must be at least {min})"));
                }
                if ridged {
                    let (inner, spacing) = second_of(guide);
                    dims.ridge = ridge_thickness(&drive, half, &inner, second_half, &course, 2.0 * STEP);
                    ridge = Some(Ridge { height: depth, outer, drive: inner, half: second_half, spacing });
                }
                (!ridged).then_some(Groove { depth, half, outer, step })
            } else {
                None
            };
            (dims.smallest, dims.largest) = (v.smallest, largest);
            Form::Disc { drive, groove, ridge, second, thickness: b.thickness }
        };

        if ridged && dims.ridge < (0.05 * f.roller_diameter).max(0.2) {
            return Err(if f.roller_spacing > 0.0 { CLOSE } else { NARROW }.into());
        }

        // ---- the motion
        if let Form::Disc { drive, groove, second, ridge, .. } = &form
            && f.tip == Tip::Roller
            && (roller_overlap(drive, &course, &[-half, half][..if groove.is_some() { 2 } else { 1 }], half) > OVERLAP
                || second.is_some_and(|c| roller_overlap(&c.drive, &course, &[-c.half], c.half) > OVERLAP)
                || ridge.is_some_and(|c| roller_overlap(&c.drive, &course, &[c.half], c.half) > OVERLAP)
                || groove.and_then(|g| g.step).is_some_and(|c| roller_overlap(drive, &course, &[-c.half, c.half], c.half) > OVERLAP))
        {
            return Err(CROSSING.into());
        }
        if let Form::Disc { drive, .. } = &form
            && drive.guide.is_flat()
        {
            if let Guide::Tilt { pivot, offset, .. } = drive.guide {
                // along the face
                let reach = |s: State| ((s.p - pivot).norm().powi(2) - offset * offset).max(0.0).sqrt();
                let [lo, hi] = [1.0, -1.0].map(|k| k * least_of(&course, STEP, &|p, a| k * reach(drive.state(p.jet(a)))));
                dims.shoe = [lo, hi];
            } else {
                let reach = -least_of(&course, STEP, &|p, a| -p.jet(a)[1].abs());
                dims.face = tidy(reach.hypot(0.5 * b.thickness) * (1.0 + MARGIN) + 1.0);
            }
        }

        // ---- bolt holes
        let bolts = if with_bolts {
            let h = &spec.bolts;
            let hole = 0.5 * h.diameter;
            let room = match &form {
                Form::Disc { second: Some(c), .. } => c.neck,
                Form::Barrel(t) => t.floor,
                _ => dims.smallest,
            };
            let [min, max] = [bolt_circle(h, inside, wall), room - wall - hole];
            let circle = if h.circle_diameter > 0.0 { 0.5 * h.circle_diameter } else { (0.5 * (min + max) * 2.0).round() / 2.0 };
            let circle = if h.circle_diameter > 0.0 { circle } else { circle.clamp(min, max.max(min)) };
            if circle < min - 1e-6 || circle > max + 1e-6 {
                let (lo, hi) = (up(2.0 * min), down(2.0 * max));
                return Err(format!("螺絲孔的節圓直徑必須在 {lo} ~ {hi} mm 之間 (bolts.circle_diameter must be between {lo} and {hi})"));
            }
            Some(HoleCircle { count: h.count, hole, circle, first: FRAC_PI_2 + h.angle.to_radians(), row: None })
        } else {
            None
        };
        Ok(Plan::finish(spec, course, form, dims, bore, hubs, bolts, msg))
    }

    /// Examines the motion of a cam whose shape is known.
    #[allow(clippy::too_many_arguments)]
    fn finish(spec: CamSpec, course: Course, form: Form, dims: Dims, bore: Option<BoreGeo>, hubs: [Option<(f64, f64)>; 2], bolts: Option<HoleCircle>, msg: Messages) -> Plan {
        let (m, wanted) = (&spec.motion, wanted_angle(&spec));
        let half = match &form {
            Form::Disc { groove: Some(g), .. } => g.half,
            Form::Barrel(t) => t.half,
            _ => dims.roller,
        };
        let samples: Vec<Sample> = course.samples(STEP).map(|(p, a)| sample(&form, half, p, a)).collect();
        let omega = m.rpm * TAU / 60.0;
        let least = |f: &dyn Fn(&Sample) -> f64| {
            let f = |s: &Sample| Some(f(s)).filter(|v| *v >= 0.0).unwrap_or(f64::INFINITY);
            least_of(&course, STEP, &|p, a| f(&sample(&form, half, p, a)))
        };
        let peak = |f: &dyn Fn(&Sample) -> f64| -least_of(&course, STEP, &|p, a| Some(-f(&sample(&form, half, p, a))).filter(|v| v.is_finite()).unwrap_or(0.0)).min(0.0);
        let peaks = Peaks {
            pressure_angle: peak(&|s| s.second.map_or(0.0, |c| c.0).max(s.pressure_angle)),
            wanted,
            convex: least(&|s| s.radius).min(least(&|s| s.second.map_or(-1.0, |c| c.1))),
            hollow: least(&|s| -s.radius).min(least(&|s| s.second.map_or(-1.0, |c| -c.1))),
            velocity: peak(&|s| s.jet[1].abs()) * omega,
            acceleration: peak(&|s| s.jet[2].abs()) * omega.powi(2),
            jerk: peak(&|s| s.jet[3].abs()) * omega.powi(3),
        };

        let mut plan = Plan { spec, course, form, dims, bore, hubs, bolts, samples, peaks, loads: Loads::default(), msg };
        plan.loads = plan.loads();
        plan.look_for_problems();
        plan
    }

    /// A plate that slides to and fro.
    fn linear(spec: CamSpec, larger: f64, automatic: &mut Option<f64>) -> Result<Plan, String> {
        let (f, m, b) = (&spec.follower, &spec.motion, &spec.body);
        let mut msg = Messages::default();
        if f.movement == Movement::Oscillating {
            return Err("移動凸輪只支援直動從動件 (cam linear needs follower.movement translating)".into());
        }
        if f.tip == Tip::Flat {
            return Err("移動凸輪不能用平底，因為平底只會停在最高點；請用滾子或尖端 (cam linear needs follower.tip roller or knife)".into());
        }
        let course = Course::of(m, 1.0, Cycle::Open)?;
        let lift = course.range[1];
        msg.notes.extend(moved_down(&spec, &course));
        in_range("轉速", "motion.rpm", m.rpm, limits::RPM)?;
        spec.load.check()?;
        spec.machining.check()?;
        if m.max_pressure_angle != 0.0 {
            in_range("容許壓力角", "motion.max_pressure_angle", m.max_pressure_angle, limits::PRESSURE_ANGLE)?;
        }
        in_range("凸輪厚度", "body.thickness", b.thickness, limits::MIN_STEP..=limits::MAX_LENGTH)?;
        length_or_auto("全長行程", "body.travel", b.travel)?;
        length_or_auto("底部高度", "body.base_height", b.base_height)?;
        let mut dims = Dims { length: b.thickness, roller_width: if f.roller_width > 0.0 { f.roller_width } else { b.thickness }, ..Dims::default() };
        if f.tip == Tip::Roller {
            in_range("滾子直徑", "follower.roller_diameter", f.roller_diameter, limits::MIN_STEP..=limits::MAX_LENGTH)?;
            length_or_auto("滾子寬度", "follower.roller_width", f.roller_width)?;
            dims.roller = 0.5 * f.roller_diameter;
        }
        let half = dims.roller;
        let wanted = wanted_angle(&spec);

        // ---- holes to fasten it, in the part below the lowest edge
        let h = &spec.bolts;
        let hole = 0.5 * h.diameter;
        let wall = (0.6 * h.diameter).max(1.0);
        if h.enabled {
            if !limits::BOLTS.contains(&h.count) {
                return Err(format!("螺絲孔數量必須是 1 ~ {} (bolts.count)", limits::BOLTS.end()));
            }
            in_range("螺絲孔直徑", "bolts.diameter", h.diameter, limits::MIN_STEP..=limits::MAX_LENGTH)?;
        }
        let needed = if h.enabled { 2.0 * (hole + wall) } else { 0.0 };
        let height = if b.base_height > 0.0 { b.base_height } else { tidy((0.5 * lift).clamp(5.0, 50.0).max(needed)) };
        if height < needed - 1e-6 {
            let min = up(needed);
            return Err(format!("底部高度放不下螺絲孔，至少需要 {min} mm (body.base_height must be at least {min} for the bolts)"));
        }
        if spec.bore.enabled || spec.hub_left.enabled || spec.hub_right.enabled {
            msg.notes.push("移動凸輪沒有軸孔與輪轂，已忽略這些設定 (bore and hubs are not used for linear cams)".into());
        }

        // ---- as short as possible
        let margin = tidy((1.2 * half).max(3.0));
        let turn = if m.direction == Turn::Ccw { 1.0 } else { -1.0 };
        let drive = |travel: f64| Drive { slide: Some(Slide { per: travel / TAU, half, margin }), ..Drive::new(Guide::Line { x: 0.0, y0: height + half }, turn) };
        let needs = Needs { half, groove: false, inside: false, relief: 0.0, radius: if half > 0.0 { (0.25 * half).max(0.5) } else { 1.0 }, core: 0.0 };
        let auto = |strict: bool| {
            smallest_size(1.0f64.max(0.2 * lift), |travel| {
                let v = judge(&drive(travel), &course, &needs, 4.0 * STEP);
                v.radius >= needs.radius && (!strict || v.pressure <= wanted)
            })
        };
        let travel = if b.travel > 0.0 { b.travel } else { automatic.or_else(|| auto(true)).or_else(|| auto(false)).ok_or(NO_SIZE)? };
        *automatic = Some(travel);
        let travel = if larger > 1.0 { tidy(travel * larger) } else { travel };
        let drive = drive(travel);
        if judge(&drive, &course, &needs, STEP).radius < 0.02 {
            return Err(undercut("全長行程", "body.travel", auto(false).map(|t| 0.5 * t)));
        }
        if half > 0.0 && roller_overlap(&drive, &course, &[-half], half) > OVERLAP {
            return Err(CROSSING.into());
        }
        (dims.base, dims.prime, dims.smallest, dims.largest) = (height, height + half, height, height + lift);
        dims.travel = travel;
        let bolts = h.enabled.then(|| {
            let whole = travel + 2.0 * margin;
            let from = if turn > 0.0 { -margin } else { -travel - margin };
            let apart = whole / h.count as f64;
            HoleCircle { count: h.count, hole, circle: 0.0, first: 0.0, row: Some([from + 0.5 * apart, apart, 0.5 * height]) }
        });
        if bolts.is_some_and(|b| b.count > 1 && b.row.is_some_and(|r| r[1] < h.diameter + wall)) {
            return Err("螺絲孔太多，彼此太近 (bolts.count is too large for this length)".into());
        }
        let form = Form::Disc { drive, groove: None, ridge: None, second: None, thickness: b.thickness };
        Ok(Plan::finish(spec, course, form, dims, None, [None; 2], bolts, msg))
    }

    /// Where the cam is when it has turned by `angle` [rad], or has slid as far as that means.
    pub fn cam_place(&self, angle: f64) -> Placement {
        if self.dims.travel > 0.0 {
            return Placement::upright(-self.turn() * self.dims.travel / TAU * angle, 0.0, 0.0, 0.0);
        }
        Placement::upright(0.0, 0.0, 0.0, self.turn() * angle)
    }

    /// Way of the middle of a roller around the cam, or along it.
    pub fn way(&self, drive: &Drive, tol: f64) -> Vec<V3> {
        if drive.slide.is_none() {
            let mut line = self.outline(drive, 0.0).polyline(tol);
            line.extend(line.first().copied());
            return line;
        }
        self.course.samples(STEP).map(|(p, a)| drive.on_cam(p, a, 0.0)).collect()
    }

    fn look_for_problems(&mut self) {
        let (f, m, p) = (&self.spec.follower, &self.spec.motion, &self.peaks);
        let mut warnings = Vec::new();
        if p.pressure_angle > p.wanted + 1e-3 {
            let [is, want] = [p.pressure_angle, p.wanted].map(|a| plain(a.to_degrees(), 1));
            warnings.push(format!(
                "最大壓力角 {is}° 超過 {want}°，從動件可能卡住：加大{}或拉長升程、回程的角度 (pressure angle {is} deg above {want} deg)",
                match self.spec.cam {
                    CamKind::Index if self.spec.body.index_form == IndexForm::Cylindrical => "外徑、增加工位數、改用弧面式，",
                    CamKind::Index => "外徑、增加工位數，",
                    k if k.is_spatial() => "外徑",
                    CamKind::Linear => "全長行程",
                    _ => "基圓",
                }
            ));
        }
        let sharp = (0.1 * f.roller_diameter).min(1.0);
        if p.convex < sharp && !self.spec.cam.is_spatial() {
            warnings.push(format!(
                "輪廓最小曲率半徑只有 {} mm，尖角容易磨損，建議加大基圓 (the cam has a sharp edge)",
                plain(p.convex, 2)
            ));
        }
        let jumps = self.jumps();
        if !jumps.is_empty() {
            let list = jumps.iter().map(|a| format!("{}°", plain(a.to_degrees(), 1))).collect::<Vec<_>>().join("、");
            let text = format!("加速度在 {list} 有突跳，會引起振動，只適合低速 (the acceleration jumps)");
            if m.rpm > 200.0 { warnings.push(text) } else { self.msg.notes.push(text) }
        }
        if f.tip == Tip::Knife {
            self.msg.notes.push("尖端從動件磨損很快，適合教學或輕負載的低速機構 (a knife edge wears quickly)".into());
        }
        if self.spec.ridged() && self.dims.ridge < 0.15 * f.roller_diameter {
            warnings.push(format!("凸脊最薄處只有 {} mm，請確認強度，或加大滾子中心距 (the ridge is thin)", plain(self.dims.ridge, 2)));
        }
        if self.dims.pivot > 0.0 && matches!(self.form, Form::Disc { .. }) {
            let room = self.dims.pivot - self.reach();
            if room < 0.5 * f.roller_diameter {
                warnings.push(format!(
                    "樞軸離凸輪外緣只有 {} mm，可能放不下軸，請加長搖臂或樞軸距離 (the pivot is too close to the cam)",
                    plain(room, 1)
                ));
            }
        }
        warnings.extend(self.arm_collisions());
        let l = &self.loads;
        if let Some(at) = l.lifts {
            warnings.push(format!(
                "彈簧太弱或轉速太高，從動件在 {}° 附近會離開凸輪；請加強彈簧，或把彈簧設為自動 (the follower leaves the cam: use a stronger spring)",
                plain(at.to_degrees(), 0)
            ));
        }
        if let Some((stress, at)) = l.stress
            && stress > l.allowable
        {
            let [is, may] = [stress, l.allowable].map(|v| plain(v, 0));
            warnings.push(format!(
                "接觸應力 {is} MPa（{}° 附近）超過容許值 {may} MPa：請加大滾子或厚度、減輕負載，或換更硬的材料 (contact pressure {is} MPa above {may} MPa)",
                plain(at.to_degrees(), 0)
            ));
        }
        if !self.hubs.iter().flatten().all(|h| h.0 <= self.innermost()) {
            unreachable!("hubs have been checked");
        }
        self.msg.warnings.extend(warnings);
    }

    /// Heights at which the arms or bars of the follower of a disc cam begin, in front of the cam and behind it (which only the frame of a
    /// conjugate cam has). In between are the cam, the rollers and some play.
    pub fn bars(&self) -> [f64; 2] {
        let (d, w) = (&self.dims, self.dims.roller_width);
        let play = |r: f64| (0.1 * r).max(0.5);
        match &self.form {
            Form::Disc { second: Some(c), .. } => {
                // the rollers may be wider or narrower than the cams
                let t = 0.5 * (d.length - c.gap);
                [d.length.max(d.length - 0.5 * (t - w)) + play(d.roller), (0.5 * (t - w)).min(0.0) - play(d.roller)]
            }
            Form::Disc { groove, ridge, .. } if d.roller > 0.0 => {
                let ends = match groove.map(|g| g.depth).or(ridge.map(|c| c.height)) {
                    None => 0.5 * (d.length + w),
                    Some(depth) => d.length - depth + d.gap + w + if groove.is_some_and(|g| g.step.is_some()) { w + d.gap } else { 0.0 },
                };
                [ends.max(d.length) + play(d.roller), 0.0]
            }
            _ => [d.length + play(self.blade()), 0.0],
        }
    }

    /// Half of the width of a knife edge and its arm.
    pub fn blade(&self) -> f64 {
        (0.15 * self.dims.base).clamp(2.0, 10.0)
    }

    /// What the arms hit at some angle of the cam.
    fn arm_collisions(&self) -> Vec<String> {
        let Form::Disc { drive, second, ridge, .. } = &self.form else { return Vec::new() };
        if let Guide::Tilt { pivot, .. } = drive.guide {
            // the bar in front of the cam that carries the face
            let (half, room) = (self.blade(), self.bars()[0] - self.dims.length);
            let clear = least_of(&self.course, 4.0 * STEP, &|p, a| dist_point_segment(V3::ZERO, drive.state(p.jet(a)).p + V3::Y * half, pivot));
            return match self.hubs[1] {
                Some((radius, length)) if radius + half > clear && length > room => {
                    vec![format!("搖臂會撞到正面輪轂：請縮小輪轂直徑，或把輪轂長度減到 {} mm 以下 (the arm hits hub_right)", plain((room * 100.0).floor() / 100.0, 2))]
                }
                _ => Vec::new(),
            };
        }
        let Guide::Arm { pivot, .. } = drive.guide else { return Vec::new() };
        let mut out = Vec::new();
        let knife = self.spec.follower.tip == Tip::Knife;
        let half = if knife { self.blade() } else { self.dims.roller };
        let [front, back] = self.bars();
        // smallest distance of the middle of an arm from the axis
        let clear = |d: &Drive| least_of(&self.course, 4.0 * STEP, &|p, a| dist_point_segment(V3::ZERO, d.state(p.jet(a)).p, pivot));
        let mut arms = vec![(clear(drive), 1, front - self.dims.length)];
        arms.extend(ridge.map(|r| (clear(&r.drive), 1, front - self.dims.length)));
        arms.extend(second.map(|c| (clear(&c.drive), 0, -back)));
        for (distance, side, room) in arms {
            let Some((radius, length)) = self.hubs[side] else { continue };
            let deep = radius + half - distance;
            if deep > 1e-6 && length > room {
                let (zh, en) = [("背面輪轂", "hub_left"), ("正面輪轂", "hub_right")][side];
                let text = format!(
                    "搖臂會撞到{zh}，最多重疊 {} mm：請縮小輪轂直徑、把輪轂長度減到 {} mm 以下，或加大樞軸距離 (the arm hits {en})",
                    plain(deep, 1),
                    plain((room * 100.0).floor() / 100.0, 2)
                );
                if !out.contains(&text) {
                    out.push(text);
                }
            }
        }
        // the sleeve or the pin at the pivot is beside the cam
        if second.is_some() && pivot.norm() - half < self.reach() {
            out.push(format!("兩支搖臂之間的軸套會撞到凸輪，請把樞軸距離加大 {} mm 以上 (the sleeve at the pivot hits the cam)", plain(self.reach() + half - pivot.norm(), 1)));
        }
        // the sides of the blade have a slope of 21 degrees
        if knife && self.peaks.pressure_angle > 68f64.to_radians() {
            out.push("壓力角太大，刀口的側面會切到凸輪 (the side of the knife edge hits the cam)".into());
        }
        out
    }

    /// Largest radius of the cam without hubs.
    pub fn reach(&self) -> f64 {
        match &self.form {
            Form::Disc { groove: Some(g), .. } => g.outer,
            Form::Disc { ridge: Some(r), .. } => r.outer,
            Form::Disc { .. } => self.dims.largest,
            Form::Barrel(t) => t.largest(),
        }
    }

    /// Diameter that is entered as body.outer_diameter, for cams that are grooved or run along their axis.
    pub fn outer_diameter(&self) -> f64 {
        2.0 * match &self.form {
            Form::Barrel(t) if matches!(t.body, Body::Cone { .. }) => t.reference(),
            Form::Barrel(t) => t.outer,
            Form::Disc { .. } => self.reach(),
        }
    }

    /// Lower part of a groove for two rollers.
    pub fn step(&self) -> Option<Step> {
        match &self.form {
            Form::Disc { groove, .. } => groove.and_then(|g| g.step),
            Form::Barrel(t) => t.step,
        }
    }

    /// Way of the second roller of disc cams that is not on the same stud as the first one, and its distance [mm] or angle [rad].
    pub fn other_roller(&self) -> Option<(Drive, f64)> {
        match &self.form {
            Form::Disc { second: Some(c), .. } => Some((c.drive, c.spacing)),
            Form::Disc { ridge: Some(r), .. } => Some((r.drive, r.spacing)),
            _ => None,
        }
    }

    /// Radius around the axis that is free for hubs.
    pub fn innermost(&self) -> f64 {
        match &self.form {
            Form::Disc { .. } => self.dims.smallest + 1e-6,
            Form::Barrel(t) => t.end(0).min(t.end(1)),
        }
    }

    /// Cam angles at which the acceleration jumps [rad].
    pub fn jumps(&self) -> Vec<f64> {
        let pieces = &self.course.pieces;
        let scale = self.samples.iter().map(|s| s.jet[2].abs()).fold(0.0, f64::max);
        let next = |i: usize| &pieces[(i + 1) % pieces.len()];
        let last = pieces.len() - 1;
        let jump = |i: usize| {
            let [before, after] = [pieces[i].jet(pieces[i].to)[2], next(i).jet(next(i).from)[2]];
            // an open motion begins and ends at rest
            if i == last && self.course.open { before.abs().max(after.abs()) } else { (before - after).abs() }
        };
        (0..pieces.len()).filter(|i| jump(*i) > 1e-6 * scale).map(|i| next(i).from).collect()
    }

    /// State of the follower at any cam angle, for disc cams.
    pub fn state(&self, angle: f64) -> Option<State> {
        match &self.form {
            Form::Disc { drive, .. } => Some(drive.state(self.course.jet(angle))),
            Form::Barrel(_) => None,
        }
    }

    /// The cam and its follower at any cam angle [rad].
    pub fn sample_at(&self, angle: f64) -> Sample {
        let a = angle.clamp(0.0, TAU);
        let pieces = &self.course.pieces;
        self.sample_on(&pieces[pieces.partition_point(|p| p.to < a).min(pieces.len() - 1)], a)
    }

    /// The same at an angle on a piece of the motion, which decides about the side where the acceleration jumps.
    pub(crate) fn sample_on(&self, piece: &Piece, a: f64) -> Sample {
        let half = match &self.form {
            Form::Disc { groove: Some(g), .. } => g.half,
            Form::Barrel(t) => t.half,
            _ => self.dims.roller,
        };
        sample(&self.form, half, piece, a)
    }

    /// +1 if the cam turns counter-clockwise.
    pub fn turn(&self) -> f64 {
        if self.spec.motion.direction == Turn::Ccw { 1.0 } else { -1.0 }
    }

    /// Outline of a disc cam that lies at the distance `away` from the way of the roller.
    pub fn outline(&self, drive: &Drive, away: f64) -> Path {
        outline(drive, &self.course, away)
    }

    /// Edge of a plate cam, both edges of a conjugate cam, or the inner and outer side of the groove, then those of
    /// its lower part, or the outer and inner side of the ridge; nothing for barrel cams.
    pub fn outlines(&self) -> Vec<Path> {
        match &self.form {
            Form::Disc { drive, second: Some(c), .. } => vec![self.outline(drive, -self.dims.roller), self.outline(&c.drive, -c.half)],
            Form::Disc { drive, ridge: Some(r), .. } => vec![self.outline(drive, -self.dims.roller), self.outline(&r.drive, r.half)],
            Form::Disc { drive, groove: None, .. } => vec![self.outline(drive, -self.dims.roller)],
            Form::Disc { drive, groove: Some(g), .. } => {
                let mut away = vec![-g.half, g.half + g.step.map_or(0.0, |s| s.relief)];
                away.extend(g.step.iter().flat_map(|s| [-s.half - s.relief, s.half]));
                away.into_iter().map(|a| self.outline(drive, a)).collect()
            }
            Form::Barrel(_) => Vec::new(),
        }
    }
}

pub(crate) const NO_SIZE: &str = "找不到合適的尺寸，請減少升程、拉長各段角度，或自行輸入尺寸 (no size fits this motion: use less lift, longer segments or enter the size yourself)";

/// The pins of the roller and of the pivot of an arm need some material between them.
pub(crate) fn room_for_pivot(arm: f64, roller: f64) -> Result<(), String> {
    let min = up(1.5 * roller);
    if arm < 1.5 * roller {
        return Err(format!("搖臂太短，樞軸會碰到滾子，搖臂長度至少需要 {min} mm (follower.arm_length must be at least {min} for this roller)"));
    }
    Ok(())
}

const TOO_FAST: &str = "平底搖臂擺動太快：凸輪每轉 1°，平底最多只能擺約 0.5°。請減少擺角、拉長各段角度，或改用滾子 (an oscillating flat face must turn by less than half of the angle of the cam)";

/// Radius of the cylinder between conjugate cams as a share of their smallest radius.
const NECK: f64 = 0.95;

/// Overlap that comes from rounding and from the chords of the check [mm].
pub(crate) const OVERLAP: f64 = 0.01;

pub(crate) fn undercut(zh: &str, en: &str, enough: Option<f64>) -> String {
    let help = enough.map_or(String::new(), |r| {
        let d = plain(2.0 * r, 3);
        format!("；{zh}至少約 {d} mm (undercut: {en} should be about {d} or more, or 0 for automatic)")
    });
    format!("從動件會過切，輪廓無法正確加工。請加大{zh}、縮小滾子，或拉長升程、回程的角度{help}")
}

/// Smallest radius of the circle on which bolt holes fit around `inside`.
fn bolt_circle(b: &Bolts, inside: f64, wall: f64) -> f64 {
    let hole = 0.5 * b.diameter;
    let apart = if b.count > 1 { (hole + 0.5 * wall) / (PI / b.count as f64).sin() } else { 0.0 };
    (if inside > 0.0 { inside + wall + hole } else { 0.0 }).max(apart)
}

fn sample(form: &Form, half: f64, piece: &Piece, angle: f64) -> Sample {
    let jet = piece.jet(angle);
    match form {
        Form::Disc { drive, second, groove, ridge, .. } => {
            let s = drive.state(jet);
            // the first roller touches with its inner side, these with their outer one
            let outside = |drive: &Drive, half: f64| {
                let s = drive.state(jet);
                // the cam is hollow where the way of the roller is not
                let radius = -edge_radius(s.curvature, -half);
                (s.pressure_angle(), radius, drive.place(s.p, angle), drive.place(s.p + s.normal * half, angle))
            };
            let step = groove.and_then(|g| g.step).map(|c| outside(drive, c.half));
            let ridge = ridge.map(|r| outside(&r.drive, r.half));
            let second = second.map(|c| {
                let s = c.drive.state(jet);
                let to_cam = |p| c.drive.place(p, angle);
                (s.pressure_angle(), edge_radius(s.curvature, c.half), to_cam(s.p), to_cam(s.p - s.normal * c.half))
            });
            let flat = drive.guide.is_flat();
            Sample {
                angle,
                jet,
                pressure_angle: s.pressure_angle(),
                radius: if flat { 1.0 / s.curvature } else { edge_radius(s.curvature, half) },
                middle: drive.place(s.p, angle),
                touch: drive.place(s.p - s.normal * half, angle),
                second: second.or(step).or(ridge),
            }
        }
        Form::Barrel(t) => {
            let (first, second) = if t.rib.is_some() { (1, 0) } else { (0, 1) };
            let spacing = t.rib.map_or(0.0, |r| r.spacing);
            // the rollers of a turret do the same one after the other
            let other = t.step.map(|c| (c.half, t.ledge())).or(t.rib.filter(|_| t.index.is_none()).map(|r| (r.half, t.outer)));
            Sample {
                angle,
                jet,
                pressure_angle: t.pressure(jet, if t.step.is_some() { 0.5 * (t.outer + t.ledge()) } else { t.middle() }, 0.0),
                radius: t.bend(jet, 0.0) - half,
                middle: t.center(jet[0], angle, 0.0),
                touch: t.unrolled(piece, angle, t.outer, first, half),
                second: other.map(|(w, r)| (t.pressure(jet, t.middle(), spacing), t.bend(jet, spacing) - w, t.center(jet[0], angle, spacing), t.unrolled(piece, angle, r, second, w))),
            }
        }
    }
}

/// Largest pressure angle that is wanted [rad].
fn wanted_angle(spec: &CamSpec) -> f64 {
    let given = spec.motion.max_pressure_angle;
    if given > 0.0 { given } else if spec.oscillating() { 45.0 } else { 30.0 }.to_radians()
}

/// The motion of a turret: its end counts as one station.
fn one_station(spec: &CamSpec, course: Course, msg: &mut Messages) -> Result<Course, String> {
    let count = spec.body.stations;
    if !limits::STATIONS.contains(&count) {
        let (lo, hi) = (limits::STATIONS.start(), limits::STATIONS.end());
        return Err(format!("工位數必須在 {lo} ~ {hi} 之間 (body.stations must be between {lo} and {hi})"));
    }
    let end = course.jet(TAU)[0];
    if end < 1e-6 || end < course.range[1] - 1e-9 || least_of(&course, 4.0 * STEP, &|p, a| p.jet(a)[1]) < -1e-6 * end {
        return Err("分度凸輪的轉盤只能前進：位置必須從 0 開始一路升高，不能下降 (the motion of an indexing cam must rise from 0 and never go back)".into());
    }
    let pitch = 360.0 / count as f64;
    if (end.to_degrees() - pitch).abs() > 1e-6 {
        let (is, stop) = (plain(end.to_degrees(), 3), plain(pitch, 3));
        msg.notes.push(format!("{count} 個工位每次轉 {stop}°：運動的終點 {is}° 已按比例換算成 {stop}° (the motion is scaled to one station, {stop} degrees)"));
    }
    Course::of(&spec.motion, pitch.to_radians() / end * 1f64.to_radians(), spec.cam.cycle())
}

/// Tells that the lowest point of a drawn motion is not 0.
fn moved_down(spec: &CamSpec, course: &Course) -> Option<String> {
    let k = if spec.oscillating() { 180.0 / PI } else { 1.0 };
    let (low, is, unit) = (plain(course.lowest * k, 3), plain(course.range[1] * k, 3), spec.unit());
    (spec.motion.source == MotionSource::Diagram && course.lowest.abs() > 5e-4 * course.range[1])
        .then(|| format!("位置圖的最低點是 {low} {unit}，凸輪以它作為位置 0；行程是 {is} {unit} (the lowest position of the diagram, {low}, counts as 0)"))
}

/// Distance between two rollers with the diameter `d` that leaves a solid ridge between them. `steepest`: largest pressure angle, `per`:
/// millimeters per unit of the distance.
pub(crate) fn roller_distance(d: f64, steepest: f64, per: f64, thickness: impl Fn(f64) -> f64) -> f64 {
    let start = 1.3 * d / steepest.min(1.2).cos() / per;
    let mut sizes = (0..16).map(|i| tidy(start * (1.0 + 0.1 * i as f64)));
    sizes.clone().find(|c| thickness(*c) >= 0.25 * d).unwrap_or_else(|| sizes.next_back().expect("there are sizes"))
}

/// Smallest thickness of the ridge of a face cam between the two rollers.
fn ridge_thickness(first: &Drive, half: f64, second: &Drive, second_half: f64, course: &Course, step: f64) -> f64 {
    let side = |d: &Drive, away: f64| sparse(course.samples(step).map(|(p, a)| d.on_cam(p, a, away)).collect(), step);
    let (outer, inner) = (side(first, -half), side(second, second_half));
    // walls that have passed each other leave nothing
    let crossed = outer.iter().zip(&inner).any(|(o, i)| o.norm() <= i.norm());
    if crossed { 0.0 } else { apart(&outer, &inner, true) }
}

/// Outline of a disc cam at the distance `away` from the way of the roller, counter-clockwise.
pub fn outline(drive: &Drive, course: &Course, away: f64) -> Path {
    let level = drive.slide.is_some();
    let segs = course.pieces.iter().map(|p| {
        let (from, to) = if drive.turn > 0.0 { (p.to, p.from) } else { (p.from, p.to) };
        let at = |t: f64| drive.on_cam(p, from + (to - from) * t, away);
        if p.dwell && level {
            Seg::Line { a: at(0.0), b: at(1.0) }
        } else if p.dwell {
            let start = at(0.0);
            let from = start.angle();
            Seg::Arc { c: V3::ZERO, r: start.norm(), from, to: from + (p.to - p.from) }
        } else {
            Seg::Curve(BSpline::fit_smooth(at, FIT))
        }
    });
    let mut segs: Vec<Seg> = segs.collect();
    if drive.turn > 0.0 {
        segs.reverse();
    }
    if let Some(c) = drive.slide {
        // the plate below, larger by the same distance on all sides
        let (first, last, more) = (segs[0].start(), segs[segs.len() - 1].end(), away + c.half);
        let side = c.margin + more;
        let corners = [last, last - V3::X * side, v2(last.x - side, -more), v2(first.x + side, -more), first + V3::X * side, first];
        segs.extend(corners.windows(2).map(|w| Seg::Line { a: w[0], b: w[1] }));
    }
    Path(segs)
}

/// Parts of lines with the boxes around them, to find quickly what is close to a point.
struct Near(Vec<([V3; 2], Vec<[V3; 2]>)>);

impl Near {
    fn new<'a>(lines: impl Iterator<Item = &'a Vec<V3>>) -> Near {
        let mut parts = Vec::new();
        for line in lines {
            let ends: Vec<[V3; 2]> = line.windows(2).map(|w| [w[0], w[1]]).collect();
            for part in ends.chunks(24) {
                let points = || part.iter().flatten();
                let lo = points().fold(part[0][0], |m, p| v2(m.x.min(p.x), m.y.min(p.y)));
                let hi = points().fold(part[0][0], |m, p| v2(m.x.max(p.x), m.y.max(p.y)));
                parts.push(([lo, hi], part.to_vec()));
            }
        }
        Near(parts)
    }

    /// Smallest distance to a point, if it is below `limit`.
    fn distance(&self, c: V3, limit: f64) -> f64 {
        let mut best = limit;
        for ([lo, hi], part) in &self.0 {
            if c.x < lo.x - best || c.x > hi.x + best || c.y < lo.y - best || c.y > hi.y + best {
                continue;
            }
            best = part.iter().map(|w| dist_point_segment(c, w[0], w[1])).fold(best, f64::min);
        }
        best
    }
}

/// How deep the roller cuts into the cam at any angle [mm], calculated by turning it.
/// `sides`: distances of the outlines from the way of its middle, negative on the side of the axis.
fn roller_overlap(drive: &Drive, course: &Course, sides: &[f64], half: f64) -> f64 {
    let mut lines: Vec<Vec<V3>> = Vec::new();
    for &away in sides {
        let mut line: Vec<V3> = Vec::new();
        for piece in &course.pieces {
            let at = |angle: f64| drive.on_cam(piece, angle, away);
            let n = ((piece.to - piece.from) / STEP).ceil().max(4.0) as usize;
            for k in 0..n {
                let [from, to] = [k, k + 1].map(|k| piece.at(k as f64 / n as f64));
                line.push(at(from));
                fill_in(&at, [from, to], [at(from), at(to)], 8, &mut line);
            }
        }
        let last = &course.pieces[course.pieces.len() - 1];
        line.push(if drive.slide.is_some() { drive.on_cam(last, last.to, away) } else { line[0] });
        lines.push(line);
    }
    let near = Near::new(lines.iter());
    let mut worst: f64 = 0.0;
    for piece in &course.pieces {
        let mut before: Option<(f64, V3)> = None;
        for angle in piece.samples(4.0 * STEP) {
            let c = drive.on_cam(piece, angle, 0.0);
            // a steep motion moves a small roller far within a few degrees
            if let Some((from, p)) = before {
                let between = (c.dist(p) / (0.7 * half)).ceil().min(400.0) as usize;
                for k in 1..between {
                    let c = drive.on_cam(piece, from + (angle - from) * k as f64 / between as f64, 0.0);
                    worst = worst.max(half - near.distance(c, half));
                }
            }
            worst = worst.max(half - near.distance(c, half));
            before = Some((angle, c));
        }
        if stopped() {
            break;
        }
    }
    worst
}

/// Adds points between two points of a line where its chords would leave it.
fn fill_in(at: &impl Fn(f64) -> V3, [from, to]: [f64; 2], ends: [V3; 2], depth: usize, line: &mut Vec<V3>) {
    let middle = 0.5 * (from + to);
    let p = at(middle);
    if depth > 0 && dist_point_segment(p, ends[0], ends[1]) > 0.2 * OVERLAP {
        fill_in(at, [from, middle], [ends[0], p], depth - 1, line);
        line.push(p);
        fill_in(at, [middle, to], [p, ends[1]], depth - 1, line);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn examples_have_no_problems() {
        for e in Example::ALL {
            let p = Plan::new(&e.spec()).unwrap_or_else(|m| panic!("{e:?}: {m}"));
            assert!(p.msg.warnings.is_empty(), "{e:?} {:?}", p.msg);
            assert!(p.peaks.pressure_angle <= p.peaks.wanted + 1e-3, "{e:?}");
        }
    }

    #[test]
    fn keys_of_the_standard() {
        assert_eq!([standard_key(12.0), standard_key(25.0), standard_key(50.0)], [(4.0, 1.8), (8.0, 3.3), (14.0, 3.8)]);
        assert!(standard_key(4.0).0 < 2.0 && standard_key(200.0).0 > 32.0);
    }

    /// A drop within a few degrees needs a large cam, but it is possible, and an even larger one is as well.
    #[test]
    fn steep_motions_are_not_refused() {
        let line = |angle: f64, position: f64, line: LineKind| DiagramPoint { angle, position, line, law: Law::default(), rounding: 0.0 };
        let mut spec = Example::PlateRoller.spec();
        spec.motion.source = MotionSource::Diagram;
        spec.motion.diagram.points = vec![line(0.0, 0.0, LineKind::Law), line(120.0, 15.0, LineKind::Straight), line(180.0, 15.0, LineKind::Law), line(295.0, 3.4, LineKind::Law), line(300.0, 0.0, LineKind::Straight)];
        let base = Plan::new(&spec).unwrap().dims.base;
        for larger in [1.5, 4.0, 10.0] {
            spec.body.base_diameter = 2.0 * base * larger;
            Plan::new(&spec).unwrap();
        }
        // on a small cam the roller really does not fit
        spec.body.base_diameter = 40.0;
        assert!(Plan::new(&spec).is_err());
    }

    /// The curvature of a flat follower is r = base + s + s'', and it needs no pressure angle.
    #[test]
    fn flat_followers() {
        let mut spec = Example::PlateFlat.spec();
        spec.body.base_diameter = 120.0;
        let p = Plan::new(&spec).unwrap();
        for s in &p.samples {
            assert!((s.radius - (60.0 + s.jet[0] + s.jet[2])).abs() < 1e-9 && s.pressure_angle == 0.0);
            assert!((s.touch.norm() - (60.0 + s.jet[0]).hypot(s.jet[1])).abs() < 1e-9);
        }
        spec.body.base_diameter = 10.0;
        spec.bore.enabled = false;
        assert!(Plan::new(&spec).unwrap_err().contains("過切"));
    }

    #[test]
    fn a_too_small_base_circle_undercuts() {
        let mut spec = Example::Groove.spec();
        spec.bore.enabled = false;
        spec.body.base_diameter = 12.0;
        for (s, angle) in spec.motion.segments.iter_mut().zip([50.0, 130.0, 50.0, 130.0]) {
            s.angle = angle;
        }
        let e = Plan::new(&spec).unwrap_err();
        assert!(e.contains("過切") && e.contains("至少約"), "{e}");
    }

    /// The smallest radius of a short, steep motion lies between the usual samples.
    #[test]
    fn short_steep_motions_of_flat_followers() {
        let mut spec = Example::PlateFlat.spec();
        let segment = |angle: f64, to: f64, law: Law| Segment { angle, to, law };
        spec.motion.segments = vec![segment(91.0, 0.0, Law::Cycloidal), segment(3.0, 3.0, Law::Poly345), segment(266.0, 0.0, Law::Cycloidal)];
        let p = Plan::new(&spec).unwrap();
        // the peak factor of the acceleration is 10 / 3^0.5
        let exact = p.dims.base + 3.0 * 0.933 - 3.0 * 10.0 / 3f64.sqrt() / 3f64.to_radians().powi(2);
        assert!(exact >= 1.0 && (p.peaks.convex - exact).abs() < 0.01, "{} {exact}", p.peaks.convex);
        let line = p.outlines()[0].polyline(0.01);
        let n = line.len();
        assert!((0..n).all(|i| (line[(i + 1) % n] - line[i]).cross(line[(i + 2) % n] - line[(i + 1) % n]).z > 0.0));
    }

    #[test]
    fn arms_that_hit_something() {
        let mut spec = Example::PlateArm.spec();
        spec.follower.arm_length = 11.0;
        assert!(Plan::new(&spec).unwrap_err().contains("至少需要 12 mm"));
        // the arm passes in front of the hub
        spec.follower.arm_length = 80.0;
        (spec.follower.pivot_distance, spec.body.base_diameter) = (45.0, 80.0);
        spec.hub_right = Hub { enabled: true, diameter: 70.0, length: 10.0 };
        let hits = |spec: &CamSpec| Plan::new(spec).unwrap().msg.warnings.iter().any(|w| w.contains("搖臂會撞到正面輪轂"));
        assert!(hits(&spec));
        spec.hub_right.length = 0.5;
        assert!(!hits(&spec));
        (spec.hub_right.length, spec.follower.pivot_distance) = (10.0, 0.0);
        assert!(!hits(&spec));
    }

    #[test]
    fn plans_can_be_given_up() {
        let stop = Arc::new(AtomicBool::new(true));
        assert!(unless_stopped(&stop, || Plan::new(&Example::PlateRoller.spec())).is_err());
        assert!(Plan::new(&Example::PlateRoller.spec()).is_ok());
    }

    #[test]
    fn combinations_that_do_not_exist() {
        let mut spec = Example::Cone.spec();
        spec.follower.movement = Movement::Oscillating;
        assert!(Plan::new(&spec).is_err());
        // a turret does not go back
        let mut spec = Example::IndexGloboidal.spec();
        spec.motion.segments[1].to = 20.0;
        assert!(Plan::new(&spec).unwrap_err().contains("只能前進"));
        let mut spec = Example::Groove.spec();
        spec.follower.tip = Tip::Flat;
        assert!(Plan::new(&spec).is_err());
        for example in [Example::ConstantBreadth, Example::ConstantDiameter, Example::Linear] {
            let mut spec = example.spec();
            assert!(Plan::new(&spec).is_ok());
            spec.follower.movement = Movement::Oscillating;
            assert!(Plan::new(&spec).is_err());
        }
        let mut spec = Example::Linear.spec();
        spec.follower.tip = Tip::Flat;
        assert!(Plan::new(&spec).is_err());
        let mut spec = Example::ConstantBreadth.spec();
        spec.follower.tip = Tip::Knife;
        assert!(Plan::new(&spec).is_err());
        // the second half has to begin where the first one ends
        let mut spec = Example::ConstantBreadth.spec();
        spec.motion.segments[2].to = 5.0;
        assert!(Plan::new(&spec).unwrap_err().contains("最高位置"));
    }

    #[test]
    fn jumps_of_the_acceleration_are_found() {
        let mut spec = Example::PlateRoller.spec();
        assert!(Plan::new(&spec).unwrap().jumps().is_empty());
        spec.motion.segments.iter_mut().for_each(|s| s.law = Law::Harmonic);
        assert_eq!(Plan::new(&spec).unwrap().jumps().len(), 4);
        spec.motion.rpm = 500.0;
        assert!(Plan::new(&spec).unwrap().msg.warnings.iter().any(|w| w.contains("突跳")));
    }
}
