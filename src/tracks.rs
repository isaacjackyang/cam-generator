//! Sizes of the cams whose follower runs around them: barrel, end, cone and sphere cams and indexing cams.

use crate::barrel::{Index, Rib, Step, Track};
use crate::geom::*;
use crate::motion::Course;
use crate::params::*;
use crate::plan::{down, least_of, length_or_auto, roller_distance, size_between, tidy, undercut, up, CLOSE, NO_SIZE, OVERLAP, STEP};
use crate::spatial::{turned, Body, Ride, Way};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// What is known before the size of the cam.
pub(crate) struct Given<'a> {
    pub spec: &'a CamSpec,
    pub course: &'a Course,
    pub turn: f64,
    /// Radius of the roller, and distances of the walls from the middles of the first and the second one.
    pub roller: f64,
    pub half: f64,
    pub second_half: f64,
    pub step: Option<Step>,
    /// Depth of the groove or height of the ridge.
    pub depth: f64,
    /// Material that stays beside the groove.
    pub edge: f64,
    /// Radius that the bore, the hubs and holes need, and the one that leaves a stronger wall.
    pub core: f64,
    pub roomy: f64,
    /// Largest pressure angle that is wanted [rad].
    pub wanted: f64,
}

/// Room of a track along its axis.
struct Placed {
    track: Track,
    /// Length of the body that is needed.
    needed: f64,
}

/// Half of the length of an indexing cam, as an angle of the turret in pitches: at least, and usually.
const SHORT: f64 = 0.51;
const LONG: f64 = 0.53;

const NO_TURRET: &str = "找不到合適的尺寸，請縮小滾子、加大轉盤半徑（0 = 自動），或拉長各段角度 (no size fits: use a smaller follower.roller_diameter, a larger follower.arm_length, 0 = automatic, or longer segments)";

/// Radius of the circle on which the rollers of a turret stand.
pub(crate) fn turret(spec: &CamSpec) -> f64 {
    let (arm, d) = (spec.follower.arm_length, spec.follower.roller_diameter);
    if arm > 0.0 {
        return arm;
    }
    let pitch = TAU / spec.body.stations as f64;
    // with few stations a roller needs a longer way out of the ridge, and beside a cylinder a longer way back from it
    let back = match (spec.body.index_form, spec.body.stations) {
        (IndexForm::Cylindrical, 4) => 4.7,
        (IndexForm::Cylindrical, 5) => 2.4,
        _ => 0.0,
    };
    tidy((back * d).max(1.9 * d / (2.0 * (0.5 * pitch).sin())).max(0.5 * d / (0.95 - (LONG * pitch).sin()).max(0.05)))
}

/// Bottom of a flat roller above the hollow floor between its rim and a globoidal cam.
pub(crate) fn hollow(spec: &CamSpec) -> f64 {
    let globoid = spec.cam == CamKind::Index && spec.body.index_form == IndexForm::Globoidal;
    let r = 0.5 * spec.follower.roller_diameter;
    if globoid { 1.05 * r * r / (2.0 * turret(spec)) } else { 0.0 }
}

impl Given<'_> {
    fn ridged(&self) -> bool {
        self.spec.ridged()
    }

    fn relief(&self) -> f64 {
        self.step.map_or(0.0, |s| s.relief)
    }

    /// From the middle of a roller to where the groove is widest.
    fn beside(&self) -> f64 {
        self.half + self.relief()
    }

    fn plain(&self, body: Body, ride: Ride, outer: f64) -> Track {
        let (course, turn, half, step) = (self.course.clone(), self.turn, self.half, self.step);
        Track { course, turn, body, ride, outer, floor: outer - self.depth, half, step, rib: None, foot: None, index: None, length: 0.0 }
    }

    /// The track on a body with this outer level (End: radius); `None` if it cannot exist.
    fn track(&self, outer: f64) -> Option<Placed> {
        if outer - self.depth <= 0.0 {
            return None;
        }
        match self.spec.cam {
            CamKind::Cone => self.cone(outer),
            CamKind::Sphere => self.sphere(outer),
            CamKind::Index => self.index(outer, true),
            _ => self.cylinder(outer),
        }
    }

    /// Distance between the two rollers of a ridge: `per` millimeters for one unit of the motion.
    fn spacing(&self, track: &Track, per: f64) -> f64 {
        if !self.ridged() {
            return 0.0;
        }
        let (entered, unit) = (self.spec.follower.roller_spacing, if track.swings() { 1f64.to_radians() } else { 1.0 });
        if entered > 0.0 {
            return entered * unit;
        }
        let steepest = track.course.samples(4.0 * STEP).map(|(p, a)| track.pressure(p.jet(a), track.floor, 0.0)).fold(0.0, f64::max);
        let with = |spacing: f64| Track { rib: Some(Rib { spacing: spacing * unit, half: self.second_half }), ..track.clone() };
        roller_distance(2.0 * self.roller, steepest, per * unit, |c| with(c).thickness(8.0 * STEP)) * unit
    }

    fn with_rib(&self, spacing: f64) -> Option<Rib> {
        (spacing > 0.0).then_some(Rib { spacing, half: self.second_half })
    }

    /// Barrel and end cams.
    fn cylinder(&self, outer: f64) -> Option<Placed> {
        let (f, b, lift) = (&self.spec.follower, &self.spec.body, self.course.range[1]);
        let arm = f.arm_length;
        let swings = self.spec.oscillating();
        // the roller of an arm: X, and the height above the middle of its way
        let sense = if f.pivot_side == HandSide::Left { 1.0 } else { -1.0 };
        let away = |range: f64| if f.pivot_distance > 0.0 { f.pivot_distance } else { 0.5 * arm * (1.0 + (0.5 * range).cos()) };
        // `first`: angle of the arm in the lowest position, `pivot`: distance and height of the pivot
        let on_arm = |first: f64, pivot: [f64; 2]| {
            let pivot = v3(-sense * pivot[0], 0.0, pivot[1]);
            let start = pivot + v3(sense * first.cos(), 0.0, first.sin()) * arm;
            Ride { start, axis: V3::Y, way: Way::Swing { pivot, hinge: V3::Y * -sense } }
        };
        let straight = |z: f64| Ride { start: V3::Z * z, axis: V3::Y, way: Way::Slide(V3::Z) };
        let mut track = self.plain(Body::Cylinder, if swings { on_arm(-0.5 * lift, [away(lift), 0.0]) } else { straight(0.0) }, outer);
        let spacing = self.spacing(&track, if swings { arm } else { 1.0 });
        track.rib = self.with_rib(spacing);
        let range = lift + spacing;
        if swings && (range > 150f64.to_radians() || (arm - away(range)).abs().max((arm * (0.5 * range).cos() - away(range)).abs()) > 0.8 * track.floor) {
            return None;
        }
        // way of the rollers along the axis
        let way = if swings { 2.0 * arm * (0.5 * range).sin() } else { range };
        let place = |lowest: f64| if swings { on_arm(spacing - 0.5 * range, [away(range), lowest + 0.5 * way]) } else { straight(lowest + spacing) };
        if self.spec.cam == CamKind::End {
            let foot = b.thickness;
            let least = foot + (0.2 * way).clamp(1.0, 5.0);
            let needed = least + way;
            track.length = if b.length > 0.0 { b.length } else { tidy(foot + (0.25 * way).max(0.3 * f.roller_diameter).max(3.0) + way) };
            (track.foot, track.ride) = (Some(foot), place(track.length - way + self.half));
            return Some(Placed { track, needed });
        }
        let needed = way + 2.0 * self.beside();
        track.length = if b.length > 0.0 { b.length } else { tidy(needed + 2.0 * self.edge) };
        track.ride = place(0.5 * (track.length - way));
        Some(Placed { track, needed: needed + 1.0 })
    }

    fn cone(&self, wide: f64) -> Option<Placed> {
        let angle = self.spec.body.cone_angle.to_radians();
        let (sin, cos) = angle.sin_cos();
        let (outer, lift) = (wide * cos, self.course.range[1]);
        if outer <= self.depth {
            return None;
        }
        let (axis, way) = (v3(0.0, cos, sin), v3(0.0, -sin, cos));
        let ride = |along: f64| Ride { start: way * along, axis, way: Way::Slide(way) };
        // the back end cuts the floor of the groove further up than the outside
        let below = |edge: f64| -outer * angle.tan() + (self.depth * angle.tan() + 0.5 * edge).max(edge) + self.beside();
        let mut track = self.plain(Body::Cone { angle }, ride(below(self.edge)), outer);
        let spacing = self.spacing(&track, 1.0);
        track.rib = self.with_rib(spacing);
        let length = |edge: f64| outer * sin + (below(edge) + spacing + lift + self.beside() + edge) * cos;
        let needed = length(1.0);
        let entered = self.spec.body.length;
        track.length = if entered > 0.0 { entered } else { tidy(length(self.edge)) };
        // what is longer than needed is divided between both ends
        track.ride = ride(below(0.0) + spacing + 0.5 * (track.length - length(0.0)) / cos);
        (track.body.radius(outer, track.length) > 0.0).then_some(Placed { track, needed })
    }

    fn sphere(&self, outer: f64) -> Option<Placed> {
        let lift = self.course.range[1];
        let (floor, middle) = (outer - self.depth, outer - 0.5 * self.depth);
        let ride = |z: f64, first: f64| Ride { start: V3::Z * z, axis: turned(V3::Y, V3::X, first), way: Way::Swing { pivot: V3::Z * z, hinge: V3::X } };
        let mut track = self.plain(Body::Sphere { z: 0.0 }, ride(0.0, -0.5 * lift), outer);
        let spacing = self.spacing(&track, middle);
        track.rib = self.with_rib(spacing);
        let range = lift + spacing;
        // half of the length, for the walls at the outside and at the floor
        let reach = |edge: f64| {
            let at = |level: f64, edge: f64| level * (0.5 * range + ((self.beside() / level).min(1.0)).asin()).min(FRAC_PI_2).sin() + edge;
            at(outer, edge).max(at(floor, 0.5 * edge))
        };
        let needed = 2.0 * reach(0.5);
        let entered = self.spec.body.length;
        track.length = if entered > 0.0 { entered } else { tidy(2.0 * reach(self.edge)) };
        let z = 0.5 * track.length;
        (track.body, track.ride) = (Body::Sphere { z }, ride(z, spacing - 0.5 * range));
        (z < 0.95 * floor && range < 150f64.to_radians()).then_some(Placed { track, needed })
    }

    /// Largest level of the outside for which the rollers on the far side of a turret beside a cylinder can pass the ridge.
    fn largest(&self) -> f64 {
        if self.spec.cam != CamKind::Index || self.spec.body.index_form == IndexForm::Globoidal {
            return limits::MAX_LENGTH;
        }
        let far = 2.0 * turret(self.spec) - self.half;
        0.5 * (far * far + self.depth * self.depth) / self.depth
    }

    /// The turret turns by one pitch while the cam turns once. The first roller comes in at the back and goes on to the front; the ridge lies
    /// between it and the next one below. `whole`: with a length at which the ridge ends well, otherwise with any.
    fn index(&self, outer: f64, whole: bool) -> Option<Placed> {
        let (b, arm) = (&self.spec.body, turret(self.spec));
        let pitch = TAU / b.stations as f64;
        let globoid = b.index_form == IndexForm::Globoidal;
        // of the outside, on which the ridge has to reach from one roller to the next
        let radius = if globoid { arm - 0.5 * self.depth } else { arm };
        let length = |share: f64| 2.0 * radius * (share * pitch).min(1.4).sin();
        let needed = length(SHORT);
        let with = |length: f64| {
            let z = 0.5 * length;
            let (body, ride) = if globoid {
                let c = arm + outer - 0.5 * self.depth;
                let (pivot, axis) = (v3(0.0, c, z), turned(V3::Y, -V3::X, -0.5 * pitch));
                (Body::Globoid { c, z }, Ride { start: pivot - axis * c, axis, way: Way::Swing { pivot, hinge: -V3::X } })
            } else {
                let sense = if self.spec.follower.pivot_side == HandSide::Left { 1.0 } else { -1.0 };
                let pivot = v3(-sense * 0.5 * arm * (1.0 + (0.5 * pitch).cos()), 0.0, z);
                let first = -0.5 * pitch;
                (Body::Cylinder, Ride { start: pivot + v3(sense * first.cos(), 0.0, first.sin()) * arm, axis: V3::Y, way: Way::Swing { pivot, hinge: V3::Y * -sense } })
            };
            let mut track = self.plain(body, ride, outer);
            track.rib = Some(Rib { spacing: pitch, half: self.second_half });
            track.index = Some(Index { rollers: b.stations as usize, pitch });
            track.length = length;
            track
        };
        let fits = if globoid { radius > 0.0 } else { 0.5 * arm * (1.0 - (0.5 * pitch).cos()) < 0.8 * (outer - self.depth) };
        // on a large cylinder the rollers on the far side of the turret would still reach the ridge
        let passes = |length: f64| {
            let height = ((0.5 * length + self.half) / arm).min(1.0);
            let far = arm * (0.5 * (1.0 + (0.5 * pitch).cos()) + (1.0 - height * height).sqrt()) - self.half;
            globoid || far > (outer * outer - (outer - self.depth).powi(2)).sqrt()
        };
        // the ridge has to end where the rollers leave the cam, and not beside a part that runs straight around it
        let good = |track: &Track| {
            let leaves = |end: usize, side: usize| {
                let far = track.side_at([[-PI, PI][end], 0.0, 0.0, 0.0], 0.0, track.outer, side, [self.second_half, self.half][side]).z;
                if end == 0 { far < 0.0 } else { far > track.length }
            };
            0.5 * track.length < 0.98 * radius && passes(track.length) && leaves(0, 0) && leaves(1, 1) && track.ends_are_clear()
        };
        if !fits {
            return None;
        }
        let track = if !whole {
            Some(with(needed))
        } else if b.length > 0.0 {
            Some(with(b.length)).filter(good)
        } else {
            let usual = tidy(length(LONG).max(needed + 1.0));
            (0..40).map(|i| tidy(usual * (1.0 + 0.0125 * i as f64))).map(with).find(good)
        };
        track.map(|track| Placed { track, needed })
    }

    /// Checks the sizes and chooses those that are automatic.
    pub fn find(&self) -> Result<Track, String> {
        let (b, cam) = (&self.spec.body, self.spec.cam);
        length_or_auto("本體長度", "body.length", b.length)?;
        if cam == CamKind::Index {
            self.room_between_rollers()?;
        }
        let ridge = self.ridged() || cam == CamKind::Index;
        // both rollers of a ridge
        let below = |t: &Track| [0.0, t.rib.filter(|_| t.index.is_none()).map_or(0.0, |r| r.spacing)];
        // where the groove is bent most
        let radius_of = |t: &Track| least_of(&t.course, 4.0 * STEP, &|p, a| below(t).map(|b| t.bend(p.jet(a), b)).into_iter().fold(f64::MAX, f64::min)) - self.half.max(if ridge { self.second_half } else { 0.0 }) - self.relief();
        let pressure_of = |t: &Track| t.course.samples(4.0 * STEP).flat_map(|(p, a)| below(t).map(|b| t.pressure(p.jet(a), t.middle(), b))).fold(0.0, f64::max);
        // smallest radius of the floor, on which the walls around the bore depend
        let inner = |t: &Track| [0.0, t.length].into_iter().map(|z| t.body.radius(t.floor, z)).fold(if matches!(t.body, Body::Sphere { .. }) { f64::MAX } else { t.floor }, |m, r| if r.is_nan() { 0.0 } else { m.min(r) });
        let thick = |t: &Track| cam != CamKind::Index || t.thickness(8.0 * STEP) >= 0.25 * self.roller;
        let least = self.depth + self.core.max(self.half + 1.0);
        let core = self.core.max(if matches!(cam, CamKind::Cone | CamKind::Sphere) { 1.0 } else { self.half + 1.0 });
        // the rollers of a turret beside a cylinder move aslant where they begin and end, by half a pitch at least
        let slant = if cam == CamKind::Index && b.index_form == IndexForm::Cylindrical { PI / b.stations as f64 + 10f64.to_radians() } else { 0.0 };
        let wanted = self.wanted.max(slant);
        let auto = |strict: bool| {
            size_between(least.max(self.depth + self.roomy), self.largest(), |outer| {
                let good = |t: &Track| inner(t) >= self.roomy.max(core) - 1e-6 && radius_of(t) >= 0.25 * self.roller && (!strict || pressure_of(t) <= wanted) && thick(t);
                // the search for a good length of an indexing cam takes longer than all the rest
                if cam == CamKind::Index {
                    return outer > self.depth && self.index(outer, false).is_some_and(|p| good(&p.track)) && self.index(outer, true).is_some();
                }
                self.track(outer).is_some_and(|p| good(&p.track))
            })
        };
        let entered = b.outer_diameter > 0.0;
        let outer = if entered { 0.5 * b.outer_diameter } else { auto(true).or_else(|| auto(false)).ok_or(if cam == CamKind::Index { NO_TURRET } else { NO_SIZE })? };
        if outer < least - 1e-6 {
            let min = up(2.0 * least);
            return Err(format!("外徑太小，溝槽底部放不下軸孔與輪轂，至少需要 {min} mm (body.outer_diameter must be at least {min})"));
        }
        let Some(Placed { track, needed }) = self.track(outer) else {
            if cam == CamKind::Index && b.length > 0.0 && self.spec.body.length != 0.0 {
                let mut free = self.spec.clone();
                free.body.length = 0.0;
                if let Some(p) = (Given { spec: &free, course: self.course, step: self.step, ..*self }).track(outer) {
                    let length = plain(p.track.length, 3);
                    return Err(format!("凸脊在這個本體長度的兩端無法完整進出，可以用 {length} mm，或填 0 自動決定 (body.length: the ridge does not end cleanly, use {length} or 0)"));
                }
            }
            let help = if entered && let Some(r) = auto(false) { let d = up(2.0 * r); format!("；外徑約需 {d} mm (body.outer_diameter about {d})") } else { String::new() };
            return Err(format!("這些尺寸無法組成機構，請調整外徑、臂長、樞軸距離或行程{help} (the sizes do not fit together)"));
        };
        if track.length < needed - 1e-6 {
            let min = up(needed);
            return Err(format!("本體長度太短，至少需要 {min} mm (body.length must be at least {min})"));
        }
        if inner(&track) < core - 1e-6 {
            let help = auto(false).map_or(String::new(), |r| { let d = up(2.0 * r); format!("，約需 {d} mm (body.outer_diameter about {d})") });
            return Err(format!("本體的細端放不下軸孔與輪轂，請加大外徑{help} (the thin end is too small for the bore and the hubs)"));
        }
        if let Some(rib) = track.rib.filter(|_| track.index.is_none()) {
            let per = if cam == CamKind::Sphere { track.middle() } else if track.swings() { self.spec.follower.arm_length } else { 1.0 };
            if rib.spacing * per < self.roller + self.second_half + (0.1 * self.roller).max(0.2) {
                return Err(CLOSE.into());
            }
        }
        if radius_of(&track) < 0.02 || track.overlap() > OVERLAP {
            return Err(undercut("外徑", "body.outer_diameter", auto(false)));
        }
        Ok(track)
    }

    /// The rollers of a turret need room beside each other and for a ridge.
    fn room_between_rollers(&self) -> Result<(), String> {
        let (arm, pitch) = (turret(self.spec), TAU / self.spec.body.stations as f64);
        let radius = if self.spec.body.index_form == IndexForm::Globoidal { arm - 0.5 * self.depth } else { arm };
        let free = 2.0 * radius * (0.5 * pitch).sin() - 2.0 * self.roller;
        let need = 0.2 * self.roller;
        if free < need {
            // an automatic height of the ridge gets smaller with the roller
            let share = if radius < arm && self.spec.body.groove_depth == 0.0 { 0.5 * self.depth / (2.0 * self.roller) } else { 0.0 };
            let (at_most, side) = (if share > 0.0 { arm } else { radius.max(0.0) }, 2.0 * (0.5 * pitch).sin());
            let d = down(at_most * side / (1.17 + share * side));
            return Err(format!("滾子太擠，中間放不下凸脊：滾子直徑最多約 {d} mm，或加大轉盤半徑、減少工位數 (follower.roller_diameter at most about {d}, or a larger follower.arm_length)"));
        }
        Ok(())
    }
}
