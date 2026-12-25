//! Programs for milling machines. Cams that are flat are milled around their outline in the plane; cams on a body that turns need a
//! fourth axis: there the cutter goes the way of the roller while the cam turns.

use crate::barrel::Track;
use crate::drawing::{corners, Corner};
use crate::geom::*;
use crate::kinematics::Drive;
use crate::params::{limits, Machining};
use crate::plan::{BoreShapeOf, Form, Plan};
use crate::spatial::Body;
use std::f64::consts::{PI, TAU};
use std::fmt::Write;

/// Diameters of common end mills [mm].
const CUTTERS: [f64; 14] = [0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 16.0, 20.0];

/// Distance between passes beside each other, as a share of the radius of the cutter.
const BESIDE: f64 = 1.5;

/// How much deeper than the plate a cut through it goes [mm].
const THROUGH: f64 = 0.5;

impl Machining {
    pub(crate) fn check(&self) -> Result<(), String> {
        let values = [
            ("刀具直徑", "machining.cutter_diameter", self.cutter_diameter, 0.0, limits::MAX_LENGTH),
            ("進給", "machining.feed", self.feed, 1.0, 1e5),
            ("下刀進給", "machining.plunge_feed", self.plunge_feed, 1.0, 1e5),
            ("主軸轉速", "machining.spindle", self.spindle, 1.0, 2e5),
            ("每層切深", "machining.step_down", self.step_down, 0.01, 1e3),
            ("安全高度", "machining.safe_height", self.safe_height, 0.1, 1e3),
        ];
        for (zh, en, v, least, most) in values {
            if !(least..=most).contains(&v) {
                return Err(format!("{zh}必須在 {least} ~ {most} 之間，目前是 {v} ({en} must be between {least} and {most})"));
            }
        }
        Ok(())
    }
}

/// The program while it is written.
struct Program {
    out: String,
    feed: f64,
    plunge: f64,
    safe: f64,
    at: V3,
    minutes: f64,
}

impl Program {
    fn line(&mut self, text: &str) {
        let _ = write!(self.out, "{text}\r\n");
    }

    fn note(&mut self, text: &str) {
        debug_assert!(text.is_ascii() && !text.contains(['(', ')']), "{text}");
        self.line(&format!("({text})"));
    }

    fn rapid(&mut self, p: V3) {
        self.line(&format!("G0 X{} Y{}", n(p.x), n(p.y)));
        self.at = p.with_z(self.at.z);
    }

    fn up(&mut self) {
        self.line(&format!("G0 Z{}", n(self.safe)));
        self.at.z = self.safe;
    }

    fn down(&mut self, z: f64) {
        self.line(&format!("G1 Z{} F{}", n(z), n(self.plunge)));
        self.minutes += (self.at.z - z).abs() / self.plunge;
        self.at.z = z;
        self.line(&format!("F{}", n(self.feed)));
    }

    /// A line or an arc to `p`.
    fn cut(&mut self, p: V3, bulge: f64) {
        let (a, chord) = (self.at, p - self.at.with_z(p.z));
        let angle = 4.0 * bulge.atan();
        // nearly straight arcs are lines
        if chord.norm() * bulge.abs() < 1e-4 {
            self.line(&format!("G1 X{} Y{}", n(p.x), n(p.y)));
            self.minutes += chord.norm() / self.feed;
        } else {
            let middle = chord * 0.5 + v2(-chord.y, chord.x) * (0.25 * (1.0 / bulge - bulge));
            let turn = if bulge > 0.0 { "G3" } else { "G2" };
            self.line(&format!("{turn} X{} Y{} I{} J{}", n(p.x), n(p.y), n(middle.x), n(middle.y)));
            self.minutes += (angle * middle.norm()).abs() / self.feed;
        }
        self.at = p.with_z(a.z);
    }

    /// Around a closed line in layers. `lead`: where the cutter goes down, if not on the line.
    fn around(&mut self, line: &[Corner], lead: Option<V3>, layers: &[f64]) {
        self.up();
        self.rapid(lead.unwrap_or(line[0].0));
        for z in layers {
            self.down(*z);
            if lead.is_some() {
                self.cut(line[0].0, 0.0);
            }
            for i in 0..line.len() {
                self.cut(line[(i + 1) % line.len()].0, line[i].1);
            }
            if let Some(p) = lead {
                self.cut(p, 0.0);
            }
        }
        self.up();
    }

    /// A round hole that is wider than the cutter.
    fn hole(&mut self, c: V3, r: f64, layers: &[f64]) {
        let half = (0.25 * PI).tan();
        self.around(&[(c + V3::X * r, half), (c - V3::X * r, half)], Some(c), layers);
    }
}

fn n(v: f64) -> String {
    plain(v, 4)
}

/// The same line the other way around.
fn reversed(line: &[Corner]) -> Vec<Corner> {
    let count = line.len();
    (0..count).map(|i| (line[(count - i) % count].0, -line[(2 * count - i - 1) % count].1)).collect()
}

fn mirrored(line: &[Corner]) -> Vec<Corner> {
    line.iter().map(|(p, b)| (v2(-p.x, p.y), -b)).collect()
}

/// Heights of the layers from `top` down to `bottom`.
fn layers(top: f64, bottom: f64, step: f64) -> Vec<f64> {
    let count = ((top - bottom) / step - 1e-9).ceil().max(1.0) as usize;
    (1..=count).map(|i| top + (bottom - top) * i as f64 / count as f64).collect()
}

/// Positions beside each other from `lo` to `hi`, the middle first and both ends last.
fn beside(lo: f64, hi: f64, step: f64) -> Vec<f64> {
    if hi - lo < 1e-6 {
        return vec![0.5 * (lo + hi)];
    }
    let count = ((hi - lo) / step).ceil() as usize;
    let mut all: Vec<f64> = (0..=count).map(|i| lo + (hi - lo) * i as f64 / count as f64).collect();
    let middle = 0.5 * (lo + hi);
    all.sort_by(|a, b| (a - middle).abs().total_cmp(&(b - middle).abs()));
    all
}

/// Largest usual cutter that is not wider than this.
fn usual(width: f64) -> f64 {
    CUTTERS.into_iter().rfind(|d| *d <= width + 1e-9).unwrap_or(width)
}

fn too_large(d: f64, most: f64, zh: &str, en: &str) -> String {
    let most = plain((most * 100.0 + 1e-6).floor() / 100.0, 2);
    format!("刀具直徑 {} mm 太大，{zh}最多只能用 {most} mm (machining.cutter_diameter at most {most}: {en})", plain(d, 3))
}

/// Diameter of the cutter: the entered one if it fits, or a usual one.
pub fn cutter(plan: &Plan) -> Result<f64, String> {
    let given = plan.spec.machining.cutter_diameter;
    let narrow = |width: f64| {
        if given > width + 1e-9 {
            return Err(too_large(given, width, "溝槽", "the groove is narrow"));
        }
        Ok(if given > 0.0 { given } else { usual(width) })
    };
    let low = plan.step().map_or(f64::INFINITY, |s| 2.0 * s.half + s.relief);
    match &plan.form {
        Form::Disc { groove: Some(g), .. } => narrow((2.0 * g.half).min(low)),
        Form::Barrel(t) if t.rib.is_none() && t.foot.is_none() => narrow((2.0 * t.half).min(low)),
        Form::Barrel(_) | Form::Disc { ridge: Some(_), .. } => {
            let most = 2.0 * plan.dims.roller;
            if given > most + 1e-9 {
                return Err(too_large(given, most, "不能大於滾子，", "not larger than the roller"));
            }
            Ok(if given > 0.0 { given } else { usual(most) })
        }
        Form::Disc { .. } => {
            let hollow = 2.0 * plan.peaks.hollow;
            if given > hollow {
                return Err(too_large(given, hollow, "輪廓的凹部", "the hollow parts of the profile are narrow"));
            }
            Ok(if given > 0.0 { given } else { usual((0.9 * hollow).min(10.0)) })
        }
    }
}

/// The program for a cam.
pub fn gcode(plan: &Plan) -> Result<String, String> {
    let m = &plan.spec.machining;
    let d = cutter(plan)?;
    let hub = plan.hubs.iter().flatten().map(|h| h.1).fold(0.0, f64::max);
    let mut p = Program { out: String::new(), feed: m.feed, plunge: m.plunge_feed, safe: m.safe_height, at: V3::ZERO, minutes: 0.0 };
    if let Form::Disc { .. } = plan.form {
        p.safe += hub;
    }
    match &plan.form {
        Form::Disc { .. } => disc(&mut p, plan, 0.5 * d),
        Form::Barrel(t) => turning(&mut p, plan, t, 0.5 * d),
    }
    let mut head = Program { out: String::new(), ..p };
    head.line("%");
    head.note(&format!("CAM-GEN {} - {} CAM", env!("CARGO_PKG_VERSION"), plan.spec.cam.name().to_uppercase()));
    head.note(&format!("END MILL D{} - UNITS MM", plain(d, 3)));
    head.note(&format!("CUTTING TIME ABOUT {} MIN", plain(p.minutes.max(0.1), 1)));
    head.note("CHECK THE PROGRAM IN A SIMULATION BEFORE CUTTING");
    head.line("G21 G90 G17 G40 G49 G80");
    head.line("G54");
    head.line("T1 M6");
    head.line(&format!("S{} M3", plain(m.spindle, 0)));
    Ok(head.out + &p.out + "M5\r\nM30\r\n%\r\n")
}

fn disc(p: &mut Program, plan: &Plan, r: f64) {
    let Form::Disc { drive, groove, ridge, second, thickness } = &plan.form else { unreachable!("a disc cam") };
    let m = &plan.spec.machining;
    let front = plan.dims.length;
    if drive.slide.is_some() {
        p.note("X0: WHERE THE FOLLOWER STANDS AT THE BEGINNING - Y0: LOWER EDGE - Z0: FRONT FACE");
    } else {
        p.note("X0 Y0: AXIS OF THE CAM - Z0: FRONT FACE OF THE CAM, WITHOUT HUB");
        p.note("+Y POINTS TO THE FOLLOWER AT THE CAM ANGLE 0");
    }
    p.line("G94");
    p.up();
    let path = |drive: &Drive, away: f64| corners(&plan.outline(drive, away).0);
    let holes = |p: &mut Program, bore: bool| {
        let through = layers(0.0, -front - THROUGH, m.step_down);
        let wide = |hole: f64| hole > r + 1e-6;
        if let Some(b) = plan.bore.filter(|_| bore) {
            if !wide(b.r) {
                p.note("THE BORE IS TOO SMALL FOR THIS CUTTER: DRILL IT");
            } else {
                p.note("BORE");
                p.hole(V3::ZERO, b.r - r, &through);
                if b.shape != BoreShapeOf::Round {
                    p.note("THE KEYWAY OR THE CORNERS OF THE BORE ARE NOT PART OF THIS PROGRAM");
                }
            }
        }
        if let Some(b) = &plan.bolts {
            if wide(b.hole) {
                p.note("SCREW HOLES");
                b.centers().for_each(|c| p.hole(c, b.hole - r, &through));
            } else {
                p.note("DRILL THE SCREW HOLES AT");
                b.centers().for_each(|c| p.note(&format!("X{} Y{} D{}", n(c.x), n(c.y), plain(2.0 * b.hole, 3))));
            }
        }
    };
    if let Some(g) = groove {
        p.note(&format!("BLANK: TURNED DISC D{}, {} THICK, WITH ITS BORE", plain(2.0 * g.outer, 3), plain(front, 3)));
        holes(p, false);
        let relief = g.step.map_or(0.0, |s| s.relief);
        let upper = g.step.map_or(g.depth, |s| s.depth);
        let mut parts = vec![("GROOVE", [-g.half + r, g.half + relief - r], [0.0, -upper])];
        parts.extend(g.step.map(|s| ("LOWER PART OF THE GROOVE", [-s.half - s.relief + r, s.half - r], [-upper, -g.depth])));
        for (name, [lo, hi], [top, bottom]) in parts {
            p.note(name);
            for away in beside(lo, hi, BESIDE * r) {
                // the cutter climbs along both sides
                let line = path(drive, away);
                let line = if away < 0.5 * (lo + hi) - 1e-9 { reversed(&line) } else { line };
                p.around(&line, None, &layers(top, bottom, m.step_down));
            }
        }
        return;
    }
    if let Some(c) = ridge {
        p.note(&format!("BLANK: TURNED DISC D{}, {} THICK, WITH ITS BORE", plain(2.0 * c.outer, 3), plain(front, 3)));
        let depth = layers(0.0, -c.height, m.step_down);
        let farthest = |line: &[Corner]| line.iter().map(|q| q.0.norm()).fold(0.0, f64::max);
        let nearest = |line: &[Corner]| line.iter().map(|q| q.0.norm()).fold(f64::INFINITY, f64::min);
        let first = -plan.dims.roller + r;
        p.note("OUTSIDE OF THE RIDGE, FROM THE EDGE OF THE DISC");
        // as long as the cutter still reaches the disc and the hollow parts allow it
        let mut away = vec![first];
        while away.len() < 200 {
            let next = away[away.len() - 1] + BESIDE * r;
            if next + plan.dims.roller > 0.98 * plan.peaks.hollow || nearest(&path(drive, away[away.len() - 1])) - r > c.outer {
                break;
            }
            away.push(next);
        }
        let covered = nearest(&path(drive, away[away.len() - 1]));
        // circles where the lines beside the ridge would cross themselves
        let ring = farthest(&path(drive, first)) + r;
        let circle = |radius: f64| vec![(V3::X * radius, -(0.25 * PI).tan()), (V3::X * -radius, -(0.25 * PI).tan())];
        let mut radius = c.outer + 0.5 * r;
        while covered - r < c.outer && radius > ring {
            p.around(&circle(radius), Some(V3::X * (c.outer + r + 2.0)), &depth);
            radius -= BESIDE * r;
        }
        for a in away.iter().rev() {
            let line = reversed(&path(drive, *a));
            p.around(&line, Some(line[0].0.normalized() * (c.outer + r + 2.0)), &depth);
        }
        p.note("INSIDE OF THE RIDGE");
        let wall = path(&c.drive, c.half - r);
        let hub = plan.hubs[1].map_or(plan.bore.map_or(0.0, |b| b.reach()), |h| h.0);
        let (most, least) = (nearest(&wall), hub + r);
        if most > least {
            for radius in beside(least, most, BESIDE * r).into_iter().rev() {
                p.around(&reversed(&circle(radius)), None, &depth);
            }
        }
        p.around(&wall, None, &depth);
        p.note("CHECK WHETHER MATERIAL IS LEFT BESIDE THE RIDGE");
        holes(p, false);
        return;
    }
    let outside = |p: &mut Program, line: Vec<Corner>, bottom: f64| {
        let line = reversed(&line);
        let start = line[0].0;
        // from outside
        let away = if drive.slide.is_some() { V3::Y } else { start.normalized() };
        let lead = start + away * (2.0 * r + 2.0);
        p.around(&line, Some(lead), &layers(0.0, bottom, m.step_down));
    };
    if let Some(c) = second {
        p.note(&format!("BLANK: WITH A TURNED NECK D{} BETWEEN THE CAMS, {} WIDE, AND ITS BORE", plain(2.0 * c.neck, 3), plain(c.gap, 3)));
        p.note("CAM A IN FRONT");
        outside(p, path(drive, -plan.dims.roller + r), -thickness - 0.5 * c.gap);
        p.note("TURN THE PART OVER AROUND THE Y AXIS - Z0: BACK FACE OF THE CAM, WITHOUT HUB");
        p.line("M0");
        p.note("CAM B");
        let line = path(&c.drive, -c.half + r);
        // seen from the back it runs clockwise
        let line = reversed(&mirrored(&line));
        outside(p, line, -thickness - 0.5 * c.gap);
        return;
    }
    p.note(&format!("BLANK: PLATE, {} THICK", plain(front, 3)));
    holes(p, plan.hubs.iter().all(|h| h.is_none()));
    p.note("PROFILE");
    outside(p, path(drive, -plan.dims.roller + r), -front - THROUGH);
}

/// Largest distance between a line that the cutter follows and its chords [mm], and largest step of the cam [rad].
const CHORD: f64 = 2e-3;
const LONGEST: f64 = PI / 2.0;

/// Mills a cam that is turned by a fourth axis: the cutter goes the way of the roller. Cones need a tilted spindle, spheres and hollow
/// bodies one that tilts while it cuts.
fn turning(p: &mut Program, plan: &Plan, t: &Track, r: f64) {
    let m = &plan.spec.machining;
    // steepest directions of the roller
    let tilts = [0.0, t.course.range[1], -t.rib.map_or(0.0, |b| b.spacing)].map(|s| tilt(t.pose(s, 0.0).axis));
    let (steady, straight) = (tilts.iter().all(|b| (b - tilts[0]).abs() < 1e-9), tilts.iter().all(|b| b.abs() < 1e-9));
    p.note("X: ALONG THE AXIS OF THE CAM, X0 IS ITS BACK END - Y0 Z0: AXIS OF THE CAM");
    p.note("A: ANGLE OF THE CAM - A0: +Z POINTS TO THE FOLLOWER AT THE CAM ANGLE 0");
    p.note("SEEN FROM THE FRONT END, POSITIVE A TURNS THE CAM COUNTERCLOCKWISE");
    p.note("IF THE TABLE TURNS THE OTHER WAY, REVERSE THE SIGN OF A OR THE CAM IS MIRRORED");
    if !straight {
        p.note("B: TILT OF THE SPINDLE AROUND Y - B0: ALONG Z, POSITIVE B: THE SPINDLE LEANS TO +X");
        p.note("X Y Z: TIP OF THE CUTTER, WITHOUT THE LENGTH OF THE TOOL: USE THE TOOL TIP CONTROL OF THE MACHINE");
        if steady {
            p.note(&format!("B{} STAYS THE SAME", n(tilts[0].to_degrees())));
        } else {
            p.note("A AND B MOVE TOGETHER");
        }
    }
    let shape = match t.body {
        Body::Cylinder if t.foot.is_some() => format!("PIPE D{} X D{} ON A DISC, {} LONG", plain(2.0 * t.outer, 3), plain(2.0 * t.floor, 3), plain(t.length, 3)),
        Body::Cylinder => format!("TURNED WITH D{}", plain(2.0 * t.outer, 3)),
        Body::Cone { .. } => format!("CONE TURNED WITH D{} TO D{}", plain(2.0 * t.reference(), 3), plain(2.0 * t.body.radius(t.outer, t.length), 3)),
        Body::Sphere { .. } => format!("SPHERE TURNED WITH D{}", plain(2.0 * t.outer, 3)),
        Body::Globoid { c, .. } => format!("TURNED HOLLOW WITH R{}, D{} IN THE MIDDLE", plain(c - t.outer, 3), plain(2.0 * t.outer, 3)),
    };
    p.note(&format!("BLANK: {shape} AND ITS BORE"));
    p.safe += t.largest();
    let safe = p.safe;
    p.line(&format!("G0 Z{}", n(safe)));
    if steady && !straight {
        p.line(&format!("G0 B{}", n(tilts[0].to_degrees())));
    }
    let relief = t.step.map_or(0.0, |s| s.relief);
    // room between the way of a roller and an end of the cam
    let ends = [(0.0, 0.0), (t.course.range[1], t.rib.map_or(0.0, |b| b.spacing))].map(|(s, below)| t.center(s, 0.0, below).y);
    let reach = |room: f64| {
        let count = (room.max(0.0) / (BESIDE * r)).ceil() as usize;
        (0..=count).rev().map(|i| room.max(0.0) * i as f64 / count.max(1) as f64).collect::<Vec<f64>>()
    };
    let depth = [t.outer, t.floor];
    // offsets of the cutter from the middle of a roller, how far that is below the first one, and the levels of the layers
    let mut parts: Vec<(&str, Vec<f64>, f64, [f64; 2])> = Vec::new();
    match (t.rib, t.step) {
        (Some(rib), _) if t.index.is_some() => {
            parts.push(("WAY OF A ROLLER THROUGH THE CAM", beside(-t.half + r, rib.half - r, BESIDE * r), 0.0, depth));
        }
        (Some(rib), _) => {
            let above = reach(t.tall() - ends[0] + t.half);
            parts.push(("ABOVE THE RIDGE", above.into_iter().map(|a| a - t.half + r).collect(), 0.0, depth));
            let below = reach(ends[1] + rib.half);
            parts.push(("BELOW THE RIDGE", below.into_iter().map(|a| rib.half - r - a).collect(), rib.spacing, depth));
        }
        _ if t.foot.is_some() => {
            // through the wall, also with the edge of the cutter
            let through = (t.floor * t.floor - r * r).max(0.0).sqrt() - 0.5;
            parts.push(("END OF THE PIPE", reach(t.length - ends[0] + t.half).into_iter().map(|a| a - t.half + r).collect(), 0.0, [t.outer, through.max(0.5 * t.floor)]));
        }
        (None, Some(s)) => {
            parts.push(("GROOVE", beside(-t.half + r, t.half + relief - r, BESIDE * r), 0.0, [t.outer, t.ledge()]));
            parts.push(("LOWER PART OF THE GROOVE", beside(-s.half - s.relief + r, s.half - r, BESIDE * r), 0.0, [t.ledge(), t.floor]));
        }
        (None, None) => parts.push(("GROOVE", beside(-t.half + r, t.half - r, BESIDE * r), 0.0, depth)),
    }
    let mut turns = 0.0;
    for (name, offsets, below, [top, bottom]) in parts {
        p.note(name);
        let middle = 0.5 * (top + bottom);
        let bottoms = layers(top, bottom, m.step_down);
        for offset in offsets {
            // the cutter at an angle of the cam, for the height 0 of its tip above the start of the axis, and its direction
            let at = |jet: [f64; 4], angle: f64| {
                let [tip, axis] = t.cutter(jet, middle, offset, below);
                Knife { angle, tip, axis }
            };
            let line = if t.index.is_some() { through(t, &at) } else { around(t, &at) };
            mill(p, t, &line, &bottoms, &mut turns, [m.feed, m.plunge_feed, safe], steady);
        }
    }
}

/// Angle by which a cutter leans along the axis of the cam [rad].
fn tilt(axis: V3) -> f64 {
    axis.z.atan2(axis.y)
}

/// A cutter at an angle of the cam; the tip is the point of its axis at the height 0.
#[derive(Clone, Copy)]
struct Knife {
    angle: f64,
    tip: V3,
    axis: V3,
}

type Place<'a> = &'a dyn Fn([f64; 4], f64) -> Knife;

/// Shares of a piece at which the line of the cutter has corners.
fn divided(t: &Track, length: f64, at: &dyn Fn(f64) -> Knife) -> Vec<f64> {
    let far = |k: Knife, level: f64| (k.tip + k.axis * level) + V3::Y * (k.angle * t.outer);
    let ts = crate::bspline::chord_params(|u| { let k = at(u); vec![far(k, t.floor), far(k, t.outer)] }, CHORD);
    let mut out = vec![0.0];
    for w in ts.windows(2) {
        let parts = ((w[1] - w[0]) * length / LONGEST).ceil().max(1.0) as usize;
        out.extend((1..=parts).map(|k| w[0] + (w[1] - w[0]) * k as f64 / parts as f64));
    }
    out
}

/// The way of the cutter during one turn.
fn around(t: &Track, at: Place) -> Vec<Knife> {
    let mut line: Vec<Knife> = Vec::new();
    for piece in &t.course.pieces {
        let on = |u: f64| at(piece.jet(piece.at(u)), piece.at(u));
        let from = if line.is_empty() { 0 } else { 1 };
        line.extend(divided(t, piece.to - piece.from, &on)[from..].iter().map(|u| on(*u)));
    }
    line
}

/// The way of a cutter that enters an indexing cam at its back end and leaves it at the front end.
fn through(t: &Track, at: Place) -> Vec<Knife> {
    let free = 2.5 * t.half;
    let inside = |k: &Knife| (-free..=t.length + free).contains(&(k.tip + k.axis * t.outer).z);
    let mut line: Vec<Knife> = Vec::new();
    for turn in t.turns() {
        for piece in &t.course.pieces {
            let on = |u: f64| {
                let a = piece.at(u) + TAU * turn as f64;
                let mut jet = piece.jet(piece.at(u));
                jet[0] += t.jet(TAU * turn as f64)[0];
                at(jet, a)
            };
            let from = if line.is_empty() { 0 } else { 1 };
            line.extend(divided(t, piece.to - piece.from, &on)[from..].iter().map(|u| on(*u)));
        }
    }
    // the last place in front of the cam and the first one behind it stay
    let first = line.iter().position(inside).unwrap_or(0).saturating_sub(1);
    let last = line.iter().rposition(inside).map_or(line.len(), |i| (i + 2).min(line.len()));
    line[first..last].to_vec()
}

/// Mills along a line in layers. `turns`: by which angle the cam has turned before.
fn mill(p: &mut Program, t: &Track, line: &[Knife], bottoms: &[f64], turns: &mut f64, [feed, plunge, safe]: [f64; 3], steady: bool) {
    let a = |angle: f64, turns: f64| n((t.turn * (angle + turns)).to_degrees());
    let lean = |k: &Knife| if steady { String::new() } else { format!(" B{}", n(tilt(k.axis).to_degrees())) };
    // the program moves along the axis of the cam, sideways and away from it
    let at = |k: &Knife, level: f64| { let q = k.tip + k.axis * level; v3(q.z, q.x, q.y) };
    let closed = t.index.is_none();
    let first = &line[0];
    // from above, along the cutter: a cutter that leans starts where its axis reaches the safe height
    let high = |k: &Knife| at(k, (safe - k.tip.y) / k.axis.y);
    let start = |p: &mut Program, turns: f64| {
        let q = high(first);
        p.line("G94");
        p.line(&format!("G0 X{} Y{} A{}{}", n(q.x), n(q.y), a(first.angle, turns), lean(first)));
    };
    start(p, *turns);
    let mut height = safe;
    for (i, &bottom) in bottoms.iter().enumerate() {
        if !closed && i > 0 {
            p.line("G94");
            p.line(&format!("G0 Z{}", n(safe)));
            height = safe;
            start(p, *turns);
        }
        let q = at(first, bottom);
        p.line("G94");
        p.line(&format!("G1 X{} Y{} Z{} F{}", n(q.x), n(q.y), n(q.z), n(plunge)));
        p.minutes += (height - bottom).abs() / plunge;
        height = bottom;
        // the time of every block counts, as controls treat the feed of a turning axis differently
        p.line("G93");
        for w in line.windows(2) {
            let [p0, p1] = [0, 1].map(|i| at(&w[i], bottom));
            let way = (p1 - p0).norm().hypot(bottom * (w[1].angle - w[0].angle));
            let minutes = (way / feed).max(1e-6);
            p.minutes += minutes;
            let y = if p0.y == 0.0 && p1.y == 0.0 { String::new() } else { format!(" Y{}", n(p1.y)) };
            let z = if (p1.z - bottom).abs() < 1e-9 && (p0.z - bottom).abs() < 1e-9 { String::new() } else { format!(" Z{}", n(p1.z)) };
            p.line(&format!("G1 X{}{y}{z} A{}{} F{}", n(p1.x), a(w[1].angle, *turns), lean(&w[1]), plain(1.0 / minutes, 3)));
        }
        if closed {
            *turns += TAU;
        }
    }
    p.line("G94");
    // straight out of the groove
    let q = high(line.last().expect("a line"));
    if !steady || (q - at(line.last().expect("a line"), height)).with_z(0.0).norm() > 1e-6 {
        p.line(&format!("G1 X{} Y{} Z{} F{}", n(q.x), n(q.y), n(q.z), n(feed)));
    }
    p.line(&format!("G0 Z{}", n(safe)));
}

/// Ways of the cutter in a program: heights and points around closed lines, for checks.
#[cfg(test)]
pub fn moves(text: &str) -> Vec<(V3, V3, bool)> {
    let mut out = Vec::new();
    let (mut at, mut mode) = (V3::ZERO, 0);
    for line in text.lines().filter(|l| !l.starts_with(['(', '%'])) {
        let words: Vec<(char, f64)> = line.split_whitespace().map(|w| (w.chars().next().unwrap(), w[1..].parse().unwrap())).collect();
        let get = |c: char| words.iter().find(|w| w.0 == c).map(|w| w.1);
        if let Some(g) = get('G').filter(|g| *g <= 3.0) {
            mode = g as i32;
        }
        if get('X').or(get('Y')).or(get('Z')).is_none() {
            continue;
        }
        let to = v3(get('X').unwrap_or(at.x), get('Y').unwrap_or(at.y), get('Z').unwrap_or(at.z));
        if mode >= 2 {
            let c = at + v2(get('I').unwrap(), get('J').unwrap());
            let (from, end) = ((at - c).angle(), (to - c).angle());
            let r = at.with_z(0.0).dist(c.with_z(0.0));
            assert!((to.with_z(0.0).dist(c.with_z(0.0)) - r).abs() < 2e-3, "{line}");
            let mut turn = (end - from).rem_euclid(TAU);
            if mode == 2 {
                turn -= TAU;
            }
            let count = (turn.abs() / 0.02).ceil().max(1.0) as usize;
            let mut before = at;
            for i in 1..=count {
                let a = from + turn * i as f64 / count as f64;
                let q = (c + v2(a.cos(), a.sin()) * r).with_z(at.z);
                out.push((before, q, true));
                before = q;
            }
        } else {
            out.push((at, to, mode == 1));
        }
        at = to;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bspline::dist_point_segment;
    use crate::params::Example;

    /// The cutter touches every point of the profile and never goes deeper, at the full depth.
    #[test]
    fn the_cutter_follows_the_profile() {
        for e in Example::ALL {
            let mut spec = e.spec();
            spec.machining.step_down = 4.0;
            let plan = Plan::new(&spec).unwrap();
            let Form::Disc { ridge, groove, second, .. } = &plan.form else { continue };
            for d in [0.0, 3.0] {
                spec.machining.cutter_diameter = d;
                let plan = Plan::new(&spec).unwrap();
                let r = 0.5 * cutter(&plan).unwrap();
                let text = gcode(&plan).unwrap();
                assert!(text.is_ascii() && text.ends_with("M30\r\n%\r\n"));
                let (a, b) = if second.is_some() { text.split_once("M0\r\n").unwrap() } else { (&text[..], "") };
                let outlines = plan.outlines();
                for (k, outline) in outlines.iter().enumerate() {
                    let cuts = moves(if k == 1 && second.is_some() { b } else { a });
                    let depth = match (groove, ridge) {
                        (Some(g), _) => g.step.map_or(g.depth, |s| if k < 2 { s.depth } else { g.depth }),
                        (_, Some(c)) => c.height,
                        _ => plan.dims.length.min(spec.body.thickness),
                    };
                    let deep: Vec<_> = cuts.iter().filter(|c| c.2 && c.0.z <= -depth + 1e-3 && c.1.z <= -depth + 1e-3).collect();
                    assert!(!deep.is_empty(), "{e:?} {k}");
                    let mirror = if k == 1 && second.is_some() { -1.0 } else { 1.0 };
                    for q in outline.polyline(0.01).iter().step_by(5) {
                        let q = v2(mirror * q.x, q.y);
                        let near = deep.iter().map(|c| dist_point_segment(q, c.0.with_z(0.0), c.1.with_z(0.0))).fold(f64::MAX, f64::min);
                        // the bore and the holes are far away
                        assert!((near - r).abs() < 0.012, "{e:?} D{d} outline {k}: {near} instead of {r}");
                    }
                }
            }
        }
    }

    #[test]
    fn a_turning_cam() {
        for e in [Example::Barrel, Example::BarrelConjugate, Example::BarrelRidge] {
            let mut spec = e.spec();
            for d in [0.0, 4.0] {
                spec.machining.cutter_diameter = d;
                let plan = Plan::new(&spec).unwrap();
                let Form::Barrel(t) = &plan.form else { panic!() };
                let text = gcode(&plan).unwrap();
                let lowest = moves(&text).iter().map(|m| m.1.z).fold(f64::MAX, f64::min);
                assert!((lowest - t.floor).abs() < 1e-3, "{e:?}");
                assert!(text.contains("G93") && text.len() < 6_000_000, "{}", text.len());
                // the cutter as wide as the groove goes the way of the roller
                if e == Example::Barrel && d == 0.0 {
                    let values = |l: &str| Some([l.split_whitespace().find_map(|w| w.strip_prefix('X'))?, l.split_whitespace().find_map(|w| w.strip_prefix('A'))?].map(|v| v.parse::<f64>().unwrap()));
                    let line: Vec<[f64; 2]> = text.lines().filter(|l| l.starts_with("G1 X")).filter_map(values).collect();
                    for w in line.windows(2) {
                        for k in [0.25, 0.5, 1.0] {
                            let [x, a] = [0, 1].map(|i| w[0][i] + (w[1][i] - w[0][i]) * k);
                            let exact = t.ride.start.z + plan.course.jet((a * t.turn).to_radians())[0];
                            // measured along the axis, not across the line
                            assert!((x - exact).abs() < t.half - 0.5 * cutter(&plan).unwrap() + 5e-3, "{x} instead of {exact} at {a}");
                        }
                    }
                }
                // whole turns
                let last: f64 = text.lines().rev().find_map(|l| l.split_whitespace().find_map(|w| w.strip_prefix('A'))).unwrap().parse().unwrap();
                assert!((last / 360.0 - (last / 360.0).round()).abs() < 1e-6 && last.abs() > 1.0);
            }
        }
    }

    /// Places of the cutter in a program for a cam that turns, seen from the cam: tip and direction.
    fn knives(text: &str) -> Vec<[V3; 2]> {
        let mut out = Vec::new();
        // X, Y, Z, A, B
        let mut at = [0.0f64; 5];
        for line in text.lines().filter(|l| !l.starts_with(['(', '%'])) {
            let mut to = at;
            for w in line.split_whitespace() {
                if let Some(i) = ['X', 'Y', 'Z', 'A', 'B'].iter().position(|c| w.starts_with(*c)) {
                    to[i] = w[1..].parse().unwrap();
                }
            }
            if line.starts_with("G1") {
                let way = (0..3).map(|i| (to[i] - at[i]).abs()).fold(0.0, f64::max);
                let count = (way / 0.2).max((to[3] - at[3]).abs() / 0.5).ceil().max(1.0) as usize;
                out.extend((1..=count).map(|k| {
                    let [x, y, z, a, b] = [0, 1, 2, 3, 4].map(|i| at[i] + (to[i] - at[i]) * k as f64 / count as f64);
                    let (sin, cos) = b.to_radians().sin_cos();
                    [v3(y, z, x), v3(0.0, cos, sin)].map(|q| q.rot_z(-a.to_radians()))
                }));
            }
            at = to;
        }
        out
    }

    /// How deep a cutter cuts into the walls at most, and how much it leaves at most [mm].
    fn errors(spec: &crate::params::CamSpec) -> [f64; 2] {
        let plan = Plan::new(spec).unwrap();
        let Form::Barrel(t) = &plan.form else { panic!() };
        let (r, knives) = (0.5 * cutter(&plan).unwrap(), knives(&gcode(&plan).unwrap()));
        let (mut worst, mut points) = ([0.0f64; 2], 0);
        let relief = t.step.map_or(0.0, |s| s.relief);
        for (turn, i) in t.turns().flat_map(|turn| (0..90).map(move |i| (turn, i))) {
            let a = TAU * (turn as f64 + (i as f64 + 0.3) / 90.0);
            for side in 0..if t.foot.is_some() { 1 } else { 2 } {
                // of a stepped groove the upper part
                let w = if side == 0 { t.rib.map_or(t.half, |b| b.half) } else { t.half + relief };
                let foot = if t.step.is_some() { t.ledge() } else { t.floor };
                for level in [foot + 0.01, 0.5 * (foot + t.outer), t.outer - 0.01] {
                    let q = t.side_at(t.jet(a), a, level, side, w);
                    // a flat cutter leaves some material in the corners of a round floor, where the roller does not reach either
                    let below = t.rib.filter(|_| side == 0).map_or(0.0, |b| b.spacing);
                    let [tip, axis] = t.cutter(t.jet(a), level, 0.0, below);
                    if !(0.0..=t.length).contains(&q.z) || (q.rot_z(t.turn * a) - tip).dot(axis) < foot {
                        continue;
                    }
                    points += 1;
                    let gap = |k: &[V3; 2]| {
                        let along = (q - k[0]).dot(k[1]);
                        if along < 0.0 { f64::MAX } else { (q - k[0] - k[1] * along).norm() - r }
                    };
                    let least = knives.iter().map(gap).fold(f64::MAX, f64::min);
                    worst = [worst[0].max(-least), worst[1].max(least)];
                }
            }
        }
        assert!(points > 100, "{points}");
        worst
    }

    /// It neither cuts into the walls, on the way down either, nor leaves much of them.
    #[test]
    fn the_cutter_follows_the_walls() {
        let mut specs: Vec<_> = Example::ALL.iter().map(|e| (format!("{e:?}"), e.spec())).filter(|(_, s)| s.cam.is_spatial()).collect();
        for (name, spec) in specs.clone() {
            if name == "BarrelArm" || name == "Cone" || name == "Sphere" {
                for form in [crate::params::ConjugateForm::Stepped, crate::params::ConjugateForm::Ridge] {
                    let mut spec = spec.clone();
                    (spec.body.conjugate, spec.body.conjugate_form, spec.body.clearance) = (true, form, 0.0);
                    spec.motion.direction = crate::params::Turn::Cw;
                    specs.push((format!("{name} {form:?}"), spec));
                }
            }
        }
        std::thread::scope(|scope| {
            for part in specs.chunks_mut(4) {
                scope.spawn(move || {
                    for (name, spec) in part {
                        spec.machining.step_down = 100.0;
                        for d in [0.0, 12.0, 6.0] {
                            spec.machining.cutter_diameter = d;
                            let [cut, left] = errors(spec);
                            // a smaller cutter touches the wall in the middle of its height, and is a little away from it above and below
                            assert!(cut < 0.004 && left < if d == 0.0 { 0.02 } else { 0.1 }, "{name} D{d}: {cut} mm too deep, {left} mm left");
                        }
                    }
                });
            }
        });
    }

    #[test]
    fn unsuitable_cutters() {
        let mut spec = Example::Groove.spec();
        spec.machining.cutter_diameter = 30.0;
        assert!(gcode(&Plan::new(&spec).unwrap()).unwrap_err().contains("刀具直徑 30 mm 太大"));
        assert_eq!([0.7, 7.0, 30.0].map(usual), [0.5, 6.0, 20.0]);
        assert_eq!(layers(0.0, -10.0, 4.0).len(), 3);
        let line = [(v2(0.0, 0.0), 0.5), (v2(1.0, 0.0), 0.0), (v2(1.0, 1.0), 0.1)];
        assert_eq!(reversed(&reversed(&line)), line);
        assert_eq!(reversed(&line)[0], (v2(0.0, 0.0), -0.1));
    }
}
