//! Files with numbers and lines: the outline as DXF and the motion as CSV.

use crate::bspline::BSpline;
use crate::geom::*;
use crate::kinematics::Guide;
use crate::params::{CamKind, Tip};
use crate::barrel::Track;
use crate::spatial::Body;
use crate::plan::{BoreShapeOf, Form, Plan};
use crate::solids::{Path, Seg, FIT};
use std::f64::consts::{PI, TAU};
use std::fmt::Write;

/// Largest deviation of the arcs in a DXF file from the exact outline [mm].
const DXF_TOLERANCE: f64 = 5e-4;

/// Corner of a polyline and the bulge of the arc after it: the tangent of a quarter of its angle.
pub(crate) type Corner = (V3, f64);

/// Two arcs from `a` to `b` that begin and end in the directions `ta` and `tb` and have a common tangent where they meet.
fn biarc(a: V3, ta: V3, b: V3, tb: V3) -> [Corner; 2] {
    let v = b - a;
    let t = ta + tb;
    let k = 2.0 * (1.0 - ta.dot(tb));
    let vt = v.dot(t);
    let d = if k < 1e-9 { v.dot(v) / (2.0 * vt) } else { ((vt * vt + k * v.dot(v)).sqrt() - vt) / k };
    let m = (a + ta * d + b - tb * d) * 0.5;
    let bulge = |from: V3, to: V3, t: V3, end: bool| {
        let c = to - from;
        let angle = (t.x * c.y - t.y * c.x).atan2(t.dot(c));
        (0.5 * if end { -angle } else { angle }).tan()
    };
    [(a, bulge(a, m, ta, false)), (m, bulge(m, b, tb, true))]
}

/// Distance of a point from the arc between two corners.
fn off_arc(p: V3, (a, bulge): Corner, b: V3) -> f64 {
    let c = b - a;
    if bulge.abs() < 1e-9 {
        return crate::bspline::dist_point_segment(p, a, b);
    }
    // the center lies to the left of the chord for counter-clockwise arcs
    let center = (a + b) * 0.5 + v2(-c.y, c.x) * (0.25 * (1.0 / bulge - bulge));
    (p.dist(center) - a.dist(center)).abs()
}

fn arcs(curve: &BSpline, slope: &BSpline, from: f64, to: f64, depth: u32, out: &mut Vec<Corner>) {
    let [a, b] = [from, to].map(|t| curve.eval(t));
    let [first, second] = biarc(a, slope.eval(from).normalized(), b, slope.eval(to).normalized());
    let good = (1..8).all(|i| {
        let p = curve.eval(from + (to - from) * i as f64 / 8.0);
        off_arc(p, first, second.0).min(off_arc(p, second, b)) < DXF_TOLERANCE
    });
    if good || depth == 0 {
        out.extend([first, second]);
    } else {
        let middle = 0.5 * (from + to);
        arcs(curve, slope, from, middle, depth - 1, out);
        arcs(curve, slope, middle, to, depth - 1, out);
    }
}

/// Lines and arcs along a path, without its end.
pub(crate) fn corners(segs: &[Seg]) -> Vec<Corner> {
    let mut out = Vec::new();
    for s in segs {
        match s {
            Seg::Line { a, .. } => out.push((*a, 0.0)),
            Seg::Arc { c, r, from, to } => {
                let n = ((to - from).abs() / PI - 1e-9).ceil().max(1.0) as usize;
                let step = (to - from) / n as f64;
                let at = |i: usize| *c + v2((from + step * i as f64).cos(), (from + step * i as f64).sin()) * *r;
                out.extend((0..n).map(|i| (at(i), (0.25 * step).tan())));
            }
            Seg::Curve(b) => {
                let (from, to) = b.domain();
                let middle = 0.5 * (from + to);
                let slope = b.derivative();
                arcs(b, &slope, from, middle, 12, &mut out);
                arcs(b, &slope, middle, to, 12, &mut out);
            }
        }
    }
    out
}

struct Dxf(String);

impl Dxf {
    fn pair(&mut self, code: u32, value: impl std::fmt::Display) {
        let _ = write!(self.0, "{code}\r\n{value}\r\n");
    }
    fn number(&mut self, code: u32, v: f64) {
        self.pair(code, fixed(v, 6));
    }
    fn entity(&mut self, kind: &str, layer: &str) {
        self.pair(0, kind);
        self.pair(8, layer);
    }
    fn point(&mut self, code: u32, p: V3) {
        self.number(code, p.x);
        self.number(code + 10, p.y);
    }
    fn line(&mut self, layer: &str, a: V3, b: V3) {
        self.entity("LINE", layer);
        self.point(10, a);
        self.point(11, b);
    }
    fn circle(&mut self, layer: &str, c: V3, r: f64) {
        self.entity("CIRCLE", layer);
        self.point(10, c);
        self.number(40, r);
    }
    fn polyline(&mut self, layer: &str, corners: &[Corner], closed: bool) {
        self.entity("POLYLINE", layer);
        self.pair(66, 1);
        self.point(10, V3::ZERO);
        self.pair(70, closed as u8);
        for (p, bulge) in corners {
            self.entity("VERTEX", layer);
            self.point(10, *p);
            if *bulge != 0.0 {
                self.pair(42, fixed(*bulge, 9));
            }
        }
        self.entity("SEQEND", layer);
    }
    fn path(&mut self, layer: &str, path: &Path) {
        self.polyline(layer, &corners(&path.0), true);
    }
}

/// Layers with their color numbers and line types.
const LAYERS: [(&str, u8, &str); 7] = [
    ("PROFILE_B", 6, "CONTINUOUS"),
    ("PITCH_CURVE_B", 1, "CENTER"),
    ("PROFILE", 7, "CONTINUOUS"), ("HOLES", 5, "CONTINUOUS"), ("PITCH_CURVE", 1, "CENTER"), ("BASE_CIRCLE", 3, "DASHED"), ("REFERENCE", 8, "CENTER"),
];

/// Outline of the cam as a DXF file (R12, in mm) made of lines and arcs with common tangents. Barrel cams: the groove at the outside of
/// the cylinder, unrolled.
pub fn dxf(plan: &Plan) -> String {
    let mut d = Dxf(String::new());
    for (code, value) in [(0, "SECTION"), (2, "HEADER"), (9, "$ACADVER"), (1, "AC1009"), (0, "ENDSEC"), (0, "SECTION"), (2, "TABLES")] {
        d.pair(code, value);
    }
    let types: [(&str, &str, &[f64]); 3] =
        [("CONTINUOUS", "Solid line", &[]), ("CENTER", "Center ____ _ ____", &[12.0, -2.0, 2.0, -2.0]), ("DASHED", "Dashed __ __ __", &[4.0, -2.0])];
    d.pair(0, "TABLE");
    d.pair(2, "LTYPE");
    d.pair(70, types.len());
    for (name, text, pattern) in types {
        d.pair(0, "LTYPE");
        d.pair(2, name);
        d.pair(70, 0);
        d.pair(3, text);
        d.pair(72, 65);
        d.pair(73, pattern.len());
        d.number(40, pattern.iter().map(|v| v.abs()).sum());
        pattern.iter().for_each(|v| d.number(49, *v));
    }
    d.pair(0, "ENDTAB");
    d.pair(0, "TABLE");
    d.pair(2, "LAYER");
    d.pair(70, LAYERS.len());
    for (name, color, kind) in LAYERS {
        d.pair(0, "LAYER");
        d.pair(2, name);
        d.pair(70, 0);
        d.pair(62, color);
        d.pair(6, kind);
    }
    for (code, value) in [(0, "ENDTAB"), (0, "ENDSEC"), (0, "SECTION"), (2, "ENTITIES")] {
        d.pair(code, value);
    }
    match &plan.form {
        Form::Disc { drive, groove, ridge, second, .. } => {
            let reach = plan.reach() + 5.0;
            let outlines = plan.outlines();
            // conjugate cams lie side by side
            let count = if second.is_some() { 1 } else { outlines.len().min(2) };
            for path in &outlines[..count] {
                d.path("PROFILE", path);
            }
            if groove.is_some_and(|g| g.step.is_some()) {
                outlines[2..].iter().for_each(|path| d.path("PROFILE_B", path));
            }
            if let Some(r) = ridge {
                d.path("PITCH_CURVE_B", &plan.outline(&r.drive, 0.0));
            }
            if groove.is_some() || ridge.is_some() {
                d.circle("PROFILE", V3::ZERO, plan.reach());
            }
            if drive.slide.is_some() {
                if plan.dims.roller > 0.0 {
                    let line: Vec<Corner> = plan.way(drive, 0.0).into_iter().map(|p| (p, 0.0)).collect();
                    d.polyline("PITCH_CURVE", &line, false);
                }
                plan.bolts.iter().flat_map(|b| b.centers().map(move |c| (b, c))).for_each(|(b, c)| d.circle("HOLES", c, b.hole));
                d.pair(0, "ENDSEC");
                d.pair(0, "EOF");
                return d.0;
            }
            if plan.dims.roller > 0.0 {
                d.path("PITCH_CURVE", &plan.outline(drive, 0.0));
            }
            d.circle("BASE_CIRCLE", V3::ZERO, plan.dims.base);
            if let Guide::Line { x, .. } = drive.guide
                && x != 0.0
            {
                d.line("REFERENCE", v2(x, 0.0), v2(x, reach + 5.0));
            }
            let mut middles = vec![V3::ZERO];
            if let Some(c) = second {
                let at = v2(2.0 * reach + 10.0, 0.0);
                middles.push(at);
                d.path("PROFILE_B", &outlines[1].clone().moved(at));
                d.path("PITCH_CURVE_B", &plan.outline(&c.drive, 0.0).moved(at));
            }
            for at in middles {
                d.line("REFERENCE", at - V3::X * reach, at + V3::X * reach);
                // longer on the side of the follower at the cam angle 0
                d.line("REFERENCE", at - V3::Y * reach, at + V3::Y * (reach + 5.0));
                if let Some(b) = &plan.bore {
                    match b.shape {
                        BoreShapeOf::Round => d.circle("HOLES", at, b.r),
                        _ => d.path("HOLES", &b.path().moved(at)),
                    }
                }
                for (b, c) in plan.bolts.iter().flat_map(|b| b.centers().map(move |c| (b, c))) {
                    d.circle("HOLES", at + c, b.hole);
                }
            }
        }
        Form::Barrel(t) => {
            unrolled(&mut d, t);
        }
    }
    d.pair(0, "ENDSEC");
    d.pair(0, "EOF");
    d.0
}

/// The side of a cam with a groove or ridge around it, seen from outside, with the angle around the cam to the right.
fn unrolled(d: &mut Dxf, t: &Track) {
    let (round, tall) = (TAU * t.reference(), t.tall());
    // a cone becomes a part of a ring around its tip
    let cone = if let Body::Cone { angle } = t.body { Some((t.reference() / angle.sin(), angle.sin())) } else { None };
    // of a point of the chart, whose X follows the cam angle
    let sheet = |q: V3| {
        let x = if t.turn > 0.0 { round - q.x } else { q.x };
        match cone {
            Some((far, sin)) => V3::Y * -far + V3::X.rot_z(0.5 * PI - (x - 0.5 * round) / t.reference() * sin) * (far - q.y),
            None => v2(x, q.y),
        }
    };
    let mut frame = Vec::new();
    for (y, back) in [(0.0, false), (tall, true)] {
        let count = if cone.is_some() { 180 } else { 1 };
        frame.extend((0..=count).map(|i| if back { count - i } else { i }).map(|i| (sheet(v2(round * i as f64 / count as f64, y)), 0.0)));
    }
    if t.index.is_some() {
        // the ridge winds around the cam: what reaches over one edge goes on at the other
        let (rib, whole) = (t.rib.expect("a ridge between two rollers"), v2(round, 0.0));
        type Line<'a> = &'a dyn Fn([f64; 4], f64) -> V3;
        let sides: [(&str, Line); 3] = [
            ("PROFILE", &|jet, a| t.chart(t.side_at(jet, a, t.outer, 0, rib.half), a)),
            ("PROFILE", &|jet, a| t.chart(t.side_at(jet, a, t.outer, 1, t.half), a)),
            ("PITCH_CURVE", &|jet, a| t.center(jet[0], a, 0.0)),
        ];
        for (layer, at) in sides {
            let mut line: Vec<(V3, f64)> = Vec::new();
            for turn in t.turns() {
                let start = TAU * turn as f64;
                for (_, a) in t.course.samples(0.5f64.to_radians()) {
                    let q = at(t.jet(a + start), a + start) - whole * turn as f64;
                    if (0.0..=tall).contains(&q.y) {
                        line.push((sheet(q), 0.0));
                    } else if line.len() > 1 {
                        d.polyline(layer, &std::mem::take(&mut line), false);
                    } else {
                        line.clear();
                    }
                }
                if line.len() > 1 {
                    d.polyline(layer, &line, false);
                }
                line.clear();
            }
        }
        return d.polyline("PROFILE", &frame, true);
    }
    // a side of the groove or ridge at a level, or the way of a roller that is `below` the first one
    enum Of {
        Side(f64, usize, f64),
        Middle(f64),
    }
    let relief = t.step.map_or(0.0, |s| s.relief);
    let mut lines = vec![("PITCH_CURVE", Of::Middle(0.0))];
    match t.rib {
        Some(r) => lines.extend([("PROFILE", Of::Side(t.outer, 0, r.half)), ("PROFILE", Of::Side(t.outer, 1, t.half)), ("PITCH_CURVE_B", Of::Middle(r.spacing))]),
        None if t.foot.is_some() => lines.push(("PROFILE", Of::Side(t.outer, 0, t.half))),
        None => lines.extend([("PROFILE", Of::Side(t.outer, 0, t.half)), ("PROFILE", Of::Side(t.outer, 1, t.half + relief))]),
    }
    // the lower part of the groove, at its upper edge
    lines.extend(t.step.iter().flat_map(|s| [("PROFILE_B", Of::Side(t.ledge(), 0, s.half + relief)), ("PROFILE_B", Of::Side(t.ledge(), 1, s.half))]));
    for (layer, of) in lines {
        let segs = t.course.pieces.iter().map(|p| {
            let at = |u: f64| {
                let a = p.at(u);
                sheet(match of {
                    Of::Side(level, side, w) => t.unrolled(p, a, level, side, w),
                    Of::Middle(below) => t.center(p.jet(a)[0], a, below),
                })
            };
            if p.dwell && cone.is_none() { Seg::Line { a: at(0.0), b: at(1.0) } } else { Seg::Curve(BSpline::fit_smooth(at, FIT)) }
        });
        let segs: Vec<Seg> = segs.collect();
        let mut line = corners(&segs);
        line.push((segs[segs.len() - 1].end(), 0.0));
        d.polyline(layer, &line, false);
    }
    d.polyline("PROFILE", &frame, true);
}

/// Table of the motion and the outline, one line for every `step` degrees of the cam.
pub fn csv(plan: &Plan, step: f64) -> String {
    let arm = plan.spec.oscillating();
    let (unit, k) = if arm { ("deg", 180.0 / PI) } else { ("mm", 1.0) };
    let omega = plan.spec.motion.rpm * TAU / 60.0;
    let barrel = matches!(plan.form, Form::Barrel(_));
    let ridge = plan.spec.ridged() || plan.spec.cam == CamKind::Index;
    let [middle, touch] = if plan.spec.cam == CamKind::End {
        ["roller_center", "end_edge"]
    } else if barrel && ridge {
        ["roller_center", "ridge_upper_edge"]
    } else if barrel {
        ["groove_center", "groove_lower_edge"]
    } else {
        [if plan.spec.follower.tip == Tip::Roller { "pitch_curve" } else { "contact" }, "profile"]
    };
    let second = plan.samples[0].second.is_some();
    // spreadsheets recognize the encoding by the mark at the beginning
    let mut out = String::from("\u{feff}");
    let _ = write!(
        out,
        "cam_angle_deg,position_{unit},velocity_{unit}/s,acceleration_{unit}/s2,jerk_{unit}/s3,pressure_angle_deg,curvature_radius_mm,\
         {middle}_x_mm,{middle}_y_mm,{touch}_x_mm,{touch}_y_mm{},contact_force_N,contact_stress_MPa,{}\r\n",
        if barrel && ridge && second {
            ",pressure_angle_b_deg,curvature_radius_b_mm,roller_center_b_x_mm,roller_center_b_y_mm,ridge_lower_edge_x_mm,ridge_lower_edge_y_mm"
        } else if barrel && second {
            ",pressure_angle_b_deg,curvature_radius_b_mm,groove_center_b_x_mm,groove_center_b_y_mm,groove_upper_edge_b_x_mm,groove_upper_edge_b_y_mm"
        } else if second {
            ",pressure_angle_b_deg,curvature_radius_b_mm,pitch_curve_b_x_mm,pitch_curve_b_y_mm,profile_b_x_mm,profile_b_y_mm"
        } else {
            ""
        },
        if plan.dims.travel > 0.0 { "push_force_N" } else { "torque_Nm" }
    );
    let n = (360.0 / step).round() as usize;
    for i in 0..=n {
        let s = plan.sample_at(TAU * i as f64 / n as f64);
        let [p, v, a, j] = s.jet;
        let values = [p * k, v * k * omega, a * k * omega.powi(2), j * k * omega.powi(3), s.pressure_angle.to_degrees()];
        let _ = write!(out, "{}", plain(360.0 * i as f64 / n as f64, 6));
        for v in values {
            let _ = write!(out, ",{}", fixed(v, 6));
        }
        // a straight edge has no radius
        let _ = write!(out, ",{}", if s.radius.abs() < 1e7 { fixed(s.radius, 4) } else { String::new() });
        for v in [s.middle.x, s.middle.y, s.touch.x, s.touch.y] {
            let _ = write!(out, ",{}", fixed(v, 6));
        }
        if let Some((pressure, radius, middle, touch)) = s.second {
            let radius = if radius.abs() < 1e7 { fixed(radius, 4) } else { String::new() };
            let _ = write!(out, ",{},{radius}", fixed(pressure.to_degrees(), 6));
            for v in [middle.x, middle.y, touch.x, touch.y] {
                let _ = write!(out, ",{}", fixed(v, 6));
            }
        }
        let f = plan.force_at(s.angle);
        let _ = write!(out, ",{},{},{}", fixed(f.normal, 4), f.stress.map_or(String::new(), |v| fixed(v, 3)), fixed(f.torque, 6));
        out.push_str("\r\n");
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::{BoreShape, Example};

    /// Points and bulges of all polylines in a layer, and whether they are closed.
    fn polylines(text: &str, layer: &str) -> Vec<(Vec<Corner>, bool)> {
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(lines.len() % 2, 0);
        let mut out: Vec<(Vec<Corner>, bool)> = Vec::new();
        let (mut kind, mut here) = ("", false);
        for pair in lines.chunks(2) {
            let number = || pair[1].parse::<f64>().unwrap();
            match pair[0] {
                "0" => kind = pair[1],
                "8" => {
                    here = pair[1] == layer;
                    match kind {
                        "POLYLINE" if here => out.push((Vec::new(), false)),
                        "VERTEX" if here => out.last_mut().unwrap().0.push((V3::ZERO, 0.0)),
                        _ => {}
                    }
                }
                "70" if here && kind == "POLYLINE" => out.last_mut().unwrap().1 = pair[1] == "1",
                "10" if here && kind == "VERTEX" => out.last_mut().unwrap().0.last_mut().unwrap().0.x = number(),
                "20" if here && kind == "VERTEX" => out.last_mut().unwrap().0.last_mut().unwrap().0.y = number(),
                "42" if here && kind == "VERTEX" => out.last_mut().unwrap().0.last_mut().unwrap().1 = number(),
                _ => {}
            }
        }
        out
    }

    #[test]
    fn outlines_follow_the_cam() {
        for e in [Example::PlateRoller, Example::PlateFlat, Example::PlateArm, Example::Groove] {
            let mut spec = e.spec();
            spec.bore.shape = BoreShape::Keyway;
            let plan = Plan::new(&spec).unwrap();
            let text = dxf(&plan);
            let lines = polylines(&text, "PROFILE");
            assert_eq!(lines.len(), plan.outlines().len());
            assert_eq!(polylines(&text, "HOLES").len(), 1);
            let (outline, closed) = &lines[0];
            assert!(*closed && outline.len() < 400, "{} corners", outline.len());
            for s in &plan.samples {
                let next = |i: usize| outline[(i + 1) % outline.len()].0;
                // only arcs whose ends are near the point
                let near = |i: &usize| s.touch.dist(outline[*i].0) < outline[*i].0.dist(next(*i)) + 0.01;
                let off = (0..outline.len()).filter(near).map(|i| off_arc(s.touch, outline[i], next(i))).fold(f64::MAX, f64::min);
                assert!(off < 6e-4, "{e:?} {off}");
            }
        }
    }

    #[test]
    fn unrolled_grooves() {
        let plan = Plan::new(&Example::Barrel.spec()).unwrap();
        let Form::Barrel(t) = &plan.form else { panic!() };
        let lines = polylines(&dxf(&plan), "PROFILE");
        assert_eq!(lines.iter().map(|l| l.1).collect::<Vec<_>>(), [false, false, true]);
        for (line, _) in &lines[..2] {
            let (first, last) = (line[0].0, line[line.len() - 1].0);
            assert!((first.y - last.y).abs() < 1e-5 && ((first.x - last.x).abs() - TAU * t.outer).abs() < 1e-5);
        }
        // the groove is as wide as in the parameters where the roller stands still
        assert!((lines[1].0[0].0.y - lines[0].0[0].0.y - 2.0 * t.half).abs() < 1e-5);
    }

    #[test]
    fn tables_have_a_line_per_step() {
        for e in Example::ALL {
            let text = csv(&Plan::new(&e.spec()).unwrap(), 1.0);
            let lines: Vec<&str> = text.trim_start_matches('\u{feff}').lines().collect();
            assert_eq!(lines.len(), 362);
            let columns = if e.spec().cam == CamKind::Conjugate || e.spec().body.conjugate { 20 } else { 14 };
            assert!(lines.iter().all(|l| l.split(',').count() == columns));
        }
    }
}
