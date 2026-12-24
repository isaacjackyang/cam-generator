//! Dimensioned drawings: the front of the cam with its follower (barrel cams: the unrolled groove) and a section along the axis.

use super::charts::SERIES;
use super::editor::Hl;
use super::{ACCENT, WARN};
use crate::geom::{plain, v2, Placement, V3};
use crate::kinematics::{Drive, Guide};
use crate::mesh::fill;
use crate::params::CamSpec;
use crate::plan::{Form, HoleCircle, Plan};
use crate::solids::Path;
use eframe::egui::{epaint::Mesh, pos2, vec2, Align2, Color32, FontId, Painter, Pos2, Rect, Sense, Shape, Stroke, Ui, Vec2};
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

const LINE: Color32 = Color32::from_rgb(52, 58, 66);
const THIN: Color32 = Color32::from_rgb(120, 126, 134);
const CAM_A: Color32 = Color32::from_rgb(208, 224, 243);
const CAM_B: Color32 = Color32::from_rgb(250, 226, 208);
const GROOVE: Color32 = Color32::from_rgb(160, 188, 222);
const DEEP: Color32 = Color32::from_rgb(118, 152, 196);
const ORANGE: Color32 = Color32::from_rgb(250, 205, 155);
const PAPER: Color32 = Color32::WHITE;

/// A closed line with the triangles that fill it.
struct Area {
    points: Vec<V3>,
    triangles: Vec<[u32; 3]>,
}

impl Area {
    fn new(path: &Path, tol: f64) -> Area {
        let points = path.polyline(tol);
        let triangles = fill(&points.iter().map(|p| (p.x, p.y)).collect::<Vec<_>>());
        Area { points, triangles }
    }

    fn paint(&self, p: &Painter, at: &impl Fn(V3) -> Pos2, color: Color32, line: Stroke) {
        let points: Vec<Pos2> = self.points.iter().map(|q| at(*q)).collect();
        let mut mesh = Mesh::default();
        points.iter().for_each(|q| mesh.colored_vertex(*q, color));
        self.triangles.iter().for_each(|t| mesh.add_triangle(t[0], t[1], t[2]));
        p.add(mesh);
        p.add(Shape::closed_line(points, line));
    }
}

/// Small picture of a kind of cam for the buttons.
pub(super) struct Art {
    areas: Vec<Area>,
    /// Middles and radius of the rollers.
    rollers: Vec<V3>,
    roller: f64,
    bore: f64,
    /// Radius of the disc around the groove.
    disc: f64,
    /// Middle of the groove around a cylinder with the radius and length.
    track: Option<(Vec<V3>, f64, f64, f64)>,
}

impl Art {
    pub fn new(spec: &CamSpec) -> Art {
        let plan = Plan::new(spec).expect("the example is valid");
        let d = &plan.dims;
        let mut art = Art { areas: Vec::new(), rollers: Vec::new(), roller: d.roller, bore: plan.bore.map_or(0.0, |b| b.r), disc: 0.0, track: None };
        art.areas = plan.outlines().iter().map(|o| Area::new(o, 0.1)).collect();
        match &plan.form {
            Form::Disc { drive, groove, second, .. } => {
                let start = plan.course.jet(0.0);
                art.rollers.push(drive.state(start).p);
                art.rollers.extend(second.map(|c| c.drive.state(start).p));
                art.disc = groove.map_or(0.0, |g| g.outer);
            }
            Form::Barrel(t) => {
                let line = (0..=48).map(|i| {
                    let a = PI * i as f64 / 48.0;
                    v2(t.z0 + plan.course.jet(a)[0], -t.outer * a.cos())
                });
                art.track = Some((line.collect(), t.outer, t.length, t.half));
            }
        }
        art
    }

    pub fn paint(&self, p: &Painter, rect: Rect) {
        let line = Stroke::new(1.1_f32, LINE);
        if let Some((track, r, length, half)) = &self.track {
            let s = (rect.width() / *length as f32).min(rect.height() / (2.0 * r) as f32) * 0.9;
            let at = |q: V3| rect.center() + vec2((q.x - 0.5 * length) as f32, -q.y as f32) * s;
            p.rect(Rect::from_two_pos(at(v2(0.0, -r)), at(v2(*length, *r))), 2.0, CAM_A, line, eframe::egui::StrokeKind::Middle);
            p.add(Shape::line(track.iter().map(|q| at(*q)).collect(), Stroke::new(2.0 * *half as f32 * s, GROOVE)));
            for side in [-half, *half] {
                p.add(Shape::line(track.iter().map(|q| at(*q + V3::X * side)).collect(), line));
            }
            return;
        }
        let r = self.areas.iter().flat_map(|a| &a.points);
        let (mut lo, mut hi) = r.fold((v2(f64::MAX, f64::MAX), v2(f64::MIN, f64::MIN)), |(lo, hi), q| (v2(lo.x.min(q.x), lo.y.min(q.y)), v2(hi.x.max(q.x), hi.y.max(q.y))));
        for m in &self.rollers {
            (lo, hi) = (v2(lo.x.min(m.x - self.roller), lo.y.min(m.y - self.roller)), v2(hi.x.max(m.x + self.roller), hi.y.max(m.y + self.roller)));
        }
        if self.disc > 0.0 {
            (lo, hi) = (v2(-self.disc, -self.disc), v2(self.disc, self.disc));
        }
        let s = (rect.width() / (hi.x - lo.x) as f32).min(rect.height() / (hi.y - lo.y) as f32);
        let mid = (lo + hi) * 0.5;
        let at = |q: V3| rect.center() + vec2((q.x - mid.x) as f32, (mid.y - q.y) as f32) * s;
        let circle = |c: V3, r: f64, color| p.circle(at(c), r as f32 * s, color, line);
        if self.disc > 0.0 {
            circle(V3::ZERO, self.disc, CAM_A);
            self.areas[1].paint(p, &at, GROOVE, line);
            self.areas[0].paint(p, &at, CAM_A, line);
        } else {
            for (area, color) in self.areas.iter().zip([CAM_A, CAM_B]).rev() {
                area.paint(p, &at, color, line);
            }
        }
        circle(V3::ZERO, self.bore, PAPER);
        for m in &self.rollers {
            circle(*m, self.roller, Color32::from_rgb(244, 178, 110));
        }
    }
}

/// Draws dimensions, those of the input under the pointer in color.
struct Pen<'a> {
    p: &'a Painter,
    hl: Hl,
}

impl Pen<'_> {
    fn style(&self, sym: &str) -> (Stroke, Color32, FontId) {
        if self.hl == Some(sym) {
            (Stroke::new(1.8_f32, ACCENT), ACCENT, FontId::proportional(13.5))
        } else {
            (Stroke::new(0.9_f32, THIN), LINE, FontId::proportional(11.5))
        }
    }

    fn text(&self, at: Pos2, align: Align2, sym: &str, text: String) {
        if text.is_empty() {
            return;
        }
        let (_, color, font) = self.style(sym);
        let galley = self.p.layout_no_wrap(text, font, color);
        let mut r = align.anchor_size(at, galley.size());
        // inside the drawing
        let clip = self.p.clip_rect().shrink(1.0);
        r = r.translate(vec2((clip.left() - r.left()).max(0.0) - (r.right() - clip.right()).max(0.0), (clip.top() - r.top()).max(0.0) - (r.bottom() - clip.bottom()).max(0.0)));
        self.p.rect_filled(r.expand2(vec2(2.0, 0.0)), 2.0, PAPER.gamma_multiply(0.85));
        self.p.galley(r.min, galley, color);
    }

    /// Line between two points with arrows at both ends and a text in the middle, moved by `by`.
    fn dim(&self, sym: &str, a: Pos2, b: Pos2, text: String, by: Vec2) {
        let (line, ..) = self.style(sym);
        self.p.line_segment([a, b], line);
        let d = (b - a).normalized();
        if (b - a).length() > 12.0 {
            for (tip, d) in [(a, d), (b, -d)] {
                let side = vec2(-d.y, d.x) * 2.2;
                self.p.add(Shape::convex_polygon(vec![tip, tip + d * 7.0 + side, tip + d * 7.0 - side], line.color, Stroke::NONE));
            }
        }
        self.text(a + (b - a) * 0.5 + by, Align2::CENTER_CENTER, sym, text);
    }

    /// Text outside of the drawing with a line to the point it belongs to.
    fn leader(&self, sym: &str, to: Pos2, from: Pos2, text: String) {
        let (line, ..) = self.style(sym);
        self.p.line_segment([to, from], line);
        self.p.circle_filled(to, 2.0, line.color);
        let align = if from.x < to.x { Align2::RIGHT_CENTER } else { Align2::LEFT_CENTER };
        self.text(from, align, sym, text);
    }
}

fn around(c: Pos2, r: f32) -> Vec<Pos2> {
    (0..=48).map(|i| c + Vec2::angled(i as f32 / 48.0 * std::f32::consts::TAU) * r).collect()
}

fn n(v: f64) -> String {
    plain(v, 2)
}

pub(super) struct Sheet {
    pub plan: Arc<Plan>,
    /// Edges of the cam in its own frame.
    areas: Vec<Area>,
    /// Ways of the middles of the rollers.
    ways: Vec<Vec<V3>>,
}

impl Sheet {
    pub fn new(plan: Arc<Plan>) -> Sheet {
        let tol = 0.001 * plan.dims.largest.max(plan.dims.length).max(1.0);
        let areas = plan.outlines().iter().map(|o| Area::new(o, tol)).collect();
        let ways = match &plan.form {
            Form::Disc { drive, .. } if plan.dims.roller > 0.0 => {
                [Some(*drive), plan.other_roller().map(|c| c.0)].into_iter().flatten().map(|d| plan.outline(&d, 0.0).polyline(tol)).collect()
            }
            _ => Vec::new(),
        };
        Sheet { plan, areas, ways }
    }

    /// `angle`: by which the cam has turned [rad].
    pub fn paint(&self, ui: &mut Ui, size: Vec2, angle: f64, hl: Hl) {
        let (rect, _) = ui.allocate_exact_size(size, Sense::hover());
        let p = ui.painter_at(rect);
        p.rect_filled(rect, 4.0, PAPER);
        let side = (0.36 * rect.height()).clamp(84.0, 150.0);
        let (top, bottom) = rect.split_top_bottom_at_y(rect.bottom() - side);
        match &self.plan.form {
            Form::Disc { drive, .. } => self.front(&ui.painter_at(top), top.shrink(8.0), drive, angle, hl),
            Form::Barrel(_) => self.unrolled(&ui.painter_at(top), top.shrink(8.0), angle, hl),
        }
        p.hline(rect.shrink(8.0).x_range(), bottom.top(), Stroke::new(1.0_f32, Color32::from_gray(225)));
        self.section(&ui.painter_at(bottom), bottom.shrink2(vec2(8.0, 6.0)), hl);
    }

    fn front(&self, p: &Painter, rect: Rect, drive: &Drive, angle: f64, hl: Hl) {
        let plan = &*self.plan;
        // the way of a second roller beside the first one, and their distance
        let second = plan.other_roller();
        let ridged = plan.spec.ridged();
        let (d, lift) = (&plan.dims, plan.course.range[1]);
        let reach = plan.reach();
        let step = plan.step();
        let state = |drive: &Drive, s: f64| drive.state([s, 0.0, 0.0, 0.0]).p;
        // everything that moves stays inside
        let (mut lo, mut hi) = (v2(-reach, -reach), v2(reach, reach));
        let mut show = |q: V3, r: f64| (lo, hi) = (v2(lo.x.min(q.x - r), lo.y.min(q.y - r)), v2(hi.x.max(q.x + r), hi.y.max(q.y + r)));
        for drive in [Some(drive), second.as_ref().map(|c| &c.0)].into_iter().flatten() {
            for s in [0.0, lift] {
                show(state(drive, s), d.roller.max(0.1 * reach));
            }
            if let Guide::Arm { pivot, .. } = drive.guide {
                show(pivot, 0.5 * d.roller);
            }
        }
        let room = vec2(44.0, 15.0);
        let s = ((rect.width() - 2.0 * room.x) / (hi.x - lo.x) as f32).min((rect.height() - 2.0 * room.y) / (hi.y - lo.y) as f32);
        let mid = (lo + hi) * 0.5;
        let at = |q: V3| rect.center() + vec2((q.x - mid.x) as f32, (mid.y - q.y) as f32) * s;
        let place = Placement::upright(0.0, 0.0, 0.0, plan.turn() * angle);
        let turned = place.mover();
        let cam = |q: V3| at(turned(q));
        let pen = Pen { p, hl };
        let outline = Stroke::new(1.5_f32, LINE);

        // the cam
        if let Form::Disc { groove: Some(g), .. } = &plan.form {
            p.circle(at(V3::ZERO), g.outer as f32 * s, CAM_A, outline);
            self.areas[1].paint(p, &cam, GROOVE, outline);
            if let [_, _, inner, outer] = &self.areas[..] {
                // the lower part of the groove
                let thin = Stroke::new(1.0_f32, LINE);
                outer.paint(p, &cam, DEEP, thin);
                inner.paint(p, &cam, GROOVE, thin);
            }
            self.areas[0].paint(p, &cam, CAM_A, outline);
        } else if ridged {
            p.circle(at(V3::ZERO), reach as f32 * s, GROOVE, outline);
            self.areas[0].paint(p, &cam, CAM_A, outline);
            self.areas[1].paint(p, &cam, GROOVE, outline);
        } else {
            for (area, color) in self.areas.iter().zip([CAM_A, CAM_B]).rev() {
                area.paint(p, &cam, color, outline);
            }
            if let Some(b) = self.areas.get(1) {
                // what the front cam hides
                let line: Vec<Pos2> = b.points.iter().chain(b.points.first()).map(|q| cam(*q)).collect();
                p.extend(Shape::dashed_line(&line, Stroke::new(1.0_f32, WARN), 4.0, 3.0));
            }
        }
        if let Some((r, _)) = plan.hubs[1] {
            p.circle_stroke(at(V3::ZERO), r as f32 * s, pen_line(&pen, "D2", 1.2));
        }
        for hole in plan.bolts.iter().flat_map(HoleCircle::paths) {
            p.add(Shape::convex_polygon(hole.polyline(0.02 * d.largest).into_iter().map(cam).collect(), PAPER, pen_line(&pen, "dh", 1.2)));
        }
        if let Some(b) = &plan.bore {
            let area = Area::new(&b.path(), 0.005 * b.r);
            area.paint(p, &cam, PAPER, pen_line(&pen, "B", 1.3));
        }
        // lines of the construction
        let circle = |r: f64| -> Vec<Pos2> { (0..=72).map(|i| at(V3::X.rot_z(TAU * i as f64 / 72.0) * r)).collect() };
        p.extend(Shape::dashed_line(&circle(d.base), pen_line(&pen, "Db", 1.0), 5.0, 4.0));
        if let Some(b) = &plan.bolts {
            p.extend(Shape::dashed_line(&circle(b.circle), pen_line(&pen, "Dh", 0.9), 5.0, 3.0));
        }
        for (way, color) in self.ways.iter().zip(SERIES) {
            let line: Vec<Pos2> = way.iter().chain(way.first()).map(|q| cam(*q)).collect();
            p.extend(Shape::dashed_line(&line, Stroke::new(1.0_f32, color), 7.0, 3.0));
        }
        let cross = 0.12 * reach;
        for d in [V3::X, V3::Y] {
            p.line_segment([at(d * -cross), at(d * cross)], Stroke::new(0.8_f32, THIN));
        }

        // the follower
        let position = plan.course.jet(angle)[0];
        let steel = Color32::from_rgb(205, 209, 214);
        match drive.guide {
            Guide::Face { y0 } => {
                let (y, r) = (y0 + position, d.face);
                p.rect(Rect::from_two_pos(at(v2(-r, y)), at(v2(r, y)) - vec2(0.0, 7.0)), 1.0, steel, outline, eframe::egui::StrokeKind::Middle);
                p.line_segment([at(v2(0.0, y)) - vec2(0.0, 7.0), pos2(at(V3::ZERO).x, rect.top())], Stroke::new(4.0_f32, THIN));
            }
            Guide::Arm { pivot, .. } => {
                for drive in [Some(drive), second.as_ref().map(|c| &c.0)].into_iter().flatten() {
                    let ends = [at(pivot), at(state(drive, position))];
                    p.line_segment(ends, Stroke::new(5.0_f32, THIN));
                    p.line_segment(ends, Stroke::new(3.0_f32, steel));
                }
                p.circle(at(pivot), (0.35 * d.roller) as f32 * s + 2.0, PAPER, outline);
            }
            Guide::Line { x, .. } if second.is_none() => {
                let q = state(drive, position);
                p.line_segment([at(q), pos2(at(v2(x, 0.0)).x, rect.top())], Stroke::new(4.0_f32, THIN));
            }
            Guide::Line { .. } => {
                let (other, _) = second.expect("two rollers");
                let [a, b] = [drive, &other].map(|d| at(state(d, position)));
                p.line_segment([a, b], Stroke::new(1.0_f32, THIN));
                if ridged {
                    p.line_segment([b, pos2(a.x, rect.top())], Stroke::new(4.0_f32, THIN));
                }
            }
        }
        if d.roller > 0.0 {
            for (i, drive) in [Some(drive), second.as_ref().map(|c| &c.0)].into_iter().flatten().enumerate() {
                let c = at(state(drive, position));
                p.circle(c, d.roller as f32 * s, ORANGE, pen_line(&pen, "dr", 1.5));
                if let Some(b) = step {
                    p.extend(Shape::dashed_line(&around(c, b.roller as f32 * s), pen_line(&pen, "ds", 1.2), 4.0, 3.0));
                    pen.leader("ds", c + vec2(0.7, 0.7) * b.roller as f32 * s, c + vec2(0.7, 0.7) * d.roller as f32 * s + vec2(12.0, 5.0), format!("ds Ø{}", n(2.0 * b.roller)));
                }
                if second.is_some() {
                    p.text(c, Align2::CENTER_CENTER, ["A", "B"][i], FontId::proportional(12.0), LINE);
                }
            }
        }

        // dimensions
        let out = |deg: f64, r: f64| {
            let u = V3::X.rot_z(deg.to_radians());
            let from = at(u * (reach * 1.02)) + vec2(u.x as f32, -u.y as f32) * 8.0;
            (at(u * r), from)
        };
        // where no arm and no other dimension is
        let [base_at, bore_at] = match (second, drive.guide) {
            (None, _) => [-38.0, -142.0],
            _ if ridged => [-38.0, -142.0],
            (_, Guide::Arm { pivot, .. }) if pivot.x < 0.0 => [-12.0, -50.0],
            (_, Guide::Arm { .. }) => [192.0, 230.0],
            _ => [172.0, -142.0],
        };
        let (to, from) = out(base_at, d.base);
        pen.leader("Db", to, from, format!("Db Ø{}", n(2.0 * d.base)));
        if let Some(b) = &plan.bore {
            let (to, from) = out(bore_at, b.r);
            pen.leader("B", to, from, format!("B {}{}", if plan.spec.bore.shape == crate::params::BoreShape::Round { "Ø" } else { "" }, n(plan.spec.bore.size)));
        }
        if let Some(b) = &plan.bolts {
            let (to, from) = out(-165.0, b.circle);
            pen.leader("Dh", to, from, format!("Dh Ø{}", n(2.0 * b.circle)));
        }
        if matches!(&plan.form, Form::Disc { groove: Some(_), .. } | Form::Disc { ridge: Some(_), .. }) {
            let (to, from) = out(-15.0, reach);
            pen.leader("D", to, from, format!("D Ø{}", n(2.0 * reach)));
        }
        let unit = plan.spec.unit();
        let k = super::charts::per_unit(plan);
        if d.roller > 0.0 {
            let c = at(state(drive, position));
            let r = d.roller as f32 * s;
            pen.leader("dr", c + vec2(0.7, -0.7) * r, c + vec2(0.7, -0.7) * r + vec2(12.0, -5.0), format!("dr Ø{}", n(2.0 * d.roller)));
        }
        match drive.guide {
            Guide::Arm { pivot, .. } => {
                let q = state(drive, position);
                pen.dim("L", at(pivot), at(q), format!("L {}", n(plan.spec.follower.arm_length)), vec2(0.0, -9.0));
                pen.dim("A", at(V3::ZERO), at(pivot), format!("A {}", n(d.pivot)), vec2(0.0, 9.0));
                if let Some(c) = second {
                    pen.text(at(pivot) + vec2(0.0, 18.0), Align2::CENTER_CENTER, "C", format!("C {}°", n(c.1.to_degrees())));
                }
                pen.text(pos2(rect.right(), rect.top()), Align2::RIGHT_TOP, "S", format!("行程 S {}{unit}", n(lift * k)));
            }
            _ => {
                let (a, b) = (state(drive, 0.0), state(drive, lift));
                let left = at(a).x - (d.roller.max(d.face).max(0.05 * reach) as f32 * s) - 10.0;
                pen.dim("S", pos2(left, at(a).y), pos2(left, at(b).y), format!("S {}", n(lift * k)), vec2(-20.0, 0.0));
                if a.x != 0.0 {
                    let y = at(v2(0.0, -reach)).y + 6.0;
                    p.line_segment([at(v2(a.x, 0.0)), pos2(at(a).x, y)], Stroke::new(0.7_f32, THIN));
                    pen.dim("e", pos2(at(V3::ZERO).x, y), pos2(at(a).x, y), format!("e {}", n(plan.spec.follower.offset)), vec2(0.0, 8.0));
                }
                if let Some(c) = second {
                    let right = at(v2(reach, 0.0)).x + 10.0;
                    pen.dim("C", pos2(right, at(state(drive, position)).y), pos2(right, at(state(&c.0, position)).y), format!("C {}", n(c.1)), vec2(4.0, 0.0));
                }
            }
        }
        // the direction in which it turns, in the corner
        let c = rect.left_top() + vec2(13.0, 13.0);
        let on = |i: i32| c + Vec2::angled(-plan.turn() as f32 * (0.2 + 0.3 * i as f32)) * 9.0;
        let line = pen_line(&pen, "ω", 1.6);
        p.add(Shape::line((0..=15).map(on).collect(), line));
        let (tip, d) = (on(16), (on(16) - on(15)).normalized());
        let side = vec2(-d.y, d.x) * 3.5;
        p.add(Shape::convex_polygon(vec![tip + d * 3.0, tip - d * 4.0 + side, tip - d * 4.0 - side], line.color, Stroke::NONE));
        pen.text(c + vec2(16.0, 0.0), Align2::LEFT_CENTER, "ω", if plan.turn() > 0.0 { "逆時針" } else { "順時針" }.into());
    }

    /// The groove of a barrel cam: the angle to the right, the axis upwards.
    fn unrolled(&self, p: &Painter, rect: Rect, angle: f64, hl: Hl) {
        let plan = &*self.plan;
        let Form::Barrel(t) = &plan.form else { return };
        let pen = Pen { p, hl };
        let area = Rect::from_min_max(rect.min + vec2(50.0, 14.0), rect.max - vec2(12.0, 24.0));
        let round = TAU * t.outer;
        // the same scale in both directions, if it is not too flat then
        let sx = area.width() / round as f32;
        let sy = (area.height() / t.length as f32).min(2.5 * sx);
        let base = area.center().y + 0.5 * t.length as f32 * sy;
        let at = |q: V3| pos2(area.left() + q.x as f32 * sx, base - q.y as f32 * sy);
        let sheet = Rect::from_two_pos(at(V3::ZERO), at(v2(round, t.length)));
        p.rect_filled(sheet, 0.0, if t.rib.is_some() { GROOVE } else { CAM_A });
        // the sides of the groove: how far they are from its middle
        let inner = p.with_clip_rect(sheet.expand(0.5).intersect(p.clip_rect()));
        let relief = t.step.map_or(0.0, |s| s.relief);
        let mut parts = vec![match t.rib {
            // the ridge, between the way of the second roller and that of the first one
            Some(r) => (r.half, -t.half, CAM_A, 1.5),
            None => (-t.half, t.half + relief, GROOVE, 1.5_f32),
        }];
        let below = V3::Y * t.rib.map_or(0.0, |r| r.spacing);
        parts.extend(t.step.map(|s| (-s.half - relief, s.half, DEEP, 1.0)));
        for (low, high, color, width) in parts {
            let side = |by: f64, down: V3| -> Vec<Pos2> {
                let along = |s: &crate::plan::Sample| v2(t.outer, s.jet[1]).normalized();
                plan.samples.iter().map(|s| (s, along(s))).map(|(s, d)| at(s.middle - down + v2(-d.y, d.x) * by)).collect()
            };
            let (low, high) = (side(low, below), side(high, V3::ZERO));
            let mut mesh = Mesh::default();
            for (i, (a, b)) in low.iter().zip(&high).enumerate() {
                mesh.colored_vertex(*a, color);
                mesh.colored_vertex(*b, color);
                if i > 0 {
                    let k = 2 * i as u32;
                    mesh.add_triangle(k - 2, k - 1, k);
                    mesh.add_triangle(k - 1, k, k + 1);
                }
            }
            inner.add(mesh);
            inner.add(Shape::line(low, Stroke::new(width, LINE)));
            inner.add(Shape::line(high, Stroke::new(width, LINE)));
        }
        let middle: Vec<Pos2> = plan.samples.iter().map(|s| at(s.middle)).collect();
        inner.extend(Shape::dashed_line(&middle, Stroke::new(1.0_f32, SERIES[0]), 7.0, 3.0));
        if t.rib.is_some() {
            let middle: Vec<Pos2> = plan.samples.iter().map(|s| at(s.middle - below)).collect();
            inner.extend(Shape::dashed_line(&middle, Stroke::new(1.0_f32, SERIES[1]), 7.0, 3.0));
        }
        p.rect_stroke(sheet, 0.0, Stroke::new(1.5_f32, LINE), eframe::egui::StrokeKind::Middle);
        for deg in (0..=360).step_by(90) {
            let x = at(v2(round * deg as f64 / 360.0, 0.0));
            p.line_segment([x, x + vec2(0.0, 4.0)], Stroke::new(1.0_f32, THIN));
            p.text(x + vec2(0.0, 5.0), Align2::CENTER_TOP, format!("{deg}°"), FontId::proportional(11.0), THIN);
        }
        let s = plan.sample_at(angle);
        let c = at(s.middle);
        // in a drawing with two scales the roller is no circle
        let ring = |r: f64| (0..=40).map(|i| V3::X.rot_z(TAU * i as f64 / 40.0) * r).map(|q| at(s.middle + q)).collect::<Vec<_>>();
        p.add(Shape::convex_polygon(ring(plan.dims.roller), ORANGE, pen_line(&pen, "dr", 1.5)));
        if let Some(r) = t.rib {
            let other = at(s.middle - below);
            let ring = ring(plan.dims.roller).into_iter().map(|q| q + (other - c)).collect();
            p.add(Shape::convex_polygon(ring, ORANGE, pen_line(&pen, "dr", 1.5)));
            for (at, name) in [(c, "A"), (other, "B")] {
                p.text(at, Align2::CENTER_CENTER, name, FontId::proportional(12.0), LINE);
            }
            let x = c.x + if c.x > area.center().x { -1.0 } else { 1.0 } * (plan.dims.roller as f32 * sx + 8.0);
            pen.dim("C", pos2(x, c.y), pos2(x, other.y), format!("C {}", n(r.spacing)), vec2(if c.x > area.center().x { -20.0 } else { 20.0 }, 0.0));
        }
        if let Some(b) = t.step {
            p.extend(Shape::dashed_line(&ring(b.roller), pen_line(&pen, "ds", 1.2), 4.0, 3.0));
        }
        pen.leader("dr", c, c + vec2(if c.x > area.center().x { -26.0 } else { 26.0 }, -16.0), format!("dr Ø{}", n(2.0 * plan.dims.roller)));
        let left = area.left() - 12.0;
        let [lo, hi] = [0.0, plan.course.range[1]].map(|v| at(v2(0.0, t.z0 + v)).y);
        pen.dim("S", pos2(left, lo), pos2(left, hi), format!("S {}", n(plan.course.range[1])), vec2(-14.0, 0.0));
    }

    /// Section along the axis: the back on the left, the front on the right.
    fn section(&self, p: &Painter, rect: Rect, hl: Hl) {
        let plan = &*self.plan;
        let d = &plan.dims;
        let pen = Pen { p, hl };
        let hub = |i: usize| plan.hubs[i].map_or(0.0, |h| h.1);
        let r = plan.reach();
        let r = plan.hubs.iter().flatten().map(|h| h.0).fold(r, f64::max);
        let (from, to) = (-hub(0), d.length + hub(1));
        // the roller of a barrel cam reaches out of the groove
        let above = if let Form::Barrel(t) = &plan.form { (t.floor + if t.step.is_some() { 2.0 } else { 1.0 } * (d.gap + d.roller_width) - r).max(0.0) } else { 0.0 };
        let s = ((rect.width() - 170.0) / (to - from) as f32).min((rect.height() - 30.0) / (2.0 * r + above) as f32);
        let center = pos2(rect.center().x, rect.center().y - 11.0 + 0.5 * above as f32 * s);
        let at = |z: f64, y: f64| pos2(center.x + (z - 0.5 * (from + to)) as f32 * s, center.y - y as f32 * s);
        let line = Stroke::new(1.3_f32, LINE);
        let block = |z: [f64; 2], r: f64, color: Color32| {
            p.rect(Rect::from_two_pos(at(z[0], r), at(z[1], -r)), 0.0, color, line, eframe::egui::StrokeKind::Middle);
        };
        // the hub in front of a face cam with a ridge begins at the foot of the ridge
        let face = if let Form::Disc { ridge: Some(c), .. } = &plan.form { d.length - c.height } else { d.length };
        let bore_end = if plan.hubs[1].is_some() { to } else { face };
        for (i, z) in [[from, 0.0], [face, to]].into_iter().enumerate() {
            if let Some((r, _)) = plan.hubs[i] {
                block(z, r, CAM_A);
            }
        }
        let below = at(0.0, -r).y + 9.0;
        let level = |sym: &str, z: [f64; 2], text: String| pen.dim(sym, pos2(at(z[0], 0.0).x, below), pos2(at(z[1], 0.0).x, below), text, vec2(0.0, 8.0));
        match &plan.form {
            Form::Disc { second: Some(c), thickness: t, .. } => {
                let front = t + c.gap;
                block([*t, front], c.neck, CAM_A);
                block([0.0, *t], d.largest, CAM_B);
                block([front, d.length], d.largest, CAM_A);
                level("t", [0.0, *t], format!("t {}", n(*t)));
                level("g", [*t, front], String::new());
                pen.leader("g", at(t + 0.5 * c.gap, 0.8 * d.largest), pos2(at(to, 0.0).x + 14.0, at(0.0, 0.8 * d.largest).y), format!("g {}", n(c.gap)));
                for (z, name) in [(0.5 * t, "B"), (front + 0.5 * t, "A")] {
                    p.text(at(z, -0.75 * d.largest), Align2::CENTER_CENTER, name, FontId::proportional(12.0), LINE);
                }
            }
            Form::Disc { ridge: Some(c), drive, thickness: t, .. } => {
                block([0.0, face], c.outer, CAM_A);
                level("t", [0.0, *t], format!("t {}", n(*t)));
                let b = c.drive.state([0.0; 4]).p.norm();
                for side in [1.0, -1.0] {
                    let area = Rect::from_two_pos(at(face, side * (b + c.half)), at(*t, side * (d.prime - d.roller)));
                    p.rect(area, 0.0, CAM_A, pen_line(&pen, "dg", 1.3), eframe::egui::StrokeKind::Middle);
                }
                debug_assert!((drive.state([0.0; 4]).p.norm() - d.prime).abs() < 1e-6);
                for y in [d.prime, b] {
                    let area = Rect::from_two_pos(at(face + d.gap, y - d.roller), at(face + d.gap + d.roller_width, y + d.roller));
                    p.rect(area, 1.0, ORANGE, pen_line(&pen, "br", 1.2), eframe::egui::StrokeKind::Middle);
                }
                let y = d.prime - d.roller - 0.5 * d.ridge;
                pen.leader("dg", at(*t, y), pos2(at(to, 0.0).x + 14.0, at(0.0, y).y), format!("h {}", n(c.height)));
            }
            Form::Disc { groove, thickness: t, .. } => {
                block([0.0, *t], r.min(groove.map_or(d.largest, |g| g.outer)), CAM_A);
                level("t", [0.0, *t], format!("t {}", n(*t)));
                if let Some(g) = groove {
                    let upper = g.step.map_or(g.depth, |s| s.depth);
                    for side in [1.0, -1.0] {
                        let cut = |z: [f64; 2], low: f64, high: f64| {
                            let area = Rect::from_two_pos(at(z[0], side * (d.prime - low)), at(z[1], side * (d.prime + high)));
                            p.rect(area, 0.0, PAPER, pen_line(&pen, "dg", 1.3), eframe::egui::StrokeKind::Middle);
                        };
                        if let Some(s) = g.step {
                            cut([t - g.depth, t - upper], s.half + s.relief, s.half);
                        }
                        cut([t - upper, *t], g.half, g.half + g.step.map_or(0.0, |s| s.relief));
                    }
                    pen.leader("dg", at(t - g.depth, d.prime), pos2(at(from, 0.0).x - 14.0, at(0.0, d.prime).y), format!("dg {}", n(g.depth)));
                    let z = t - g.depth + d.gap;
                    let roller = |z: f64, r: f64, sym| {
                        let area = Rect::from_two_pos(at(z, d.prime - r), at(z + d.roller_width, d.prime + r));
                        p.rect(area, 1.0, ORANGE, pen_line(&pen, sym, 1.2), eframe::egui::StrokeKind::Middle);
                    };
                    if let Some(s) = g.step {
                        roller(z, s.roller, "ds");
                    }
                    roller(z + if g.step.is_some() { d.roller_width + d.gap } else { 0.0 }, d.roller, "br");
                }
            }
            Form::Barrel(t) if t.rib.is_some() => {
                let rib = t.rib.expect("there is a ridge");
                block([0.0, t.length], t.floor, CAM_A);
                level("LB", [0.0, t.length], format!("L {}", n(t.length)));
                for (side, a) in [(1.0, 0.0), (-1.0, PI)] {
                    let z = t.z0 + plan.course.jet(a)[0];
                    let area = Rect::from_two_pos(at(z - rib.spacing + rib.half, side * t.floor), at(z - t.half, side * t.outer));
                    p.rect(area, 0.0, CAM_A, pen_line(&pen, "dg", 1.3), eframe::egui::StrokeKind::Middle);
                }
                let y = t.floor + d.gap;
                for z in [t.z0, t.z0 - rib.spacing].map(|z| z + plan.course.jet(0.0)[0]) {
                    let area = Rect::from_two_pos(at(z - d.roller, y), at(z + d.roller, y + d.roller_width));
                    p.rect(area, 1.0, ORANGE, pen_line(&pen, "br", 1.2), eframe::egui::StrokeKind::Middle);
                }
                let z = t.z0 + plan.course.jet(PI)[0] - t.half;
                let right = at(to, 0.0).x + 14.0;
                pen.leader("D", at(z, -t.outer), pos2(right, at(0.0, -0.95 * t.outer).y), format!("D Ø{}", n(2.0 * t.outer)));
                pen.leader("dg", at(z, -0.5 * (t.floor + t.outer)), pos2(at(from, 0.0).x - 14.0, at(0.0, -0.5 * (t.floor + t.outer)).y), format!("h {}", n(t.outer - t.floor)));
            }
            Form::Barrel(t) => {
                block([0.0, t.length], t.outer, CAM_A);
                level("LB", [0.0, t.length], format!("L {}", n(t.length)));
                for (side, a) in [(1.0, 0.0), (-1.0, PI)] {
                    let z = t.z0 + plan.course.jet(a)[0];
                    let cut = |r: [f64; 2], low: f64, high: f64| {
                        let area = Rect::from_two_pos(at(z - low, side * r[0]), at(z + high, side * r[1]));
                        p.rect(area, 0.0, PAPER, pen_line(&pen, "dg", 1.3), eframe::egui::StrokeKind::Middle);
                    };
                    if let Some(s) = t.step {
                        cut([t.floor, t.ledge()], s.half + s.relief, s.half);
                    }
                    cut([if t.step.is_some() { t.ledge() } else { t.floor }, t.outer], t.half, t.half + t.step.map_or(0.0, |s| s.relief));
                }
                let z = t.z0 + plan.course.jet(0.0)[0];
                let y = t.floor + d.gap;
                let roller = |y: f64, r: f64, sym| {
                    let area = Rect::from_two_pos(at(z - r, y), at(z + r, y + d.roller_width));
                    p.rect(area, 1.0, ORANGE, pen_line(&pen, sym, 1.2), eframe::egui::StrokeKind::Middle);
                };
                if let Some(s) = t.step {
                    roller(y, s.roller, "ds");
                }
                roller(y + if t.step.is_some() { d.roller_width + d.gap } else { 0.0 }, d.roller, "br");
                pen.leader("dg", at(z - t.half, 0.5 * (t.floor + t.outer)), pos2(at(from, 0.0).x - 14.0, at(0.0, 0.5 * (t.floor + t.outer)).y), format!("dg {}", n(t.outer - t.floor)));
                let right = pos2(at(to, 0.0).x + 14.0, at(0.0, 0.9 * t.outer).y);
                pen.leader("D", at(t.length, 0.9 * t.outer), right, format!("D Ø{}", n(2.0 * t.outer)));
            }
        }
        if let Some(b) = &plan.bore {
            p.rect(Rect::from_two_pos(at(from, b.r), at(bore_end, -b.r)), 0.0, PAPER, pen_line(&pen, "B", 1.2), eframe::egui::StrokeKind::Middle);
        }
        p.extend(Shape::dashed_line(&[at(from, 0.0) - vec2(8.0, 0.0), at(to, 0.0) + vec2(8.0, 0.0)], Stroke::new(0.9_f32, THIN), 9.0, 3.0));
        for (i, (sd, sl)) in [("D1", "H1"), ("D2", "H2")].into_iter().enumerate() {
            let Some((hr, length)) = plan.hubs[i] else { continue };
            let sign: f64 = if i == 0 { -1.0 } else { 1.0 };
            let edge = if i == 0 { from } else { to };
            let x = at(edge, 0.0).x + 14.0 * sign as f32;
            pen.leader(sd, at(edge, -0.8 * hr), pos2(x, at(0.0, -0.8 * hr).y), format!("{sd} Ø{}", n(2.0 * hr)));
            let [a, b] = if i == 0 { [from, 0.0] } else { [d.length, to] }.map(|z| pos2(at(z, 0.0).x, below));
            // beside the thickness of the cam
            pen.dim(sl, a, b, format!("{sl} {}", n(length)), vec2(14.0 * sign as f32, 8.0));
        }
        p.text(rect.left_top(), Align2::LEFT_TOP, "背面", FontId::proportional(11.0), THIN);
        p.text(rect.right_top(), Align2::RIGHT_TOP, "正面", FontId::proportional(11.0), THIN);
    }
}

/// Line of a part of the drawing that belongs to an input.
fn pen_line(pen: &Pen, sym: &str, width: f32) -> Stroke {
    if pen.hl == Some(sym) { Stroke::new(width + 1.0, ACCENT) } else { Stroke::new(width, LINE) }
}
