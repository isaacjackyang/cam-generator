//! Dimensioned drawings: the front of the cam with its follower (barrel cams: the unrolled groove) and a section along the axis.

use super::charts::SERIES;
use super::editor::Hl;
use super::{ACCENT, WARN};
use crate::barrel::Track;
use crate::geom::{plain, v2, V3};
use crate::kinematics::{Drive, Guide};
use crate::mesh::fill;
use crate::params::CamSpec;
use crate::plan::{Form, HoleCircle, Plan};
use crate::solids::Path;
use crate::spatial::{Body, Way};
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

/// What the letters beside dimensions mean, for those that a cam has.
pub(super) fn legend(plan: &Plan) -> String {
    let track = if let Form::Barrel(t) = &plan.form { Some(t) } else { None };
    let end = track.is_some_and(|t| t.foot.is_some());
    let (d, b) = (&plan.dims, plan.spec.ridged() || track.is_some_and(|t| t.rib.is_some()));
    let all = [
        ("Db", "基圓直徑", d.base > 0.0 && d.travel == 0.0),
        ("T", "全長行程", d.travel > 0.0),
        ("Hb", "底部高度", d.travel > 0.0),
        ("W", if d.roller > 0.0 { "兩滾子的距離" } else { "兩平面的距離" }, d.twin > 0.0),
        ("D", "外徑", !matches!(&plan.form, Form::Disc { groove: None, ridge: None, .. })),
        ("dr", "滾子直徑", d.roller > 0.0),
        ("ds", "小滾子直徑", plan.step().is_some()),
        ("dg", "管壁厚度", end),
        (if b { "h" } else { "dg" }, if b { "凸脊高度" } else { "溝槽深度" }, !end && d.gap > 0.0),
        ("S", "行程", true),
        ("e", if d.shoe[1] > 0.0 { "平底到樞軸的距離" } else { "偏置量" }, plan.spec.follower.offset != 0.0),
        ("A", "樞軸距離", d.pivot > 0.0 && matches!(&plan.form, Form::Disc { .. })),
        ("L", "搖臂長度", d.pivot > 0.0 && matches!(&plan.form, Form::Disc { .. })),
        ("Lb", "本體長度", matches!(&plan.form, Form::Barrel(_))),
        ("C", "兩滾子的距離或夾角", plan.other_roller().is_some() || plan.spec.ridged()),
        ("t", if end { "底板厚度" } else { "厚度" }, end || matches!(&plan.form, Form::Disc { .. })),
        ("g", "兩片間距", matches!(&plan.form, Form::Disc { second: Some(_), .. })),
        ("B", "軸孔", plan.bore.is_some()),
        ("Dh", "螺絲孔節圓直徑", plan.bolts.is_some() && d.travel == 0.0),
    ];
    all.into_iter().filter(|a| a.2).map(|a| format!("{} {}", a.0, a.1)).collect::<Vec<_>>().join("　")
}

/// Small picture of a kind of cam for the buttons.
pub(super) struct Art {
    areas: Vec<Area>,
    /// Middles and radius of the rollers.
    rollers: Vec<V3>,
    roller: f64,
    /// Heights of flat faces.
    faces: Vec<f64>,
    bore: f64,
    /// Radius of the disc around the groove.
    disc: f64,
    /// A cam that is seen from the side.
    side: Option<Profile>,
}

/// Side view of a cam whose follower runs around it: the axis to the right.
struct Profile {
    /// Lines across the body.
    body: Vec<[V3; 2]>,
    /// Grooves or ridges with their width.
    lines: Vec<(Vec<V3>, f64)>,
    ridge: bool,
    /// Wheels with their radius: a turret and its rollers.
    wheels: Vec<(V3, f64)>,
}

impl Profile {
    fn new(plan: &Plan, t: &Track) -> Profile {
        let seen = |q: V3| v2(q.z, q.y);
        let half_turn = |a: f64, s: f64, below: f64| {
            let pose = t.pose(s, below);
            pose.point(t.depth(&pose, t.outer)).rot_z(-t.turn * a)
        };
        let steps = |n: usize| (0..=n).map(move |i| i as f64 / n as f64);
        if t.foot.is_some() {
            let piece = |a: f64| t.course.pieces.iter().find(|p| a <= p.to).expect("a turn");
            let body = steps(48).map(|u| u * PI).map(|a| seen(t.side(piece(a), a, t.outer, 0, t.half))).map(|q| [v2(0.0, q.y), q]);
            let s = t.course.jet(0.0)[0];
            let wheels = vec![(seen(half_turn(0.0, s, 0.0)), plan.dims.roller)];
            return Profile { body: body.collect(), lines: Vec::new(), ridge: false, wheels };
        }
        let level = if t.rib.is_some() { t.floor } else { t.outer };
        let body = silhouette(t, level).into_iter().map(|(z, r)| [v2(z, -r), v2(z, r)]).collect();
        let inside = |q: &V3| (0.0..=t.length).contains(&q.z);
        if let (Some(index), Way::Swing { pivot, .. }) = (t.index, t.ride.way) {
            let mut lines = Vec::new();
            for turn in t.turns() {
                let line = steps(60).map(|u| u * PI + TAU * turn as f64).map(|a| half_turn(a, t.jet(a)[0], 0.5 * index.pitch));
                lines.push((line.filter(inside).map(seen).collect::<Vec<V3>>(), 0.8 * plan.dims.roller));
            }
            lines.retain(|l| l.0.len() > 1);
            let mut wheels = Vec::new();
            if t.is_globoid() {
                wheels.push((seen(pivot), pivot.y - t.outer - 0.5));
                wheels.extend((0..index.rollers).map(|k| {
                    let pose = t.pose(t.jet(0.0)[0], -(k as f64) * index.pitch);
                    (seen(pose.point(0.5 * (t.floor + t.outer))), 0.8 * plan.dims.roller)
                }));
            }
            return Profile { body, lines, ridge: true, wheels };
        }
        let line = steps(48).map(|u| u * PI).map(|a| seen(half_turn(a, t.course.jet(a)[0], 0.0))).collect();
        Profile { body, lines: vec![(line, 2.0 * t.half)], ridge: false, wheels: Vec::new() }
    }

    fn paint(&self, p: &Painter, rect: Rect) {
        let line = Stroke::new(1.1_f32, LINE);
        let mut points: Vec<V3> = self.body.iter().flatten().copied().collect();
        points.extend(self.wheels.iter().flat_map(|(c, r)| [*c - v2(*r, *r), *c + v2(*r, *r)]));
        let (mut lo, mut hi) = (points[0], points[0]);
        for q in points {
            (lo, hi) = (v2(lo.x.min(q.x), lo.y.min(q.y)), v2(hi.x.max(q.x), hi.y.max(q.y)));
        }
        let (size, middle) = (hi - lo, (lo + hi) * 0.5);
        let s = (rect.width() / size.x as f32).min(rect.height() / size.y as f32) * 0.92;
        let at = |q: V3| rect.center() + vec2((q.x - middle.x) as f32, (middle.y - q.y) as f32) * s;
        strip(p, &self.body, &at, CAM_A, line);
        // a ridge ends where the body does
        let ends = self.body.iter().flatten().fold(Rect::NOTHING, |r, q| r.union(Rect::from_min_max(at(*q), at(*q))));
        let p = &p.with_clip_rect(if self.ridge { ends.expand(0.6).intersect(p.clip_rect()) } else { p.clip_rect() });
        for (track, width) in &self.lines {
            let color = if self.ridge { CAM_B } else { GROOVE };
            p.add(Shape::line(track.iter().map(|q| at(*q)).collect(), Stroke::new(*width as f32 * s, color)));
            for side in [-0.5 * width, 0.5 * width] {
                p.add(Shape::line(track.iter().map(|q| at(*q + V3::X * side)).collect(), line));
            }
        }
        let p = &p.with_clip_rect(rect);
        for (i, (c, r)) in self.wheels.iter().enumerate() {
            let color = if self.wheels.len() > 1 && i == 0 { GROOVE } else { ORANGE };
            p.circle(at(*c), *r as f32 * s, color, line);
        }
    }
}

/// Heights and radii of a level of the body from the back to the front.
fn silhouette(t: &Track, level: f64) -> Vec<(f64, f64)> {
    let n = if t.body.bow(level).is_finite() { 32 } else { 1 };
    (0..=n).map(|i| t.length * i as f64 / n as f64).map(|z| (z, t.body.radius(level, z))).collect()
}

/// Area between two lines, given as pairs of points across it.
fn strip(p: &Painter, pairs: &[[V3; 2]], at: &dyn Fn(V3) -> Pos2, color: Color32, line: Stroke) {
    let mut mesh = Mesh::default();
    for (i, pair) in pairs.iter().enumerate() {
        pair.iter().for_each(|q| mesh.colored_vertex(at(*q), color));
        if i > 0 {
            let k = 2 * i as u32;
            mesh.add_triangle(k - 2, k - 1, k);
            mesh.add_triangle(k - 1, k, k + 1);
        }
    }
    p.add(mesh);
    let outline = pairs.iter().map(|q| q[0]).chain(pairs.iter().rev().map(|q| q[1])).map(at).collect();
    p.add(Shape::closed_line(outline, line));
}

impl Art {
    pub fn new(spec: &CamSpec) -> Art {
        let plan = Plan::new(spec).expect("the example is valid");
        let d = &plan.dims;
        let mut art = Art { areas: Vec::new(), rollers: Vec::new(), roller: d.roller, faces: Vec::new(), bore: plan.bore.map_or(0.0, |b| b.r), disc: 0.0, side: None };
        art.areas = plan.outlines().iter().map(|o| Area::new(o, 0.1)).collect();
        match &plan.form {
            Form::Disc { drive, groove, second, .. } => {
                let start = plan.course.jet(0.0);
                art.rollers.push(drive.state(start).p);
                art.rollers.extend(second.map(|c| c.drive.state(start).p));
                if d.twin > 0.0 {
                    let y = d.prime - d.twin;
                    if d.roller > 0.0 { art.rollers.push(v2(0.0, y)) } else { art.faces = vec![y, d.prime] }
                }
                if d.travel > 0.0 {
                    // where it stands on the upper part
                    let a = 0.62 * TAU;
                    art.rollers = vec![drive.place(drive.state(plan.course.jet(a)).p, a)];
                }
                art.disc = groove.map_or(0.0, |g| g.outer);
            }
            Form::Barrel(t) => art.side = Some(Profile::new(&plan, t)),
        }
        art
    }

    pub fn paint(&self, p: &Painter, rect: Rect) {
        let line = Stroke::new(1.1_f32, LINE);
        if let Some(side) = &self.side {
            return side.paint(p, rect);
        }
        let r = self.areas.iter().flat_map(|a| &a.points);
        let (mut lo, mut hi) = r.fold((v2(f64::MAX, f64::MAX), v2(f64::MIN, f64::MIN)), |(lo, hi), q| (v2(lo.x.min(q.x), lo.y.min(q.y)), v2(hi.x.max(q.x), hi.y.max(q.y))));
        for y in &self.faces {
            (lo.y, hi.y) = (lo.y.min(*y), hi.y.max(*y));
        }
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
        if self.bore > 0.0 {
            circle(V3::ZERO, self.bore, PAPER);
        }
        for y in &self.faces {
            p.line_segment([at(v2(lo.x, *y)), at(v2(hi.x, *y))], Stroke::new(2.4_f32, Color32::from_rgb(214, 130, 50)));
        }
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
    walls: Vec<Wall>,
    /// A drawing to print, which shows more.
    paper: bool,
}

/// A groove or ridge, unrolled: pairs of points on both walls.
struct Wall {
    pairs: Vec<[V3; 2]>,
    color: Color32,
    width: f32,
}

/// The groove or ridge on the unrolled side of a cam.
fn walls(t: &Track) -> Vec<Wall> {
    let step = 1f64.to_radians();
    if let (Some(_), Some(rib)) = (t.index, t.rib) {
        let whole = v2(TAU * t.reference(), 0.0);
        return t
            .turns()
            .map(|turn| {
                let pair = |a: f64| {
                    let a = a + TAU * turn as f64;
                    let jet = t.jet(a);
                    [(0, rib.half), (1, t.half)].map(|(side, w)| t.chart(t.side_at(jet, a, t.outer, side, w), a) - whole * turn as f64)
                };
                Wall { pairs: t.course.samples(step).map(|(_, a)| pair(a)).collect(), color: CAM_A, width: 1.5 }
            })
            .filter(|w| w.pairs.iter().flatten().any(|q| (0.0..=t.tall()).contains(&q.y)))
            .collect();
    }
    let relief = t.step.map_or(0.0, |s| s.relief);
    let wall = |level: f64, [low, high]: [f64; 2], color, width| {
        let pairs = t.course.samples(step).map(|(p, a)| [(0, low), (1, high)].map(|(side, w)| t.unrolled(p, a, level, side, w)));
        Wall { pairs: pairs.collect(), color, width }
    };
    let mut out = vec![match t.rib {
        // the ridge, between the way of the second roller and that of the first one
        Some(r) => wall(t.outer, [r.half, t.half], CAM_A, 1.5),
        None => wall(t.outer, [t.half, t.half + relief], GROOVE, 1.5),
    }];
    if t.foot.is_some() {
        let end = v2(0.0, t.tall());
        out[0].pairs.iter_mut().for_each(|p| p[1] = p[0].with_y(end.y));
    }
    out.extend(t.step.map(|s| wall(t.ledge(), [s.half + relief, s.half], DEEP, 1.0)));
    out
}

impl Sheet {
    pub fn new(plan: Arc<Plan>) -> Sheet {
        let tol = 0.001 * plan.dims.largest.max(plan.dims.length).max(1.0);
        let areas = plan.outlines().iter().map(|o| Area::new(o, tol)).collect();
        let ways = match &plan.form {
            Form::Disc { drive, .. } if plan.dims.roller > 0.0 => {
                [Some(*drive), plan.other_roller().map(|c| c.0)].into_iter().flatten().map(|d| plan.way(&d, tol)).collect()
            }
            _ => Vec::new(),
        };
        let walls = if let Form::Barrel(t) = &plan.form { walls(t) } else { Vec::new() };
        Sheet { plan, areas, ways, walls, paper: false }
    }

    pub fn for_paper(plan: Arc<Plan>) -> Sheet {
        Sheet { paper: true, ..Sheet::new(plan) }
    }

    /// `angle`: by which the cam has turned [rad].
    pub fn paint(&self, ui: &mut Ui, size: Vec2, angle: f64, hl: Hl) {
        let (rect, _) = ui.allocate_exact_size(size, Sense::hover());
        let p = ui.painter_at(rect);
        p.rect_filled(rect, 4.0, PAPER);
        let side = (0.36 * rect.height()).clamp(84.0, 150.0f32.max(0.3 * rect.height()));
        let (top, bottom) = rect.split_top_bottom_at_y(rect.bottom() - side);
        match &self.plan.form {
            Form::Disc { drive, .. } if drive.slide.is_some() => self.plate(&ui.painter_at(top), top.shrink(8.0), drive, angle, hl),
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
            if let Guide::Arm { pivot, .. } | Guide::Tilt { pivot, .. } = drive.guide {
                show(pivot, 0.5 * d.roller.max(plan.blade()));
            }
        }
        if d.twin > 0.0 {
            show(v2(0.0, d.prime - d.twin), 1.3 * d.roller.max(0.05 * reach));
        }
        if self.paper {
            let place = plan.cam_place(angle);
            let mover = place.mover();
            self.ways.iter().flatten().for_each(|q| show(mover(*q), 0.0));
        }
        let room = vec2(44.0, 15.0);
        let s = ((rect.width() - 2.0 * room.x) / (hi.x - lo.x) as f32).min((rect.height() - 2.0 * room.y) / (hi.y - lo.y) as f32);
        let mid = (lo + hi) * 0.5;
        let at = |q: V3| rect.center() + vec2((q.x - mid.x) as f32, (mid.y - q.y) as f32) * s;
        let place = plan.cam_place(angle);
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
            let line: Vec<Pos2> = way.iter().map(|q| cam(*q)).collect();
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
            Guide::Face { y0 } if d.twin > 0.0 => {
                // the frame around the cam
                let (y, x) = (y0 + position, d.largest + 1.0);
                let wall = 7.0;
                let inner = Rect::from_two_pos(at(v2(-x, y)), at(v2(x, y - d.twin)));
                p.rect_stroke(inner.expand(0.5 * wall), 1.0, Stroke::new(wall, LINE), eframe::egui::StrokeKind::Middle);
                p.rect_stroke(inner.expand(0.5 * wall), 1.0, Stroke::new(wall - 2.6, steel), eframe::egui::StrokeKind::Middle);
                p.line_segment([at(v2(0.0, y)) - vec2(0.0, wall), pos2(at(V3::ZERO).x, rect.top())], Stroke::new(4.0_f32, THIN));
            }
            Guide::Tilt { pivot, offset, sense } => {
                let q = |x: f64, y: f64| {
                    let a = sense * position;
                    at(pivot + v2(sense * x, y - offset).rot_z(a))
                };
                let r = plan.blade();
                let [from, to] = [d.shoe[0] - 0.5 * r, d.shoe[1] + 0.5 * r];
                p.add(Shape::convex_polygon(vec![q(from, 0.0), q(to, 0.0), q(to, 1.2 * r), q(from, 1.2 * r)], steel, outline));
                let ends = [at(pivot), q(from + r, 0.6 * r)];
                p.line_segment(ends, Stroke::new(5.0_f32, THIN));
                p.line_segment(ends, Stroke::new(3.0_f32, steel));
                p.circle(at(pivot), (0.35 * r) as f32 * s + 2.0, PAPER, outline);
            }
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
                if d.twin > 0.0 {
                    let low = at(q - V3::Y * d.twin);
                    p.line_segment([at(q), low], Stroke::new(4.0_f32, THIN));
                    p.circle(low, d.roller as f32 * s, ORANGE, pen_line(&pen, "dr", 1.5));
                    p.text(low, Align2::CENTER_CENTER, "B", FontId::proportional(12.0), LINE);
                }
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
                if second.is_some() || d.twin > 0.0 {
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
        if let (true, Form::Disc { groove: None, ridge: None, second: None, .. }) = (self.paper, &plan.form) {
            let far = plan.samples.iter().map(|q| q.touch).max_by(|a, b| a.norm().total_cmp(&b.norm())).unwrap_or(V3::ZERO);
            let (tip, side) = (cam(far), if turned(far).x < 0.0 { -1.0 } else { 1.0 });
            pen.dim("", at(V3::ZERO), tip, String::new(), Vec2::ZERO);
            pen.leader("", tip, tip + vec2(18.0 * side, 14.0), format!("Rmax {}", n(far.norm())));
        }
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
            Guide::Tilt { pivot, .. } => {
                let across = 0.5 * (d.shoe[0] + d.shoe[1]) - plan.spec.follower.arm_length;
                let foot = v2(across * -pivot.x.signum(), d.base);
                if plan.spec.follower.offset != 0.0 {
                    let x = at(pivot).x + 14.0 * pivot.x.signum() as f32;
                    p.line_segment([at(foot), pos2(x, at(foot).y)], Stroke::new(0.6_f32, THIN));
                    pen.dim("e", pos2(x, at(pivot).y), pos2(x, at(foot).y), format!("e {}", n(plan.spec.follower.offset)), vec2(16.0 * pivot.x.signum() as f32, 0.0));
                }
                let y = at(pivot).y + 22.0;
                pen.dim("L", pos2(at(pivot).x, y), pos2(at(V3::ZERO).x, y), format!("L {}", n(plan.spec.follower.arm_length)), vec2(0.0, -9.0));
                pen.dim("A", at(V3::ZERO), at(pivot), format!("A {}", n(d.pivot)), vec2(0.0, 9.0));
                pen.text(pos2(rect.right(), rect.top()), Align2::RIGHT_TOP, "S", format!("行程 S {}{unit}", n(lift * k)));
            }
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
                if d.twin > 0.0 {
                    let (right, y) = (at(v2(reach + 1.5, 0.0)).x + 16.0, a.y + position);
                    pen.dim("W", pos2(right, at(v2(0.0, y)).y), pos2(right, at(v2(0.0, y - d.twin)).y), format!("W {}", n(d.twin)), vec2(4.0, 0.0));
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

    /// A cam that slides, drawn at rest with the follower above it.
    fn plate(&self, p: &Painter, rect: Rect, drive: &Drive, angle: f64, hl: Hl) {
        let plan = &*self.plan;
        let (d, lift, pen) = (&plan.dims, plan.course.range[1], Pen { p, hl });
        let points = &self.areas[0].points;
        let (from, to) = points.iter().fold((f64::MAX, f64::MIN), |r, q| (r.0.min(q.x), r.1.max(q.x)));
        let top = d.largest + 2.0 * d.roller.max(0.04 * d.travel);
        let area = Rect::from_min_max(rect.min + vec2(52.0, 26.0), rect.max - vec2(52.0, 40.0));
        let s = (area.width() / (to - from) as f32).min(area.height() / top as f32);
        let mid = v2(0.5 * (from + to), 0.5 * top);
        let at = |q: V3| area.center() + vec2((q.x - mid.x) as f32, (mid.y - q.y) as f32) * s;
        self.areas[0].paint(p, &at, CAM_A, Stroke::new(1.5_f32, LINE));
        for hole in plan.bolts.iter().flat_map(HoleCircle::paths) {
            p.add(Shape::convex_polygon(hole.polyline(0.02 * d.largest).into_iter().map(at).collect(), PAPER, pen_line(&pen, "dh", 1.2)));
        }
        for way in &self.ways {
            let line: Vec<Pos2> = way.iter().map(|q| at(*q)).collect();
            p.extend(Shape::dashed_line(&line, Stroke::new(1.0_f32, SERIES[0]), 7.0, 3.0));
        }
        // the follower
        let q = drive.place(drive.state(plan.course.jet(angle)).p, angle);
        p.line_segment([at(q), pos2(at(q).x, rect.top())], Stroke::new(4.0_f32, THIN));
        if d.roller > 0.0 {
            let (c, r) = (at(q), d.roller as f32 * s);
            p.circle(c, r, ORANGE, pen_line(&pen, "dr", 1.5));
            let side = if c.x > area.center().x { -1.0 } else { 1.0 };
            pen.leader("dr", c + vec2(0.7 * side, -0.7) * r, c + vec2(0.7 * side, -0.7) * r + vec2(14.0 * side, -5.0), format!("dr Ø{}", n(2.0 * d.roller)));
        }
        // dimensions
        let low = at(V3::ZERO).y;
        let ends = [0.0, drive.turn * d.travel];
        let y = low + 14.0;
        for x in ends {
            p.line_segment([at(v2(x, 0.0)), pos2(at(v2(x, 0.0)).x, y + 4.0)], Stroke::new(0.6_f32, THIN));
        }
        pen.dim("T", pos2(at(v2(ends[0], 0.0)).x, y), pos2(at(v2(ends[1], 0.0)).x, y), format!("T {}", n(d.travel)), vec2(0.0, 9.0));
        let left = at(v2(from, 0.0)).x - 12.0;
        pen.dim("Hb", pos2(left, low), pos2(left, at(v2(0.0, d.base)).y), format!("Hb {}", n(d.base)), vec2(-20.0, 0.0));
        let right = at(v2(to, 0.0)).x + 12.0;
        let [a, b] = [d.base, d.base + lift].map(|y| at(v2(0.0, y)).y);
        pen.dim("S", pos2(right, a), pos2(right, b), format!("S {}", n(lift)), vec2(20.0, 0.0));
        // the way it slides
        let (c, side) = (rect.right_top() + vec2(-106.0, 9.0), -drive.turn as f32);
        let [tail, tip] = [c + vec2(12.0 - 12.0 * side, 0.0), c + vec2(12.0 + 12.0 * side, 0.0)];
        let line = pen_line(&pen, "ω", 1.6);
        p.line_segment([tail, tip], line);
        p.add(Shape::convex_polygon(vec![tip + vec2(3.0 * side, 0.0), tip + vec2(-5.0 * side, 3.5), tip + vec2(-5.0 * side, -3.5)], line.color, Stroke::NONE));
        pen.text(c + vec2(32.0, 0.0), Align2::LEFT_CENTER, "ω", if side > 0.0 { "凸輪向右移動" } else { "凸輪向左移動" }.into());
    }

    /// The side of a cam that slides: its thickness to the right.
    fn side(&self, p: &Painter, rect: Rect, hl: Hl) {
        let plan = &*self.plan;
        let (d, pen) = (&plan.dims, Pen { p, hl });
        let line = Stroke::new(1.3_f32, LINE);
        let high = d.largest + 2.0 * d.roller;
        let s = ((rect.width() - 170.0) / d.length as f32).min((rect.height() - 26.0) / high as f32);
        let foot = pos2(rect.center().x - 0.5 * d.length as f32 * s, rect.bottom() - 20.0);
        let at = |z: f64, y: f64| pos2(foot.x + z as f32 * s, foot.y - y as f32 * s);
        let block = |z: [f64; 2], y: [f64; 2], color: Color32, line: Stroke| {
            p.rect(Rect::from_two_pos(at(z[0], y[0]), at(z[1], y[1])), 0.0, color, line, eframe::egui::StrokeKind::Middle);
        };
        block([0.0, d.length], [0.0, d.largest], CAM_A, line);
        p.line_segment([at(0.0, d.base), at(d.length, d.base)], Stroke::new(0.8_f32, THIN));
        if let Some(b) = &plan.bolts {
            let y = b.centers().next().map_or(0.0, |c| c.y);
            block([0.0, d.length], [y - b.hole, y + b.hole], PAPER, pen_line(&pen, "dh", 1.2));
            pen.leader("dh", at(d.length, y), pos2(at(d.length, y).x + 14.0, at(0.0, y).y), format!("dh Ø{}", n(2.0 * b.hole)));
        }
        if d.roller > 0.0 {
            let z = 0.5 * (d.length - d.roller_width);
            block([z, z + d.roller_width], [d.base, d.base + 2.0 * d.roller].map(|y| y + plan.course.range[1]), ORANGE, pen_line(&pen, "br", 1.2));
        }
        let below = foot.y + 9.0;
        pen.dim("t", pos2(at(0.0, 0.0).x, below), pos2(at(d.length, 0.0).x, below), format!("t {}", n(d.length)), vec2(0.0, 8.0));
        p.text(rect.left_top(), Align2::LEFT_TOP, "背面", FontId::proportional(11.0), THIN);
        p.text(rect.right_top(), Align2::RIGHT_TOP, "正面", FontId::proportional(11.0), THIN);
    }

    /// The side of a cam whose follower runs around it: the angle to the right, the axis upwards.
    fn unrolled(&self, p: &Painter, rect: Rect, angle: f64, hl: Hl) {
        let plan = &*self.plan;
        let Form::Barrel(t) = &plan.form else { return };
        let pen = Pen { p, hl };
        let area = Rect::from_min_max(rect.min + vec2(50.0, 14.0), rect.max - vec2(12.0, 24.0));
        let (radius, tall) = (t.reference(), t.tall());
        let round = TAU * radius;
        // the same scale in both directions, if it is not too flat then
        let sx = area.width() / round as f32;
        let sy = (area.height() / tall as f32).min(2.5 * sx);
        let base = area.center().y + 0.5 * tall as f32 * sy;
        let at = |q: V3| pos2(area.left() + q.x as f32 * sx, base - q.y as f32 * sy);
        let sheet = Rect::from_two_pos(at(V3::ZERO), at(v2(round, tall)));
        p.rect_filled(sheet, 0.0, if t.rib.is_some() { GROOVE } else { CAM_A });
        let inner = p.with_clip_rect(sheet.expand(0.5).intersect(p.clip_rect()));
        for w in &self.walls {
            strip(&inner, &w.pairs, &at, w.color, Stroke::NONE);
            for side in [0, 1] {
                inner.add(Shape::line(w.pairs.iter().map(|q| at(q[side])).collect(), Stroke::new(w.width, LINE)));
            }
        }
        let spacing = t.rib.map(|r| r.spacing);
        // ways of the rollers
        for (i, below) in [Some(0.0), spacing].into_iter().flatten().enumerate() {
            for turn in t.turns() {
                let back = TAU * turn as f64;
                let way: Vec<Pos2> = plan.samples.iter().map(|s| at(t.center(t.jet(s.angle.min(TAU - 1e-9) + back)[0], s.angle, below))).collect();
                let color = SERIES[if t.index.is_some() { 0 } else { i }];
                inner.extend(Shape::dashed_line(&way, Stroke::new(1.0_f32, color), 7.0, 3.0));
            }
        }
        p.rect_stroke(sheet, 0.0, Stroke::new(1.5_f32, LINE), eframe::egui::StrokeKind::Middle);
        for deg in (0..=360).step_by(90) {
            let x = at(v2(round * deg as f64 / 360.0, 0.0));
            p.line_segment([x, x + vec2(0.0, 4.0)], Stroke::new(1.0_f32, THIN));
            p.text(x + vec2(0.0, 5.0), Align2::CENTER_TOP, format!("{deg}°"), FontId::proportional(11.0), THIN);
        }
        // in a drawing with two scales the roller is no circle
        let ring = |c: V3, r: f64| (0..=40).map(|i| V3::X.rot_z(TAU * i as f64 / 40.0) * r).map(|q| at(c + q)).collect::<Vec<_>>();
        let s = t.course.jet(angle)[0];
        let first = t.center(s, angle, 0.0);
        let mut rollers = vec![first];
        if let Some(index) = t.index {
            // all that are at the cam
            rollers = (0..index.rollers).map(|k| k as f64 - (index.rollers / 2) as f64).filter(|k| k.abs() * index.pitch < 1.4).map(|k| t.center(s, angle, k * index.pitch)).collect();
            rollers.retain(|q| (-plan.dims.roller..tall + plan.dims.roller).contains(&q.y));
        } else {
            rollers.extend(spacing.map(|below| t.center(s, angle, below)));
        }
        for c in &rollers {
            p.add(Shape::convex_polygon(ring(*c, plan.dims.roller), ORANGE, pen_line(&pen, "dr", 1.5)));
        }
        let c = at(first);
        // on the side with more room
        let out = if c.x > area.center().x { -1.0 } else { 1.0 };
        let unit = |v: f64| if t.swings() { format!("{}°", n(v.to_degrees())) } else { n(v) };
        if let (Some(spacing), None) = (spacing, t.index) {
            for (q, name) in rollers.iter().zip(["A", "B"]) {
                p.text(at(*q), Align2::CENTER_CENTER, name, FontId::proportional(12.0), LINE);
            }
            let x = c.x + out * (plan.dims.roller as f32 * sx + 8.0);
            pen.dim("C", pos2(x, c.y), pos2(x, at(rollers[1]).y), format!("C {}", unit(spacing)), vec2(20.0 * out, 0.0));
        }
        if let Some(b) = t.step {
            p.extend(Shape::dashed_line(&ring(first, b.roller), pen_line(&pen, "ds", 1.2), 4.0, 3.0));
        }
        pen.leader("dr", c, c + vec2(26.0 * out, -16.0), format!("dr Ø{}", n(2.0 * plan.dims.roller)));
        let left = area.left() - 12.0;
        let [lo, hi] = [0.0, plan.course.range[1]].map(|v| at(v2(0.0, t.center(v, 0.0, 0.0).y)).y);
        pen.dim("S", pos2(left, lo), pos2(left, hi), format!("S {}", unit(plan.course.range[1])), vec2(-14.0, 0.0));
    }

    /// Section along the axis: the back on the left, the front on the right.
    fn section(&self, p: &Painter, rect: Rect, hl: Hl) {
        let plan = &*self.plan;
        let d = &plan.dims;
        if d.travel > 0.0 {
            return self.side(p, rect, hl);
        }
        let pen = Pen { p, hl };
        let hub = |i: usize| plan.hubs[i].map_or(0.0, |h| h.1);
        let r = plan.reach();
        let r = plan.hubs.iter().flatten().map(|h| h.0).fold(r, f64::max);
        let (from, to) = (-hub(0), d.length + hub(1));
        // the roller of a barrel cam reaches out of the groove
        let above = if let Form::Barrel(t) = &plan.form {
            let top = t.floor + if t.step.is_some() { 2.0 } else { 1.0 } * (d.gap + d.roller_width);
            (t.pose(t.course.jet(0.0)[0], 0.0).point(top).y - r).max(0.0)
        } else {
            0.0
        };
        let s = ((rect.width() - 170.0) / (to - from) as f32).min((rect.height() - 30.0) / (2.0 * r + above) as f32);
        let center = pos2(rect.center().x, rect.center().y - 11.0 + 0.5 * above as f32 * s);
        let at = |z: f64, y: f64| pos2(center.x + (z - 0.5 * (from + to)) as f32 * s, center.y - y as f32 * s);
        let line = Stroke::new(1.3_f32, LINE);
        let block = |z: [f64; 2], r: f64, color: Color32| {
            p.rect(Rect::from_two_pos(at(z[0], r), at(z[1], -r)), 0.0, color, line, eframe::egui::StrokeKind::Middle);
        };
        // the hub in front of a face cam with a ridge begins at the foot of the ridge, that of an end cam at the disc
        let face = match &plan.form {
            Form::Disc { ridge: Some(c), .. } => d.length - c.height,
            Form::Barrel(t) => t.foot.unwrap_or(d.length),
            _ => d.length,
        };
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
            Form::Barrel(t) => self.runner(&pen, t, &at, [from, to]),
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

impl Sheet {
    /// Section of a cam whose follower runs around it, with the rollers. `at`: a height and a distance from the axis.
    fn runner(&self, pen: &Pen, t: &Track, at: &dyn Fn(f64, f64) -> Pos2, [from, to]: [f64; 2]) {
        let (plan, p) = (&*self.plan, pen.p);
        let d = &plan.dims;
        let line = Stroke::new(1.3_f32, LINE);
        let body = silhouette(t, if t.rib.is_some() { t.floor } else { t.outer });
        let place = |q: V3| at(q.x, q.y);
        let pairs = |shape: &[(f64, f64)]| shape.iter().map(|(z, r)| [v2(*z, -r), v2(*z, *r)]).collect::<Vec<_>>();
        if let Some(foot) = t.foot {
            // the highest part of the pipe behind the section
            strip(p, &pairs(&[(foot, t.outer), (t.length, t.outer)]), &place, GROOVE, Stroke::new(0.8_f32, THIN));
            strip(p, &pairs(&[(0.0, t.outer), (foot, t.outer)]), &place, CAM_A, line);
        } else {
            strip(p, &pairs(&body), &place, CAM_A, line);
        }
        // a part between two levels and two distances from the middle of a roller, on the side of the cam where the roller is at the angle
        let cell = |angle: f64, below: f64, levels: [f64; 2], across: [f64; 2]| {
            let pose = t.pose(t.jet(angle)[0], below);
            let way = pose.way(t.floor).normalized();
            let up = if angle == 0.0 { 1.0 } else { -1.0 };
            let point = |level: f64, by: f64| { let q = pose.point(level) + way * by; v2(q.z, up * q.y) };
            vec![[point(levels[0], across[0]), point(levels[0], across[1])], [point(levels[1], across[0]), point(levels[1], across[1])]]
        };
        let edge = pen_line(pen, "dg", 1.3);
        let clip = |mut c: Vec<[V3; 2]>| { c.iter_mut().flatten().for_each(|q| q.x = q.x.clamp(0.0, t.length)); c };
        for angle in [0.0, PI] {
            match (t.rib, t.step) {
                (Some(rib), _) => {
                    let count = t.index.map_or(0, |i| (1.4 / i.pitch) as i32 + 1);
                    for k in -count..=count {
                        // between a roller and the next one below it
                        let [low, high] = [cell(angle, (k as f64 + 1.0) * rib.spacing, [t.floor, t.outer], [0.0, rib.half]), cell(angle, k as f64 * rib.spacing, [t.floor, t.outer], [0.0, -t.half])];
                        let ridge: Vec<[V3; 2]> = low.iter().zip(&high).map(|(a, b)| [a[1], b[1]]).collect();
                        if ridge.iter().flatten().any(|q| (0.0..=t.length).contains(&q.x)) {
                            strip(p, &clip(ridge), &place, CAM_A, edge);
                        }
                    }
                }
                (None, _) if t.foot.is_some() => {
                    let foot = t.foot.expect("a pipe");
                    let mut wall = cell(angle, 0.0, [t.floor, t.outer], [0.0, -t.half]);
                    wall.iter_mut().for_each(|c| c[0].x = foot);
                    strip(p, &wall, &place, CAM_A, line);
                }
                (None, step) => {
                    let relief = step.map_or(0.0, |s| s.relief);
                    if let Some(s) = step {
                        strip(p, &cell(angle, 0.0, [t.floor, t.ledge()], [-s.half - relief, s.half]), &place, PAPER, edge);
                    }
                    let bottom = if step.is_some() { t.ledge() } else { t.floor };
                    strip(p, &cell(angle, 0.0, [bottom, t.outer], [-t.half, t.half + relief]), &place, PAPER, edge);
                }
            }
        }
        // the rollers at the cam angle 0
        let base = t.floor + d.gap;
        let roller = |below: f64, h: f64, r: f64, sym| strip(p, &cell(0.0, below, [h, h + d.roller_width], [-r, r]), &place, ORANGE, pen_line(pen, sym, 1.2));
        if let Some(index) = t.index {
            for k in 0..index.rollers {
                let k = k as f64 - (index.rollers / 2) as f64;
                let z = t.pose(t.jet(0.0)[0], k * index.pitch).point(t.outer).z;
                if k.abs() * index.pitch < 1.4 && (-d.roller..t.length + d.roller).contains(&z) {
                    roller(k * index.pitch, base, d.roller, "br");
                }
            }
        } else if let Some(s) = t.step {
            roller(0.0, base, s.roller, "ds");
            roller(0.0, base + d.roller_width + d.gap, d.roller, "br");
        } else {
            roller(0.0, base, d.roller, "br");
            if let Some(r) = t.rib {
                roller(r.spacing, base, d.roller, "br");
            }
        }
        let below = at(0.0, -plan.hubs.iter().flatten().map(|h| h.0).fold(plan.reach(), f64::max)).y + 9.0;
        pen.dim("LB", pos2(at(0.0, 0.0).x, below), pos2(at(t.length, 0.0).x, below), format!("Lb {}", n(t.length)), vec2(0.0, 8.0));
        let (left, right) = (at(from, 0.0).x - 14.0, at(to, 0.0).x + 14.0);
        // where the diameter is measured
        let (z, r) = match t.body {
            Body::Cone { .. } => (0.0, t.reference()),
            Body::Sphere { z } | Body::Globoid { z, .. } => (z, t.outer),
            Body::Cylinder if t.rib.is_some() => (cell(PI, 0.0, [t.floor, t.outer], [-t.half, 0.0])[1][0].x, t.outer),
            Body::Cylinder => (t.length, t.outer),
        };
        let side = if matches!(t.body, Body::Cone { .. }) { left } else { right };
        pen.leader("D", at(z, -r), pos2(side, at(0.0, -0.92 * plan.reach()).y), format!("D Ø{}", n(plan.outer_diameter())));
        let name = if t.rib.is_some() { "h" } else { "dg" };
        // a ridge is measured on its back side
        let wall = match t.rib {
            Some(r) => cell(PI, r.spacing, [t.floor, t.outer], [r.half, 0.0]),
            None => cell(0.0, 0.0, [t.floor, t.outer], [-t.half, 0.0]),
        };
        let middle = (wall[0][0] + wall[1][0]) * 0.5;
        pen.leader("dg", place(middle), pos2(left, place(middle).y.min(below - 30.0)), format!("{name} {}", n(t.outer - t.floor)));
        if let Some(foot) = t.foot {
            pen.leader("t", at(0.5 * foot, -0.6 * t.outer), pos2(left, at(0.0, -0.6 * t.outer).y), format!("t {}", n(foot)));
        }
    }
}

/// Line of a part of the drawing that belongs to an input.
fn pen_line(pen: &Pen, sym: &str, width: f32) -> Stroke {
    if pen.hl == Some(sym) { Stroke::new(width + 1.0, ACCENT) } else { Stroke::new(width, LINE) }
}
