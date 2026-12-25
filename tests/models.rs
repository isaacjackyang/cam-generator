//! Cams with random parameters: whatever the program accepts has to be a closed solid that its follower touches and never enters.

use cam_gen::geom::{V3, v3};
use cam_gen::model::Model;
use cam_gen::params::*;
use cam_gen::plan::Plan;
use std::f64::consts::TAU;
use std::sync::Arc;

/// Small random number generator, so that every run tests the same cams.
struct Dice(u64);

impl Dice {
    fn unit(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (self.0 >> 40) as f64 / (1u64 << 24) as f64
    }
    fn within(&mut self, lo: f64, hi: f64) -> f64 {
        ((lo + (hi - lo) * self.unit()) * 100.0).round() / 100.0
    }
    fn yes(&mut self, share: f64) -> bool {
        self.unit() < share
    }
    fn of<T: Copy>(&mut self, all: &[T]) -> T {
        all[(self.unit() * all.len() as f64) as usize]
    }
}

fn random(d: &mut Dice) -> CamSpec {
    let mut s = d.of(&Example::ALL).spec();
    let n = 2 + (d.unit() * 5.0) as usize;
    let mut left = 360.0;
    s.motion.segments = (0..n)
        .map(|i| {
            let angle = if i + 1 == n { left } else { d.within(0.5, 1.4) * 360.0 / n as f64 * 0.8 };
            let angle = (angle * 100.0).round() / 100.0;
            left = ((left - angle) * 100.0).round() / 100.0;
            Segment { angle, to: d.within(2.0, 20.0), law: d.of(&Law::ALL) }
        })
        .collect();
    s.motion.segments[n - 1].to = 0.0;
    if n > 2 && d.yes(0.5) {
        s.motion.segments[1].to = s.motion.segments[0].to;
    }
    if d.yes(0.4) {
        let n = 2 + (d.unit() * 6.0) as usize;
        let first = if d.yes(0.5) { 0.0 } else { d.within(0.0, 20.0) };
        let points = (0..n).map(|i| DiagramPoint {
            angle: first + ((i as f64 + 0.6 * d.unit() * (i > 0) as u8 as f64) * 330.0 / n as f64 * 10.0).round() / 10.0,
            position: if i % 2 == 0 && d.yes(0.5) { 0.0 } else { d.within(0.0, 20.0) },
            line: d.of(&[LineKind::Straight, LineKind::Curve, LineKind::Law]),
            law: d.of(&Law::ALL),
            rounding: if d.yes(0.2) { d.within(1.0, 40.0) } else { 0.0 },
        });
        s.motion.diagram.points = points.collect();
        s.motion.diagram.rounding = d.within(2.0, 30.0);
        s.motion.source = MotionSource::Diagram;
    }
    if s.cam.cycle() == Cycle::Half {
        let top = s.motion.segments.iter().map(|m| m.to).fold(0.0, f64::max);
        s.motion.segments.iter_mut().for_each(|m| m.angle *= 0.5);
        s.motion.segments[n - 1].to = top;
        s.motion.diagram.points.iter_mut().for_each(|p| p.angle *= 0.5);
    }
    s.motion.direction = d.of(&[Turn::Ccw, Turn::Cw]);
    s.follower.roller_diameter = d.within(6.0, 26.0);
    s.follower.offset = if d.yes(0.4) && s.cam != CamKind::Constant { d.within(-8.0, 8.0) } else { 0.0 };
    s.follower.pivot_side = d.of(&[HandSide::Left, HandSide::Right]);
    s.follower.arm_length = d.within(60.0, 120.0);
    s.body.clearance = d.of(&[0.0, 0.05, 0.1]);
    s.body.thickness = d.within(8.0, 30.0);
    s.bore.shape = d.of(&BoreShape::ALL);
    s.bore.size = d.within(5.0, 20.0);
    s.bore.angle = d.within(0.0, 90.0);
    for hub in [&mut s.hub_left, &mut s.hub_right] {
        *hub = Hub { enabled: d.yes(0.3), diameter: 32.0, length: d.within(2.0, 15.0) };
    }
    s.bolts.enabled = (!s.cam.is_spatial() || s.cam == CamKind::End) && d.yes(0.3);
    if s.cam == CamKind::Index {
        // the turret only goes on
        let mut to = 0.0;
        for m in &mut s.motion.segments {
            to += if d.yes(0.5) { m.to + 1.0 } else { 0.0 };
            m.to = to;
        }
        let last = s.motion.segments.len() - 1;
        s.motion.segments[last].to += 5.0;
        s.motion.source = MotionSource::Segments;
        s.body.stations = d.of(&[4, 5, 6, 8, 10, 12, 16, 24]);
        s.follower.arm_length = if d.yes(0.5) { 0.0 } else { s.follower.arm_length };
    }
    if s.cam == CamKind::Cone {
        s.body.cone_angle = d.within(5.0, 60.0);
    }
    if s.oscillating() && s.cam == CamKind::Barrel && d.yes(0.5) {
        s.body.conjugate = true;
        s.body.conjugate_form = d.of(&ConjugateForm::ALL);
    }
    if matches!(s.cam, CamKind::Cone | CamKind::Sphere) && d.yes(0.5) {
        s.body.conjugate = true;
        s.body.conjugate_form = d.of(&ConjugateForm::ALL);
    }
    s
}

/// Smallest distance of the corners of a mesh from a cylinder that begins at `at`.
fn room(points: &[V3], at: V3, axis: V3, length: f64, r: f64) -> f64 {
    let along = |p: &V3| (*p - at).dot(axis);
    let inside = points.iter().filter(|p| (-1e-9..=length + 1e-9).contains(&along(p)));
    inside.map(|p| (*p - at - axis * along(p)).norm() - r).fold(f64::MAX, f64::min)
}

/// Builds the cam and lets its follower run around it.
fn verify(spec: &CamSpec, plan: Plan, what: &str) {
    let plan = Arc::new(plan);
    let m = Model::build(plan.clone(), None).unwrap_or_else(|e| panic!("{e}\n{what}"));
    for p in &m.parts {
        assert_eq!(p.mesh.open_edges(), 0, "{} {what}", p.name);
        assert!(p.mesh.volume() > 0.0, "{} {what}", p.name);
    }
    let points: Vec<V3> = m.parts[0].mesh.faces.iter().flat_map(|f| f.pts.iter().copied()).collect();
    let small = plan.step();
    let turned = |k: usize| {
        let places = m.places(TAU * k as f64 / 24.0);
        // back into the frame of the cam
        let (rot, by) = (-places[0].rot, v3(places[0].x, places[0].y, places[0].z));
        (places, move |p: V3| (p - by).rot_z(rot))
    };
    for (i, part) in m.parts.iter().enumerate().filter(|(_, p)| p.name.starts_with("roller")) {
        let r = small.filter(|_| part.name == "roller_b").map_or(plan.dims.roller, |s| s.roller);
        for k in 0..24 {
            let (places, turn) = turned(k);
            let (at, axis) = (turn(places[i].apply(V3::ZERO)), places[i].apply_dir(v3(0.0, 0.0, 1.0)).rot_z(-places[0].rot));
            let free = room(&points, at, axis, plan.dims.roller_width, r);
            assert!(free > -0.03, "{} at {}°: {free}\n{what}", part.name, 15 * k);
        }
    }
    if spec.follower.tip == Tip::Flat {
        // the cam touches the face from below, and that on its other side from above
        let i = m.parts.iter().position(|p| ["follower", "frame", "shoe"].contains(&p.name)).unwrap();
        // between two corners of the mesh it does not touch
        let off = m.tolerance + 0.003;
        let face = if plan.dims.pivot > 0.0 { -spec.follower.offset } else { 0.0 };
        for k in 0..24 {
            let places = m.places(TAU * k as f64 / 24.0);
            let [cam, face_at] = [places[0], places[i]];
            let y = |p: &V3| (cam.apply(*p) - v3(face_at.x, face_at.y, 0.0)).rot_z(-face_at.rot).y;
            let (low, high) = points.iter().map(y).fold((f64::MAX, f64::MIN), |r, y| (r.0.min(y), r.1.max(y)));
            assert!((high - face).abs() < off, "face at {}°: {high} {face}\n{what}", 15 * k);
            let play = low + plan.dims.twin;
            assert!(plan.dims.twin == 0.0 || (play - spec.body.clearance).abs() < off, "frame at {}°: {play}\n{what}", 15 * k);
        }
    }
    if spec.follower.tip == Tip::Knife {
        // the edge is on the outline, whose corners are close to each other
        for k in 0..24 {
            let (places, turn) = turned(k);
            let at = turn(places[1].apply(V3::ZERO));
            let off = if plan.dims.travel > 0.0 {
                // on straight parts there are no corners
                let s = plan.sample_at(TAU * k as f64 / 24.0);
                (at - s.touch - v3(0.0, 0.0, at.z)).norm()
            } else {
                points.iter().map(|p| (p.x - at.x).hypot(p.y - at.y)).fold(f64::MAX, f64::min)
            };
            assert!(off < 0.05 * plan.dims.largest, "knife at {}°: {off}\n{what}", 15 * k);
        }
    }
}

fn check(numbers: std::ops::Range<u64>) {
    let (mut built, mut kinds) = (0, std::collections::HashSet::new());
    for seed in numbers.clone() {
        let mut spec = random(&mut Dice(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15)));
        if spec.cam == CamKind::Plate && seed % 5 == 0 {
            spec.follower.tip = Tip::Knife;
        }
        if spec.follower.movement == Movement::Oscillating && spec.follower.tip == Tip::Flat {
            spec.follower.offset *= 2.0;
        }
        let Ok(plan) = Plan::new(&spec) else { continue };
        built += 1;
        kinds.insert((spec.cam, spec.follower.tip, spec.oscillating(), spec.stepped(), spec.ridged(), spec.motion.source == MotionSource::Diagram));
        verify(&spec, plan, &format!("{seed}: {}", serde_json::to_string(&spec).unwrap()));
    }
    assert!(built as f64 > 0.4 * (numbers.end - numbers.start) as f64, "only {built} cams were possible");
    println!("{built} cams, kinds {kinds:?}");
}

/// Every cam with every follower that exists.
fn all_types() -> Vec<(String, CamSpec)> {
    let mut all = Vec::new();
    for cam in CamKind::ALL {
        for movement in Movement::ALL {
            for tip in Tip::ALL {
                for form in [None, Some(ConjugateForm::Stepped), Some(ConjugateForm::Ridge)] {
                    let example = match (cam, form) {
                        (CamKind::Plate, None) => Example::PlateRoller,
                        (CamKind::Conjugate, None) => Example::Conjugate,
                        (CamKind::Constant, None) => Example::ConstantBreadth,
                        (CamKind::Linear, None) => Example::Linear,
                        (CamKind::Groove, None) => Example::Groove,
                        (CamKind::Groove, Some(ConjugateForm::Stepped)) => Example::GrooveConjugate,
                        (CamKind::Groove, Some(ConjugateForm::Ridge)) => Example::GrooveRidge,
                        (CamKind::Barrel, None) => Example::Barrel,
                        (CamKind::Barrel, Some(ConjugateForm::Stepped)) => Example::BarrelConjugate,
                        (CamKind::Barrel, Some(ConjugateForm::Ridge)) => Example::BarrelRidge,
                        (CamKind::End, None) => Example::End,
                        (CamKind::Cone, _) => Example::Cone,
                        (CamKind::Sphere, _) => Example::Sphere,
                        // two forms of its own
                        (CamKind::Index, None) => Example::IndexCylindrical,
                        (CamKind::Index, Some(ConjugateForm::Ridge)) => Example::IndexGloboidal,
                        _ => continue,
                    };
                    let swings = movement == Movement::Oscillating;
                    let possible = match cam {
                        CamKind::Plate => true,
                        CamKind::Constant => tip != Tip::Knife && !swings,
                        CamKind::Linear => tip != Tip::Flat && !swings,
                        CamKind::Cone => tip == Tip::Roller && !swings,
                        CamKind::Sphere | CamKind::Index => tip == Tip::Roller && swings,
                        CamKind::Conjugate | CamKind::Groove | CamKind::Barrel | CamKind::End => tip == Tip::Roller,
                    };
                    if !possible {
                        continue;
                    }
                    let mut s = example.spec();
                    (s.follower.movement, s.follower.tip) = (movement, tip);
                    if let (CamKind::Cone | CamKind::Sphere, Some(form)) = (cam, form) {
                        (s.body.conjugate, s.body.conjugate_form) = (true, form);
                    }
                    all.push((format!("{cam:?} {movement:?} {tip:?} {form:?}"), s));
                }
            }
        }
    }
    all
}

/// A motion can be drawn for every type of cam and follower, whatever lines it is made of.
#[test]
fn every_type_can_be_drawn() {
    use LineKind::{Curve, Law as Rest, Straight};
    let drawings: [&[(f64, f64, LineKind)]; 6] = [
        &[(0.0, 0.0, Straight), (120.0, 15.0, Straight), (180.0, 15.0, Straight), (300.0, 0.0, Straight)],
        &[(0.0, 0.0, Straight), (180.0, 15.0, Straight)],
        &[(0.0, 0.0, Curve), (60.0, 8.0, Curve), (120.0, 4.0, Curve), (180.0, 14.0, Curve), (240.0, 6.0, Curve), (300.0, 10.0, Curve)],
        &[(10.0, 3.0, Curve), (70.0, 12.0, Curve), (130.0, 9.0, Straight), (170.0, 9.0, Rest), (260.0, 1.0, Straight), (300.0, 4.0, Straight)],
        &[(0.0, 0.0, Straight), (60.0, 0.0, Straight), (90.0, 15.0, Straight), (200.0, 15.0, Straight), (230.0, 0.0, Straight)],
        &[(0.0, 0.0, Straight), (40.0, 0.0, Straight), (110.0, 10.0, Straight), (150.0, 10.0, Curve), (190.0, 16.0, Curve), (235.0, 12.0, Curve), (300.0, 0.0, Straight)],
    ];
    let types = all_types();
    assert_eq!(types.len(), 34, "{:?}", types.iter().map(|t| &t.0).collect::<Vec<_>>());
    std::thread::scope(|scope| {
        for drawing in drawings {
            let types = &types;
            scope.spawn(move || {
                for (name, spec) in types {
                    for direction in [Turn::Ccw, Turn::Cw] {
                        let mut spec = spec.clone();
                        spec.motion.source = MotionSource::Diagram;
                        spec.motion.direction = direction;
                        spec.motion.diagram.points = drawing.iter().map(|&(angle, position, line)| DiagramPoint { angle, position, line, law: Law::default(), rounding: 0.0 }).collect();
                        if spec.oscillating() && spec.follower.tip == Tip::Flat {
                            // it cannot turn faster
                            spec.motion.diagram.points.iter_mut().for_each(|p| p.position *= 0.4);
                        }
                        if spec.cam.cycle() == Cycle::Half {
                            spec.motion.diagram.points.iter_mut().for_each(|p| p.angle *= 0.5);
                        }
                        if spec.cam == CamKind::Index {
                            // the turret never goes back: every point is higher than the one before
                            let mut to = 0.0;
                            for (i, p) in spec.motion.diagram.points.iter_mut().enumerate() {
                                to += if i == 0 { 0.0 } else if p.position < 1.0 { 0.0 } else { p.position + 5.0 };
                                (p.position, p.line) = (to, if p.line == Curve { Rest } else { p.line });
                            }
                        }
                        let what = format!("{name} {direction:?} {drawing:?}");
                        let plan = Plan::new(&spec).unwrap_or_else(|e| panic!("{e}\n{what}"));
                        verify(&spec, plan, &what);
                    }
                }
            });
        }
    });
}

#[test]
fn random_cams_1() {
    check(0..150);
}

#[test]
fn random_cams_2() {
    check(150..300);
}

#[test]
fn random_cams_3() {
    check(300..450);
}

#[test]
fn random_cams_4() {
    check(450..600);
}
