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
    s.motion.direction = d.of(&[Turn::Ccw, Turn::Cw]);
    s.follower.roller_diameter = d.within(6.0, 26.0);
    s.follower.offset = if d.yes(0.4) { d.within(-8.0, 8.0) } else { 0.0 };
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
    s.bolts.enabled = s.cam != CamKind::Barrel && d.yes(0.3);
    s
}

/// Smallest distance of the corners of a mesh from a cylinder that begins at `at`.
fn room(points: &[V3], at: V3, axis: V3, length: f64, r: f64) -> f64 {
    let along = |p: &V3| (*p - at).dot(axis);
    let inside = points.iter().filter(|p| (-1e-9..=length + 1e-9).contains(&along(p)));
    inside.map(|p| (*p - at - axis * along(p)).norm() - r).fold(f64::MAX, f64::min)
}

fn check(numbers: std::ops::Range<u64>) {
    let (mut built, mut kinds) = (0, std::collections::HashSet::new());
    for seed in numbers.clone() {
        let spec = random(&mut Dice(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15)));
        let Ok(plan) = Plan::new(&spec) else { continue };
        let (plan, what) = (Arc::new(plan), || format!("{seed}: {}", serde_json::to_string(&spec).unwrap()));
        let m = Model::build(plan.clone(), None).unwrap_or_else(|e| panic!("{e}\n{}", what()));
        for p in &m.parts {
            assert_eq!(p.mesh.open_edges(), 0, "{} {}", p.name, what());
            assert!(p.mesh.volume() > 0.0, "{} {}", p.name, what());
        }
        built += 1;
        kinds.insert((spec.cam, spec.oscillating(), spec.stepped(), spec.ridged(), spec.motion.source == MotionSource::Diagram));
        if spec.follower.tip != Tip::Roller {
            continue;
        }
        let points: Vec<V3> = m.parts[0].mesh.faces.iter().flat_map(|f| f.pts.iter().copied()).collect();
        let small = plan.step();
        for (i, part) in m.parts.iter().enumerate().filter(|(_, p)| p.name.starts_with("roller")) {
            let r = small.filter(|_| part.name == "roller_b").map_or(plan.dims.roller, |s| s.roller);
            for k in 0..24 {
                let places = m.places(TAU * k as f64 / 24.0);
                // back into the frame of the cam
                let turn = |p: V3| p.rot_z(-places[0].rot);
                let (at, axis) = (turn(places[i].apply(V3::ZERO)), turn(places[i].apply_dir(v3(0.0, 0.0, 1.0))));
                let free = room(&points, at, axis, plan.dims.roller_width, r);
                assert!(free > -0.03, "{} at {}°: {free}\n{}", part.name, 15 * k, what());
            }
        }
    }
    assert!(built as f64 > 0.4 * (numbers.end - numbers.start) as f64, "only {built} cams were possible");
    println!("{built} cams, kinds {kinds:?}");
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
