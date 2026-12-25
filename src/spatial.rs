//! What cams have in common whose follower moves along or across their axis: the surfaces of revolution around which its rollers
//! run, and the ways on which the axes of these rollers move.
//!
//! Frame of the machine: the axis of the cam is Z, and the follower stands on the side of +Y.

use crate::brep::{Curve, Surface};
use crate::geom::*;

/// Surfaces of revolution around Z that lie inside each other. Their `level` grows towards the outside; places along their side are
/// told by `along`, which grows upwards.
#[derive(Clone, Copy, Debug)]
pub enum Body {
    /// Level: radius. Along: height.
    Cylinder,
    /// Narrower at the top. `angle`: between its side and its axis. Level: distance from the axis at a right angle to the side.
    /// Along: distance on the side.
    Cone { angle: f64 },
    /// Middle on the axis at the height `z`. Level: radius. Along: angle above the equator.
    Sphere { z: f64 },
    /// Hollow around the axis of a turret, which crosses that of the cam at the distance `c` and the height `z`. Level: `c` minus the
    /// distance from that axis. Along: angle around it.
    Globoid { c: f64, z: f64 },
}

impl Body {
    pub fn level(&self, q: V3) -> f64 {
        let r = q.xy_norm();
        match *self {
            Body::Cylinder => r,
            Body::Cone { angle } => r * angle.cos() + q.z * angle.sin(),
            Body::Sphere { z } => r.hypot(q.z - z),
            Body::Globoid { c, z } => c - (c - r).hypot(q.z - z),
        }
    }

    pub fn along(&self, q: V3) -> f64 {
        let r = q.xy_norm();
        match *self {
            Body::Cylinder => q.z,
            Body::Cone { angle } => q.z * angle.cos() - r * angle.sin(),
            Body::Sphere { z } => (q.z - z).atan2(r),
            Body::Globoid { c, z } => (q.z - z).atan2(c - r),
        }
    }

    /// Radius and height of a place.
    fn place(&self, level: f64, along: f64) -> [f64; 2] {
        let (sin, cos) = along.sin_cos();
        match *self {
            Body::Cylinder => [level, along],
            Body::Cone { angle } => [level * angle.cos() - along * angle.sin(), level * angle.sin() + along * angle.cos()],
            Body::Sphere { z } => [level * cos, z + level * sin],
            Body::Globoid { c, z } => [c - (c - level) * cos, z + (c - level) * sin],
        }
    }

    /// Point in the direction `angle` around the axis.
    pub fn point(&self, level: f64, along: f64, angle: f64) -> V3 {
        let [r, z] = self.place(level, along);
        v2(angle.cos(), angle.sin()) * r + V3::Z * z
    }

    /// Radius at a height; NaN where the surface has ended.
    pub fn radius(&self, level: f64, height: f64) -> f64 {
        match *self {
            Body::Cylinder => level,
            Body::Cone { angle } => (level - height * angle.sin()) / angle.cos(),
            Body::Sphere { z } => (level * level - (height - z).powi(2)).sqrt(),
            Body::Globoid { c, z } => c - ((c - level).powi(2) - (height - z).powi(2)).sqrt(),
        }
    }

    /// Radius of the side as seen from the front; infinite if it is straight.
    pub fn bow(&self, level: f64) -> f64 {
        match *self {
            Body::Cylinder | Body::Cone { .. } => f64::INFINITY,
            Body::Sphere { .. } => level,
            Body::Globoid { c, .. } => c - level,
        }
    }

    /// The surface, and whether its normal points away from the axis.
    pub fn surface(&self, level: f64) -> (Surface, bool) {
        let (axis, xdir) = (V3::Z, V3::X);
        match *self {
            Body::Cylinder => (Surface::Cylinder { origin: V3::ZERO, axis, xdir, radius: level }, true),
            Body::Cone { angle } => (Surface::Cone { origin: V3::ZERO, axis: -axis, xdir, radius: level / angle.cos(), half_angle: angle }, true),
            Body::Sphere { z } => (Surface::Sphere { origin: axis * z, axis, xdir, radius: level }, true),
            Body::Globoid { c, z } => (Surface::Torus { origin: axis * z, axis, xdir, major: c, minor: c - level }, false),
        }
    }

    /// Line along the side between two places in the same direction from the axis.
    pub fn side(&self, level: f64, angle: f64, upwards: bool) -> Curve {
        let out = v2(angle.cos(), angle.sin());
        let (z, from, out) = match *self {
            Body::Cylinder | Body::Cone { .. } => return Curve::Line,
            Body::Sphere { z } => (z, 0.0, out),
            Body::Globoid { c, z } => (z, c, -out),
        };
        let axis = out.cross(V3::Z) * if upwards { 1.0 } else { -1.0 };
        let center = v2(angle.cos(), angle.sin()) * from + V3::Z * z;
        Curve::Circle { center, axis, xdir: out, radius: self.bow(level) }
    }
}

/// How the axis of a roller moves.
#[derive(Clone, Copy, Debug)]
pub enum Way {
    Slide(V3),
    /// Around a line through a point.
    Swing { pivot: V3, hinge: V3 },
}

/// The axis of a roller in the lowest position, which points away from the cam, and its way.
#[derive(Clone, Copy, Debug)]
pub struct Ride {
    pub start: V3,
    pub axis: V3,
    pub way: Way,
}

/// The axis of a roller at one position: the point at the distance h from its start, its derivatives by the position.
#[derive(Clone, Copy, Debug)]
pub struct Pose {
    pub start: V3,
    pub axis: V3,
    first: [V3; 2],
    second: [V3; 2],
}

impl Pose {
    pub fn point(&self, h: f64) -> V3 {
        self.start + self.axis * h
    }
    /// Derivatives of the point by the position.
    pub fn way(&self, h: f64) -> V3 {
        self.first[0] + self.first[1] * h
    }
    fn bend(&self, h: f64) -> V3 {
        self.second[0] + self.second[1] * h
    }
    /// Direction in which the axis turns.
    fn turns(&self) -> V3 {
        self.first[1]
    }
}

/// Where a roller touches the side of a groove, for `v` and `a`, the first two derivatives of the position by the cam angle.
pub struct Contact {
    /// Normal of the side towards higher positions.
    pub normal: V3,
    /// Between this normal and the way of the roller.
    pub pressure_angle: f64,
    /// Curvature of the side across the roller, positive if it is hollow for one that touches it from above; and its twist.
    pub curvature: f64,
    pub twist: f64,
}

/// Turns `p` around the direction `k` (length 1).
pub fn turned(p: V3, k: V3, angle: f64) -> V3 {
    let (sin, cos) = angle.sin_cos();
    p * cos + k.cross(p) * sin + k * (k.dot(p) * (1.0 - cos))
}

impl Ride {
    pub fn pose(&self, s: f64) -> Pose {
        match self.way {
            Way::Slide(way) => Pose { start: self.start + way * s, axis: self.axis, first: [way, V3::ZERO], second: [V3::ZERO; 2] },
            Way::Swing { pivot, hinge } => {
                let (arm, axis) = (turned(self.start - pivot, hinge, s), turned(self.axis, hinge, s));
                let first = [hinge.cross(arm), hinge.cross(axis)];
                Pose { start: pivot + arm, axis, first, second: first.map(|f| hinge.cross(f)) }
            }
        }
    }

    /// Whether this is a roller at a right angle to the axis of the cam, which it follows.
    pub fn is_plain(&self) -> bool {
        matches!(self.way, Way::Slide(V3::Z)) && self.axis == V3::Y && self.start.x == 0.0 && self.start.y == 0.0
    }
}

/// Velocity of a point of the roller, seen from the cam that turns by `turn` radians per radian of the cam angle.
fn velocity(pose: &Pose, h: f64, v: f64, turn: f64) -> V3 {
    pose.way(h) * v - V3::Z.cross(pose.point(h)) * turn
}

/// Direction towards higher positions in which a roller touches the cam at the distance `h`.
fn normal(pose: &Pose, h: f64, v: f64, turn: f64) -> V3 {
    pose.axis.cross(velocity(pose, h, v, turn) * -turn).normalized()
}

/// Point of the machine where a roller with the radius `w` touches the upper (`side` = 1) or lower (-1) wall at a level of the body.
pub fn touch(body: &Body, pose: &Pose, v: f64, turn: f64, level: f64, side: f64, w: f64) -> V3 {
    let at = |h: f64| pose.point(h) + normal(pose, h, v, turn) * (side * w);
    let off = |h: f64| body.level(at(h)) - level;
    let (mut a, mut fa) = (level, off(level));
    let mut b = level - fa;
    for _ in 0..12 {
        let fb = off(b);
        if fb.abs() < 1e-13 * level.max(1.0) || fb == fa {
            break;
        }
        let next = b - fb * (b - a) / (fb - fa);
        (a, fa, b) = (b, fb, next);
    }
    at(b)
}

/// The side of a groove at the distance `h`.
pub fn contact(pose: &Pose, h: f64, [_, v, a, _]: [f64; 4], turn: f64) -> Contact {
    let (m, way, axis) = (pose.point(h), pose.way(h), pose.axis);
    let relative = velocity(pose, h, v, turn);
    let n = normal(pose, h, v, turn);
    let around = |p: V3| V3::Z.cross(p) * turn;
    let bent = pose.bend(h) * (v * v) + way * a - around(way) * (2.0 * v) + around(around(m));
    let turning = pose.turns() * v - around(axis);
    let along = relative.dot(axis);
    let across = (relative - axis * along).norm();
    Contact {
        normal: n,
        pressure_angle: (n.dot(way) / way.norm()).clamp(-1.0, 1.0).acos(),
        curvature: (bent.dot(n) - 2.0 * along * turning.dot(n)) / (across * across),
        twist: turning.dot(n) / across,
    }
}

impl Contact {
    /// Largest radius of a roller that leaves no edge on either side of the groove.
    pub fn room(&self) -> f64 {
        let half = 0.5 * self.curvature.abs();
        1.0 / (half + half.hypot(self.twist))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    #[test]
    fn surfaces_are_consistent() {
        for (body, level) in [
            (Body::Cylinder, 30.0),
            (Body::Cone { angle: 0.6 }, 40.0),
            (Body::Sphere { z: 25.0 }, 40.0),
            (Body::Globoid { c: 90.0, z: 30.0 }, 35.0),
        ] {
            for along in [-0.4, 0.0, 0.3] {
                let q = body.point(level, along, 1.0);
                assert!((body.level(q) - level).abs() < 1e-12 && (body.along(q) - along).abs() < 1e-12, "{body:?}");
                assert!((body.radius(level, q.z) - q.xy_norm()).abs() < 1e-12, "{body:?}");
                // the surface as it is written into files
                let off = match body.surface(level).0 {
                    Surface::Cylinder { radius, .. } => q.xy_norm() - radius,
                    Surface::Cone { origin, axis, radius, half_angle, .. } => q.xy_norm() - radius - (q - origin).dot(axis) * half_angle.tan(),
                    Surface::Sphere { origin, radius, .. } => q.dist(origin) - radius,
                    Surface::Torus { origin, major, minor, .. } => (q.xy_norm() - major).hypot(q.z - origin.z) - minor,
                    _ => panic!(),
                };
                assert!(off.abs() < 1e-12, "{body:?} {off}");
                if let Curve::Circle { center, axis, xdir, radius } = body.side(level, 1.0, true) {
                    let on = center + (xdir * along.cos() + axis.cross(xdir) * along.sin()) * radius;
                    assert!(on.dist(q) < 1e-12, "{body:?} {on:?} {q:?}");
                }
            }
        }
    }

    /// The formulas for the contact against the motion itself: the relative velocity lies in the side, and the curvature is that of the
    /// way of the roller.
    #[test]
    fn contact_against_the_motion() {
        let cone = 0.5f64;
        let rides = [
            Ride { start: V3::Z * 20.0, axis: V3::Y, way: Way::Slide(V3::Z) },
            Ride { start: V3::ZERO, axis: v3(0.0, cone.cos(), cone.sin()), way: Way::Slide(v3(0.0, -cone.sin(), cone.cos())) },
            Ride { start: v3(3.0, 0.0, 10.0), axis: V3::Y, way: Way::Swing { pivot: v3(-80.0, 0.0, 20.0), hinge: -V3::Y } },
            Ride { start: V3::Z * 25.0, axis: turned(V3::Y, V3::X, -0.2), way: Way::Swing { pivot: V3::Z * 25.0, hinge: V3::X } },
            Ride { start: v3(0.0, 90.0, 30.0) - turned(V3::Y, -V3::X, 0.3) * 90.0, axis: turned(V3::Y, -V3::X, 0.3), way: Way::Swing { pivot: v3(0.0, 90.0, 30.0), hinge: -V3::X } },
        ];
        for ride in rides {
            // millimeters or radians
            let k = if matches!(ride.way, Way::Slide(_)) { 10.0 } else { 0.2 };
            let s = |o: f64| [k * (1.0 + o.sin()), k * o.cos(), -k * o.sin(), -k * o.cos()];
            for turn in [1.0, -1.0] {
                for o in [0.1, 0.9, 2.5, 4.0] {
                    let h = 35.0;
                    let on_cam = |o: f64, h: f64| ride.pose(s(o)[0]).point(h).rot_z(-turn * o);
                    let c = contact(&ride.pose(s(o)[0]), h, s(o), turn);
                    let n = c.normal.rot_z(-turn * o);
                    let e = 1e-4;
                    let d = (on_cam(o + e, h) - on_cam(o - e, h)) / (2.0 * e);
                    let axis = on_cam(o, h + 1.0) - on_cam(o, h);
                    assert!(d.dot(n).abs() < 1e-5 && axis.dot(n).abs() < 1e-12, "{ride:?} {}", d.dot(n));
                    // on the side of higher positions
                    let up = ride.pose(s(o)[0] + 1e-3 * k).point(h).rot_z(-turn * o) - on_cam(o, h);
                    assert!(up.dot(n) > 0.0 && c.pressure_angle < 0.5 * PI, "{ride:?} {turn}");
                    // points around the contact line, at the same distance across it
                    let (across, lean) = (d - axis * d.dot(axis), d.dot(axis));
                    let second = (on_cam(o + e, h - lean * e) + on_cam(o - e, h + lean * e) - on_cam(o, h) * 2.0) / (e * e);
                    let curvature = second.dot(n) / across.norm().powi(2);
                    assert!((curvature - c.curvature).abs() < 1e-5 + 1e-3 * c.curvature.abs(), "{ride:?} {curvature} {}", c.curvature);
                }
            }
        }
    }

    #[test]
    fn rollers_touch_at_the_level() {
        let body = Body::Globoid { c: 90.0, z: 30.0 };
        let pivot = v3(0.0, 90.0, 30.0);
        let ride = Ride { start: pivot - V3::Y * 90.0, axis: V3::Y, way: Way::Swing { pivot, hinge: -V3::X } };
        for (s, v) in [(0.0, 0.0), (0.2, 0.5), (-0.3, 0.9)] {
            let pose = ride.pose(s);
            for side in [-1.0, 1.0] {
                let q = touch(&body, &pose, v, 1.0, 35.0, side, 8.0);
                assert!((body.level(q) - 35.0).abs() < 1e-11);
                let h = (q - pose.start).dot(pose.axis);
                assert!((q.dist(pose.point(h)) - 8.0).abs() < 1e-11);
            }
        }
    }
}
