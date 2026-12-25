//! Where the follower of a plate or groove cam is and what it leaves of the cam.
//!
//! Everything is calculated in the frame of the machine: the axis of the cam is Z and the follower stands above it (+Y). Seen from
//! the cam the follower goes around it in the opposite direction; [`Drive::to_cam`] turns points into the frame of the cam.

use crate::geom::*;
use crate::motion::{Jet, Piece};
use crate::params::HandSide;

/// How the follower is guided.
#[derive(Clone, Copy, Debug)]
pub enum Guide {
    /// The middle of the roller moves parallel to Y at the distance `x` from it, `y0` is its lowest position.
    Line { x: f64, y0: f64 },
    /// The middle of the roller moves on a circle around the pivot. `start`: direction of the arm in the lowest position [rad],
    /// `sense`: +1 if it lifts counter-clockwise.
    Arm { pivot: V3, length: f64, start: f64, sense: f64 },
    /// A flat face parallel to X, at the height `y0` in the lowest position.
    Face { y0: f64 },
    /// A flat face that turns around the pivot, `offset` away from it on the side of the cam. In the lowest position it is parallel to X
    /// and touches the cam above its axis. `sense`: +1 if the pivot is on the left, so that it lifts counter-clockwise.
    Tilt { pivot: V3, offset: f64, sense: f64 },
}

/// A cam that slides along X instead of turning.
#[derive(Clone, Copy, Debug)]
pub struct Slide {
    /// Way of the cam [mm] while the motion goes on by one radian.
    pub per: f64,
    /// Distance from the way of the follower to the edge of the cam, and what the plate is longer than the motion at each end.
    pub half: f64,
    pub margin: f64,
}

impl Guide {
    pub fn is_flat(&self) -> bool {
        matches!(self, Guide::Face { .. } | Guide::Tilt { .. })
    }

    /// Arm whose roller stands right above the axis, at the distance `prime`, in its lowest position.
    pub fn arm(prime: f64, length: f64, distance: f64, side: HandSide) -> Option<Guide> {
        let cos = (distance * distance + prime * prime - length * length) / (2.0 * distance * prime);
        if !(cos.abs() < 1.0) {
            return None;
        }
        let sense = if side == HandSide::Left { 1.0 } else { -1.0 };
        let pivot = v2(-sense * (1.0 - cos * cos).sqrt(), cos) * distance;
        Some(Guide::Arm { pivot, length, start: (v2(0.0, prime) - pivot).angle(), sense })
    }

    /// The second roller of a conjugate cam, on the other side of the axis and fixed to the first one. `spacing`: distance between the
    /// rollers [mm] or angle between the arms [rad]; 0 = so that it comes as close to the axis as the first one. Returns the guide and
    /// the spacing.
    pub fn opposite(self, lift: f64, spacing: f64) -> (Guide, f64) {
        match self {
            Guide::Line { x, y0 } => {
                let d = if spacing > 0.0 { spacing } else { 2.0 * y0 + lift };
                (Guide::Line { x, y0: y0 - d }, d)
            }
            Guide::Arm { pivot, length, start, sense } => {
                // angle between the first arm and the line to the axis
                let lowest = (sense * (start - (-pivot).angle())).rem_euclid(std::f64::consts::TAU);
                let d = if spacing > 0.0 { spacing } else { 2.0 * lowest + lift };
                (Guide::Arm { pivot, length, start: start - sense * d, sense }, d)
            }
            Guide::Face { .. } | Guide::Tilt { .. } => unreachable!("flat faces have no second roller"),
        }
    }
}

/// A guide together with the direction of the cam.
#[derive(Clone, Copy, Debug)]
pub struct Drive {
    pub guide: Guide,
    /// +1 if the cam turns counter-clockwise.
    pub turn: f64,
    /// Whether the cam pushes the follower back instead of lifting it: the second roller of a conjugate cam.
    pub back: bool,
    pub slide: Option<Slide>,
}

/// The follower at one angle of the cam.
#[derive(Clone, Copy, Debug)]
pub struct State {
    /// Middle of the roller, tip of the knife, or the point where a flat face touches the cam.
    pub p: V3,
    /// Direction from the cam to the follower where they touch.
    pub normal: V3,
    /// Direction in which the cam moves the follower there.
    pub rises: V3,
    /// Curvature of the way of `p` on the cam [1/mm], positive where it is convex; for a flat face that of the cam itself.
    pub curvature: f64,
}

impl State {
    /// Angle between the push of the cam and the way of the follower [rad].
    pub fn pressure_angle(&self) -> f64 {
        let across = self.normal.x * self.rises.y - self.normal.y * self.rises.x;
        across.atan2(self.normal.dot(self.rises)).abs()
    }
}

fn left_of(v: V3) -> V3 {
    v2(-v.y, v.x)
}

impl Drive {
    pub fn new(guide: Guide, turn: f64) -> Drive {
        Drive { guide, turn, back: false, slide: None }
    }

    pub fn state(&self, [s, v, a, _]: Jet) -> State {
        let o = self.turn;
        // position, velocity and acceleration by the angle of the cam
        let (p, dp, ddp, rises) = match self.guide {
            Guide::Face { y0 } => {
                let h = y0 + s;
                return State { p: v2(o * v, h), normal: V3::Y, rises: V3::Y, curvature: 1.0 / (h + a) };
            }
            Guide::Tilt { pivot, offset, sense } => {
                let (sin, cos) = (sense * s).sin_cos();
                // along the face away from the pivot, and away from the cam
                let (along, normal) = (v2(cos, sin) * sense, v2(-sin, cos));
                // how fast the face turns, seen from the cam
                let d = 1.0 - o * sense * v;
                let (foot, height) = (along.dot(pivot), normal.dot(pivot));
                if d < 0.05 {
                    // the face turns nearly as fast as the cam: nothing can touch it
                    return State { p: v2(0.0, height - offset), normal, rises: normal, curvature: -1.0 };
                }
                let arm = along * (-foot / d) - normal * offset;
                let radius = height - offset - (a * foot / (d * d) + v * v * height / d) / d;
                return State { p: pivot + arm, normal, rises: (left_of(arm) * sense).normalized(), curvature: 1.0 / radius };
            }
            Guide::Line { x, y0 } => (v2(x, y0 + s), V3::Y * v, V3::Y * a, V3::Y),
            Guide::Arm { pivot, length, start, sense } => {
                let (sin, cos) = (start + sense * s).sin_cos();
                let along = v2(cos, sin);
                let up = left_of(along) * sense;
                (pivot + along * length, up * (length * v), up * (length * a) - along * (length * v * v), up)
            }
        };
        // the same seen from the cam
        let (t, tt) = match self.slide {
            Some(c) => (dp + V3::X * (o * c.per), ddp),
            None => (dp - left_of(p) * o, ddp - left_of(dp) * (2.0 * o) - p),
        };
        let speed = t.norm();
        let normal = left_of(t) * (o / speed);
        State { p, normal, rises: if self.back { -rises } else { rises }, curvature: -o * (t.x * tt.y - t.y * tt.x) / speed.powi(3) }
    }

    /// A direction of the machine, or a point if the cam turns, in the frame of the cam, which has turned by `angle`.
    fn to_cam(self, p: V3, angle: f64) -> V3 {
        p.rot_z(-self.turn * angle)
    }

    /// A point of the machine in the frame of the cam.
    pub fn place(&self, p: V3, angle: f64) -> V3 {
        match self.slide {
            Some(c) => p + V3::X * (self.turn * c.per * angle),
            None => self.to_cam(p, angle),
        }
    }

    /// Point of the cam at the distance `away` from the middle of the roller, positive towards the outside.
    pub fn on_cam(&self, piece: &Piece, angle: f64, away: f64) -> V3 {
        let s = self.state(piece.jet(angle));
        self.place(s.p + s.normal * away, angle)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion::Course;
    use crate::params::{Example, Movement, Turn};

    /// The formulas agree with differences between neighboring points on the cam.
    #[test]
    fn normals_and_curvatures() {
        let arm = |side| Guide::arm(40.0, 80.0, 88.0, side).unwrap();
        let tilt = |sense: f64, offset: f64| Guide::Tilt { pivot: v2(-80.0 * sense, 40.0 + offset), offset, sense };
        for guide in [Guide::Line { x: 6.0, y0: 40.0 }, arm(HandSide::Left), arm(HandSide::Right), Guide::Face { y0: 60.0 }, tilt(1.0, 0.0), tilt(-1.0, 7.0), tilt(1.0, -5.0)] {
            for (turn, slide) in [(1.0, None), (-1.0, None), (1.0, Some(Slide { per: 60.0, half: 0.0, margin: 0.0 })), (-1.0, Some(Slide { per: 40.0, half: 0.0, margin: 0.0 }))] {
                if slide.is_some() && !matches!(guide, Guide::Line { .. }) {
                    continue;
                }
                let mut m = Example::PlateRoller.spec().motion;
                m.direction = Turn::Ccw;
                let unit = if matches!(guide, Guide::Arm { .. } | Guide::Tilt { .. }) { 1f64.to_radians() } else { 1.0 };
                let course = Course::new(&m, unit).unwrap();
                let drive = Drive { slide, ..Drive::new(guide, turn) };
                for piece in &course.pieces {
                    for i in 1..30 {
                        let (at, h) = (piece.at(i as f64 / 30.0), 1e-4);
                        let [a, b, c] = [at - h, at, at + h].map(|x| drive.on_cam(piece, x, 0.0));
                        let state = drive.state(piece.jet(at));
                        let normal = drive.to_cam(state.normal, at);
                        let t = (c - a) / (2.0 * h);
                        let normal = if slide.is_some() { state.normal } else { normal };
                        assert!(normal.dot(t.normalized()).abs() < 1e-6 && normal.dot(b) > 0.0 || slide.is_some() && normal.y > 0.0, "{guide:?}");
                        let tt = (c - b * 2.0 + a) / (h * h);
                        let k = -turn * (t.x * tt.y - t.y * tt.x) / t.norm().powi(3);
                        assert!((k - state.curvature).abs() < 2e-5, "{guide:?} {k} {}", state.curvature);
                    }
                }
            }
        }
    }

    #[test]
    fn an_arm_starts_above_the_axis_and_rises() {
        for side in [HandSide::Left, HandSide::Right] {
            let guide = Guide::arm(40.0, 80.0, 85.0, side).unwrap();
            let Guide::Arm { pivot, .. } = guide else { panic!() };
            assert_eq!(pivot.x < 0.0, side == HandSide::Left);
            let drive = Drive::new(guide, 1.0);
            assert!(drive.state([0.0; 4]).p.dist(v2(0.0, 40.0)) < 1e-12);
            assert!(drive.state([0.2, 0.0, 0.0, 0.0]).p.norm() > 45.0);
        }
        assert!(Guide::arm(10.0, 80.0, 100.0, HandSide::Left).is_none());
        assert_ne!(Movement::Translating, Movement::Oscillating);
    }

    /// Both rollers of a conjugate cam keep their distance and come equally close to the axis.
    #[test]
    fn opposite_rollers() {
        for (guide, lift) in [(Guide::Line { x: 6.0, y0: 40.0 }, 15.0), (Guide::arm(40.0, 80.0, 88.0, HandSide::Left).unwrap(), 0.25), (Guide::arm(40.0, 80.0, 88.0, HandSide::Right).unwrap(), 0.25)] {
            let (second, _) = guide.opposite(lift, 0.0);
            let at = |g: Guide, s: f64| Drive::new(g, 1.0).state([s, 0.0, 0.0, 0.0]).p;
            assert!((at(guide, 0.0).norm() - at(second, lift).norm()).abs() < 1e-9);
            assert!(at(second, 0.0).norm() > at(second, lift).norm() && at(second, 0.0).y < 0.0);
            assert!((at(guide, 0.0).dist(at(second, 0.0)) - at(guide, lift).dist(at(second, lift))).abs() < 1e-9);
        }
    }

    #[test]
    fn a_resting_roller_leaves_a_circle() {
        let s = Drive::new(Guide::Line { x: 0.0, y0: 40.0 }, 1.0).state([5.0, 0.0, 0.0, 0.0]);
        assert!((s.curvature - 1.0 / 45.0).abs() < 1e-15 && s.pressure_angle() < 1e-12);
    }
}
