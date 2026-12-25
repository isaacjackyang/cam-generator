//! Motion laws and the motion of the follower over one turn of the cam.

use crate::params::{limits, Cycle, Diagram, DiagramPoint, Law, LineKind, Motion, MotionSource, Segment};
use std::f64::consts::{PI, TAU};

/// Position and its first three derivatives.
pub type Jet = [f64; 4];

impl Law {
    /// Fractions of the segment between which the law is smooth.
    pub fn breaks(self) -> &'static [f64] {
        match self {
            Law::ConstantVelocity => &[0.0, 0.25, 0.75, 1.0],
            Law::Parabolic => &[0.0, 0.5, 1.0],
            Law::ModifiedTrapezoid => &[0.0, 0.125, 0.375, 0.625, 0.875, 1.0],
            Law::ModifiedSine => &[0.0, 0.125, 0.875, 1.0],
            Law::Harmonic | Law::Cycloidal | Law::Poly345 | Law::Poly4567 => &[0.0, 1.0],
        }
    }

    /// The law from 0 to 1 at the fraction `u`. `piece`: the interval of [`Law::breaks`] to use, which decides about the side at
    /// its ends, where the acceleration may jump.
    pub fn jet(self, u: f64, piece: usize) -> Jet {
        match self {
            Law::ConstantVelocity => {
                // the velocity rises like half a cosine wave
                let (b, v) = (0.25, 4.0 / 3.0);
                let w = PI / b;
                let ramp = |u: f64| {
                    let (s, c) = (w * u).sin_cos();
                    [0.5 * v * (u - s / w), 0.5 * v * (1.0 - c), 0.5 * v * w * s, 0.5 * v * w * w * c]
                };
                match piece {
                    0 => ramp(u),
                    1 => [0.5 + v * (u - 0.5), v, 0.0, 0.0],
                    _ => mirrored(ramp(1.0 - u)),
                }
            }
            Law::Parabolic => {
                let half = |u: f64| [2.0 * u * u, 4.0 * u, 4.0, 0.0];
                if piece == 0 { half(u) } else { mirrored(half(1.0 - u)) }
            }
            Law::Harmonic => {
                let (s, c) = (PI * u).sin_cos();
                [0.5 * (1.0 - c), 0.5 * PI * s, 0.5 * PI * PI * c, -0.5 * PI.powi(3) * s]
            }
            Law::Cycloidal => {
                let (s, c) = (TAU * u).sin_cos();
                [u - s / TAU, 1.0 - c, TAU * s, TAU * TAU * c]
            }
            Law::ModifiedTrapezoid => {
                // quarter sine, constant, quarter cosine and the same mirrored
                let a = 8.0 * PI / (2.0 + PI);
                let w = 4.0 * PI;
                let first = |u: f64, piece: usize| match piece {
                    0 => {
                        let (s, c) = (w * u).sin_cos();
                        [a / w * (u - s / w), a / w * (1.0 - c), a * s, a * w * c]
                    }
                    1 => {
                        let (t, v0) = (u - 0.125, a / w);
                        [a / w * (0.125 - 1.0 / w) + v0 * t + 0.5 * a * t * t, v0 + a * t, a, 0.0]
                    }
                    _ => {
                        let t = u - 0.375;
                        let (s, c) = (w * t).sin_cos();
                        let v1 = a / w + 0.25 * a;
                        let s1 = a / w * (0.125 - 1.0 / w) + 0.25 * a / w + 0.03125 * a;
                        [s1 + v1 * t + a / (w * w) * (1.0 - c), v1 + a / w * s, a * c, -a * w * s]
                    }
                };
                // the middle piece reaches to both sides of the middle
                if piece < 3 && u <= 0.5 { first(u, piece) } else { mirrored(first(1.0 - u, 4 - piece)) }
            }
            Law::ModifiedSine => {
                let k = 4.0 + PI;
                match piece {
                    0 => {
                        let (s, c) = (4.0 * PI * u).sin_cos();
                        [(PI * u - 0.25 * s) / k, PI * (1.0 - c) / k, 4.0 * PI * PI * s / k, 16.0 * PI.powi(3) * c / k]
                    }
                    1 => {
                        let w = 4.0 * PI / 3.0;
                        let (s, c) = (w * u + PI / 3.0).sin_cos();
                        [(2.0 + PI * u - 2.25 * s) / k, (PI - 2.25 * w * c) / k, 2.25 * w * w * s / k, 2.25 * w.powi(3) * c / k]
                    }
                    _ => mirrored(self.jet(1.0 - u, 0)),
                }
            }
            Law::Poly345 => {
                let (u2, u3) = (u * u, u * u * u);
                [
                    u3 * (10.0 - 15.0 * u + 6.0 * u2),
                    30.0 * u2 * (1.0 - u) * (1.0 - u),
                    60.0 * u * (1.0 - 3.0 * u + 2.0 * u2),
                    60.0 * (1.0 - 6.0 * u + 6.0 * u2),
                ]
            }
            Law::Poly4567 => {
                let (u2, u3) = (u * u, u * u * u);
                [
                    u3 * u * (35.0 - 84.0 * u + 70.0 * u2 - 20.0 * u3),
                    140.0 * u3 * (1.0 - u).powi(3),
                    420.0 * u2 * (1.0 - u) * (1.0 - u) * (1.0 - 2.0 * u),
                    840.0 * u * (1.0 - u) * (1.0 - 5.0 * u + 5.0 * u2),
                ]
            }
        }
    }

    /// Largest velocity and acceleration of the law from 0 to 1.
    pub fn peaks(self) -> [f64; 2] {
        let mut out = [0.0f64; 2];
        for (piece, w) in self.breaks().windows(2).enumerate() {
            for i in 0..=400 {
                let j = self.jet(w[0] + (w[1] - w[0]) * i as f64 / 400.0, piece);
                out = [out[0].max(j[1].abs()), out[1].max(j[2].abs())];
            }
        }
        out
    }
}

/// The second half of a law whose first half is known at the fraction 1 - u.
fn mirrored([s, v, a, j]: Jet) -> Jet {
    [1.0 - s, v, -a, j]
}

/// The function of the angle that a piece follows.
#[derive(Clone, Copy, Debug)]
enum Shape {
    /// `part`: interval of the law. Where it begins and how long it is [rad], position at its beginning and what is added until its end.
    Law { law: Law, part: usize, start: f64, beta: f64, base: f64, rise: f64 },
    /// Polynomial of the angle since `start`.
    Poly { start: f64, c: [f64; 6] },
}

impl Shape {
    fn jet(&self, angle: f64) -> Jet {
        match *self {
            Shape::Law { law, part, start, beta: b, base, rise } => {
                let [s, v, a, j] = law.jet(((angle - start) / b).clamp(0.0, 1.0), part);
                [base + rise * s, rise * v / b, rise * a / (b * b), rise * j / (b * b * b)]
            }
            Shape::Poly { start, c } => {
                let x = angle - start;
                // the polynomial and its derivatives, each divided by the factorial
                let mut out = [0.0; 4];
                for c in c.into_iter().rev() {
                    for k in (1..4).rev() {
                        out[k] = out[k] * x + out[k - 1];
                    }
                    out[0] = out[0] * x + c;
                }
                [out[0], out[1], 2.0 * out[2], 6.0 * out[3]]
            }
        }
    }

    /// The same, later by an angle and higher by a distance.
    fn moved(self, later: f64, higher: f64) -> Shape {
        match self {
            Shape::Law { law, part, start, beta, base, rise } => Shape::Law { law, part, start: start + later, beta, base: base + higher, rise },
            Shape::Poly { start, mut c } => {
                c[0] += higher;
                Shape::Poly { start: start + later, c }
            }
        }
    }

    /// Polynomial with the given position, velocity and acceleration at both ends.
    fn between(from: f64, a: Jet, to: f64, b: Jet) -> Shape {
        let h = to - from;
        let (s, v, w) = (a[0], a[1] * h, 0.5 * a[2] * h * h);
        // what is missing at the end
        let d = [b[0] - s - v - w, b[1] * h - v - 2.0 * w, b[2] * h * h - 2.0 * w];
        let c = [s, v, w, 10.0 * d[0] - 4.0 * d[1] + 0.5 * d[2], -15.0 * d[0] + 7.0 * d[1] - d[2], 6.0 * d[0] - 3.0 * d[1] + 0.5 * d[2]];
        let mut scale = 1.0;
        Shape::Poly {
            start: from,
            c: c.map(|c| {
                let v = c / scale;
                scale *= h;
                v
            }),
        }
    }
}

/// A part of the turn in which the motion is smooth.
#[derive(Clone, Copy, Debug)]
pub struct Piece {
    /// Cam angles where it begins and ends [rad].
    pub from: f64,
    pub to: f64,
    /// Changes only where the follower stands still for a moment at least: number of the segment, or of the part of a drawn motion
    /// between two such angles.
    pub segment: usize,
    /// The follower stands still.
    pub dwell: bool,
    shape: Shape,
}

impl Piece {
    /// Position of the follower and its derivatives by the cam angle [per rad] at an angle within the piece.
    pub fn jet(&self, angle: f64) -> Jet {
        let jet = self.shape.jet(angle);
        if self.dwell { [jet[0], 0.0, 0.0, 0.0] } else { jet }
    }

    pub fn at(&self, t: f64) -> f64 {
        self.from + (self.to - self.from) * t
    }

    /// Angles about `step` apart with both ends of the piece, at least nine.
    pub fn samples(&self, step: f64) -> impl Iterator<Item = f64> + use<> {
        let n = ((self.to - self.from) / step).ceil().max(8.0) as usize;
        let piece = *self;
        (0..=n).map(move |i| piece.at(i as f64 / n as f64))
    }
}

/// Part of a drawn motion.
#[derive(Clone, Copy, Debug)]
struct Span {
    from: f64,
    to: f64,
    dwell: bool,
    shape: Shape,
}

/// Lines of a drawn motion before and after its corners are rounded. The rounded motion still passes through every point: lines speed
/// up and slow down between their own ends, so that dwells and the highest and lowest positions stay exactly as they were set. Angles [rad] go on over 360 degrees until the first point comes
/// again. Positions are not moved yet.
#[derive(Clone, Debug)]
pub struct Drawn {
    lines: Vec<Vec<Span>>,
    rounded: Vec<Span>,
    /// Angles before and after every point over which the corner is rounded [rad]; 0 where nothing has to change.
    pub rounding: Vec<[f64; 2]>,
}

impl Drawn {
    pub fn new(d: &Diagram, unit: f64) -> Result<Drawn, String> {
        Drawn::of(d, unit, Cycle::Turn)
    }

    /// Checks the points.
    pub fn of(d: &Diagram, unit: f64, cycle: Cycle) -> Result<Drawn, String> {
        let whole;
        let d = if cycle == Cycle::Half {
            if let Some(i) = d.points.iter().position(|p| p.angle >= 180.0) {
                return Err(format!("這種凸輪只畫前半圈，第 {} 點的角度必須小於 180°，後半圈會自動產生 (motion.diagram.points[{i}].angle must be below 180: the second half follows by itself)", i + 1));
            }
            whole = d.doubled();
            &whole
        } else {
            d
        };
        let open = cycle == Cycle::Open;
        let (p, n) = (&d.points, d.points.len());
        if !(2..=limits::POINTS).contains(&n) {
            return Err(format!("位置圖需要 2 ~ {} 個點 (motion.diagram.points needs 2 to {} entries)", limits::POINTS, limits::POINTS));
        }
        let [least, most] = [limits::ROUNDING.start(), limits::ROUNDING.end()];
        if !limits::ROUNDING.contains(&d.rounding) {
            return Err(format!("轉折圓滑必須在 {least}° ~ {most}° 之間 (motion.diagram.rounding must be between {least} and {most})"));
        }
        for (i, q) in p.iter().enumerate() {
            let k = i + 1;
            if !(q.angle >= 0.0 && q.angle < 360.0) {
                return Err(format!("第 {k} 點的角度必須大於或等於 0°、小於 360° (motion.diagram.points[{i}].angle)"));
            }
            if i > 0 && !(q.angle - p[i - 1].angle >= limits::MIN_ANGLE - 1e-9) {
                return Err(format!("第 {k} 點的角度必須比前一點大 {}° 以上 (motion.diagram.points[{i}].angle must grow by {} at least)", limits::MIN_ANGLE, limits::MIN_ANGLE));
            }
            if !(q.position >= 0.0 && q.position <= limits::MAX_LENGTH) {
                return Err(format!("第 {k} 點的位置必須大於或等於 0 (motion.diagram.points[{i}].position must not be negative)"));
            }
            if q.rounding != 0.0 && !limits::ROUNDING.contains(&q.rounding) {
                return Err(format!("第 {k} 點的圓滑必須在 {least}° ~ {most}° 之間，0 = 使用共用的設定 (motion.diagram.points[{i}].rounding)"));
            }
        }
        if p[0].angle + 360.0 - p[n - 1].angle < limits::MIN_ANGLE - 1e-9 {
            return Err(format!("最後一點和第一點太近，至少要隔 {}° (the last of motion.diagram.points is too close to the first one)", limits::MIN_ANGLE));
        }

        // angles and positions of the points; the first one comes again at the end
        let x: Vec<f64> = p.iter().map(|q| q.angle.to_radians()).chain([p[0].angle.to_radians() + TAU]).collect();
        let mut y: Vec<f64> = p.iter().chain([&p[0]]).map(|q| q.position * unit).collect();
        if open {
            // the follower stays where the last point is
            y[n] = y[n - 1];
        }
        let length = |i: usize| x[i + 1] - x[i];
        let slope = |i: usize| (y[i + 1] - y[i]) / length(i);
        let curve = |i: usize| p[i].line == LineKind::Curve;

        let before = |i: usize| (i + n - 1) % n;
        let level = |i: usize| (y[i + 1] - y[i]).abs() < 1e-12;
        let still = |i: usize| level(i) || p[i].line == LineKind::Law;

        // velocity at the points: none next to a dwell or a law and at the highest and lowest points, so that nothing goes beyond them
        let stop = |i: usize| still(i) || still(before(i)) || slope(i) * slope(before(i)) <= 0.0;
        // curves meet with a continuous acceleration
        let free: Vec<bool> = (0..n).map(|i| curve(i) && curve(before(i)) && !stop(i)).collect();
        // with these velocities and no acceleration at the points, no line can turn back between its ends
        let calm: Vec<f64> = (0..n)
            .map(|i| {
                let (a, b) = (slope(before(i)), slope(i));
                match (curve(before(i)), curve(i)) {
                    _ if stop(i) => 0.0,
                    // the curve goes on in the direction of the straight line
                    (true, false) => b.signum() * b.abs().min(1.9 * a.abs()),
                    (false, true) => a.signum() * a.abs().min(1.9 * b.abs()),
                    _ => 2.0 * a * b / (a + b),
                }
            })
            .collect();
        let mut v = calm.clone();
        for _ in 0..100 {
            for i in (0..n).filter(|i| free[*i]) {
                let (a, b) = (before(i), (i + 1) % n);
                let (g, h) = (length(a), length(i));
                v[i] = (3.0 * (h * slope(a) + g * slope(i)) - h * v[a] - g * v[b]) / (2.0 * (g + h));
            }
        }
        let mut w: Vec<f64> = (0..n)
            .map(|i| {
                let a = before(i);
                if !(curve(i) && curve(a)) || level(i) || level(a) {
                    return 0.0;
                }
                let after = (6.0 * slope(i) - 4.0 * v[i] - 2.0 * v[(i + 1) % n]) / length(i);
                let mean = 0.5 * (after + (2.0 * v[a] + 4.0 * v[i] - 6.0 * slope(a)) / length(a));
                // away from the highest and lowest points the motion goes back
                if free[i] || mean * slope(i) > 0.0 { mean } else { 0.0 }
            })
            .collect();
        let bent = |i: usize, v: &[f64], w: &[f64]| {
            let k = (i + 1) % n;
            Shape::between(x[i], [y[i], v[i], w[i], 0.0], x[i + 1], [y[i + 1], v[k], w[k], 0.0])
        };
        // curves that would go beyond their points become calmer
        for _ in 0..60 {
            let back = |i: &usize| {
                let shape = bent(*i, &v, &w);
                (0..=40).any(|k| shape.jet(x[*i] + length(*i) * k as f64 / 40.0)[1] * slope(*i).signum() < -1e-7 * slope(*i).abs())
            };
            let bad: Vec<usize> = (0..n).filter(|i| curve(*i) && !level(*i)).filter(back).collect();
            if bad.is_empty() {
                break;
            }
            let ends: std::collections::BTreeSet<usize> = bad.iter().flat_map(|i| [*i, (i + 1) % n]).collect();
            for i in ends {
                v[i] = calm[i] + 0.75 * (v[i] - calm[i]);
                w[i] *= 0.75;
            }
        }

        let line = |i: usize| -> Vec<Span> {
            let (from, to, h) = (x[i], x[i + 1], length(i));
            let whole = |dwell: bool, shape: Shape| vec![Span { from, to, dwell, shape }];
            match p[i].line {
                _ if level(i) => whole(true, Shape::Poly { start: from, c: [y[i], 0.0, 0.0, 0.0, 0.0, 0.0] }),
                LineKind::Curve => whole(false, bent(i, &v, &w)),
                LineKind::Straight => whole(false, Shape::Poly { start: from, c: [y[i], slope(i), 0.0, 0.0, 0.0, 0.0] }),
                LineKind::Law => {
                    let law = p[i].law;
                    let at = |u: f64| if u == 1.0 { to } else { from + h * u };
                    let parts = law.breaks().windows(2).enumerate();
                    parts.map(|(part, w)| Span { from: at(w[0]), to: at(w[1]), dwell: false, shape: Shape::Law { law, part, start: from, beta: h, base: y[i], rise: y[i + 1] - y[i] } }).collect()
                }
            }
        };
        let mut lines: Vec<Vec<Span>> = (0..n).map(line).collect();
        if open {
            let level = |from: f64, to: f64, y: f64| Span { from, to, dwell: true, shape: Shape::Poly { start: from, c: [y, 0.0, 0.0, 0.0, 0.0, 0.0] } };
            lines[n - 1] = vec![level(x[n - 1], TAU, y[n - 1])];
            if x[0] > 0.0 {
                lines[n - 1].push(level(TAU, x[n], y[0]));
            }
        }

        // which lines have to change near their ends: straight ones to reach the velocity at the point, laws that begin or end with an
        // acceleration that the neighbor does not have
        let height = y.iter().fold(0.0f64, |m, v| m.max(*v)).max(1e-9);
        let ends = |i: usize| {
            let (a, b) = (&lines[i][0], lines[i].last().expect("a line"));
            [a.shape.jet(a.from), b.shape.jet(b.to)]
        };
        let changes = |i: usize, end: usize| {
            let point = (i + end) % n;
            let own = ends(i)[end];
            match p[i].line {
                _ if level(i) => false,
                LineKind::Curve => false,
                // what is missing at one end makes the whole line faster
                LineKind::Straight => ends(i).iter().zip([i, (i + 1) % n]).any(|(own, k)| (own[1] - v[k]).abs() > 1e-9 * height),
                LineKind::Law => {
                    let other = if end == 0 { ends(before(i))[1] } else { ends(point)[0] };
                    let same = p[if end == 0 { before(i) } else { point }].line == LineKind::Law && (own[2] - other[2]).abs() < 1e-7 * height;
                    own[2].abs() > 1e-7 * height && !same
                }
            }
        };
        let wanted = |i: usize| if p[i].rounding > 0.0 { p[i].rounding } else { d.rounding }.to_radians();
        let mut rounding = vec![[0.0; 2]; n];
        let mut rounded = Vec::new();
        for i in 0..n {
            let next = (i + 1) % n;
            let (from, to, h) = (x[i], x[i + 1], length(i));
            let mut r = [if changes(i, 0) { wanted(i) } else { 0.0 }, if changes(i, 1) { wanted(next) } else { 0.0 }];
            // both ends share the line
            let share = (h / (r[0] + r[1]).max(1e-12)).min(1.0);
            r = r.map(|r| r * share);
            (rounding[i][1], rounding[next][0]) = (r[0], r[1]);
            if r == [0.0; 2] {
                rounded.extend(lines[i].iter().copied());
                continue;
            }
            let (a, b) = (from + r[0], to - r[1]);
            let (start, end) = ([y[i], v[i], 0.0, 0.0], [y[i + 1], v[next], 0.0, 0.0]);
            // the middle, and where it is at both of its ends
            let (middle, joints) = if p[i].line == LineKind::Law {
                let at = |angle: f64| lines[i].iter().find(|s| angle <= s.to + 1e-12).unwrap_or(&lines[i][lines[i].len() - 1]).shape.jet(angle);
                (lines[i].clone(), [at(a), at(b)])
            } else {
                // constant velocity that makes up for what is missing near the ends
                let cruise = (y[i + 1] - y[i] - 0.5 * (r[0] * v[i] + r[1] * v[next])) / (h - 0.5 * (r[0] + r[1]));
                let base = y[i] + 0.5 * r[0] * (v[i] + cruise);
                let shape = Shape::Poly { start: a, c: [base, cruise, 0.0, 0.0, 0.0, 0.0] };
                (vec![Span { from, to, dwell: false, shape }], [shape.jet(a), shape.jet(b)])
            };
            if r[0] > 0.0 {
                rounded.push(Span { from, to: a, dwell: false, shape: Shape::between(from, start, a, joints[0]) });
            }
            for s in middle {
                let (from, to) = (s.from.max(a), s.to.min(b));
                if to - from > SLIVER {
                    rounded.push(Span { from, to, ..s });
                }
            }
            if r[1] > 0.0 {
                rounded.push(Span { from: b, to, dwell: false, shape: Shape::between(b, joints[1], to, end) });
            }
        }
        // what was too short to keep belongs to its neighbor
        for i in 1..rounded.len() {
            rounded[i].from = rounded[i - 1].to;
        }
        Ok(Drawn { lines, rounded, rounding })
    }

    fn sampled<'a>(spans: impl Iterator<Item = &'a Span>, step: f64) -> Vec<[f64; 2]> {
        spans
            .flat_map(|s| {
                let n = if s.dwell { 1 } else { ((s.to - s.from) / step).ceil().max(4.0) as usize };
                (0..=n).map(move |k| s.from + (s.to - s.from) * k as f64 / n as f64).map(|a| [a, s.shape.jet(a)[0]])
            })
            .collect()
    }

    /// Height of the line that begins at a point at an angle [rad] on it, as it was drawn.
    pub fn height(&self, i: usize, angle: f64) -> f64 {
        let spans = &self.lines[i];
        spans.iter().find(|s| angle <= s.to).unwrap_or(&spans[spans.len() - 1]).shape.jet(angle)[0]
    }

    /// Points of the line that begins at a point, as it was drawn: angle [rad] and position.
    pub fn line(&self, i: usize, step: f64) -> Vec<[f64; 2]> {
        Drawn::sampled(self.lines[i].iter(), step)
    }

    /// Position of the finished motion at an angle [rad] between the first point and the same one in the next turn.
    pub fn position(&self, angle: f64) -> f64 {
        let i = self.rounded.partition_point(|s| s.to < angle).min(self.rounded.len() - 1);
        self.rounded[i].shape.jet(angle)[0]
    }

    /// Points of the whole motion with rounded corners.
    pub fn motion(&self, step: f64) -> Vec<[f64; 2]> {
        Drawn::sampled(self.rounded.iter(), step)
    }

    /// The pieces of one turn from 0 to 360 degrees, divided where the follower turns back, and by how much they have been moved
    /// down so that the lowest position is 0.
    fn pieces(&self) -> Result<(Vec<Piece>, f64), String> {
        let mut spans: Vec<Span> = Vec::new();
        for s in &self.rounded {
            // where the velocity is zero within the span
            let mut cuts = vec![s.from];
            if !s.dwell {
                let n = 64;
                let at = |k: usize| s.from + (s.to - s.from) * k as f64 / n as f64;
                let v = |a: f64| s.shape.jet(a)[1];
                for k in 0..n {
                    let (mut a, mut b) = (at(k), at(k + 1));
                    let (va, vb) = (v(a), v(b));
                    if k > 0 && va == 0.0 {
                        cuts.push(a);
                    }
                    if va * vb < 0.0 {
                        for _ in 0..80 {
                            let c = 0.5 * (a + b);
                            if v(c) * va > 0.0 { a = c } else { b = c }
                        }
                        cuts.push(if v(a).abs() < v(b).abs() { a } else { b });
                    }
                }
                cuts.retain(|c| *c == s.from || (*c - s.from > SLIVER && s.to - *c > SLIVER));
            } else {
                let n = ((s.to - s.from) / LONGEST_DWELL).ceil() as usize;
                cuts = (0..n).map(|k| s.from + (s.to - s.from) * k as f64 / n as f64).collect();
            }
            cuts.push(s.to);
            // a turn ends within the span
            for turn in [TAU, 2.0 * TAU] {
                if cuts[0] < turn && *cuts.last().expect("ends") > turn {
                    if let Some(near) = cuts.iter_mut().find(|c| (**c - turn).abs() < SLIVER) {
                        *near = turn;
                    } else {
                        cuts.insert(cuts.partition_point(|c| *c < turn), turn);
                    }
                }
            }
            spans.extend(cuts.windows(2).map(|w| Span { from: w[0], to: w[1], ..*s }));
        }
        // the corner at the first point may begin in the turn before
        let mut turned: Vec<Span> = spans
            .into_iter()
            .map(|s| {
                let turns = ((s.from + 0.5 * (s.to - s.from)) / TAU).floor() * TAU;
                Span { from: s.from - turns, to: s.to - turns, dwell: s.dwell, shape: s.shape.moved(-turns, 0.0) }
            })
            .collect();
        turned.sort_by(|a, b| a.from.total_cmp(&b.from));
        let count = turned.len();
        for i in 1..count {
            turned[i].from = turned[i - 1].to;
        }
        (turned[0].from, turned[count - 1].to) = (0.0, TAU);

        // the highest and lowest positions are at the ends of the spans now
        let lowest = turned.iter().map(|s| s.shape.jet(s.from)[0]).fold(f64::INFINITY, f64::min);
        let highest = turned.iter().map(|s| s.shape.jet(s.from)[0]).fold(0.0, f64::max);
        let still = |s: &Span| s.shape.jet(s.from)[1].abs() < 1e-10 * highest.max(1.0);
        let stops = turned.iter().filter(|s| still(s)).count();
        if highest - lowest > 1e-9 && stops < 2 {
            return Err("位置圖的最高點或最低點太靠近別的點，請稍微移動它 (a point of motion.diagram is too close to the highest or lowest position)".into());
        }
        let mut segment = stops - 1;
        let pieces = turned.iter().map(|s| {
            if still(s) {
                segment = (segment + 1) % stops;
            }
            Piece { from: s.from, to: s.to, segment, dwell: s.dwell, shape: s.shape.moved(0.0, -lowest) }
        });
        Ok((pieces.collect(), lowest))
    }
}

/// Parts of a drawn motion that are shorter are left out [rad].
const SLIVER: f64 = 1e-6;

impl Diagram {
    /// The whole turn of a motion that is given for its first half.
    pub fn doubled(&self) -> Diagram {
        let (lo, hi) = self.points.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |r, p| (r.0.min(p.position), r.1.max(p.position)));
        let second = self.points.iter().map(|p| DiagramPoint { angle: p.angle + 180.0, position: lo + hi - p.position, ..p.clone() });
        Diagram { points: self.points.iter().cloned().chain(second).collect(), ..self.clone() }
    }
}

/// Checked motion over one turn, in smooth pieces. Its positions are lengths [mm] or angles [rad].
#[derive(Clone, Debug)]
pub struct Course {
    pub pieces: Vec<Piece>,
    /// Lowest and highest position.
    pub range: [f64; 2],
    /// Height in the drawn diagram that has become the lowest position.
    pub lowest: f64,
    /// It does not end where it begins.
    pub open: bool,
}

/// Longest piece in which the follower stands still [rad].
const LONGEST_DWELL: f64 = 2.0 * PI / 3.0 + 1e-9;

impl Course {
    /// `unit`: what one unit of the positions is, 1 for mm and a degree in radians for angles.
    pub fn new(m: &Motion, unit: f64) -> Result<Course, String> {
        Course::of(m, unit, Cycle::Turn)
    }

    pub fn of(m: &Motion, unit: f64, cycle: Cycle) -> Result<Course, String> {
        let open = cycle == Cycle::Open;
        if m.source == MotionSource::Diagram {
            let (pieces, lowest) = Drawn::of(&m.diagram, unit, cycle)?.pieces()?;
            let highest = pieces.iter().map(|p| p.jet(p.from)[0]).fold(0.0, f64::max);
            if highest < 1e-4 * unit {
                return Err("位置圖是平的，從動件不會移動 (the follower does not move: give points of motion.diagram different positions)".into());
            }
            return Ok(Course { pieces, range: [0.0, highest], lowest, open });
        }
        let n = m.segments.len();
        if !(2..=limits::SEGMENTS).contains(&n) {
            return Err(format!("運動段數必須是 2 ~ {} 段 (motion.segments needs 2 to {} entries)", limits::SEGMENTS, limits::SEGMENTS));
        }
        for (i, s) in m.segments.iter().enumerate() {
            let k = i + 1;
            if !(s.angle >= limits::MIN_ANGLE && s.angle < 360.0) {
                return Err(format!("第 {k} 段的角度必須在 {}° ~ 360° 之間 (motion.segments[{i}].angle)", limits::MIN_ANGLE));
            }
            if !(s.to >= 0.0 && s.to <= limits::MAX_LENGTH) {
                return Err(format!("第 {k} 段的終點位置必須大於或等於 0 (motion.segments[{i}].to must not be negative)"));
            }
        }
        let sum: f64 = m.segments.iter().map(|s| s.angle).sum();
        let total = cycle.angle();
        if (sum - total).abs() > 1e-6 {
            let (zh, en) = if sum < total { ("還少", "missing") } else { ("超過", "too many") };
            let off = crate::geom::plain((sum - total).abs(), 4);
            let half = if cycle == Cycle::Half { "（後半圈會自動產生）" } else { "" };
            return Err(format!("各段角度的總和必須是 {total}°{half}，目前{zh} {off}° (the angles of motion.segments must add up to {total}, {off} {en})"));
        }
        let mut segments = m.segments.clone();
        if cycle == Cycle::Half {
            // from the last position of the first half back to 0
            let top = m.segments[n - 1].to;
            if m.segments.iter().any(|s| s.to > top + 1e-9) {
                return Err("前半圈的最後一段必須停在最高位置，後半圈才能對稱地回來 (the last segment must end at the highest position)".into());
            }
            segments.extend(m.segments.iter().map(|s| Segment { to: top - s.to, ..s.clone() }));
        }
        let (m, n) = (&Motion { segments, ..Motion::default() }, if cycle == Cycle::Half { 2 * n } else { n });
        let lowest = m.segments.iter().map(|s| s.to).fold(f64::MAX, f64::min);
        if lowest > 1e-9 && !open {
            return Err(format!("最低的位置必須是 0，目前是 {lowest} (the lowest motion.segments[].to must be 0)"));
        }
        let highest = m.segments.iter().map(|s| s.to).fold(0.0, f64::max);
        if highest < 1e-4 {
            return Err("至少要有一段升程，從動件才會移動 (the follower does not move: give a segment a higher position)".into());
        }
        // the last segment ends where the first one begins
        let mut base = if open { 0.0 } else { m.segments[n - 1].to * unit };
        let (mut start, mut pieces) = (0.0, Vec::new());
        for (i, s) in m.segments.iter().enumerate() {
            let end = if i + 1 == n { TAU } else { start + s.angle.to_radians() };
            let (beta, rise) = (end - start, s.to * unit - base);
            let dwell = rise.abs() < 1e-12;
            let steps: Vec<f64> = if dwell {
                let n = (beta / LONGEST_DWELL).ceil() as usize;
                (0..=n).map(|k| k as f64 / n as f64).collect()
            } else {
                s.law.breaks().to_vec()
            };
            for (part, w) in steps.windows(2).enumerate() {
                let at = |u: f64| if u == 1.0 { end } else { start + beta * u };
                let shape = if dwell { Shape::Poly { start, c: [base, 0.0, 0.0, 0.0, 0.0, 0.0] } } else { Shape::Law { law: s.law, part, start, beta, base, rise } };
                pieces.push(Piece { from: at(w[0]), to: at(w[1]), segment: i, dwell, shape });
            }
            base = s.to * unit;
            start = end;
        }
        Ok(Course { pieces, range: [0.0, highest * unit], lowest: 0.0, open })
    }

    /// The motion at any cam angle [rad].
    pub fn jet(&self, angle: f64) -> Jet {
        // an open motion has its last position at 360 degrees
        let a = if self.open && (0.0..=TAU).contains(&angle) { angle } else { angle.rem_euclid(TAU) };
        let i = self.pieces.partition_point(|p| p.to < a).min(self.pieces.len() - 1);
        self.pieces[i].jet(a)
    }

    /// Angles in every piece, about `step` apart, with the ends of all pieces.
    pub fn samples(&self, step: f64) -> impl Iterator<Item = (&Piece, f64)> + '_ {
        self.pieces.iter().flat_map(move |p| p.samples(step).map(move |a| (p, a)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::Segment;

    #[test]
    fn laws_run_from_0_to_1_and_fit_together() {
        for law in Law::ALL {
            let b = law.breaks();
            let last = b.len() - 2;
            let (start, end) = (law.jet(0.0, 0), law.jet(1.0, last));
            assert!(start[0].abs() < 1e-12 && start[1].abs() < 1e-12, "{law:?} {start:?}");
            assert!((end[0] - 1.0).abs() < 1e-12 && end[1].abs() < 1e-12, "{law:?} {end:?}");
            for (i, &u) in b.iter().enumerate().take(last + 1).skip(1) {
                let (x, y) = (law.jet(u, i - 1), law.jet(u, i));
                assert!((x[0] - y[0]).abs() < 1e-12 && (x[1] - y[1]).abs() < 1e-12, "{law:?} at {u}: {x:?} {y:?}");
                assert!(law == Law::Parabolic || (x[2] - y[2]).abs() < 1e-10, "{law:?} at {u}: {x:?} {y:?}");
            }
        }
    }

    #[test]
    fn derivatives_belong_together() {
        let h = 1e-5;
        for law in Law::ALL {
            for (piece, w) in law.breaks().windows(2).enumerate() {
                for i in 1..20 {
                    let u = w[0] + (w[1] - w[0]) * i as f64 / 20.0;
                    let (a, b, c) = (law.jet(u - h, piece), law.jet(u, piece), law.jet(u + h, piece));
                    for k in 0..3 {
                        let slope = (c[k] - a[k]) / (2.0 * h);
                        assert!((slope - b[k + 1]).abs() < 1e-5 * (1.0 + b[k + 1].abs()), "{law:?} {u} derivative {k}: {slope} {}", b[k + 1]);
                    }
                }
            }
        }
    }

    /// The factors in the tables of handbooks.
    #[test]
    fn peaks_are_those_of_the_handbooks() {
        let known = [
            (Law::Parabolic, 2.0, 4.0),
            (Law::Harmonic, 0.5 * PI, 4.9348),
            (Law::Cycloidal, 2.0, 2.0 * PI),
            (Law::ModifiedTrapezoid, 2.0, 4.8881),
            (Law::ModifiedSine, 1.7596, 5.5280),
            (Law::Poly345, 1.875, 5.7735),
            (Law::Poly4567, 2.1875, 7.5132),
        ];
        for (law, v, a) in known {
            let p = law.peaks();
            assert!((p[0] - v).abs() < 2e-4 && (p[1] - a).abs() < 4e-4, "{law:?} {p:?}");
        }
    }

    fn motion(steps: &[(f64, f64)]) -> Motion {
        let segments = steps.iter().map(|&(angle, to)| Segment { angle, to, law: Law::Cycloidal }).collect();
        Motion { segments, ..Motion::default() }
    }

    #[test]
    fn a_turn_is_closed() {
        let c = Course::new(&motion(&[(100.0, 12.0), (50.0, 12.0), (80.0, 5.0), (60.0, 0.0), (70.0, 0.0)]), 1.0).unwrap();
        assert_eq!(c.pieces.last().unwrap().to, TAU);
        assert_eq!(c.range, [0.0, 12.0]);
        for (a, b) in c.pieces.iter().zip(c.pieces.iter().cycle().skip(1)) {
            assert_eq!(a.to % TAU, b.from);
            assert!((a.jet(a.to)[0] - b.jet(b.from)[0]).abs() < 1e-12);
        }
        assert!((c.jet(120f64.to_radians())[0] - 12.0).abs() < 1e-12);
        assert!((c.jet(-1f64.to_radians())[0]).abs() < 1e-12);
    }

    #[test]
    fn impossible_motions_are_explained() {
        for (steps, word) in [
            (vec![(360.0, 5.0)], "2 ~"),
            (vec![(100.0, 5.0), (200.0, 0.0)], "還少 60°"),
            (vec![(300.0, 5.0), (90.0, 0.0)], "超過 30°"),
            (vec![(180.0, 5.0), (180.0, 1.0)], "最低"),
            (vec![(180.0, 0.0), (180.0, 0.0)], "升程"),
            (vec![(180.0, -5.0), (180.0, 0.0)], "第 1 段"),
            (vec![(0.0, 5.0), (180.0, 5.0), (180.0, 0.0)], "第 1 段"),
            (vec![(180.0, f64::NAN), (180.0, 0.0)], "第 1 段"),
        ] {
            let e = Course::new(&motion(&steps), 1.0).unwrap_err();
            assert!(e.contains(word), "{e}");
        }
    }

    fn diagram(points: &[(f64, f64, LineKind)], rounding: f64) -> Motion {
        let points = points.iter().map(|&(angle, position, line)| crate::params::DiagramPoint { angle, position, line, law: Law::Harmonic, rounding: 0.0 });
        Motion { source: MotionSource::Diagram, diagram: Diagram { points: points.collect(), rounding }, ..Motion::default() }
    }

    /// Positions, velocities and accelerations have no jumps, and they are the derivatives of each other.
    fn check_smooth(c: &Course, what: &str) {
        let size = c.range[1];
        assert_eq!((c.pieces[0].from, c.pieces.last().unwrap().to), (0.0, TAU), "{what}");
        for (a, b) in c.pieces.iter().zip(c.pieces.iter().cycle().skip(1)) {
            assert_eq!(a.to % TAU, b.from, "{what}");
            let (x, y) = (a.jet(a.to), b.jet(b.from));
            for (k, off) in [1e-9, 1e-7, 1e-4].into_iter().enumerate() {
                assert!((x[k] - y[k]).abs() < off * size, "{what}: derivative {k} at {}: {x:?} {y:?}", a.to.to_degrees());
            }
            assert!(a.segment == b.segment || y[1].abs() < 1e-9 * size, "{what}: {y:?}");
        }
        for p in &c.pieces {
            let h = 1e-3 * (p.to - p.from);
            for i in 1..8 {
                let a = p.at(i as f64 / 8.0);
                let (x, y, z) = (p.jet(a - h), p.jet(a), p.jet(a + h));
                for k in 0..3 {
                    let slope = (z[k] - x[k]) / (2.0 * h);
                    assert!((slope - y[k + 1]).abs() < 1e-3 * (size + y[k + 1].abs() + (z[k + 1] - x[k + 1]).abs()), "{what} derivative {k}: {slope} {y:?}");
                }
                assert!(y[0] > -1e-9 * size && y[0] < size * (1.0 + 1e-9), "{what}: {y:?}");
            }
        }
        assert!(c.pieces.iter().map(|p| p.segment).collect::<std::collections::HashSet<_>>().len() >= 2, "{what}");
    }

    /// The motion goes through every point, does not leave the range between neighboring points, and stands still where it was drawn so.
    fn check_points(c: &Course, points: &[(f64, f64, LineKind)], what: &str) {
        let size = points.iter().map(|p| p.1).fold(0.0, f64::max);
        let at = |a: f64| c.jet(a.to_radians())[0] + c.lowest;
        for (i, p) in points.iter().enumerate() {
            let q = points[(i + 1) % points.len()];
            assert!((at(p.0) - p.1).abs() < 1e-9 * size, "{what}: {} instead of {} at {}", at(p.0), p.1, p.0);
            let (lo, hi) = (p.1.min(q.1), p.1.max(q.1));
            for k in 1..50 {
                let s = at(p.0 + (q.0 - p.0).rem_euclid(360.0) * k as f64 / 50.0);
                assert!(s > lo - 1e-6 * size && s < hi + 1e-6 * size, "{what}: {s} between {p:?} and {q:?}");
            }
        }
        assert!((c.range[1] + c.lowest - size).abs() < 1e-6 * size, "{what}: {:?}", c.range);
    }

    #[test]
    fn points_stay_where_they_are() {
        let mut seed = 11u64;
        let mut dice = move || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (seed >> 40) as f64 / (1u64 << 24) as f64
        };
        for i in 0..3000 {
            let n = 2 + (dice() * 9.0) as usize;
            let first = 20.0 * dice();
            let points: Vec<_> = (0..n)
                .map(|k| {
                    let line = [LineKind::Straight, LineKind::Curve, LineKind::Law][(dice() * 3.0) as usize];
                    (first + (k as f64 + 0.9 * dice() * (k > 0) as u8 as f64) * 330.0 / n as f64, if dice() < 0.3 { 5.0 } else { 20.0 * dice() }, line)
                })
                .collect();
            let Ok(c) = Course::new(&diagram(&points, 0.5 + 40.0 * dice()), 1.0) else { continue };
            check_points(&c, &points, &format!("{i} {points:?}"));
        }
    }

    #[test]
    fn corners_of_a_drawn_motion_are_rounded() {
        use LineKind::*;
        let line = [Straight, Curve, Law];
        for code in 0..81usize {
            let kinds = [0, 1, 2, 3].map(|k| line[code / 3usize.pow(k) % 3]);
            for (first, rounding) in [(0.0, 10.0), (0.0, 0.5), (25.0, 10.0), (3.0, 40.0)] {
                let points = [(first, 0.0), (first + 60.0, 12.0), (first + 130.0, 12.0), (first + 240.0, 5.0)];
                let points: Vec<_> = points.iter().zip(kinds).map(|(p, k)| (p.0, p.1, k)).collect();
                for law in [super::Law::Harmonic, super::Law::Cycloidal, super::Law::ModifiedSine] {
                    let mut m = diagram(&points, rounding);
                    m.diagram.points.iter_mut().for_each(|p| p.law = law);
                    let c = Course::new(&m, 1.0).unwrap_or_else(|e| panic!("{e} {points:?}"));
                    let what = format!("{kinds:?} {law:?} {first} {rounding}");
                    check_smooth(&c, &what);
                    check_points(&c, &points, &what);
                }
            }
        }
    }

    /// A rise between two dwells: they keep their whole length, and between the rounded ends the velocity is constant.
    #[test]
    fn dwells_keep_their_length() {
        use LineKind::Straight;
        let c = Course::new(&diagram(&[(0.0, 0.0, Straight), (90.0, 0.0, Straight), (180.0, 9.0, Straight), (270.0, 9.0, Straight)], 10.0), 1.0).unwrap();
        let at = |deg: f64| c.jet(deg.to_radians());
        // each rounded end covers half the distance that it would at full velocity
        let v = 9.0 / 80f64.to_radians();
        for (deg, s, speed) in [(1.0, 0.0, 0.0), (89.9, 0.0, 0.0), (100.0, 0.5 * v * 10f64.to_radians(), v), (135.0, 4.5, v), (180.1, 9.0, 0.0), (269.9, 9.0, 0.0), (315.0, 4.5, -v)] {
            assert!((at(deg)[0] - s).abs() < 1e-12 && (at(deg)[1] - speed).abs() < 1e-12, "{deg} {:?}", at(deg));
        }
        // two straight lines: the top and the bottom are exactly where they were set
        let c = Course::new(&diagram(&[(0.0, 0.0, Straight), (180.0, 9.0, Straight)], 20.0), 1.0).unwrap();
        assert!(c.lowest == 0.0 && c.range[1] == 9.0 && c.jet(PI)[1].abs() < 1e-12, "{c:?}");
    }

    #[test]
    fn a_diagram_can_repeat_segments() {
        let mut m = motion(&[(100.0, 12.0), (50.0, 12.0), (80.0, 5.0), (60.0, 0.0), (70.0, 0.0)]);
        let c = Course::new(&m, 1.0).unwrap();
        (m.diagram, m.source) = (Diagram::from_segments(&m.segments), MotionSource::Diagram);
        let d = Course::new(&m, 1.0).unwrap();
        for i in 0..720 {
            let a = TAU * i as f64 / 720.0;
            assert!((c.jet(a)[0] - d.jet(a)[0]).abs() < 1e-9, "{i}");
        }
    }

    #[test]
    fn impossible_diagrams_are_explained() {
        use LineKind::Straight;
        for (points, word) in [
            (vec![(0.0, 0.0, Straight)], "2 ~"),
            (vec![(0.0, 3.0, Straight), (90.0, 3.0, Straight)], "平的"),
            (vec![(0.0, 0.0, Straight), (0.5, 3.0, Straight)], "第 2 點"),
            (vec![(0.0, 0.0, Straight), (359.5, 3.0, Straight)], "太近"),
            (vec![(0.0, 0.0, Straight), (360.0, 3.0, Straight)], "第 2 點"),
            (vec![(0.0, -1.0, Straight), (90.0, 3.0, Straight)], "第 1 點"),
            (vec![(0.0, f64::NAN, Straight), (90.0, 3.0, Straight)], "第 1 點"),
        ] {
            let e = Course::new(&diagram(&points, 10.0), 1.0).unwrap_err();
            assert!(e.contains(word), "{e}");
        }
    }
}
