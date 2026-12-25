//! Cams with a groove or ridge around them, which moves a roller along or across their axis: barrel cams, and those made of other
//! bodies of revolution.
//!
//! The sides of the groove are what the roller leaves of the body on its way (its envelope), so the roller touches them along its
//! whole depth. Own frame of the cam: the axis is Z, the body begins at z = 0 and the roller stands above it (+Y) at the cam angle 0.

use crate::brep::*;
use crate::bspline::*;
use crate::geom::*;
use crate::motion::{Course, Piece};
use crate::solids::flipped;
use crate::spatial::{self, Body, Contact, Pose, Ride, Way};
use std::f64::consts::{FRAC_PI_2, TAU};

/// Accuracy of the walls and their edges [mm]. CAD programs allow 1e-7 mm between an edge and its faces.
const WALL_FIT: f64 = 4e-8;

/// Heights in the groove through which the walls are fitted, as shares of its depth.
const DEPTHS: [f64; 7] = [0.0, 1.0 / 6.0, 2.0 / 6.0, 0.5, 4.0 / 6.0, 5.0 / 6.0, 1.0];

/// Lower part of the groove of a conjugate cam. Its smaller roller touches only the outer side (barrel: the upper wall), the roller above
/// it only the other one.
#[derive(Clone, Copy, Debug)]
pub struct Step {
    /// Depth of the upper part.
    pub depth: f64,
    /// Radius of the smaller roller, and distance of the wall it touches from its middle.
    pub roller: f64,
    pub half: f64,
    /// How much further away the walls are that no roller touches.
    pub relief: f64,
}

/// A ridge instead of a groove, between two rollers.
#[derive(Clone, Copy, Debug)]
pub struct Rib {
    /// Distance of the second roller, which is the lower one, from the first: millimeters, or the angle if they swing.
    pub spacing: f64,
    /// Distance of the wall that the second roller touches from its middle.
    pub half: f64,
}

/// Part of the groove between two radii, with the distances of its lower and upper wall from the middle of the roller.
#[derive(Clone, Copy)]
struct Band {
    radii: [f64; 2],
    widths: [f64; 2],
}

/// What makes the cam an indexing cam: it turns a turret with many rollers by one pitch in every turn.
#[derive(Clone, Copy, Debug)]
pub struct Index {
    pub rollers: usize,
    /// Angle between them [rad].
    pub pitch: f64,
}

#[derive(Clone, Debug)]
pub struct Track {
    pub course: Course,
    /// +1 if the cam turns counter-clockwise.
    pub turn: f64,
    pub body: Body,
    /// Way of the (first) roller.
    pub ride: Ride,
    /// Levels of the outside of the body and of the bottom of the groove: the radii of a cylinder.
    pub outer: f64,
    pub floor: f64,
    /// Half of the width of the groove.
    pub half: f64,
    /// Lower part of the groove of a conjugate cam.
    pub step: Option<Step>,
    /// Ridge on a body with the level `floor`, instead of a groove.
    pub rib: Option<Rib>,
    /// End cam: a pipe with the inner radius `floor` whose upper end is the only wall, on a disc with this thickness.
    pub foot: Option<f64>,
    pub index: Option<Index>,
    /// Length of the body along its axis.
    pub length: f64,
}

/// Part of the groove in which the motion is smooth, counter-clockwise around the cam.
struct Strip<'a> {
    piece: &'a Piece,
    from: f64,
    to: f64,
}

/// Two walls of the groove.
const SIDES: [f64; 2] = [-1.0, 1.0];

impl Track {
    /// Direction of the axis of the roller, seen from the cam.
    pub fn direction(&self, angle: f64) -> f64 {
        FRAC_PI_2 - self.turn * angle
    }

    /// Turns in which the ridge of an indexing cam passes the body, and the only one of others.
    pub fn turns(&self) -> std::ops::RangeInclusive<i32> {
        if self.index.is_some() { -1..=2 } else { 0..=0 }
    }

    /// The motion at any angle; the turret of an indexing cam goes on in every turn.
    pub fn jet(&self, angle: f64) -> [f64; 4] {
        let Some(index) = self.index else { return self.course.jet(angle) };
        let turns = (angle / TAU).floor();
        let [s, v, a, j] = self.course.jet(angle - TAU * turns);
        [s + turns * index.pitch, v, a, j]
    }

    /// The same position, but not further than a quarter of a turn of the turret away from the cam: rollers on its far side come back there.
    fn near(&self, s: f64, below: f64) -> f64 {
        let Some(index) = self.index else { return s };
        let middle = 0.5 * index.pitch + below;
        s.clamp(middle - 1.5, middle + 1.5)
    }

    /// Axis of the first roller, or of the one that is `below` it, in the frame of the machine.
    pub fn pose(&self, s: f64, below: f64) -> Pose {
        self.ride.pose(s - below)
    }

    /// Distance from the start of the axis of a roller at which it reaches a level.
    pub fn depth(&self, pose: &Pose, level: f64) -> f64 {
        if matches!(self.body, Body::Cylinder) { (level * level - pose.start.x * pose.start.x).max(0.0).sqrt() } else { level }
    }

    fn is_plain(&self) -> bool {
        matches!(self.body, Body::Cylinder) && self.ride.is_plain()
    }

    pub fn is_globoid(&self) -> bool {
        matches!(self.body, Body::Globoid { .. })
    }

    /// Whether the roller swings around a pivot instead of moving along a line.
    pub fn swings(&self) -> bool {
        matches!(self.ride.way, Way::Swing { .. })
    }

    /// Millimeters that the roller moves per unit of the motion, in the middle of the contact.
    pub fn lever(&self) -> f64 {
        let pose = self.pose(0.5 * self.course.range[1], 0.0);
        pose.way(self.depth(&pose, self.middle())).norm()
    }

    /// The contact at a level: of the first roller, or of the one that is `below` it.
    pub fn contact(&self, jet: [f64; 4], level: f64, below: f64) -> Contact {
        let pose = self.pose(jet[0], below);
        spatial::contact(&pose, self.depth(&pose, level), jet, self.turn)
    }

    /// Radius at which the lower part of the groove begins.
    pub fn ledge(&self) -> f64 {
        self.outer - self.step.map_or(0.0, |s| s.depth)
    }

    /// Level of the body at its ends.
    fn edge(&self) -> f64 {
        if self.rib.is_some() { self.floor } else { self.outer }
    }

    /// Radius of the body at its back or front end.
    pub fn end(&self, end: usize) -> f64 {
        if self.foot.is_some() && end == 1 {
            return self.floor;
        }
        self.body.radius(self.edge(), end as f64 * self.length)
    }

    /// Largest radius of the body.
    pub fn largest(&self) -> f64 {
        let ends = [0, 1].map(|i| self.body.radius(self.outer, i as f64 * self.length));
        let middle = if matches!(self.body, Body::Sphere { .. }) { self.outer } else { 0.0 };
        ends.into_iter().fold(middle, f64::max)
    }

    /// From the bottom of the groove to the outside.
    fn bands(&self) -> Vec<Band> {
        if let Some(r) = self.rib {
            return vec![Band { radii: [self.floor, self.outer], widths: [r.half, self.half] }];
        }
        match self.step {
            None => vec![Band { radii: [self.floor, self.outer], widths: [self.half; 2] }],
            Some(s) => vec![
                Band { radii: [self.floor, self.ledge()], widths: [s.half + s.relief, s.half] },
                Band { radii: [self.ledge(), self.outer], widths: [self.half, self.half + s.relief] },
            ],
        }
    }

    /// Point where a roller with the radius `w` touches the lower (-1) or upper (+1) wall at the level `r`: the first roller, or the one
    /// that is `below` it.
    fn wall(&self, [s, v, ..]: [f64; 4], angle: f64, r: f64, side: f64, w: f64, below: f64) -> V3 {
        if !self.is_plain() {
            let (s, v) = if self.near(s, below) == s { (s, v) } else { (self.near(s, below), 0.0) };
            return spatial::touch(&self.body, &self.pose(s, below), v, self.turn, r, side, w).rot_z(-self.turn * angle);
        }
        // rise per angle around the cam
        let slope = -self.turn * v;
        let (k, rr) = (slope * slope, r * r);
        // the distance along the axis of the roller belonging to r
        let b = rr - k;
        let along = (0.5 * (b + (b * b + 4.0 * k * (rr - w * w)).sqrt())).sqrt();
        let n = side * w / (k + along * along).sqrt();
        let (sin, cos) = self.direction(angle).sin_cos();
        let across = -slope * n;
        v3(along * cos - across * sin, along * sin + across * cos, self.ride.start.z + s - below + along * n)
    }

    /// Point on the lower (0) or upper (1) wall of the groove or ridge that the roller with the radius `w` touches.
    pub fn side(&self, piece: &Piece, angle: f64, r: f64, side: usize, w: f64) -> V3 {
        self.side_at(piece.jet(angle), angle, r, side, w)
    }

    pub(crate) fn side_at(&self, jet: [f64; 4], angle: f64, r: f64, side: usize, w: f64) -> V3 {
        match self.rib {
            // the ridge lies between the rollers
            Some(rib) if side == 0 => self.wall(jet, angle, r, 1.0, w, rib.spacing),
            Some(_) => self.wall(jet, angle, r, -1.0, w, 0.0),
            None => self.wall(jet, angle, r, SIDES[side], w, 0.0),
        }
    }

    /// A cutter that is moved aside by `off` from a roller, towards higher positions, at the level `r`: where its axis starts, like that of
    /// the roller, and its direction, in the frame of the machine.
    pub fn cutter(&self, jet: [f64; 4], r: f64, off: f64, below: f64) -> [V3; 2] {
        let pose = self.pose(self.near(jet[0], below), below);
        let h = self.depth(&pose, r);
        let aside = if off == 0.0 { V3::ZERO } else { spatial::contact(&pose, h, jet, self.turn).normal * off };
        [pose.start + aside, pose.axis]
    }

    /// Radius with which the side of the body is unrolled.
    pub fn reference(&self) -> f64 {
        if matches!(self.body, Body::Cone { .. }) { self.body.radius(self.outer, 0.0) } else { self.outer }
    }

    /// Distance along the side from the back end.
    pub fn height(&self, q: V3) -> f64 {
        let from = |z: f64| self.body.along(v3(self.body.radius(self.outer, z), 0.0, z));
        match self.body {
            Body::Cylinder => q.z,
            Body::Cone { .. } => self.body.along(q) - from(0.0),
            _ => (self.body.along(q) - from(0.0)) * self.body.bow(self.outer),
        }
    }

    /// Length of the side.
    pub fn tall(&self) -> f64 {
        self.height(v3(self.body.radius(self.outer, self.length), 0.0, self.length))
    }

    /// A point of the cam at the cam angle `angle` on the unrolled side: arc length in the direction of growing cam angles and height.
    pub fn chart(&self, q: V3, angle: f64) -> V3 {
        let beside = q.with_z(0.0).rot_z(-self.direction(angle)).angle();
        v2(self.reference() * (angle - self.turn * beside), self.height(q))
    }

    /// Middle of a roller at the outside of the body, on the unrolled side.
    pub fn center(&self, s: f64, angle: f64, below: f64) -> V3 {
        let pose = self.pose(self.near(s, below), below);
        self.chart(pose.point(self.depth(&pose, self.outer)).rot_z(-self.turn * angle), angle)
    }

    /// The point of a wall on the unrolled side.
    pub fn unrolled(&self, piece: &Piece, angle: f64, r: f64, side: usize, w: f64) -> V3 {
        self.chart(self.side(piece, angle, r, side, w), angle)
    }

    /// Smallest thickness of the ridge, at its foot or at its top.
    pub fn thickness(&self, step: f64) -> f64 {
        let half = self.rib.map_or(self.half, |r| r.half);
        let levels = if self.is_plain() { vec![self.floor] } else { vec![self.floor, self.outer] };
        let line = |level: f64, side: usize, w: f64| sparse(self.line(step, level, side, w), step);
        levels.into_iter().map(|r| apart(&line(r, 0, half), &line(r, 1, self.half), self.index.is_none())).fold(f64::INFINITY, f64::min)
    }

    /// Radius of the largest roller that the bend of the groove allows [mm].
    pub fn bend(&self, jet: [f64; 4], below: f64) -> f64 {
        if !self.is_plain() {
            return self.contact(jet, self.floor, below).room().min(self.contact(jet, self.outer, below).room());
        }
        let slope = jet[1] / self.floor;
        self.floor * self.floor * (1.0 + slope * slope).powf(1.5) / jet[2].abs()
    }

    /// Pressure angle at a level [rad].
    pub fn pressure(&self, jet: [f64; 4], level: f64, below: f64) -> f64 {
        if self.is_plain() { (jet[1].abs() / level).atan() } else { self.contact(jet, level, below).pressure_angle }
    }

    /// Level halfway along the contact, which counts for the pressure angle; of two rollers of the lower one, where it is larger.
    pub fn middle(&self) -> f64 {
        0.5 * (self.floor + if self.step.is_some() { self.ledge() } else { self.outer })
    }

    fn strips(&self) -> Vec<Strip<'_>> {
        let mut out: Vec<Strip> = self.course.pieces.iter().map(|p| Strip { piece: p, from: p.from, to: p.to }).collect();
        if self.turn > 0.0 {
            out.reverse();
            out.iter_mut().for_each(|s| std::mem::swap(&mut s.from, &mut s.to));
        }
        out
    }

    /// Adds the walls of a part of the groove. `ts`: how the edges along every strip are divided.
    fn band(&self, s: &mut Solid, strips: &[Strip], b: &Band, ts: &[Vec<f64>]) -> Walls {
        let n = strips.len();
        let at = |i: usize, t: f64, d: f64, side: usize| {
            let g = &strips[i];
            self.side(g.piece, g.from + (g.to - g.from) * t, b.level(d), side, b.widths[side])
        };
        // where the strips meet: vertices at the bottom and at the top, and the edge between them
        let sides: &[usize] = if self.foot.is_some() { &[0] } else { &[0, 1] };
        let corners: Vec<Vec<[usize; 2]>> = (0..n).map(|i| sides.iter().map(|&side| [0.0, 1.0].map(|d| s.vertex(at(i, 0.0, d, side)))).collect()).collect();
        let still: Vec<bool> = strips.iter().map(|g| g.piece.jet(g.from)[1].abs() < 1e-12).collect();
        let ribs: Vec<Vec<usize>> = (0..n).map(|i| sides.iter().map(|&side| cross_edge(s, corners[i][side], still[i], COLUMNS, &|d| at(i, 0.0, d, side))).collect()).collect();
        let edges = (0..n).map(|i| {
            let k = (i + 1) % n;
            let faces = sides.iter().map(|&side| {
                let wall = Wall {
                    at: &|t, d| at(i, t, d, side),
                    dwell: strips[i].piece.dwell,
                    down: self.faces_down(side),
                    ts: &ts[i],
                    columns: COLUMNS,
                    ribs: [ribs[i][side], ribs[k][side]],
                    corners: [corners[i][side], corners[k][side]],
                };
                wall.add(s)
            });
            faces.collect()
        });
        let edges = edges.collect();
        Walls { corners, edges }
    }

    /// The walls of a groove face each other, those of a ridge do not.
    pub(crate) fn faces_down(&self, side: usize) -> bool {
        (side == 1) != self.rib.is_some()
    }

    /// Adds the sides of the body with the groove or ridge. Returns the outlines of its ends.
    pub fn build(&self, s: &mut Solid, tol: f64) -> Result<[Vec<OEdge>; 2], String> {
        if self.index.is_some() {
            return crate::thread::build(self, s, tol);
        }
        let strips = self.strips();
        let n = strips.len();
        let bands = self.bands();
        // the parts of the groove are divided in the same way, so that they fit together
        let ts: Vec<Vec<f64>> = strips
            .iter()
            .map(|g| {
                let family = |t: f64| {
                    let angle = g.from + (g.to - g.from) * t;
                    let points = bands.iter().flat_map(|b| {
                        [0, 1].into_iter().flat_map(move |side| [0.0, 0.5, 1.0].map(|d| self.side(g.piece, angle, b.level(d), side, b.widths[side])))
                    });
                    points.collect::<Vec<V3>>()
                };
                chord_params(family, tol)
            })
            .collect();
        let walls: Vec<Walls> = bands.iter().map(|b| self.band(s, &strips, b, &ts)).collect();
        let rim = |band: usize, side: usize, d: usize| {
            let w = &walls[band];
            Rim { edges: w.edges.iter().map(|e| e[side][d]).collect(), corners: w.corners.iter().map(|c| c[side][d]).collect() }
        };

        // the surfaces beside the walls are divided only where a segment of the motion begins: the roller stands still there
        let first: Vec<usize> = (0..n).filter(|&i| strips[i].piece.segment != strips[(i + n - 1) % n].piece.segment).collect();
        let body = &self.body;
        if let Some(foot) = self.foot {
            // a pipe: only its upper end is a wall
            let outside = shell(s, Side { body, level: self.outer, z: 0.0, rim: &rim(0, 0, 1), above: false, inward: false }, &first, tol);
            let inside = shell(s, Side { body, level: self.floor, z: foot, rim: &rim(0, 0, 0), above: false, inward: true }, &first, tol);
            return Ok([outside, inside]);
        }
        let ridge = self.rib.is_some();
        // the bottom of the groove or the top of the ridge
        ring(s, body, if ridge { self.outer } else { self.floor }, &first, &rim(0, 0, ridge as usize), &rim(0, 1, ridge as usize), tol);
        if walls.len() == 2 {
            ring(s, body, self.ledge(), &first, &rim(1, 0, 0), &rim(0, 0, 1), tol);
            ring(s, body, self.ledge(), &first, &rim(0, 1, 1), &rim(1, 1, 0), tol);
        }
        // the body on both sides of the groove or ridge
        Ok([0, 1].map(|side| {
            let rim = rim(walls.len() - 1, side, !ridge as usize);
            shell(s, Side { body, level: self.edge(), z: side as f64 * self.length, rim: &rim, above: side == 1, inward: false }, &first, tol)
        }))
    }

    /// The body alone, with closed ends.
    #[cfg(test)]
    pub fn solid(&self, tol: f64) -> Result<Solid, String> {
        let mut s = Solid::default();
        let ends = self.build(&mut s, tol)?;
        use crate::solids::flat;
        for (i, outline) in ends.into_iter().enumerate() {
            flat(&mut s, i as f64 * self.foot.unwrap_or(self.length), i == 1, vec![outline]);
        }
        crate::solids::finished(s)
    }

    /// Whether the ends of an indexing cam lie beside all parts of the ridge that run straight around it, as they would split these.
    pub(crate) fn ends_are_clear(&self) -> bool {
        let far = 0.1 * self.half;
        let still = self.turns().flat_map(|t| self.course.pieces.iter().filter(|p| p.dwell).map(move |p| p.from + t as f64 * TAU));
        still.flat_map(|a| [(0, self.rib.map_or(self.half, |r| r.half)), (1, self.half)].map(|w| (a, w))).all(|(a, (side, w))| {
            let [z0, z1] = [self.floor, self.outer].map(|r| self.side_at(self.jet(a), a, r, side, w).z);
            [0.0, self.length].into_iter().all(|end| z0.max(z1) < end - far || z0.min(z1) > end + far)
        }) && self.ends_are_short()
    }

    /// Whether the edges that the ends cut out of the walls do not follow the walls for long.
    fn ends_are_short(&self) -> bool {
        let walls = [(0, self.rib.map_or(self.half, |r| r.half)), (1, self.half)];
        walls.into_iter().all(|(side, w)| {
            let mut at = [[f64::NAN; 2]; 2];
            for a in self.turns().flat_map(|t| self.course.samples(0.035).map(move |(_, a)| a + t as f64 * TAU)) {
                for (depth, r) in [self.floor, self.outer].into_iter().enumerate() {
                    let z = self.side_at(self.jet(a), a, r, side, w).z;
                    for (end, first) in at.iter_mut().enumerate() {
                        if z > end as f64 * self.length && first[depth].is_nan() {
                            first[depth] = a;
                        }
                    }
                }
            }
            at.into_iter().all(|[a, b]| (a - b).abs() < 2.5)
        })
    }

    /// Points of a wall that lie on the body, over the whole turn or, of an indexing cam, from one end to the other.
    fn line(&self, step: f64, level: f64, side: usize, w: f64) -> Vec<V3> {
        if self.index.is_none() {
            return self.course.samples(step).map(|(p, a)| self.side(p, a, level, side, w)).collect();
        }
        let turns = self.turns().flat_map(|t| self.course.samples(step).map(move |(_, a)| a + t as f64 * TAU));
        turns.map(|a| self.side_at(self.jet(a), a, level, side, w)).filter(|q| (0.0..=self.length).contains(&q.z)).collect()
    }

    /// How deep a roller cuts into the walls anywhere else than where it touches them [mm].
    pub fn overlap(&self) -> f64 {
        let bands = self.bands();
        if let Some(r) = self.rib {
            let beside = |k: f64, sides: &[usize], half: f64| self.overlap_in(&bands[0], sides, half, k);
            if let Some(index) = self.index {
                // every roller has its own ridge on both sides
                let reach = (index.rollers as f64 / 4.0).floor().clamp(1.0, 3.0) as i32;
                return (-reach..=reach).map(|k| beside(k as f64 * index.pitch, &[0, 1], self.half.min(r.half))).fold(0.0, f64::max);
            }
            // every roller on its side of the ridge
            return beside(0.0, &[1], self.half).max(beside(r.spacing, &[0], r.half));
        }
        let mut halves = vec![self.half];
        halves.extend(self.step.map(|s| s.half));
        let sides: &[usize] = if self.foot.is_some() { &[0] } else { &[0, 1] };
        bands.iter().rev().zip(halves).map(|(b, half)| self.overlap_in(b, sides, half, 0.0)).fold(0.0, f64::max)
    }

    /// The same for a roller with the radius `half`, `below` the first one, and some of the walls.
    fn overlap_in(&self, b: &Band, sides: &[usize], half: f64, below: f64) -> f64 {
        // points on large cams lie closer to each other than the size of the roller
        let step = (0.4 * half / self.largest()).clamp(0.05f64.to_radians(), 0.5f64.to_radians());
        let points: Vec<V3> = b.radii.into_iter().flat_map(|r| sides.iter().flat_map(move |side| self.line(step, r, *side, b.widths[*side]))).collect();
        let mut worst: f64 = 0.0;
        for (_, a) in self.course.samples(2.0 * step) {
            let pose = self.pose(self.jet(a)[0], below);
            let (start, axis) = (pose.start.rot_z(-self.turn * a), pose.axis.rot_z(-self.turn * a));
            let range = b.radii.map(|r| self.depth(&pose, r));
            for q in &points {
                let from = *q - start;
                let h = from.dot(axis);
                if h > range[0] - 0.5 * half && h < range[1] + 0.5 * half {
                    let off = from.dot(from) - h * h;
                    if off < half * half {
                        worst = worst.max(half - off.max(0.0).sqrt());
                    }
                }
            }
        }
        worst
    }
}

impl Band {
    fn level(&self, depth: f64) -> f64 {
        self.radii[0] + (self.radii[1] - self.radii[0]) * depth
    }
}

/// Usual number of cells of the walls between their lower and upper edges.
pub(crate) const COLUMNS: usize = 4;

/// Edge of a wall from the bottom to the top. `still`: the roller does not move, so it is straight.
pub(crate) fn cross_edge(s: &mut Solid, [v0, v1]: [usize; 2], still: bool, columns: usize, at: &dyn Fn(f64) -> V3) -> usize {
    let curve = if still {
        Curve::Line
    } else {
        let pts: Vec<V3> = DEPTHS.iter().map(|d| at(*d)).collect();
        Curve::BSpline(BSpline::interpolate(&pts, &DEPTHS, DEPTHS.len() - 1))
    };
    s.edge(curve, v0, v1, (0..=columns).map(|c| at(c as f64 / columns as f64)).collect())
}

/// Part of a wall between two cross edges, counter-clockwise around the cam.
pub(crate) struct Wall<'a> {
    /// The point at a share of the length and of the depth.
    pub at: &'a dyn Fn(f64, f64) -> V3,
    pub dwell: bool,
    pub down: bool,
    /// How the edges are divided, and in how many parts the cross edges.
    pub ts: &'a [f64],
    pub columns: usize,
    pub ribs: [usize; 2],
    /// Vertices at the bottom and at the top of both cross edges.
    pub corners: [[usize; 2]; 2],
}

impl Wall<'_> {
    /// Adds the face. Returns its edges at the bottom and at the top.
    pub fn add(&self, s: &mut Solid) -> [usize; 2] {
        let Wall { at, down, ts, ribs, corners, columns, .. } = self;
        let (surface, same, borders) = if self.dwell {
            // what a straight line leaves that turns around the axis
            let [foot, top] = [at(0.0, 0.0), at(0.0, 1.0)];
            let [(r0, z0), (r1, z1)] = [foot, top].map(|p| (p.xy_norm(), p.z));
            let ring = |r: f64, z: f64| Curve::Circle { center: V3::Z * z, axis: V3::Z, xdir: V3::X, radius: r };
            let (rise, wide) = (z1 - z0, r1 - r0);
            let up = if *down { -1.0 } else { 1.0 };
            let (axis, xdir) = (V3::Z, V3::X);
            if rise.abs() < 1e-11 {
                (Surface::Plane { origin: V3::Z * z0, normal: axis * up, xdir }, true, [ring(r0, z0), ring(r1, z0)])
            } else {
                // the normal that points up, away from the axis or towards it
                let outward = (up > 0.0) == (rise * wide.signum() < 0.0);
                let surface = if wide.abs() < 1e-11 {
                    Surface::Cylinder { origin: V3::ZERO, axis, xdir, radius: r0 }
                } else {
                    Surface::Cone { origin: axis * z0, axis: axis * (wide / rise).signum(), xdir, radius: r0, half_angle: (wide / rise).abs().atan() }
                };
                (surface, outward, [ring(r0, z0), ring(r1, z1)])
            }
        } else {
            let vs = BSpline::fit_degree(|t| [0.0, 0.5, 1.0].map(|d| at(t, d)).to_vec(), &[], WALL_FIT, 5).0;
            let pts: Vec<Vec<V3>> = DEPTHS.iter().map(|d| vs.iter().map(|t| at(*t, *d)).collect()).collect();
            let b = BSplineSurface::interpolate(&pts, &DEPTHS, &vs, [DEPTHS.len() - 1, 5]);
            let far = BSpline { ctrl: b.ctrl[b.ctrl.len() - 1].clone(), ..b.border_v() };
            let borders = [b.border_v(), far].map(Curve::BSpline);
            (Surface::BSpline(b), !down, borders)
        };
        let mut depth = 0;
        let along = borders.map(|curve| {
            let poly = ts.iter().map(|t| at(*t, depth as f64)).collect();
            let e = s.edge(curve, corners[0][depth], corners[1][depth], poly);
            depth += 1;
            e
        });
        let mut g: Vec<Vec<V3>> = (0..=*columns).map(|c| ts.iter().map(|t| at(*t, c as f64 / *columns as f64)).collect()).collect();
        // the same points as in the edges
        g[0].clone_from(&s.edges[along[0]].poly);
        g[*columns].clone_from(&s.edges[along[1]].poly);
        let last = ts.len() - 1;
        for (c, row) in g.iter_mut().enumerate() {
            (row[0], row[last]) = (s.edges[ribs[0]].poly[c], s.edges[ribs[1]].poly[c]);
        }
        let outline = vec![(ribs[0], true), (along[1], true), (ribs[1], false), (along[0], false)];
        let outline = if *down { flipped(outline) } else { outline };
        s.face(surface, same, vec![outline], FaceMesh::Grid { g, flip: *down });
        along
    }
}

/// Every so many of the points that a turn has about as many as with this step [rad]: motions of many pieces have more.
pub fn sparse(line: Vec<V3>, step: f64) -> Vec<V3> {
    let every = (line.len() as f64 * step / std::f64::consts::TAU).floor().max(1.0) as usize;
    line.into_iter().step_by(every).collect()
}

/// Smallest distance between two lines, which may be closed.
pub fn apart(a: &[V3], b: &[V3], closed: bool) -> f64 {
    // parts of the second line with a point and how far they reach from it, to skip those that are too far away
    let last = b.len().saturating_sub(!closed as usize);
    let ends: Vec<[V3; 2]> = (0..last).map(|i| [b[i], b[(i + 1) % b.len()]]).collect();
    let parts: Vec<(V3, f64, &[[V3; 2]])> = ends.chunks(12).map(|c| (c[c.len() / 2][0], c.iter().flatten().map(|p| p.dist(c[c.len() / 2][0])).fold(0.0, f64::max), c)).collect();
    let mut best = f64::INFINITY;
    for p in a {
        for (middle, reach, part) in &parts {
            if p.dist(*middle) - reach < best {
                best = part.iter().map(|e| dist_point_segment(*p, e[0], e[1])).fold(best, f64::min);
            }
        }
    }
    best
}

/// Vertices and edges of the walls of a part of the groove: [strip][side][bottom, top].
struct Walls {
    corners: Vec<Vec<[usize; 2]>>,
    edges: Vec<Vec<[usize; 2]>>,
}

/// One edge of a wall around the whole cam.
struct Rim {
    edges: Vec<usize>,
    corners: Vec<usize>,
}

impl Rim {
    fn chain(&self, strips: &[usize]) -> Vec<OEdge> {
        strips.iter().map(|m| (self.edges[*m], true)).collect()
    }

    fn poly(&self, s: &Solid, strips: &[usize]) -> Vec<V3> {
        let mut out: Vec<V3> = Vec::new();
        for m in strips {
            let p = &s.edges[self.edges[*m]].poly;
            out.extend(&p[(!out.is_empty()) as usize..]);
        }
        out
    }
}

/// The strips from every one of `first` to the next one.
fn members(first: &[usize], n: usize) -> Vec<Vec<usize>> {
    let next = |a: usize| first[(a + 1) % first.len()];
    first.iter().enumerate().map(|(a, &i)| (0..(next(a) + n - i - 1) % n + 1).map(|c| (i + c) % n).collect()).collect()
}

/// Part of a surface around the axis between two chains of edges, counter-clockwise, and two lines across. `inward`: seen from the axis.
fn level_face(s: &mut Solid, (body, level): (&Body, f64), low: Vec<OEdge>, high: Vec<OEdge>, lines: [usize; 2], g: Vec<Vec<V3>>, inward: bool) {
    let mut outline = low;
    outline.push((lines[1], true));
    outline.extend(flipped(high));
    outline.push((lines[0], false));
    let (surface, outward) = body.surface(level);
    let outline = if inward { flipped(outline) } else { outline };
    s.face(surface, outward != inward, vec![outline], FaceMesh::Grid { g, flip: inward });
}

/// Points between two on the same level, both included.
pub(crate) fn between(body: &Body, level: f64, p: V3, q: V3, steps: usize) -> Vec<V3> {
    let (turn, from, angle) = (angle_between(p, q), body.along(p), p.angle());
    let rise = body.along(q) - from;
    let inner = (1..steps).map(|c| c as f64 / steps as f64).map(|t| body.point(level, from + rise * t, angle + turn * t));
    std::iter::once(p).chain(inner).chain([q]).collect()
}

/// Edge across a level between two vertices, usually along the side of the body.
pub(crate) fn level_edge(s: &mut Solid, body: &Body, level: f64, [v0, v1]: [usize; 2], steps: usize) -> usize {
    let [p, q] = [v0, v1].map(|v| s.vertices[v]);
    let poly = between(body, level, p, q, steps);
    let turn = angle_between(p, q);
    let (from, rise) = (body.along(p), body.along(q) - body.along(p));
    let curve = if turn.abs() * p.xy_norm() < 1e-9 {
        body.side(level, p.angle(), rise > 0.0)
    } else {
        let mut b = BSpline::fit_degree(|t| vec![body.point(level, from + rise * t, p.angle() + turn * t)], &[], WALL_FIT, 5).1.remove(0);
        let last = b.ctrl.len() - 1;
        (b.ctrl[0], b.ctrl[last]) = (p, q);
        Curve::BSpline(b)
    };
    s.edge(curve, v0, v1, poly)
}

/// Number of cells between points of a level that are so far apart, around the axis and along the side.
fn cells(body: &Body, level: f64, ends: impl Iterator<Item = (V3, V3)>, tol: f64) -> usize {
    let [mut spread, mut rise, mut radius] = [0.0f64; 3];
    for (p, q) in ends {
        spread = spread.max(angle_between(p, q).abs());
        rise = rise.max((body.along(p) - body.along(q)).abs());
        radius = radius.max(p.xy_norm());
    }
    let bow = body.bow(level);
    arc_segments(radius, spread, tol, 0.1).max(if bow.is_finite() { arc_segments(bow, rise, tol, 0.1) } else { 1 })
}

/// Surface around the whole cam between two edges of walls: the bottom of the groove, or a step beside it.
fn ring(s: &mut Solid, body: &Body, level: f64, first: &[usize], low: &Rim, high: &Rim, tol: f64) {
    // as many cells across everywhere, so that neighbors fit together
    let polys = |s: &Solid, r: &Rim| r.edges.iter().flat_map(|e| s.edges[*e].poly.clone()).collect::<Vec<V3>>();
    let steps = cells(body, level, polys(s, low).into_iter().zip(polys(s, high)), tol);
    // rounding aside both ends of the lines are at the same angle, except between rollers on an arm
    let lines: Vec<usize> = first.iter().map(|&i| level_edge(s, body, level, [low.corners[i], high.corners[i]], steps)).collect();
    for (a, members) in members(first, low.edges.len()).into_iter().enumerate() {
        let g = low.poly(s, &members).into_iter().zip(high.poly(s, &members)).map(|(p, q)| between(body, level, p, q, steps)).collect();
        level_face(s, (body, level), low.chain(&members), high.chain(&members), [lines[a], lines[(a + 1) % lines.len()]], g, false);
    }
}

/// The surface between the edge of a wall and an end of the body.
struct Side<'a> {
    body: &'a Body,
    level: f64,
    /// Height of the end.
    z: f64,
    rim: &'a Rim,
    /// Whether the end lies above the wall.
    above: bool,
    inward: bool,
}

/// Adds the surface; returns the outline of the end.
fn shell(s: &mut Solid, Side { body, level, z, rim, above, inward }: Side, first: &[usize], tol: f64) -> Vec<OEdge> {
    let radius = body.radius(level, z);
    let end = |p: V3| (p.with_z(0.0) * (radius / p.xy_norm())).with_z(z);
    let all: Vec<V3> = rim.edges.iter().flat_map(|e| s.edges[*e].poly.clone()).collect();
    let steps = cells(body, level, all.into_iter().map(|p| (p, end(p))), tol);
    // lines from the end of the body to the groove
    let ends: Vec<usize> = first.iter().map(|&i| { let p = end(s.vertices[rim.corners[i]]); s.vertex(p) }).collect();
    let pairs = first.iter().zip(&ends).map(|(&i, end)| if above { [rim.corners[i], *end] } else { [*end, rim.corners[i]] });
    let uprights: Vec<usize> = pairs.map(|ends| level_edge(s, body, level, ends, steps)).collect();
    let mut outline = Vec::new();
    for (a, members) in members(first, rim.edges.len()).into_iter().enumerate() {
        let b = (a + 1) % first.len();
        let edge = rim.poly(s, &members);
        let curve = Curve::Circle { center: V3::Z * z, axis: V3::Z, xdir: V3::X, radius };
        let arc = s.edge(curve, ends[a], ends[b], edge.iter().map(|p| end(*p)).collect());
        let flat = s.edges[arc].poly.clone();
        let (low, high) = if above { (edge, flat) } else { (flat, edge) };
        let g = low.into_iter().zip(high).map(|(p, q)| between(body, level, p, q, steps)).collect();
        let (below, over) = if above { (rim.chain(&members), vec![(arc, true)]) } else { (vec![(arc, true)], rim.chain(&members)) };
        level_face(s, (body, level), below, over, [uprights[a], uprights[b]], g, inward);
        outline.push((arc, true));
    }
    outline
}

/// Angle around Z from one point to another, between -pi and pi.
pub(crate) fn angle_between(p: V3, q: V3) -> f64 {
    (p.x * q.y - p.y * q.x).atan2(p.x * q.x + p.y * q.y)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::mesh_solid;
    use crate::params::{Example, Law};
    use std::f64::consts::PI;

    fn straight(z: f64) -> Ride {
        Ride { start: V3::Z * z, axis: V3::Y, way: Way::Slide(V3::Z) }
    }

    fn track(law: Law, turn: f64) -> Track {
        let mut m = Example::Barrel.spec().motion;
        m.segments.iter_mut().for_each(|s| s.law = law);
        let course = Course::new(&m, 1.0).unwrap();
        Track { course, turn, body: Body::Cylinder, ride: straight(15.0), outer: 40.0, floor: 32.0, half: 8.0, step: None, rib: None, foot: None, index: None, length: 60.0 }
    }

    /// Wall points lie on the roller, at the wanted radius, and the roller moves along the wall there.
    #[test]
    fn walls_touch_the_roller() {
        for turn in [1.0, -1.0] {
            let t = track(Law::Cycloidal, turn);
            for (piece, a) in t.course.samples(0.1) {
                for r in [32.0, 35.0, 40.0] {
                    for side in SIDES {
                        let q = t.wall(piece.jet(a), a, r, side, 8.0, 0.0);
                        assert!((q.xy_norm() - r).abs() < 1e-10);
                        let (sin, cos) = t.direction(a).sin_cos();
                        let off = v2(-sin, cos) * (q.y * cos - q.x * sin) + V3::Z * (q.z - 15.0 - piece.jet(a)[0]);
                        assert!((off.norm() - 8.0).abs() < 1e-10 && off.z * side > 0.0);
                        let speed = V3::Z.cross(q) * -turn + V3::Z * piece.jet(a)[1];
                        assert!(speed.dot(off).abs() < 1e-8, "{}", speed.dot(off));
                    }
                }
            }
            assert!(t.overlap() < 1e-3, "{}", t.overlap());
        }
    }

    #[test]
    fn grooves_are_closed_solids() {
        for law in Law::ALL {
            for turn in [1.0, -1.0] {
                let mut s = track(law, turn).solid(0.01).unwrap();
                let m = mesh_solid(&mut s).unwrap();
                assert_eq!(m.open_edges(), 0, "{law:?}");
                // cylinder minus a groove of the width 16: its section by a cylinder of the radius r has the same area
                // as a roller moved around the cam, about 2 pi r x 16
                let expected = PI * 1600.0 * 60.0 - 16.0 * PI * (1600.0 - 1024.0);
                assert!((m.volume() / expected - 1.0).abs() < 0.02, "{law:?} {} {expected}", m.volume());
            }
        }
    }

    #[test]
    fn stepped_grooves_are_closed_solids() {
        for law in Law::ALL {
            for turn in [1.0, -1.0] {
                let mut t = track(law, turn);
                (t.floor, t.step) = (26.0, Some(Step { depth: 7.0, roller: 6.0, half: 6.0, relief: 0.5 }));
                assert!(t.overlap() < 1e-3, "{}", t.overlap());
                let m = mesh_solid(&mut t.solid(0.01).unwrap()).unwrap();
                assert_eq!(m.open_edges(), 0, "{law:?}");
                let expected = PI * 1600.0 * 60.0 - 16.5 * PI * (1600.0 - 1089.0) - 12.5 * PI * (1089.0 - 676.0);
                assert!((m.volume() / expected - 1.0).abs() < 0.02, "{law:?} {} {expected}", m.volume());
            }
        }
    }

    #[test]
    fn ridges_are_closed_solids() {
        for law in Law::ALL {
            for turn in [1.0, -1.0] {
                let mut t = track(law, turn);
                (t.ride, t.rib) = (straight(40.0), Some(Rib { spacing: 26.0, half: 8.0 }));
                assert!(t.overlap() < 1e-3, "{}", t.overlap());
                assert!((2.0..10.0).contains(&t.thickness(0.02)), "{}", t.thickness(0.02));
                let m = mesh_solid(&mut t.solid(0.01).unwrap()).unwrap();
                assert_eq!(m.open_edges(), 0, "{law:?}");
                let (r, f) = (t.outer * t.outer, t.floor * t.floor);
                // where the ridge runs at an angle it takes less room
                let expected = [0.7, 1.0].map(|share| PI * (f * t.length + 10.0 * share * (r - f)));
                assert!((expected[0]..expected[1] * 1.001).contains(&m.volume()), "{law:?} {} {expected:?}", m.volume());
            }
        }
    }

    /// The general way to calculate walls gives the same as the formulas for a plain groove.
    #[test]
    fn general_and_plain_walls() {
        for turn in [1.0, -1.0] {
            let t = track(Law::Cycloidal, turn);
            for (piece, a) in t.course.samples(0.1) {
                let jet = piece.jet(a);
                for (r, side) in [(32.0, 1.0), (40.0, -1.0)] {
                    let q = spatial::touch(&t.body, &t.pose(jet[0], 0.0), jet[1], turn, r, side, 8.0).rot_z(-turn * a);
                    assert!(q.dist(t.wall(jet, a, r, side, 8.0, 0.0)) < 1e-9);
                }
                let c = t.contact(jet, 32.0, 0.0);
                let bend = 1.0 / c.curvature.abs();
                let slope = jet[1] / 32.0;
                let plain = 1024.0 * (1.0 + slope * slope).powf(1.5) / jet[2].abs();
                assert!((1.0 / bend - 1.0 / plain).abs() < 1e-9 && c.room() <= bend, "{bend} {plain}");
                assert!((t.contact(jet, 36.0, 0.0).pressure_angle - (jet[1].abs() / 36.0).atan()).abs() < 1e-7);
            }
        }
    }

    /// Grooves on other bodies, and for rollers on arms.
    #[test]
    fn other_bodies_are_closed_solids() {
        for turn in [1.0, -1.0] {
            for k in 0..4 {
                let mut t = track(Law::ModifiedSine, turn);
                let unit = 1f64.to_radians();
                let swing = |m: f64| Course::of(&crate::params::Example::PlateArm.spec().motion, m, crate::params::Cycle::Turn).unwrap();
                match k {
                    0 => {
                        t.course = swing(unit);
                        let pivot = v3(-70.0, 0.0, 30.0);
                        t.ride = Ride { start: pivot + v3(70.0, 0.0, -12.0), axis: V3::Y, way: Way::Swing { pivot, hinge: -V3::Y } };
                    }
                    1 => {
                        let angle = 0.5f64;
                        let way = v3(0.0, -angle.sin(), angle.cos());
                        (t.body, t.length) = (Body::Cone { angle }, 50.0);
                        t.ride = Ride { start: way * (-40.0 * angle.tan() + 20.0), axis: v3(0.0, angle.cos(), angle.sin()), way: Way::Slide(way) };
                    }
                    2 => {
                        t.course = swing(unit);
                        (t.body, t.length) = (Body::Sphere { z: 25.0 }, 50.0);
                        t.ride = Ride { start: V3::Z * 25.0, axis: spatial::turned(V3::Y, V3::X, -10.0 * unit), way: Way::Swing { pivot: V3::Z * 25.0, hinge: V3::X } };
                    }
                    _ => (t.foot, t.ride) = (Some(8.0), straight(40.0)),
                }
                let m = mesh_solid(&mut t.solid(0.01).unwrap()).unwrap();
                assert_eq!(m.open_edges(), 0, "{k} {turn}");
                assert!(t.overlap() < 2e-3, "{k}: {}", t.overlap());
                let body = {
                    let n = 4000;
                    let level = |z: f64| t.body.radius(t.outer, z).powi(2);
                    (0..n).map(|i| level(t.length * (i as f64 + 0.5) / n as f64)).sum::<f64>() * PI * t.length / n as f64
                };
                let groove = 16.0 * PI * (1600.0 - 1024.0);
                let expected = match k {
                    // the wall lies half of a groove below the roller
                    3 => {
                        let mean = t.course.samples(0.01).map(|(p, a)| p.jet(a)[0]).sum::<f64>() / t.course.samples(0.01).count() as f64;
                        PI * 1600.0 * 8.0 + PI * (1600.0 - 1024.0) * (40.0 + mean - 8.0 - 8.0)
                    }
                    1 => body - groove * 0.75,
                    _ => body - groove,
                };
                assert!((m.volume() / expected - 1.0).abs() < 0.05, "{k}: {} {expected}", m.volume());
            }
        }
    }
}
