//! Barrel cams: a cylinder with a groove around it, which moves a roller along the axis.
//!
//! The axis of the roller crosses that of the cam at a right angle. The sides of the groove are what the roller leaves of the
//! cylinder on its way (its envelope), so the roller touches them along its whole depth. Own frame of the cam: the axis is Z,
//! the cylinder begins at z = 0 and the roller stands above it (+Y) at the cam angle 0.

use crate::brep::*;
use crate::bspline::*;
use crate::geom::*;
use crate::motion::{Course, Piece};
use crate::solids::{flat, flipped};
use std::f64::consts::FRAC_PI_2;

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
    /// Distance of the second roller, which is the lower one, from the first.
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

#[derive(Clone, Debug)]
pub struct Track {
    pub course: Course,
    /// +1 if the cam turns counter-clockwise.
    pub turn: f64,
    /// Radius of the cylinder and of the bottom of the groove.
    pub outer: f64,
    pub floor: f64,
    /// Half of the width of the groove.
    pub half: f64,
    /// Lower part of the groove of a conjugate cam.
    pub step: Option<Step>,
    /// Ridge on a cylinder with the radius `floor`, instead of a groove.
    pub rib: Option<Rib>,
    /// Height of the (first) roller in its lowest position, and length of the cylinder.
    pub z0: f64,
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

    /// Radius at which the lower part of the groove begins.
    pub fn ledge(&self) -> f64 {
        self.outer - self.step.map_or(0.0, |s| s.depth)
    }

    /// Radius of the cylinder at its ends.
    pub fn radius(&self) -> f64 {
        if self.rib.is_some() { self.floor } else { self.outer }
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

    /// Point where a roller with the radius `w` touches the lower (-1) or upper (+1) wall at the distance `r` from the axis of the cam.
    pub fn wall(&self, piece: &Piece, angle: f64, r: f64, side: f64, w: f64) -> V3 {
        let [s, v, ..] = piece.jet(angle);
        // rise per angle around the cam
        let slope = -self.turn * v;
        let (k, rr) = (slope * slope, r * r);
        // the distance along the axis of the roller belonging to r
        let b = rr - k;
        let along = (0.5 * (b + (b * b + 4.0 * k * (rr - w * w)).sqrt())).sqrt();
        let n = side * w / (k + along * along).sqrt();
        let (sin, cos) = self.direction(angle).sin_cos();
        let across = -slope * n;
        v3(along * cos - across * sin, along * sin + across * cos, self.z0 + s + along * n)
    }

    /// Point on the lower (0) or upper (1) wall of the groove or ridge that the roller with the radius `w` touches.
    pub fn side(&self, piece: &Piece, angle: f64, r: f64, side: usize, w: f64) -> V3 {
        match self.rib {
            // the ridge lies between the rollers
            Some(rib) if side == 0 => self.wall(piece, angle, r, 1.0, w) - V3::Z * rib.spacing,
            Some(_) => self.wall(piece, angle, r, -1.0, w),
            None => self.wall(piece, angle, r, SIDES[side], w),
        }
    }

    /// The same point on the unrolled cylinder: arc length in the direction of growing cam angles and height.
    pub fn unrolled(&self, piece: &Piece, angle: f64, r: f64, side: usize, w: f64) -> V3 {
        let q = self.side(piece, angle, r, side, w);
        let beside = q.with_z(0.0).rot_z(-self.direction(angle)).angle();
        v2(self.outer * (angle - self.turn * beside), q.z)
    }

    /// Smallest thickness of the ridge, which is thinnest at its foot.
    pub fn thickness(&self, step: f64) -> f64 {
        let half = self.rib.map_or(self.half, |r| r.half);
        let [low, high] = [(0, half), (1, self.half)].map(|(side, w)| self.course.samples(step).map(|(p, a)| self.side(p, a, self.floor, side, w)).collect()).map(|line| sparse(line, step));
        apart(&low, &high)
    }

    /// Radius of curvature [mm] of the middle of the groove, unrolled at its bottom.
    pub fn bend(&self, [_, v, a, _]: [f64; 4]) -> f64 {
        let slope = v / self.floor;
        self.floor * self.floor * (1.0 + slope * slope).powf(1.5) / a.abs()
    }

    /// Radius halfway along the contact, which counts for the pressure angle; of two rollers of the lower one, where it is larger.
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
        let radius = |d: f64| b.radii[0] + (b.radii[1] - b.radii[0]) * d;
        let at = |i: usize, t: f64, d: f64, side: usize| {
            let g = &strips[i];
            self.side(g.piece, g.from + (g.to - g.from) * t, radius(d), side, b.widths[side])
        };
        const COLUMNS: usize = 4;
        let columns = |f: &dyn Fn(f64) -> V3| (0..=COLUMNS).map(|c| f(c as f64 / COLUMNS as f64)).collect::<Vec<V3>>();

        // where the strips meet: vertices at the bottom and at the top, and the edge between them
        let corners: Vec<[[usize; 2]; 2]> = (0..n).map(|i| [0, 1].map(|side| [0.0, 1.0].map(|d| s.vertex(at(i, 0.0, d, side))))).collect();
        let still: Vec<bool> = strips.iter().map(|g| g.piece.jet(g.from)[1].abs() < 1e-12).collect();
        let ribs: Vec<[usize; 2]> = (0..n)
            .map(|i| {
                [0, 1].map(|side| {
                    let [v0, v1] = corners[i][side];
                    let curve = if still[i] {
                        Curve::Line
                    } else {
                        let pts: Vec<V3> = DEPTHS.iter().map(|d| at(i, 0.0, *d, side)).collect();
                        Curve::BSpline(BSpline::interpolate(&pts, &DEPTHS, DEPTHS.len() - 1))
                    };
                    s.edge(curve, v0, v1, columns(&|d| at(i, 0.0, d, side)))
                })
            })
            .collect();

        let mut edges: Vec<[[usize; 2]; 2]> = Vec::new();
        for (i, g) in strips.iter().enumerate() {
            let k = (i + 1) % n;
            let ts = &ts[i];
            edges.push([0, 1].map(|side| {
                // the walls of a groove face each other, those of a ridge do not
                let down = (side == 1) != self.rib.is_some();
                let (surface, borders) = if g.piece.dwell {
                    let z = at(i, 0.0, 0.0, side).z;
                    let normal = if down { -V3::Z } else { V3::Z };
                    let ring = |d: f64| Curve::Circle { center: V3::Z * z, axis: V3::Z, xdir: V3::X, radius: radius(d) };
                    (Surface::Plane { origin: V3::Z * z, normal, xdir: V3::X }, [ring(0.0), ring(1.0)])
                } else {
                    let vs = BSpline::fit_degree(|t| [0.0, 0.5, 1.0].map(|d| at(i, t, d, side)).to_vec(), &[], WALL_FIT, 5).0;
                    let pts: Vec<Vec<V3>> = DEPTHS.iter().map(|d| vs.iter().map(|t| at(i, *t, *d, side)).collect()).collect();
                    let b = BSplineSurface::interpolate(&pts, &DEPTHS, &vs, [DEPTHS.len() - 1, 5]);
                    let far = BSpline { ctrl: b.ctrl[b.ctrl.len() - 1].clone(), ..b.border_v() };
                    let borders = [b.border_v(), far].map(Curve::BSpline);
                    (Surface::BSpline(b), borders)
                };
                let mut depth = 0.0;
                let along = borders.map(|curve| {
                    let poly = ts.iter().map(|t| at(i, *t, depth, side)).collect();
                    let e = s.edge(curve, corners[i][side][depth as usize], corners[k][side][depth as usize], poly);
                    depth += 1.0;
                    e
                });
                let mut g: Vec<Vec<V3>> = (0..=COLUMNS).map(|c| ts.iter().map(|t| at(i, *t, c as f64 / COLUMNS as f64, side)).collect()).collect();
                // the same points as in the edges
                g[0].clone_from(&s.edges[along[0]].poly);
                g[COLUMNS].clone_from(&s.edges[along[1]].poly);
                let last = ts.len() - 1;
                for (c, row) in g.iter_mut().enumerate() {
                    (row[0], row[last]) = (s.edges[ribs[i][side]].poly[c], s.edges[ribs[k][side]].poly[c]);
                }
                let outline = vec![(ribs[i][side], true), (along[1], true), (ribs[k][side], false), (along[0], false)];
                let plane = matches!(surface, Surface::Plane { .. });
                let outline = if down { flipped(outline) } else { outline };
                s.face(surface, plane || !down, vec![outline], FaceMesh::Grid { g, flip: down });
                along
            }));
        }
        Walls { corners, edges }
    }

    /// Adds the cylinder with its groove. Returns the outlines of its ends.
    pub fn build(&self, s: &mut Solid, tol: f64) -> [Vec<OEdge>; 2] {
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
                        let [r0, r1] = b.radii;
                        [0, 1].into_iter().flat_map(move |side| [r0, 0.5 * (r0 + r1), r1].map(|r| self.side(g.piece, angle, r, side, b.widths[side])))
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

        // cylinders, divided only where a segment of the motion begins: the roller stands still there
        let first: Vec<usize> = (0..n).filter(|&i| strips[i].piece.segment != strips[(i + n - 1) % n].piece.segment).collect();
        let ridge = self.rib.is_some();
        // the bottom of the groove or the top of the ridge
        ring(s, if ridge { self.outer } else { self.floor }, &first, &rim(0, 0, ridge as usize), &rim(0, 1, ridge as usize), tol);
        if walls.len() == 2 {
            ring(s, self.ledge(), &first, &rim(1, 0, 0), &rim(0, 0, 1), tol);
            ring(s, self.ledge(), &first, &rim(0, 1, 1), &rim(1, 1, 0), tol);
        }

        // the cylinder on both sides of the groove or ridge
        let radius = self.radius();
        let mut outlines = [Vec::new(), Vec::new()];
        for side in 0..2 {
            let rim = rim(walls.len() - 1, side, !ridge as usize);
            let z = side as f64 * self.length;
            // lines from the end of the cylinder to the groove
            let ends: Vec<usize> = first.iter().map(|&i| { let p = s.vertices[rim.corners[i]].with_z(z); s.vertex(p) }).collect();
            let uprights: Vec<usize> = first
                .iter()
                .zip(&ends)
                .map(|(&i, end)| if side == 0 { s.line(*end, rim.corners[i]) } else { s.line(rim.corners[i], *end) })
                .collect();
            for (a, members) in members(&first, n).into_iter().enumerate() {
                let b = (a + 1) % first.len();
                let edge = rim.poly(s, &members);
                let flat: Vec<V3> = edge.iter().map(|p| p.with_z(z)).collect();
                let curve = Curve::Circle { center: V3::Z * z, axis: V3::Z, xdir: V3::X, radius };
                let arc = s.edge(curve, ends[a], ends[b], flat);
                let flat = s.edges[arc].poly.clone();
                let (low, high) = if side == 0 { (flat, edge) } else { (edge, flat) };
                let g = low.into_iter().zip(high).map(|(p, q)| vec![p, q]).collect();
                let (below, above) = if side == 0 { (vec![(arc, true)], rim.chain(&members)) } else { (rim.chain(&members), vec![(arc, true)]) };
                cylinder(s, radius, below, above, [uprights[a], uprights[b]], g);
                outlines[side].push((arc, true));
            }
        }
        outlines
    }

    /// The cylinder alone, with closed ends.
    pub fn solid(&self, tol: f64) -> Result<Solid, String> {
        let mut s = Solid::default();
        let ends = self.build(&mut s, tol);
        for (i, outline) in ends.into_iter().enumerate() {
            flat(&mut s, i as f64 * self.length, i == 1, vec![outline]);
        }
        crate::solids::finished(s)
    }

    /// How deep a roller cuts into the walls anywhere else than where it touches them [mm].
    pub fn overlap(&self) -> f64 {
        let bands = self.bands();
        if let Some(r) = self.rib {
            // every roller on its side of the ridge
            return self.overlap_in(&bands[0], &[1], self.half, 0.0).max(self.overlap_in(&bands[0], &[0], r.half, -r.spacing));
        }
        let mut halves = vec![self.half];
        halves.extend(self.step.map(|s| s.half));
        bands.iter().rev().zip(halves).map(|(b, half)| self.overlap_in(b, &[0, 1], half, 0.0)).fold(0.0, f64::max)
    }

    /// The same for a roller with the radius `half`, `above` the first one, and some of the walls.
    fn overlap_in(&self, b: &Band, sides: &[usize], half: f64, above: f64) -> f64 {
        let step = 0.5f64.to_radians();
        let points: Vec<V3> = self
            .course
            .samples(step)
            .flat_map(|(p, a)| b.radii.into_iter().flat_map(move |r| sides.iter().map(move |side| self.side(p, a, r, *side, b.widths[*side]))))
            .collect();
        let mut worst: f64 = 0.0;
        for (_, a) in self.course.samples(2.0 * step) {
            let (sin, cos) = self.direction(a).sin_cos();
            let z = self.z0 + above + self.course.jet(a)[0];
            for q in &points {
                if (q.z - z).abs() < half && q.x * cos + q.y * sin > 0.0 {
                    worst = worst.max(half - (q.y * cos - q.x * sin).hypot(q.z - z));
                }
            }
        }
        worst
    }
}

/// Every so many of the points that a turn has about as many as with this step [rad]: motions of many pieces have more.
pub fn sparse(line: Vec<V3>, step: f64) -> Vec<V3> {
    let every = (line.len() as f64 * step / std::f64::consts::TAU).floor().max(1.0) as usize;
    line.into_iter().step_by(every).collect()
}

/// Smallest distance between two closed lines.
pub fn apart(a: &[V3], b: &[V3]) -> f64 {
    let ends = |i: usize| (b[i], b[(i + 1) % b.len()]);
    a.iter().flat_map(|p| (0..b.len()).map(move |i| dist_point_segment(*p, ends(i).0, ends(i).1))).fold(f64::INFINITY, f64::min)
}

/// Vertices and edges of the walls of a part of the groove: [strip][side][bottom, top].
struct Walls {
    corners: Vec<[[usize; 2]; 2]>,
    edges: Vec<[[usize; 2]; 2]>,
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

/// Part of a cylinder that is seen from outside, between two chains of edges and two lines along the axis.
fn cylinder(s: &mut Solid, radius: f64, low: Vec<OEdge>, high: Vec<OEdge>, lines: [usize; 2], g: Vec<Vec<V3>>) {
    let mut outline = low;
    outline.push((lines[1], true));
    outline.extend(flipped(high));
    outline.push((lines[0], false));
    let surface = Surface::Cylinder { origin: V3::ZERO, axis: V3::Z, xdir: V3::X, radius };
    s.face(surface, true, vec![outline], FaceMesh::Grid { g, flip: false });
}

/// Cylinder around the whole cam between two edges of walls: the bottom of the groove, or a step beside it.
fn ring(s: &mut Solid, radius: f64, first: &[usize], low: &Rim, high: &Rim, tol: f64) {
    // rounding aside both ends of the lines are at the same angle
    let lines: Vec<usize> = first.iter().map(|&i| s.line(low.corners[i], high.corners[i])).collect();
    // as many cells across everywhere, so that neighbors fit together
    let polys = |r: &Rim| r.edges.iter().flat_map(|e| s.edges[*e].poly.clone()).collect::<Vec<V3>>();
    let spread = polys(low).iter().zip(&polys(high)).map(|(p, q)| angle_between(*p, *q).abs()).fold(0.0, f64::max);
    let steps = arc_segments(radius, spread, tol, 0.1);
    for (a, members) in members(first, low.edges.len()).into_iter().enumerate() {
        let g = low.poly(s, &members).into_iter().zip(high.poly(s, &members)).map(|(p, q)| {
            let turn = angle_between(p, q);
            let inner = (1..steps).map(|c| c as f64 / steps as f64).map(|t| p.rot_z(turn * t).with_z(p.z + (q.z - p.z) * t));
            std::iter::once(p).chain(inner).chain([q]).collect()
        });
        let g = g.collect();
        cylinder(s, radius, low.chain(&members), high.chain(&members), [lines[a], lines[(a + 1) % lines.len()]], g);
    }
}

/// Angle around Z from one point to another, between -pi and pi.
fn angle_between(p: V3, q: V3) -> f64 {
    (p.x * q.y - p.y * q.x).atan2(p.x * q.x + p.y * q.y)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::mesh_solid;
    use crate::params::{Example, Law};
    use std::f64::consts::PI;

    fn track(law: Law, turn: f64) -> Track {
        let mut m = Example::Barrel.spec().motion;
        m.segments.iter_mut().for_each(|s| s.law = law);
        let course = Course::new(&m, 1.0).unwrap();
        Track { course, turn, outer: 40.0, floor: 32.0, half: 8.0, step: None, rib: None, z0: 15.0, length: 60.0 }
    }

    /// Wall points lie on the roller, at the wanted radius, and the roller moves along the wall there.
    #[test]
    fn walls_touch_the_roller() {
        for turn in [1.0, -1.0] {
            let t = track(Law::Cycloidal, turn);
            for (piece, a) in t.course.samples(0.1) {
                for r in [32.0, 35.0, 40.0] {
                    for side in SIDES {
                        let q = t.wall(piece, a, r, side, 8.0);
                        assert!((q.xy_norm() - r).abs() < 1e-10);
                        let (sin, cos) = t.direction(a).sin_cos();
                        let off = v2(-sin, cos) * (q.y * cos - q.x * sin) + V3::Z * (q.z - t.z0 - piece.jet(a)[0]);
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
                (t.z0, t.rib) = (40.0, Some(Rib { spacing: 26.0, half: 8.0 }));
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
}
