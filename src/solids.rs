//! Solids made of outlines: extruded along Z or turned around it.

use crate::brep::*;
use crate::bspline::*;
use crate::geom::*;
use std::f64::consts::{PI, TAU};

const MAX_ARC_STEP: f64 = 6.0 * PI / 180.0;

/// Accuracy of fitted curves [mm].
pub const FIT: f64 = 1e-6;

/// Part of an outline in the XY plane.
#[derive(Clone, Debug)]
pub enum Seg {
    Line { a: V3, b: V3 },
    /// Counter-clockwise if `to` is larger than `from`.
    Arc { c: V3, r: f64, from: f64, to: f64 },
    Curve(BSpline),
}

impl Seg {
    pub fn start(&self) -> V3 {
        match self {
            Seg::Line { a, .. } => *a,
            Seg::Arc { c, r, from, .. } => *c + v2(from.cos(), from.sin()) * *r,
            Seg::Curve(b) => b.start(),
        }
    }

    pub fn end(&self) -> V3 {
        match self {
            Seg::Line { b, .. } => *b,
            Seg::Arc { c, r, to, .. } => *c + v2(to.cos(), to.sin()) * *r,
            Seg::Curve(b) => b.end(),
        }
    }

    /// Points from the start to the end whose chords are off by less than `tol`.
    pub fn points(&self, tol: f64) -> Vec<V3> {
        match self {
            Seg::Line { a, b } => vec![*a, *b],
            Seg::Arc { c, r, from, to } => {
                let n = arc_segments(*r, to - from, tol, MAX_ARC_STEP);
                let at = |i: usize| from + (to - from) * i as f64 / n as f64;
                (0..=n).map(|i| *c + v2(at(i).cos(), at(i).sin()) * *r).collect()
            }
            Seg::Curve(b) => b.sample_params(tol, 8).into_iter().map(|t| b.eval(t)).collect(),
        }
    }
}

/// Closed outline in the XY plane, counter-clockwise.
#[derive(Clone, Debug)]
pub struct Path(pub Vec<Seg>);

impl Path {
    pub fn circle(c: V3, r: f64) -> Path {
        Path(vec![Seg::Arc { c, r, from: 0.0, to: PI }, Seg::Arc { c, r, from: PI, to: TAU }])
    }

    pub fn polygon(corners: &[V3]) -> Path {
        Path((0..corners.len()).map(|i| Seg::Line { a: corners[i], b: corners[(i + 1) % corners.len()] }).collect())
    }

    /// Two half circles of the radius `r` around the origin and the point (`length`, 0), and the tangents between them.
    pub fn slot(length: f64, r: f64) -> Path {
        Path(vec![
            Seg::Arc { c: V3::ZERO, r, from: 0.5 * PI, to: 1.5 * PI },
            Seg::Line { a: v2(0.0, -r), b: v2(length, -r) },
            Seg::Arc { c: v2(length, 0.0), r, from: -0.5 * PI, to: 0.5 * PI },
            Seg::Line { a: v2(length, r), b: v2(0.0, r) },
        ])
    }

    /// Around circles of the radius `r` at the corners of a convex polygon.
    pub fn around(corners: &[V3], r: f64) -> Path {
        let n = corners.len();
        let area: f64 = (0..n).map(|i| corners[i].cross(corners[(i + 1) % n]).z).sum();
        let mut c = corners.to_vec();
        if area < 0.0 {
            c.reverse();
        }
        let way = |i: usize| (c[(i + 1) % n] - c[i % n]).angle();
        let mut segs = Vec::new();
        for i in 0..n {
            let from = way(i + n - 1) - 0.5 * PI;
            let to = from + (way(i) - way(i + n - 1)).rem_euclid(TAU);
            segs.push(Seg::Arc { c: c[i], r, from, to });
            let off = V3::X.rot_z(to) * r;
            segs.push(Seg::Line { a: c[i] + off, b: c[(i + 1) % n] + off });
        }
        Path(segs)
    }

    pub fn rotated(self, angle: f64) -> Path {
        let turn = |s| match s {
            Seg::Line { a, b } => Seg::Line { a: a.rot_z(angle), b: b.rot_z(angle) },
            Seg::Arc { c, r, from, to } => Seg::Arc { c: c.rot_z(angle), r, from: from + angle, to: to + angle },
            Seg::Curve(b) => Seg::Curve(b.map(|p| p.rot_z(angle))),
        };
        Path(self.0.into_iter().map(turn).collect())
    }

    pub fn moved(self, by: V3) -> Path {
        let shift = |s| match s {
            Seg::Line { a, b } => Seg::Line { a: a + by, b: b + by },
            Seg::Arc { c, r, from, to } => Seg::Arc { c: c + by, r, from, to },
            Seg::Curve(b) => Seg::Curve(b.map(|p| p + by)),
        };
        Path(self.0.into_iter().map(shift).collect())
    }

    /// Closed polyline, the first point not repeated.
    pub fn polyline(&self, tol: f64) -> Vec<V3> {
        self.0.iter().flat_map(|s| { let mut p = s.points(tol); p.pop(); p }).collect()
    }
}

/// Plane face at the height `z`, the first loop outside. The loops may run in any direction.
pub fn flat(s: &mut Solid, z: f64, up: bool, loops: Vec<Vec<OEdge>>) {
    let surface = Surface::Plane { origin: V3::Z * z, normal: if up { V3::Z } else { -V3::Z }, xdir: V3::X };
    s.face(surface, true, loops, FaceMesh::Planar);
}

pub fn flipped(outline: Vec<OEdge>) -> Vec<OEdge> {
    outline.into_iter().rev().map(|(e, forward)| (e, !forward)).collect()
}

/// Adds the walls along an outline between two heights. `outward`: the material is inside. Returns the edges at both heights.
pub fn walls(s: &mut Solid, path: &Path, z: [f64; 2], outward: bool, tol: f64) -> [Vec<OEdge>; 2] {
    let n = path.0.len();
    let corners: Vec<[usize; 2]> = path.0.iter().map(|g| z.map(|z| s.vertex(g.start().with_z(z)))).collect();
    let lines: Vec<usize> = corners.iter().map(|c| s.line(c[0], c[1])).collect();
    let mut rims = [Vec::new(), Vec::new()];
    for (i, seg) in path.0.iter().enumerate() {
        let k = (i + 1) % n;
        let pts = seg.points(tol);
        let mut edge = |level: usize| {
            let lift = |p: V3| p.with_z(z[level]);
            let (v0, v1) = (corners[i][level], corners[k][level]);
            let curve = match seg {
                Seg::Line { .. } => Curve::Line,
                Seg::Arc { c, r, from, to } => {
                    let axis = if to > from { V3::Z } else { -V3::Z };
                    Curve::Circle { center: lift(*c), axis, xdir: V3::X, radius: *r }
                }
                Seg::Curve(b) => {
                    let mut b = b.map(lift);
                    // the neighbors have calculated these points, too, with other rounding
                    let last = b.ctrl.len() - 1;
                    (b.ctrl[0], b.ctrl[last]) = (s.vertices[v0], s.vertices[v1]);
                    Curve::BSpline(b)
                }
            };
            s.edge(curve, v0, v1, pts.iter().map(|p| lift(*p)).collect())
        };
        let [low, high] = [edge(0), edge(1)];
        let (surface, same) = match (seg, &s.edges[low].curve, &s.edges[high].curve) {
            (Seg::Line { a, b }, ..) => {
                let along = (*b - *a).normalized();
                let normal = along.cross(V3::Z) * if outward { 1.0 } else { -1.0 };
                (Surface::Plane { origin: a.with_z(z[0]), normal, xdir: along }, true)
            }
            (Seg::Arc { c, r, from, to }, ..) => {
                (Surface::Cylinder { origin: c.with_z(0.0), axis: V3::Z, xdir: V3::X, radius: *r }, (to > from) == outward)
            }
            (_, Curve::BSpline(l), Curve::BSpline(h)) => {
                let ctrl = l.ctrl.iter().zip(&h.ctrl).map(|(p, q)| vec![*p, *q]).collect();
                (Surface::BSpline(BSplineSurface { du: l.degree, dv: 1, ku: l.knots.clone(), kv: vec![0.0, 0.0, 1.0, 1.0], ctrl }), outward)
            }
            _ => unreachable!("both edges have the kind of the segment"),
        };
        let g = s.edges[low].poly.iter().zip(&s.edges[high].poly).map(|(&p, &q)| vec![p, q]).collect();
        let outline = vec![(low, true), (lines[k], true), (high, false), (lines[i], false)];
        let outline = if outward { outline } else { flipped(outline) };
        s.face(surface, same, vec![outline], FaceMesh::Grid { g, flip: !outward });
        rims[0].push((low, true));
        rims[1].push((high, true));
    }
    rims
}

/// Plate between two heights with holes through it.
pub fn plate(outline: &Path, holes: &[Path], z: [f64; 2], tol: f64) -> Result<Solid, String> {
    let mut s = Solid::default();
    let mut loops = [Vec::new(), Vec::new()];
    for (i, path) in std::iter::once(outline).chain(holes).enumerate() {
        for (all, rim) in loops.iter_mut().zip(walls(&mut s, path, z, i == 0, tol)) {
            all.push(rim);
        }
    }
    for (i, loops) in loops.into_iter().enumerate() {
        flat(&mut s, z[i], i == 1, loops);
    }
    finished(s)
}

/// Solid of revolution around Z. `profile`: radii and heights of its edges, from the lower to the upper end face.
pub fn revolve(profile: &[(f64, f64)], tol: f64) -> Result<Solid, String> {
    let mut s = Solid::default();
    // the points at both ends of a cone belong together
    let n = arc_segments(profile.iter().map(|p| p.0).fold(0.0, f64::max), PI, tol, MAX_ARC_STEP).max(6);
    let rings: Vec<[(usize, usize); 2]> = profile
        .iter()
        .map(|&(r, z)| {
            let at = |a: f64| v3(r * a.cos(), r * a.sin(), z);
            let v = [s.vertex(at(0.0)), s.vertex(at(PI))];
            [0, 1].map(|half| {
                let poly = (0..=n).map(|i| at(PI * (half as f64 + i as f64 / n as f64))).collect();
                let curve = Curve::Circle { center: V3::Z * z, axis: V3::Z, xdir: V3::X, radius: r };
                (s.edge(curve, v[half], v[1 - half], poly), v[half])
            })
        })
        .collect();
    let rim = |i: usize| rings[i].iter().map(|e| (e.0, true)).collect::<Vec<OEdge>>();
    let last = profile.len() - 1;
    flat(&mut s, profile[0].1, false, vec![rim(0)]);
    for i in 0..last {
        let ((r0, z0), (r1, z1)) = (profile[i], profile[i + 1]);
        if z0 == z1 {
            // what grows wider shows its lower side
            let loops = if r1 > r0 { vec![rim(i + 1), rim(i)] } else { vec![rim(i), rim(i + 1)] };
            flat(&mut s, z0, r1 < r0, loops);
            continue;
        }
        let surface = if r0 == r1 {
            Surface::Cylinder { origin: V3::ZERO, axis: V3::Z, xdir: V3::X, radius: r0 }
        } else {
            let half_angle = ((r1 - r0).abs() / (z1 - z0)).atan();
            let (z, axis, radius) = if r1 > r0 { (z0, V3::Z, r0) } else { (z1, -V3::Z, r1) };
            Surface::Cone { origin: V3::Z * z, axis, xdir: V3::X, radius, half_angle }
        };
        let lines = [0, 1].map(|h| s.line(rings[i][h].1, rings[i + 1][h].1));
        for h in 0..2 {
            let (low, high) = (rings[i][h].0, rings[i + 1][h].0);
            let g = s.edges[low].poly.iter().zip(&s.edges[high].poly).map(|(&p, &q)| vec![p, q]).collect();
            let outline = vec![(low, true), (lines[1 - h], true), (high, false), (lines[h], false)];
            s.face(surface.clone(), true, vec![outline], FaceMesh::Grid { g, flip: false });
        }
    }
    flat(&mut s, profile[last].1, true, vec![rim(last)]);
    finished(s)
}

/// A solid all of whose faces are complete: the loops of plane faces get their direction.
pub fn finished(mut s: Solid) -> Result<Solid, String> {
    for fi in 0..s.faces.len() {
        if !matches!(s.faces[fi].mesh, FaceMesh::Planar) {
            continue;
        }
        for li in 0..s.faces[fi].loops.len() {
            let pts = plane_points(&s.faces[fi], &s.loop_poly(&s.faces[fi].loops[li]));
            if (signed_area(&pts) > 0.0) != (li == 0) {
                let outline = std::mem::take(&mut s.faces[fi].loops[li]);
                s.faces[fi].loops[li] = flipped(outline);
            }
        }
    }
    s.check().map_err(|e| format!("內部拓樸錯誤 (internal topology error): {e}"))?;
    Ok(s)
}

pub fn signed_area(pts: &[(f64, f64)]) -> f64 {
    let Some(&(x, y)) = pts.first() else { return 0.0 };
    let double = |w: &[(f64, f64)]| (w[0].0 - x) * (w[1].1 - y) - (w[1].0 - x) * (w[0].1 - y);
    0.5 * pts.windows(2).map(double).sum::<f64>()
}

/// Coordinates in a plane face, in which its outer loop runs counter-clockwise.
pub fn plane_points(face: &Face, pts: &[V3]) -> Vec<(f64, f64)> {
    let Surface::Plane { origin, normal, xdir } = &face.surface else { unreachable!("only plane faces are triangulated") };
    let y = (if face.same_sense { *normal } else { -*normal }).cross(*xdir);
    pts.iter().map(|&p| ((p - *origin).dot(*xdir), (p - *origin).dot(y))).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::mesh_solid;

    fn volume(mut s: Solid) -> f64 {
        let m = mesh_solid(&mut s).unwrap();
        assert_eq!(m.open_edges(), 0);
        m.volume()
    }

    #[test]
    fn plates_with_holes() {
        let outline = Path::slot(30.0, 10.0);
        let holes = [Path::circle(V3::ZERO, 4.0), Path::polygon(&[v2(28.0, -2.0), v2(32.0, -2.0), v2(32.0, 2.0), v2(28.0, 2.0)])];
        let v = volume(plate(&outline, &holes, [-1.0, 4.0], 1e-4).unwrap());
        let area = PI * 100.0 + 600.0 - PI * 16.0 - 16.0;
        assert!((v / (5.0 * area) - 1.0).abs() < 1e-4, "{v} {}", 5.0 * area);
    }

    #[test]
    fn turned_parts() {
        let v = volume(revolve(&[(3.0, 0.0), (4.0, 1.0), (4.0, 6.0), (2.0, 6.0), (2.0, 9.0), (5.0, 9.0), (5.0, 10.0)], 1e-4).unwrap());
        let exact = PI * (37.0 / 3.0 + 80.0 + 12.0 + 25.0);
        assert!((v / exact - 1.0).abs() < 2e-4, "{v} {exact}");
    }

    /// An arc that runs clockwise makes a hollow in the outline.
    #[test]
    fn hollow_arcs() {
        let path = Path(vec![
            Seg::Line { a: v2(0.0, 0.0), b: v2(20.0, 0.0) },
            Seg::Line { a: v2(20.0, 0.0), b: v2(20.0, 10.0) },
            Seg::Line { a: v2(20.0, 10.0), b: v2(15.0, 10.0) },
            Seg::Arc { c: v2(10.0, 10.0), r: 5.0, from: 0.0, to: -PI },
            Seg::Line { a: v2(5.0, 10.0), b: v2(0.0, 10.0) },
            Seg::Line { a: v2(0.0, 10.0), b: v2(0.0, 0.0) },
        ]);
        let v = volume(plate(&path, &[], [0.0, 2.0], 1e-4).unwrap());
        assert!((v - 2.0 * (200.0 - 12.5 * PI)).abs() < 0.02, "{v}");
    }
}
