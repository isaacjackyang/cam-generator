//! Triangulation of B-rep faces (watertight: faces share their edge polylines),
//! binary STL output and mesh measurements.

use crate::brep::*;
use crate::bspline::dist_point_segment;
use crate::geom::*;
use crate::solids::plane_points;
use crate::spatial::Body;
use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation};
use std::collections::{HashMap, VecDeque};
use std::io::{self, Write};

/// Triangles of one face.
#[derive(Clone, Debug, Default)]
pub struct FaceTris {
    pub pts: Vec<V3>,
    pub tris: Vec<[u32; 3]>,
}

/// Triangle mesh of a solid, grouped by face.
#[derive(Clone, Debug, Default)]
pub struct SolidMesh {
    pub faces: Vec<FaceTris>,
}

impl SolidMesh {
    pub fn triangles(&self) -> impl Iterator<Item = [V3; 3]> + '_ {
        self.faces.iter().flat_map(|f| {
            f.tris.iter().map(move |t| [f.pts[t[0] as usize], f.pts[t[1] as usize], f.pts[t[2] as usize]])
        })
    }
    pub fn triangle_count(&self) -> usize {
        self.faces.iter().map(|f| f.tris.len()).sum()
    }
    /// Volume by the divergence theorem (positive for outward normals).
    pub fn volume(&self) -> f64 {
        self.triangles().map(|[a, b, c]| a.dot(b.cross(c)) / 6.0).sum()
    }
    pub fn bbox(&self) -> (V3, V3) {
        let mut lo = v3(f64::MAX, f64::MAX, f64::MAX);
        let mut hi = v3(f64::MIN, f64::MIN, f64::MIN);
        for f in &self.faces {
            for p in &f.pts {
                lo = v3(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
                hi = v3(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
            }
        }
        (lo, hi)
    }
    /// Count of mesh edges not shared by exactly two triangles with opposite direction.
    pub fn open_edges(&self) -> usize {
        // no difference between the two zeros
        let key = |p: V3| [p.x, p.y, p.z].map(|v| (v + 0.0).to_bits());
        let mut ids: HashMap<[u64; 3], u32> = HashMap::new();
        let mut edges: HashMap<(u32, u32), i32> = HashMap::new();
        for [a, b, c] in self.triangles() {
            let mut id = |p: V3| {
                let n = ids.len() as u32;
                *ids.entry(key(p)).or_insert(n)
            };
            let (ia, ib, ic) = (id(a), id(b), id(c));
            for (u, v) in [(ia, ib), (ib, ic), (ic, ia)] {
                if u == v {
                    continue;
                }
                if u < v {
                    *edges.entry((u, v)).or_insert(0) += 1;
                } else {
                    *edges.entry((v, u)).or_insert(0) -= 1;
                }
            }
        }
        edges.values().filter(|&&c| c != 0).count()
    }
}

/// Triangulates a solid. The points move from the solid into the mesh; the exact geometry stays.
pub fn mesh_solid(s: &mut Solid) -> Result<SolidMesh, String> {
    let mut faces = Vec::with_capacity(s.faces.len());
    for fi in 0..s.faces.len() {
        faces.push(match &mut s.faces[fi].mesh {
            FaceMesh::Grid { g, flip } => mesh_grid(&std::mem::take(g), *flip),
            FaceMesh::Triangles { pts, tris } => FaceTris { pts: std::mem::take(pts), tris: std::mem::take(tris) },
            FaceMesh::Planar => mesh_plane(s, &s.faces[fi]).map_err(|e| format!("face {fi}: {e}"))?,
        });
    }
    for e in &mut s.edges {
        e.poly = Vec::new();
    }
    Ok(SolidMesh { faces })
}

fn mesh_grid(g: &[Vec<V3>], flip: bool) -> FaceTris {
    let ni = g.len();
    let nj = g[0].len();
    let mut pts: Vec<V3> = Vec::with_capacity(ni * nj);
    for row in g {
        pts.extend_from_slice(row);
    }
    let id = |i: usize, j: usize| (i * nj + j) as u32;
    let length = |a: u32, b: u32| pts[a as usize].dist(pts[b as usize]);
    let mut tris = Vec::with_capacity(2 * (ni - 1) * (nj - 1));
    let mut push = |a: u32, b: u32, c: u32| {
        let (pa, pb, pc) = (pts[a as usize], pts[b as usize], pts[c as usize]);
        // without two equal points even a triangle without an area is needed between its neighbors
        if pa == pb || pb == pc || pc == pa {
            return;
        }
        if flip { tris.push([a, c, b]) } else { tris.push([a, b, c]) }
    };
    for i in 0..ni - 1 {
        for j in 0..nj - 1 {
            let (a, b, c, d) = (id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1));
            // on a twisted surface the shorter diagonal stays closer to it
            if length(a, c) <= length(b, d) * (1.0 + 1e-9) {
                push(a, b, c);
                push(a, c, d);
            } else {
                push(a, b, d);
                push(b, c, d);
            }
        }
    }
    FaceTris { pts, tris }
}

pub fn point_in_poly(p: (f64, f64), poly: &[(f64, f64)]) -> bool {
    let mut inside = false;
    let n = poly.len();
    let mut j = n - 1;
    for i in 0..n {
        let (xi, yi) = poly[i];
        let (xj, yj) = poly[j];
        if (yi > p.1) != (yj > p.1) && p.0 < (xj - xi) * (p.1 - yi) / (yj - yi) + xi {
            inside = !inside;
        }
        j = i;
    }
    inside
}

type Cdt = ConstrainedDelaunayTriangulation<Point2<f64>>;

/// Triangulation of different points with given borders. The order of the points stays.
fn triangulated(points: Vec<Point2<f64>>, borders: Vec<[usize; 2]>, sorted: bool) -> Result<Cdt, String> {
    let (count, mut overlaps) = (points.len(), false);
    let cdt = if sorted {
        Cdt::try_bulk_load_cdt(points, borders, |_| overlaps = true).map_err(|e| format!("CDT: {e:?}"))?
    } else {
        let mut cdt = Cdt::new();
        let handles: Result<Vec<_>, _> = points.into_iter().map(|p| cdt.insert(p)).collect();
        let handles = handles.map_err(|e| format!("CDT: {e:?}"))?;
        for [a, b] in borders {
            overlaps |= cdt.try_add_constraint(handles[a], handles[b]).is_empty();
        }
        cdt
    };
    if overlaps || cdt.num_vertices() != count { Err("CDT: overlapping boundary".into()) } else { Ok(cdt) }
}

/// Triangles that fill a polygon, for drawings; none if it crosses itself.
pub(crate) fn fill(poly: &[(f64, f64)]) -> Vec<[u32; 3]> {
    let n = poly.len();
    let borders = (0..n).map(|i| [i, (i + 1) % n]).collect();
    let Ok(cdt) = triangulated(poly.iter().map(|p| Point2::new(p.0, p.1)).collect(), borders, true) else { return Vec::new() };
    let inside = |v: &[u32; 3]| {
        let [a, b, c] = v.map(|i| poly[i as usize]);
        point_in_poly(((a.0 + b.0 + c.0) / 3.0, (a.1 + b.1 + c.1) / 3.0), poly)
    };
    cdt.inner_faces().map(|f| f.vertices().map(|v| v.fix().index() as u32)).filter(inside).collect()
}

/// Triangles inside of the borders.
fn bounded(cdt: &Cdt) -> Vec<[usize; 3]> {
    // classify faces by constraint-crossing parity (0-1 BFS from the outside)
    let nf = cdt.num_all_faces();
    let mut depth = vec![u32::MAX; nf];
    let mut dq: VecDeque<usize> = VecDeque::new();
    for face in cdt.inner_faces() {
        let fi = face.fix().index();
        for e in face.adjacent_edges() {
            if e.rev().face().is_outer() {
                let d = if cdt.is_constraint_edge(e.as_undirected().fix()) { 1 } else { 0 };
                if d < depth[fi] {
                    depth[fi] = d;
                    dq.push_back(fi);
                }
            }
        }
    }
    let faces: Vec<_> = cdt.inner_faces().map(|f| f.fix()).collect();
    let mut by_index = vec![None; nf];
    for fh in &faces {
        by_index[fh.index()] = Some(*fh);
    }
    while let Some(fi) = dq.pop_front() {
        let Some(fh) = by_index[fi] else { continue };
        let face = cdt.face(fh);
        for e in face.adjacent_edges() {
            let nb = e.rev().face();
            let Some(nbi) = nb.as_inner() else { continue };
            let ni = nbi.fix().index();
            let c = cdt.is_constraint_edge(e.as_undirected().fix());
            let d = depth[fi] + if c { 1 } else { 0 };
            if d < depth[ni] {
                depth[ni] = d;
                if c { dq.push_back(ni) } else { dq.push_front(ni) }
            }
        }
    }
    // collect
    let mut tris = Vec::new();
    for fh in faces {
        if depth[fh.index()] % 2 == 0 {
            continue;
        }
        let face = cdt.face(fh);
        let vs = face.vertices();
        // always counter-clockwise, however small the triangle is
        tris.push(vs.map(|v| v.fix().index()));
    }
    tris
}

/// Mesh of a part of a surface around the axis that spans less than a turn. `border`: counter-clockwise as seen from outside.
pub(crate) fn mesh_patch(border: &[V3], body: &Body, level: f64, tol: f64) -> Result<FaceMesh, String> {
    // cells that are flat enough, as units of the plane
    let widest = border.iter().map(|p| p.xy_norm()).fold(0.0, f64::max);
    let across = 1.0 / arc_segments(widest, 1.0, tol, 0.1) as f64;
    let bow = body.bow(level);
    let up = if bow.is_finite() { 1.0 / arc_segments(bow, 1.0, tol, 0.1) as f64 } else { 4.0 * across * widest };
    let mut around = 0.0;
    let mut before = border[0];
    let mut flat: Vec<[f64; 2]> = Vec::with_capacity(border.len());
    for q in border {
        around += crate::barrel::angle_between(before, *q);
        before = *q;
        flat.push([around / across, body.along(*q) / up]);
    }
    let poly: Vec<(f64, f64)> = flat.iter().map(|q| (q[0], q[1])).collect();
    let n = flat.len();
    let mut pts = border.to_vec();
    let first = border[0].angle();
    let [wide, tall] = [0, 1].map(|k| flat.iter().fold([f64::MAX, f64::MIN], |[a, b], q| [a.min(q[k]), b.max(q[k])]));
    // points inside, not too close to the border
    for i in (wide[0].floor() as i64 + 1)..=(wide[1].ceil() as i64 - 1) {
        for k in (tall[0].floor() as i64)..=(tall[1].ceil() as i64) {
            let q = [i as f64, k as f64 + if i % 2 == 0 { 0.25 } else { 0.75 }];
            let near = |j: usize| {
                let (a, b) = (flat[j], flat[(j + 1) % n]);
                dist_point_segment(v2(q[0], q[1]), v2(a[0], a[1]), v2(b[0], b[1])) < 0.45
            };
            if point_in_poly((q[0], q[1]), &poly) && !(0..n).any(near) {
                pts.push(body.point(level, q[1] * up, first + q[0] * across));
                flat.push(q);
            }
        }
    }
    let borders = (0..n).map(|i| [i, (i + 1) % n]).collect();
    let cdt = triangulated(flat.iter().map(|q| Point2::new(q[0], q[1])).collect(), borders, false)?;
    let tris = bounded(&cdt).into_iter().map(|t| t.map(|i| i as u32)).collect();
    Ok(FaceMesh::Triangles { pts, tris })
}

fn mesh_plane(s: &Solid, f: &Face) -> Result<FaceTris, String> {
    let mut pts3: Vec<V3> = Vec::new();
    let mut loops2: Vec<Vec<(f64, f64)>> = Vec::new();
    let mut loop_ranges = Vec::new();
    for lp in &f.loops {
        let poly = s.loop_poly(lp);
        let p2 = plane_points(f, &poly);
        loop_ranges.push((pts3.len(), poly.len()));
        pts3.extend_from_slice(&poly);
        loops2.push(p2);
    }
    let all2: Vec<(f64, f64)> = loops2.iter().flatten().cloned().collect();
    // points at the same place count as one, the first of them
    let (mut points, mut handle_to_idx) = (Vec::with_capacity(all2.len()), Vec::with_capacity(all2.len()));
    let mut places = HashMap::with_capacity(all2.len());
    let handles: Vec<usize> = (0u32..)
        .zip(&all2)
        .map(|(i, &(x, y))| {
            // no difference between the two zeros
            let (x, y) = (x + 0.0, y + 0.0);
            *places.entry((x.to_bits(), y.to_bits())).or_insert_with(|| {
                points.push(Point2::new(x, y));
                handle_to_idx.push(i);
                points.len() - 1
            })
        })
        .collect();
    let borders = loop_ranges.iter().flat_map(|&(start, len)| (0..len).map(move |k| [start + k, start + (k + 1) % len]));
    let borders: Vec<[usize; 2]> = borders.map(|ends| ends.map(|i| handles[i])).filter(|[a, b]| a != b).collect();
    // on large circles the points have to be sorted first, others are faster one after the other
    let is_circle = |l: &&Vec<OEdge>| l.iter().all(|(e, _)| matches!(s.edges[*e].curve, Curve::Circle { .. }));
    let round: usize = f.loops.iter().filter(is_circle).flatten().map(|(e, _)| s.edges[*e].poly.len()).sum();
    let cdt = triangulated(points, borders, 2 * round > all2.len())?;
    let tris = bounded(&cdt).into_iter().map(|t| t.map(|i| handle_to_idx[i])).collect();
    Ok(FaceTris { pts: pts3, tris })
}

/// Writes a binary STL file of several meshes, each at its place.
pub fn write_stl(out: &mut dyn Write, meshes: &[(&SolidMesh, Placement)], name: &str) -> io::Result<()> {
    let count: usize = meshes.iter().map(|m| m.0.triangle_count()).sum();
    let count = u32::try_from(count).map_err(|_| io::Error::other("too many triangles for an STL file"))?;
    // must not start with "solid", which marks a text file
    let mut header = format!("cam-gen {name}").into_bytes();
    header.resize(80, b' ');
    out.write_all(&header)?;
    out.write_all(&count.to_le_bytes())?;
    for (mesh, place) in meshes {
        let to_place = place.mover();
        for t in mesh.triangles() {
            let [a, b, c] = t.map(&to_place);
            let normal = (b - a).cross(c - a).normalized();
            let mut record = [0u8; 50];
            let values = [normal, a, b, c].into_iter().flat_map(|v| [v.x, v.y, v.z]);
            for (bytes, v) in record.chunks_exact_mut(4).zip(values) {
                bytes.copy_from_slice(&(v as f32).to_le_bytes());
            }
            out.write_all(&record)?;
        }
    }
    Ok(())
}
