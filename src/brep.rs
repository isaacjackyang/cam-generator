//! Minimal boundary representation: enough topology and exact geometry to
//! write a valid STEP solid, plus per-edge polylines used for watertight meshing.

use crate::bspline::{BSpline, BSplineSurface};
use crate::geom::*;

#[derive(Clone, Debug)]
pub enum Curve {
    /// Straight line from the start vertex to the end vertex.
    Line,
    /// Circle; the edge runs counter-clockwise about `axis` from start to end vertex.
    Circle { center: V3, axis: V3, xdir: V3, radius: f64 },
    BSpline(BSpline),
}

#[derive(Clone, Debug)]
pub struct Edge {
    pub curve: Curve,
    pub v0: usize,
    pub v1: usize,
    /// Discretization from v0 to v1 (end points exactly equal to the vertices). Empty once the
    /// solid has its mesh.
    pub poly: Vec<V3>,
}

#[derive(Clone, Debug)]
pub enum Surface {
    Plane { origin: V3, normal: V3, xdir: V3 },
    Cylinder { origin: V3, axis: V3, xdir: V3, radius: f64 },
    /// `radius` at the origin; it grows in the direction of `axis`.
    Cone { origin: V3, axis: V3, xdir: V3, radius: f64, half_angle: f64 },
    Sphere { origin: V3, axis: V3, xdir: V3, radius: f64 },
    /// Around `axis`; the middle of the tube is `major` away from it.
    Torus { origin: V3, axis: V3, xdir: V3, major: f64, minor: f64 },
    BSpline(BSplineSurface),
}

#[derive(Clone, Debug)]
pub enum FaceMesh {
    /// Structured grid g[i][j]; triangles (i,j)(i+1,j)(i+1,j+1) face outwards unless `flip`.
    /// Empty once the solid has its mesh.
    Grid { g: Vec<Vec<V3>>, flip: bool },
    /// Planar face: triangulate the loops in the plane.
    Planar,
    /// Ready triangles that face outwards. Empty once the solid has its mesh.
    Triangles { pts: Vec<V3>, tris: Vec<[u32; 3]> },
}

/// Oriented use of an edge in a loop: (edge index, forward?).
pub type OEdge = (usize, bool);

#[derive(Clone, Debug)]
pub struct Face {
    pub surface: Surface,
    /// Whether the outward face normal agrees with the surface normal.
    pub same_sense: bool,
    /// First loop is the outer bound.
    pub loops: Vec<Vec<OEdge>>,
    pub mesh: FaceMesh,
}

#[derive(Clone, Debug, Default)]
pub struct Solid {
    pub vertices: Vec<V3>,
    pub edges: Vec<Edge>,
    pub faces: Vec<Face>,
}

impl Solid {
    pub fn vertex(&mut self, p: V3) -> usize {
        self.vertices.push(p);
        self.vertices.len() - 1
    }

    pub fn edge(&mut self, curve: Curve, v0: usize, v1: usize, mut poly: Vec<V3>) -> usize {
        let n = poly.len();
        assert!(n >= 2);
        poly[0] = self.vertices[v0];
        poly[n - 1] = self.vertices[v1];
        self.edges.push(Edge { curve, v0, v1, poly });
        self.edges.len() - 1
    }

    pub fn line(&mut self, v0: usize, v1: usize) -> usize {
        self.edge(Curve::Line, v0, v1, vec![self.vertices[v0], self.vertices[v1]])
    }

    pub fn face(&mut self, surface: Surface, same_sense: bool, loops: Vec<Vec<OEdge>>, mesh: FaceMesh) {
        self.faces.push(Face { surface, same_sense, loops, mesh });
    }

    /// Polyline of a loop (closed, first point not repeated).
    pub fn loop_poly(&self, lp: &[OEdge]) -> Vec<V3> {
        let mut out = Vec::new();
        for &(e, fwd) in lp {
            let poly = &self.edges[e].poly;
            if fwd {
                out.extend_from_slice(&poly[..poly.len() - 1]);
            } else {
                out.extend(poly.iter().rev().take(poly.len() - 1));
            }
        }
        out
    }

    /// Topological sanity check: every edge used exactly twice, once in each direction,
    /// and every loop is connected head to tail.
    pub fn check(&self) -> Result<(), String> {
        let mut uses = vec![(0u32, 0u32); self.edges.len()];
        for (fi, f) in self.faces.iter().enumerate() {
            for lp in &f.loops {
                for (k, &(e, fwd)) in lp.iter().enumerate() {
                    if fwd { uses[e].0 += 1 } else { uses[e].1 += 1 }
                    let ed = &self.edges[e];
                    let end = if fwd { ed.v1 } else { ed.v0 };
                    let (ne, nf) = lp[(k + 1) % lp.len()];
                    let nd = &self.edges[ne];
                    let start = if nf { nd.v0 } else { nd.v1 };
                    if end != start {
                        return Err(format!("face {fi}: loop not connected at edge {e}"));
                    }
                }
            }
        }
        for (i, u) in uses.iter().enumerate() {
            if *u != (1, 1) {
                return Err(format!("edge {i} used {:?} (fwd, rev)", u));
            }
        }
        Ok(())
    }
}
