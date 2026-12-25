//! The body of an indexing cam. Its ridge begins at one end, winds around the cam and leaves it at the other end, one pitch of the turret
//! further. So the angle goes on over several turns here, and the faces beside the ridge have borders of any shape.

use crate::barrel::{angle_between, cross_edge, level_edge, Track, Wall, COLUMNS};
use crate::brep::*;
use crate::bspline::chord_params;
use crate::geom::*;
use crate::mesh::mesh_patch;
use crate::solids::flipped;
use std::cell::RefCell;
use std::collections::HashMap;
use std::f64::consts::TAU;

/// Largest part of a turn in one face [rad].
const PART: f64 = 1.75;

/// Smallest angle between an end of a wall and a place where it is divided [rad].
const APART: f64 = 5e-3;

/// One side of the ridge: 0 the lower and 1 the upper one.
struct Flank<'a> {
    track: &'a Track,
    side: usize,
    half: f64,
    /// Angles near which it passes the ends of the cam, between which it does so.
    near: [[f64; 2]; 2],
    known: RefCell<HashMap<(usize, u64), f64>>,
}

impl<'a> Flank<'a> {
    fn new(track: &'a Track, side: usize) -> Result<Flank<'a>, String> {
        let half = if side == 0 { track.rib.map_or(track.half, |r| r.half) } else { track.half };
        let mut f = Flank { track, side, half, near: [[0.0; 2]; 2], known: RefCell::default() };
        let step = 0.25f64.to_radians();
        let angles: Vec<f64> = track.turns().flat_map(|t| track.course.samples(step).map(move |(_, a)| a + t as f64 * TAU)).collect();
        // over the whole depth
        let outside = |a: f64, end: usize| [0.0, 0.5, 1.0].iter().any(|d| { let z = f.free(a, *d).z; if end == 0 { z < 0.0 } else { z > track.length } });
        let gone = "凸脊沒有從本體的一端進入、另一端離開，請調整本體長度 (the ridge does not pass both ends of the cam: change body.length)";
        let last = angles.iter().rposition(|a| outside(*a, 0)).ok_or(gone)?;
        let first = angles.iter().position(|a| outside(*a, 1)).ok_or(gone)?;
        if last + 2 >= first || first == 0 {
            return Err(gone.into());
        }
        // where all depths are outside, and where all are inside
        let all = |a: f64, end: usize| [0.0, 0.5, 1.0].iter().all(|d| { let z = f.free(a, *d).z; if end == 0 { z < 0.0 } else { z > track.length } });
        let before = angles[..=last].iter().rposition(|a| all(*a, 0)).ok_or(gone)?;
        let after = first + angles[first..].iter().position(|a| all(*a, 1)).ok_or(gone)?;
        f.near = [[angles[before], angles[last + 1]], [angles[first - 1], angles[after]]];
        Ok(f)
    }

    fn level(&self, d: f64) -> f64 {
        self.track.floor + (self.track.outer - self.track.floor) * d
    }

    fn free(&self, angle: f64, d: f64) -> V3 {
        self.track.side_at(self.track.jet(angle), angle, self.level(d), self.side, self.half)
    }

    /// Angle at which it passes an end of the cam at a depth.
    fn end(&self, end: usize, d: f64) -> f64 {
        *self.known.borrow_mut().entry((end, d.to_bits())).or_insert_with(|| {
            let z = end as f64 * self.track.length;
            let [mut a, mut b] = self.near[end];
            for _ in 0..60 {
                let m = 0.5 * (a + b);
                if self.free(m, d).z < z { a = m } else { b = m }
            }
            0.5 * (a + b)
        })
    }

    /// The point where it passes an end.
    fn at_end(&self, end: usize, d: f64) -> V3 {
        let z = end as f64 * self.track.length;
        let q = self.free(self.end(end, d), d);
        self.track.body.point(self.level(d), self.track.body.along(v3(self.track.body.radius(self.level(d), z), 0.0, z)), q.angle()).with_z(z)
    }

    fn range(&self) -> [f64; 2] {
        let ends = [0, 1].map(|end| [0.0, 0.5, 1.0].map(|d| self.end(end, d)));
        [ends[0].into_iter().fold(f64::MIN, f64::max), ends[1].into_iter().fold(f64::MAX, f64::min)]
    }
}

/// Lines and vertices along a border, in the direction of growing angles.
struct Chain {
    vertices: Vec<usize>,
    edges: Vec<OEdge>,
}

impl Chain {
    fn part(&self, from: usize, to: usize) -> Vec<OEdge> {
        self.edges[from..to].to_vec()
    }
}

/// What a wall adds to the solid.
struct Built {
    /// Angles of its vertices, the ends of the cam included, for the bottom.
    angles: Vec<f64>,
    /// Borders at the bottom and at the top.
    chains: [Chain; 2],
    /// Edges on both ends of the cam, from the bottom to the top.
    ends: [usize; 2],
}

/// Adds the walls, the bottom and the top. Returns the outlines of both ends of the cam.
pub fn build(track: &Track, s: &mut Solid, tol: f64) -> Result<[Vec<OEdge>; 2], String> {
    // the borders of the pieces of the motion, and more where these are long
    let mut breaks: Vec<f64> = Vec::new();
    for turn in track.turns() {
        for p in &track.course.pieces {
            let n = ((p.to - p.from) / PART).ceil().max(1.0) as usize;
            breaks.extend((0..n).map(|i| p.from + (p.to - p.from) * i as f64 / n as f64 + turn as f64 * TAU));
        }
    }
    let flanks = [Flank::new(track, 0)?, Flank::new(track, 1)?];
    let walls = [0, 1].map(|side| wall(track, s, &flanks[side], &breaks, tol));
    let [low, high] = &walls;
    // the top lies between both walls, the bottom between the upper wall and the lower one in the next turn
    let top = region(track, s, [low, high], 1, 0.0, &breaks, tol)?;
    let bottom = region(track, s, [high, low], 0, TAU, &breaks, tol)?;
    Ok([0, 1].map(|end| {
        let mut out = bottom[end].clone();
        out.push((walls[1].ends[end], true));
        out.extend(top[end].iter().copied());
        out.push((walls[0].ends[end], false));
        out
    }))
}

fn wall(track: &Track, s: &mut Solid, f: &Flank, breaks: &[f64], tol: f64) -> Built {
    let [from, to] = f.range();
    let mut angles = vec![f64::NEG_INFINITY];
    angles.extend(breaks.iter().copied().filter(|b| *b > from + APART && *b < to - APART));
    angles.push(f64::INFINITY);
    let last = angles.len() - 1;
    // a point at a place of the list, and between two of them
    let corner = |i: usize, d: f64| if i == 0 { f.at_end(0, d) } else if i == last { f.at_end(1, d) } else { f.free(angles[i], d) };
    let angle = |i: usize, d: f64| if i == 0 { f.end(0, d) } else if i == last { f.end(1, d) } else { angles[i] };
    let corners: Vec<[usize; 2]> = (0..=last).map(|i| [0.0, 1.0].map(|d| s.vertex(corner(i, d)))).collect();
    // the edges on the ends of the cam are long arcs where the ridge passes them slowly
    let longest = [0, 1].map(|end| (f.end(end, 0.0) - f.end(end, 1.0)).abs()).into_iter().fold(0.0, f64::max);
    let columns = arc_segments(track.largest(), longest, tol, 0.1).clamp(COLUMNS, 40);
    let ribs: Vec<usize> = (0..=last)
        .map(|i| {
            let still = i > 0 && i < last && track.jet(angles[i])[1].abs() < 1e-12;
            cross_edge(s, corners[i], still, columns, &|d| corner(i, d))
        })
        .collect();
    let mut chains = [0, 1].map(|d| Chain { vertices: corners.iter().map(|c| c[d]).collect(), edges: Vec::new() });
    // counter-clockwise around the cam
    let back = track.turn > 0.0;
    for i in 0..last {
        let at = |t: f64, d: f64| {
            let t = if back { 1.0 - t } else { t };
            if t == 0.0 {
                corner(i, d)
            } else if t == 1.0 {
                corner(i + 1, d)
            } else {
                let [a, b] = [angle(i, d), angle(i + 1, d)];
                f.free(a + (b - a) * t, d)
            }
        };
        let middle = 0.5 * (angle(i, 0.5) + angle(i + 1, 0.5));
        let turn = (middle / TAU).floor() * TAU;
        let dwell = i > 0 && i + 1 < last && track.course.pieces.iter().any(|p| p.dwell && p.from + turn < middle && middle < p.to + turn);
        let ts = chord_params(|t| [0.0, 0.5, 1.0].map(|d| at(t, d)).to_vec(), tol);
        let ends = if back { [i + 1, i] } else { [i, i + 1] };
        let wall = Wall { at: &at, dwell, down: track.faces_down(f.side), ts: &ts, columns, ribs: ends.map(|k| ribs[k]), corners: ends.map(|k| corners[k]) };
        for (chain, edge) in chains.iter_mut().zip(wall.add(s)) {
            chain.edges.push((edge, !back));
        }
    }
    (angles[0], angles[last]) = (f.end(0, 0.0), f.end(1, 0.0));
    Built { angles, chains, ends: [ribs[0], ribs[last]] }
}

/// Adds the faces between the wall `a` and the wall `b` above it, which is `shift` further in the angle. Returns the edges on both ends of
/// the cam in the direction of growing angles.
fn region(track: &Track, s: &mut Solid, [a, b]: [&Built; 2], d: usize, shift: f64, breaks: &[f64], tol: f64) -> Result<[Vec<OEdge>; 2], String> {
    let level = [track.floor, track.outer][d];
    let last = [a.angles.len() - 1, b.angles.len() - 1];
    let (low, high) = (&a.chains[d], &b.chains[d]);
    // how far a point lies in the direction of growing angles from the one where the region begins
    let start = s.vertices[high.vertices[0]];
    let expected = |angle: f64| angle - (b.angles[0] - shift);
    let progress = |q: V3, angle: f64| {
        let p = -track.turn * angle_between(start, q);
        p + ((expected(angle) - p) / TAU).round() * TAU
    };
    let on_arc = |end: usize, q: V3| {
        let z = end as f64 * track.length;
        (V3::X.rot_z(q.angle()) * track.body.radius(level, z)).with_z(z)
    };
    // places along the borders: positions in the walls or on the ends of the cam
    #[derive(Clone, Copy)]
    enum Spot {
        Wall(usize),
        Arc(f64, V3),
    }
    let arcs = [
        [0.0, progress(s.vertices[low.vertices[0]], a.angles[0])],
        [progress(s.vertices[high.vertices[last[1]]], b.angles[last[1]] - shift), progress(s.vertices[low.vertices[last[0]]], a.angles[last[0]])],
    ];
    let mut cuts: Vec<[Spot; 2]> = Vec::new();
    for angle in breaks.iter().copied() {
        let of = |w: &Built, angle: f64| (1..w.angles.len() - 1).find(|i| (w.angles[*i] - angle).abs() < 1e-9);
        let (below, above) = (of(a, angle), of(b, angle + shift));
        let point = |c: &Chain, i: usize| s.vertices[c.vertices[i]];
        let arc = |end: usize, q: V3| {
            let p = progress(q, angle);
            (p > arcs[end][0] + APART && p < arcs[end][1] - APART).then(|| Spot::Arc(p, on_arc(end, q)))
        };
        let cut = match (below, above) {
            (Some(i), Some(k)) => Some([Spot::Wall(i), Spot::Wall(k)]),
            (Some(i), None) => arc(1, point(low, i)).map(|q| [Spot::Wall(i), q]),
            (None, Some(k)) => arc(0, point(high, k)).map(|q| [q, Spot::Wall(k)]),
            // the ridge has left the cam and not entered it again
            (None, None) => {
                let q = V3::X.rot_z(track.direction(angle));
                arc(0, q).zip(arc(1, q)).map(|(p, q)| [p, q])
            }
        };
        cuts.extend(cut);
    }
    // the ends of the cam, divided by the cuts
    let mut arc = |end: usize, from: usize, to: usize| {
        let mut chain = Chain { vertices: vec![from], edges: Vec::new() };
        let inner: Vec<(f64, V3)> = cuts.iter().filter_map(|c| if let Spot::Arc(p, q) = c[end] { Some((p, q)) } else { None }).collect();
        let radius = track.body.radius(level, end as f64 * track.length);
        for q in inner.iter().map(|q| Some(q.1)).chain([None]) {
            let v0 = *chain.vertices.last().expect("the first one");
            let v1 = q.map_or(to, |q| s.vertex(q));
            let [p, q] = [v0, v1].map(|v| s.vertices[v]);
            let sweep = (-track.turn * angle_between(p, q)).rem_euclid(TAU);
            let n = arc_segments(radius, sweep, tol, 0.1);
            let poly = (0..=n).map(|i| p.rot_z(-track.turn * sweep * i as f64 / n as f64)).collect();
            let center = V3::Z * p.z;
            chain.edges.push((s.edge(Curve::Circle { center, axis: V3::Z * -track.turn, xdir: V3::X, radius }, v0, v1, poly), true));
            chain.vertices.push(v1);
        }
        chain
    };
    let back = arc(0, high.vertices[0], low.vertices[0]);
    let front = arc(1, high.vertices[last[1]], low.vertices[last[0]]);
    // both borders: the back end and the lower wall, the upper wall and the front end
    let join = |first: &Chain, second: &Chain| Chain {
        vertices: first.vertices.iter().chain(&second.vertices[1..]).copied().collect(),
        edges: first.edges.iter().chain(&second.edges).copied().collect(),
    };
    let borders = [join(&back, low), join(high, &front)];
    let (mut used, mut spots) = ([0, 0], vec![[0, 0]]);
    for cut in &cuts {
        let place = |side: usize, used: &mut usize| match cut[side] {
            Spot::Wall(i) => if side == 0 { back.edges.len() + i } else { i },
            Spot::Arc(..) => {
                *used += 1;
                if side == 0 { *used } else { high.edges.len() + *used }
            }
        };
        let [first, second] = &mut used;
        spots.push([place(0, first), place(1, second)]);
    }
    spots.push([0, 1].map(|i| borders[i].edges.len()));
    if spots.windows(2).any(|w| w[1][0] < w[0][0] || w[1][1] < w[0][1]) {
        return Err("凸脊在本體兩端的形狀無法計算，請稍微調整本體長度 (change body.length a little)".into());
    }
    let lines: Vec<usize> = spots[1..spots.len() - 1]
        .iter()
        .map(|c| {
            let ends = [borders[0].vertices[c[0]], borders[1].vertices[c[1]]];
            let [p, q] = ends.map(|v| s.vertices[v]);
            let bow = track.body.bow(level);
            let rise = (track.body.along(p) - track.body.along(q)).abs();
            let steps = arc_segments(p.xy_norm(), angle_between(p, q), tol, 0.1).max(if bow.is_finite() { arc_segments(bow, rise, tol, 0.1) } else { 1 });
            level_edge(s, &track.body, level, ends, steps)
        })
        .collect();
    let (surface, outward) = track.body.surface(level);
    for (i, w) in spots.windows(2).enumerate() {
        // against the clock if the angle grows in this direction
        let mut outline = borders[0].part(w[0][0], w[1][0]);
        outline.extend(lines.get(i).map(|l| (*l, true)));
        outline.extend(flipped(borders[1].part(w[0][1], w[1][1])));
        outline.extend(i.checked_sub(1).map(|i| (lines[i], false)));
        if track.turn > 0.0 {
            outline = flipped(outline);
        }
        let mesh = mesh_patch(&s.loop_poly(&outline), &track.body, level, tol)?;
        s.face(surface.clone(), outward, vec![outline], mesh);
    }
    Ok([back.edges, front.edges])
}

#[cfg(test)]
mod tests {
    use crate::mesh::mesh_solid;
    use crate::params::*;
    use crate::plan::{Form, Plan};
    use std::f64::consts::PI;

    #[test]
    fn indexing_cams_are_closed_solids() {
        for form in IndexForm::ALL {
            for (stations, laws, turn) in [(8, Law::ModifiedSine, Turn::Ccw), (6, Law::Cycloidal, Turn::Cw), (12, Law::Harmonic, Turn::Ccw), (5, Law::Poly345, Turn::Ccw), (24, Law::ModifiedTrapezoid, Turn::Cw)] {
                let mut spec = Example::IndexCylindrical.spec();
                (spec.body.index_form, spec.body.stations, spec.motion.direction) = (form, stations, turn);
                spec.motion.segments.iter_mut().for_each(|s| s.law = laws);
                for length in [0.0, 1.35] {
                    let plan = Plan::new(&spec).unwrap_or_else(|e| panic!("{form:?} {stations}: {e}"));
                    if length > 0.0 {
                        // longer, with a part of the next ridges at both ends
                        spec.body.length = plan.dims.length * length;
                    }
                    let Ok(plan) = Plan::new(&spec) else { continue };
                    let Form::Barrel(t) = &plan.form else { panic!() };
                    let m = mesh_solid(&mut t.solid(0.01).unwrap_or_else(|e| panic!("{form:?} {stations} {length}: {e}"))).unwrap();
                    assert_eq!(m.open_edges(), 0, "{form:?} {stations} {length}");
                    // between the bottom alone and a full body
                    let volume = |level: f64| {
                        let n = 2000;
                        (0..n).map(|i| t.body.radius(level, t.length * (i as f64 + 0.5) / n as f64).powi(2)).sum::<f64>() * PI * t.length / n as f64
                    };
                    let share = (m.volume() - volume(t.floor)) / (volume(t.outer) - volume(t.floor));
                    assert!((0.08..0.65).contains(&share), "{form:?} {stations} {length}: {share}");
                    let (lo, hi) = m.bbox();
                    assert!(lo.z.abs() < 1e-9 && (hi.z - t.length).abs() < 1e-9);
                }
            }
        }
    }
}
