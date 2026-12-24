//! Non-rational B-spline curves and surfaces: evaluation, interpolation and
//! adaptive fitting of analytic curves.

use crate::geom::*;
use std::collections::HashMap;
use std::rc::Rc;

#[derive(Clone, Debug)]
pub struct BSpline {
    pub degree: usize,
    pub knots: Vec<f64>,
    pub ctrl: Vec<V3>,
}

#[derive(Clone, Debug)]
pub struct BSplineSurface {
    pub du: usize,
    pub dv: usize,
    pub ku: Vec<f64>,
    pub kv: Vec<f64>,
    /// ctrl[i][j], i along u, j along v
    pub ctrl: Vec<Vec<V3>>,
}

pub fn find_span(n: usize, p: usize, u: f64, k: &[f64]) -> usize {
    if u >= k[n + 1] {
        // last non-degenerate span
        let mut s = n;
        while s > p && k[s] >= k[n + 1] {
            s -= 1;
        }
        return s;
    }
    if u <= k[p] {
        return p;
    }
    let (mut lo, mut hi) = (p, n + 1);
    let mut mid = (lo + hi) / 2;
    while u < k[mid] || u >= k[mid + 1] {
        if u < k[mid] {
            hi = mid;
        } else {
            lo = mid;
        }
        mid = (lo + hi) / 2;
    }
    mid
}

pub fn basis_funs(span: usize, u: f64, p: usize, k: &[f64]) -> Vec<f64> {
    let mut n = vec![0.0; p + 1];
    let mut left = vec![0.0; p + 1];
    let mut right = vec![0.0; p + 1];
    n[0] = 1.0;
    for j in 1..=p {
        left[j] = u - k[span + 1 - j];
        right[j] = k[span + j] - u;
        let mut saved = 0.0;
        for r in 0..j {
            let den = right[r + 1] + left[j - r];
            let temp = if den != 0.0 { n[r] / den } else { 0.0 };
            n[r] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        n[j] = saved;
    }
    n
}

impl BSpline {
    pub fn domain(&self) -> (f64, f64) {
        (self.knots[self.degree], self.knots[self.knots.len() - 1 - self.degree])
    }

    pub fn eval(&self, u: f64) -> V3 {
        let p = self.degree;
        let n = self.ctrl.len() - 1;
        let (a, b) = self.domain();
        let u = u.clamp(a, b);
        let span = find_span(n, p, u, &self.knots);
        let nb = basis_funs(span, u, p, &self.knots);
        let mut out = V3::ZERO;
        for i in 0..=p {
            out += self.ctrl[span - p + i] * nb[i];
        }
        out
    }

    /// The derivative by the parameter.
    pub fn derivative(&self) -> BSpline {
        let p = self.degree;
        let step = |i: usize| (self.ctrl[i + 1] - self.ctrl[i]) * (p as f64 / (self.knots[i + p + 1] - self.knots[i + 1]));
        let ctrl = (0..self.ctrl.len() - 1).map(step).collect();
        BSpline { degree: p - 1, knots: self.knots[1..self.knots.len() - 1].to_vec(), ctrl }
    }

    pub fn start(&self) -> V3 {
        self.ctrl[0]
    }
    pub fn end(&self) -> V3 {
        *self.ctrl.last().unwrap()
    }

    pub fn reversed(&self) -> BSpline {
        let a = self.knots[0];
        let b = *self.knots.last().unwrap();
        let knots = self.knots.iter().rev().map(|k| a + b - k).collect();
        let ctrl = self.ctrl.iter().rev().cloned().collect();
        BSpline { degree: self.degree, knots, ctrl }
    }

    /// Apply an affine map to the control points.
    pub fn map(&self, f: impl Fn(V3) -> V3) -> BSpline {
        BSpline {
            degree: self.degree,
            knots: self.knots.clone(),
            ctrl: self.ctrl.iter().map(|&p| f(p)).collect(),
        }
    }

    /// Interpolate `pts` at parameters `params` with a clamped B-spline of degree `p`
    /// (knots by averaging, Piegl & Tiller 9.8).
    pub fn interpolate(pts: &[V3], params: &[f64], p: usize) -> BSpline {
        BSpline::interpolation(params, p).through(pts)
    }

    /// The same for any number of curves with these parameters.
    fn interpolation(params: &[f64], p: usize) -> Collocation {
        let n = params.len() - 1;
        let p = p.min(n);
        let m = n + p + 1;
        let mut knots = vec![0.0; m + 1];
        for i in 0..=p {
            knots[i] = params[0];
            knots[m - i] = params[n];
        }
        for j in 1..=(n.saturating_sub(p)) {
            let s: f64 = params[j..j + p].iter().sum();
            knots[j + p] = s / p as f64;
        }
        Collocation::new(params, p, knots)
    }

    /// Follows `f`, which resembles this curve, with the same knots: a ruled surface can connect both.
    pub fn like(&self, f: impl Fn(f64) -> V3) -> BSpline {
        let params = self.greville();
        let pts: Vec<V3> = params.iter().map(|&t| f(t)).collect();
        Collocation::new(&params, self.degree, self.knots.clone()).through(&pts)
    }

    /// The part between the parameters `a` and `b`, with exactly the same shape.
    pub fn part(&self, a: f64, b: f64) -> BSpline {
        let p = self.degree;
        let mut c = self.clone();
        // knots that almost coincide would be equal in a STEP file
        let snap = |u: f64| self.knots.iter().copied().find(|k| (k - u).abs() < 1e-7).unwrap_or(u);
        let (a, b) = (snap(a), snap(b));
        for u in [a, b] {
            while c.knots.iter().filter(|k| **k == u).count() < p {
                c.insert_knot(u);
            }
        }
        // the curve passes through the control point before a knot that occurs `degree` times
        let first = |u: f64| c.knots.iter().position(|k| *k >= u).unwrap().max(1);
        let last = c.knots.len() - 1 - p;
        let (i, j) = (first(a), first(b).min(last));
        let i = if a <= c.knots[0] { 1 } else { i };
        let mut knots = vec![a];
        knots.extend_from_slice(&c.knots[i..j + p]);
        knots.push(b);
        BSpline { degree: p, knots, ctrl: c.ctrl[i - 1..j].to_vec() }
    }

    /// Adds a knot without changing the curve (Boehm).
    fn insert_knot(&mut self, u: f64) {
        let p = self.degree;
        let k = find_span(self.ctrl.len() - 1, p, u, &self.knots);
        let ctrl = (0..=self.ctrl.len())
            .map(|i| {
                if i + p <= k {
                    self.ctrl[i]
                } else if i > k {
                    self.ctrl[i - 1]
                } else {
                    let w = (u - self.knots[i]) / (self.knots[i + p] - self.knots[i]);
                    self.ctrl[i - 1].lerp(self.ctrl[i], w)
                }
            })
            .collect();
        self.ctrl = ctrl;
        self.knots.insert(k + 1, u);
    }

    /// Fit a clamped cubic B-spline to `f` over [0, 1] by interpolation,
    /// adaptively adding interpolation parameters where the deviation exceeds `tol`.
    pub fn fit_fn(f: impl Fn(f64) -> V3, tol: f64) -> BSpline {
        BSpline::fit_exact_at(f, &[], tol)
    }

    /// The same with the degree 5. High accuracies then take a fraction of the points, if `f` is smooth.
    pub fn fit_smooth(f: impl Fn(f64) -> V3, tol: f64) -> BSpline {
        BSpline::fit_degree(|t| vec![f(t)], &[], tol, 5).1.remove(0)
    }

    /// The same as `fit_fn`, passing exactly through the points at the parameters `at`.
    pub fn fit_exact_at(f: impl Fn(f64) -> V3, at: &[f64], tol: f64) -> BSpline {
        BSpline::fit_family(|t| vec![f(t)], at, tol).1.remove(0)
    }

    /// Several curves with the same knots. `f` returns the points of all of them at a parameter. Also
    /// returns the parameters at which the curves are exact.
    pub fn fit_family(f: impl Fn(f64) -> Vec<V3>, at: &[f64], tol: f64) -> (Vec<f64>, Vec<BSpline>) {
        BSpline::fit_degree(f, at, tol, 3)
    }

    pub fn fit_degree(f: impl Fn(f64) -> Vec<V3>, at: &[f64], tol: f64, degree: usize) -> (Vec<f64>, Vec<BSpline>) {
        let mut params: Vec<f64> = (0..=degree + 1).map(|i| i as f64 / (degree + 1) as f64).collect();
        // steps of very different length would disturb the interpolation
        params.retain(|t| *t == 0.0 || *t == 1.0 || at.iter().all(|u| (t - u).abs() > 0.08));
        params.extend(at.iter().filter(|t| **t > 0.0 && **t < 1.0));
        params.sort_by(f64::total_cmp);
        // most points are needed again after a refinement
        let mut known: HashMap<u64, Rc<Vec<V3>>> = HashMap::new();
        let mut points = |t: f64| known.entry(t.to_bits()).or_insert_with(|| Rc::new(f(t))).clone();
        loop {
            let pts: Vec<Rc<Vec<V3>>> = params.iter().map(|&t| points(t)).collect();
            let interpolation = BSpline::interpolation(&params, degree);
            let through = |i: usize| interpolation.through(&pts.iter().map(|p| p[i]).collect::<Vec<_>>());
            let curves: Vec<BSpline> = (0..pts[0].len()).map(through).collect();
            let mut refined = vec![params[0]];
            let mut worst: f64 = 0.0;
            for w in params.windows(2) {
                let mut err: f64 = 0.0;
                for q in [0.25, 0.5, 0.75] {
                    let t = w[0] + (w[1] - w[0]) * q;
                    err = curves.iter().zip(points(t).iter()).map(|(c, p)| c.eval(t).dist(*p)).fold(err, f64::max);
                }
                worst = worst.max(err);
                if err > tol {
                    refined.push(0.5 * (w[0] + w[1]));
                }
                refined.push(w[1]);
            }
            if worst <= tol || params.len() > 160 {
                return (params, curves);
            }
            params = refined;
        }
    }

    /// Greville abscissae (parameter "positions" of the control points).
    pub fn greville(&self) -> Vec<f64> {
        let p = self.degree;
        (0..self.ctrl.len())
            .map(|j| {
                if p == 0 {
                    self.knots[j]
                } else {
                    self.knots[j + 1..=j + p].iter().sum::<f64>() / p as f64
                }
            })
            .collect()
    }

    /// Parameters at which to sample the curve so that the chord deviation is below `tol`.
    pub fn sample_params(&self, tol: f64, min_segs: usize) -> Vec<f64> {
        let (a, b) = self.domain();
        // Break at distinct interior knots so that C0 corners are hit exactly.
        let mut breaks = vec![a];
        for &k in &self.knots {
            if k > *breaks.last().unwrap() + 1e-12 && k < b - 1e-12 {
                breaks.push(k);
            }
        }
        breaks.push(b);
        let mut out = vec![a];
        let per_piece = (min_segs / (breaks.len() - 1)).max(1);
        for w in breaks.windows(2) {
            let (t0, t1) = (w[0], w[1]);
            let mut ts: Vec<f64> = (0..=per_piece)
                .map(|i| t0 + (t1 - t0) * i as f64 / per_piece as f64)
                .collect();
            // refine
            let mut iter = 0;
            loop {
                let mut refined = vec![ts[0]];
                let mut changed = false;
                for s in ts.windows(2) {
                    let pa = self.eval(s[0]);
                    let pb = self.eval(s[1]);
                    let mid = 0.5 * (s[0] + s[1]);
                    let pm = self.eval(mid);
                    let dev = dist_point_segment(pm, pa, pb);
                    if dev > tol && iter < 12 {
                        refined.push(mid);
                        changed = true;
                    }
                    refined.push(s[1]);
                }
                ts = refined;
                iter += 1;
                if !changed {
                    break;
                }
            }
            out.extend_from_slice(&ts[1..]);
        }
        out
    }
}

/// Parameters from 0 to 1 at which polylines follow all curves of a family within `tol`. `f` returns
/// the points of all curves at a parameter.
pub fn chord_params(f: impl Fn(f64) -> Vec<V3>, tol: f64) -> Vec<f64> {
    fn divide(f: &dyn Fn(f64) -> Vec<V3>, a: (f64, &[V3]), b: (f64, &[V3]), tol: f64, depth: u32, out: &mut Vec<f64>) {
        let at = |q: f64| a.0 + (b.0 - a.0) * q;
        let far = |points: &[V3]| points.iter().zip(a.1.iter().zip(b.1)).any(|(p, (a, b))| dist_point_segment(*p, *a, *b) > tol);
        let middle = f(at(0.5));
        if depth > 0 && (far(&middle) || far(&f(at(0.25))) || far(&f(at(0.75)))) {
            divide(f, a, (at(0.5), &middle), tol, depth - 1, out);
            divide(f, (at(0.5), &middle), b, tol, depth - 1, out);
        } else {
            out.push(b.0);
        }
    }
    let mut out = vec![0.0];
    divide(&f, (0.0, &f(0.0)), (1.0, &f(1.0)), tol, 12, &mut out);
    out
}

pub fn dist_point_segment(p: V3, a: V3, b: V3) -> f64 {
    let ab = b - a;
    let l2 = ab.dot(ab);
    if l2 == 0.0 {
        return p.dist(a);
    }
    let t = ((p - a).dot(ab) / l2).clamp(0.0, 1.0);
    p.dist(a + ab * t)
}

/// The linear equations for the control points of all curves with the same knots that pass through points at the same
/// parameters.
struct Collocation {
    degree: usize,
    knots: Vec<f64>,
    /// How the points are to be combined for every column: the row to exchange it with, and how much of it is
    /// subtracted from the rows below.
    steps: Vec<(usize, Vec<f64>)>,
    /// What remains of the rows, from the diagonal on.
    rows: Vec<Vec<f64>>,
}

impl Collocation {
    fn new(params: &[f64], p: usize, knots: Vec<f64>) -> Self {
        let n = params.len();
        let mut a = vec![vec![0.0; n]; n];
        for (row, &u) in params.iter().enumerate() {
            let span = find_span(n - 1, p, u, &knots);
            a[row][span - p..=span].copy_from_slice(&basis_funs(span, u, p, &knots)[..=p]);
        }
        // only `p` numbers on both sides of the diagonal are not zero; exchanged rows reach twice as far to the right
        let mut steps = Vec::with_capacity(n);
        for col in 0..n {
            let below = col + 1..(col + p + 1).min(n);
            let pivot = below.clone().fold(col, |best, r| if a[r][col].abs() > a[best][col].abs() { r } else { best });
            a.swap(col, pivot);
            let (upper, lower) = a.split_at_mut(col + 1);
            let row = &upper[col];
            let mut factors = Vec::new();
            if row[col].abs() >= 1e-300 {
                for other in &mut lower[..below.len()] {
                    let f = other[col] / row[col];
                    for c in col + 1..(col + 2 * p + 1).min(n) {
                        other[c] -= f * row[c];
                    }
                    factors.push(f);
                }
            }
            steps.push((pivot, factors));
        }
        let rows = a.into_iter().enumerate().map(|(r, row)| row[r..(r + 2 * p + 1).min(n)].to_vec()).collect();
        Collocation { degree: p, knots, steps, rows }
    }

    /// The curve through `pts`.
    fn through(&self, pts: &[V3]) -> BSpline {
        let mut x = pts.to_vec();
        for (col, (pivot, factors)) in self.steps.iter().enumerate() {
            x.swap(col, *pivot);
            let b = x[col];
            for (r, f) in factors.iter().enumerate() {
                x[col + 1 + r] = x[col + 1 + r] - b * *f;
            }
        }
        for (r, row) in self.rows.iter().enumerate().rev() {
            let s = (1..row.len()).fold(x[r], |s, c| s - x[r + c] * row[c]);
            x[r] = s / row[0];
        }
        (x[0], x[pts.len() - 1]) = (pts[0], pts[pts.len() - 1]);
        BSpline { degree: self.degree, knots: self.knots.clone(), ctrl: x }
    }
}

impl BSplineSurface {
    /// Surface through the points `pts[i][j]` at the parameters `us[i]` and `vs[j]` with these degrees in both
    /// directions. The curves along its borders depend only on the points there, so neighboring surfaces meet
    /// exactly.
    pub fn interpolate(pts: &[Vec<V3>], us: &[f64], vs: &[f64], degrees: [usize; 2]) -> BSplineSurface {
        let [across, along] = [(us, degrees[0]), (vs, degrees[1])].map(|(params, p)| BSpline::interpolation(params, p));
        let along_u: Vec<BSpline> =
            (0..vs.len()).map(|j| across.through(&pts.iter().map(|row| row[j]).collect::<Vec<_>>())).collect();
        let rows: Vec<BSpline> =
            (0..us.len()).map(|i| along.through(&along_u.iter().map(|c| c.ctrl[i]).collect::<Vec<_>>())).collect();
        BSplineSurface {
            du: along_u[0].degree,
            dv: rows[0].degree,
            ku: along_u[0].knots.clone(),
            kv: rows[0].knots.clone(),
            ctrl: rows.into_iter().map(|c| c.ctrl).collect(),
        }
    }

    /// Apply an affine map to the control points.
    pub fn map(&self, f: impl Fn(V3) -> V3) -> BSplineSurface {
        let ctrl = self.ctrl.iter().map(|row| row.iter().map(|&p| f(p)).collect()).collect();
        BSplineSurface { du: self.du, dv: self.dv, ku: self.ku.clone(), kv: self.kv.clone(), ctrl }
    }

    /// The border where the parameter v begins, or where it ends.
    pub fn border_u(&self, end: bool) -> BSpline {
        let j = if end { self.ctrl[0].len() - 1 } else { 0 };
        BSpline { degree: self.du, knots: self.ku.clone(), ctrl: self.ctrl.iter().map(|row| row[j]).collect() }
    }

    /// The border where the parameter u begins.
    pub fn border_v(&self) -> BSpline {
        BSpline { degree: self.dv, knots: self.kv.clone(), ctrl: self.ctrl[0].clone() }
    }

    pub fn eval(&self, u: f64, v: f64) -> V3 {
        let nu = self.ctrl.len() - 1;
        let nv = self.ctrl[0].len() - 1;
        let su = find_span(nu, self.du, u, &self.ku);
        let sv = find_span(nv, self.dv, v, &self.kv);
        let bu = basis_funs(su, u, self.du, &self.ku);
        let bv = basis_funs(sv, v, self.dv, &self.kv);
        let mut out = V3::ZERO;
        for i in 0..=self.du {
            for j in 0..=self.dv {
                out += self.ctrl[su - self.du + i][sv - self.dv + j] * (bu[i] * bv[j]);
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fit_circle_arc() {
        let f = |t: f64| v2((t * 1.5).cos() * 10.0, (t * 1.5).sin() * 10.0);
        let sp = BSpline::fit_fn(f, 1e-6);
        for i in 0..=100 {
            let t = i as f64 / 100.0;
            assert!(sp.eval(t).dist(f(t)) < 2e-6);
        }
    }

    #[test]
    fn derivatives() {
        let c = BSpline::fit_smooth(|t| v2(t * 3.0, (2.0 * t).sin()), 1e-9);
        let d = c.derivative();
        for i in 0..=20 {
            let t = i as f64 / 20.0;
            assert!(d.eval(t).dist(v2(3.0, 2.0 * (2.0 * t).cos())) < 1e-6);
        }
    }

    #[test]
    fn reversed_curve_runs_backwards() {
        let c = BSpline::fit_fn(|t| v2(t, t * t), 1e-9);
        assert!(c.reversed().eval(0.25).dist(c.eval(0.75)) < 1e-12);
    }

    #[test]
    fn curves_pass_through_points_at_uneven_parameters() {
        let f = |i: usize| v3((1.7 * i as f64).sin(), (0.9 * i as f64).cos() * 3.0, 0.1 * i as f64);
        for n in [2, 3, 4, 5, 6, 9, 40, 170] {
            for p in [1, 2, 3, 5] {
                // the steps differ by a factor of 50
                let mut params = vec![0.0];
                (1..n).for_each(|i| params.push(params[i - 1] + [1.0, 0.02, 0.3][(i * i + i / 3) % 3]));
                let pts: Vec<V3> = (0..n).map(f).collect();
                let c = BSpline::interpolate(&pts, &params, p);
                assert_eq!((c.degree, c.ctrl.len(), c.knots.len()), (p.min(n - 1), n, n + p.min(n - 1) + 1));
                for (u, q) in params.iter().zip(&pts) {
                    assert!(c.eval(*u).dist(*q) < 1e-9, "{n} points, degree {p}, at {u}");
                }
            }
        }
    }

    #[test]
    fn surfaces_through_points_share_their_borders() {
        let f = |u: f64, v: f64| v3((u + 0.3 * v).cos() * 10.0, (u + v * v).sin() * 10.0, 5.0 * v);
        let us = BSpline::fit_family(|u| [0.0, 0.4, 1.0].map(|v| f(u, v)).to_vec(), &[], 1e-5).0;
        let vs = BSpline::fit_family(|v| [0.0, 0.6, 1.0].map(|u| f(u, v)).to_vec(), &[], 1e-5).0;
        let surface = |shift: f64| {
            let pts: Vec<Vec<V3>> = us.iter().map(|u| vs.iter().map(|v| f(u + shift, *v)).collect()).collect();
            BSplineSurface::interpolate(&pts, &us, &vs, [3, 3])
        };
        let (a, b) = (surface(0.0), surface(1.0));
        for i in 0..=20 {
            for j in 0..=20 {
                let (u, v) = (i as f64 / 20.0, j as f64 / 20.0);
                assert!(a.eval(u, v).dist(f(u, v)) < 3e-5, "{u} {v}");
            }
        }
        // both surfaces have the same curve where they meet, and the plane sections stay plane
        for (p, q) in a.ctrl[us.len() - 1].iter().zip(&b.ctrl[0]) {
            assert!(p.dist(*q) < 1e-12);
        }
        assert!(b.border_v().eval(0.3).dist(b.eval(0.0, 0.3)) < 1e-12);
        assert!(b.border_u(true).eval(0.3).dist(b.eval(0.3, 1.0)) < 1e-12);
        assert!(a.ctrl.iter().all(|row| row[0].z == 0.0 && (row[vs.len() - 1].z - 5.0).abs() < 1e-12));
    }

    #[test]
    fn chords_follow_all_curves() {
        let f = |t: f64| vec![v2(t.cos(), t.sin()) * 10.0, v2(t, 0.0), v2(t, (6.0 * t).sin())];
        let params = chord_params(f, 0.01);
        assert!(params.len() > 5 && params.len() < 40 && params[0] == 0.0 && *params.last().unwrap() == 1.0);
        for w in params.windows(2) {
            let (a, b) = (f(w[0]), f(w[1]));
            for q in 0..=8 {
                let p = f(w[0] + (w[1] - w[0]) * q as f64 / 8.0);
                assert!((0..3).all(|i| dist_point_segment(p[i], a[i], b[i]) < 0.0105));
            }
        }
    }

    #[test]
    fn part_of_a_curve_keeps_its_shape() {
        let f = |t: f64| v2((2.0 * t).cos() * 10.0, (3.0 * t).sin() * 4.0);
        let c = BSpline::fit_fn(f, 1e-6);
        let knot = c.knots[c.knots.len() / 2];
        assert!(knot > 0.2 && knot < 0.8);
        for (a, b) in [(0.0, 1.0), (0.0, 0.37), (0.61, 1.0), (0.2, 0.9), (knot, 1.0), (0.1, knot), (0.0, knot + 1e-9), (0.985, 1.0)] {
            let part = c.part(a, b);
            assert_eq!(part.knots.len(), part.ctrl.len() + part.degree + 1);
            let (a, b) = part.domain();
            assert!(part.start().dist(c.eval(a)) < 1e-12 && part.end().dist(c.eval(b)) < 1e-12, "{a} {b}");
            for i in 0..=50 {
                let t = a + (b - a) * i as f64 / 50.0;
                assert!(part.eval(t).dist(c.eval(t)) < 1e-12, "{a} {b} at {t}");
            }
        }
    }

    #[test]
    fn curves_can_share_their_knots() {
        let c = BSpline::fit_fn(|t| v2(t, t * t), 1e-7);
        let g = |t: f64| v2(t, t * t + 0.3 * t);
        let d = c.like(g);
        assert_eq!(c.knots, d.knots);
        assert!((0..=40).all(|i| d.eval(i as f64 / 40.0).dist(g(i as f64 / 40.0)) < 1e-6));
    }
}
