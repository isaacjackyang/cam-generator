//! Small 3D vector type used throughout the geometry code.

use std::ops::{Add, AddAssign, Div, Mul, Neg, Sub};

#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct V3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

#[inline]
pub const fn v3(x: f64, y: f64, z: f64) -> V3 {
    V3 { x, y, z }
}

#[inline]
pub const fn v2(x: f64, y: f64) -> V3 {
    V3 { x, y, z: 0.0 }
}

impl V3 {
    pub const ZERO: V3 = v3(0.0, 0.0, 0.0);
    pub const X: V3 = v3(1.0, 0.0, 0.0);
    pub const Y: V3 = v3(0.0, 1.0, 0.0);
    pub const Z: V3 = v3(0.0, 0.0, 1.0);

    #[inline]
    pub fn dot(self, o: V3) -> f64 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }
    #[inline]
    pub fn cross(self, o: V3) -> V3 {
        v3(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }
    #[inline]
    pub fn norm(self) -> f64 {
        self.dot(self).sqrt()
    }
    #[inline]
    pub fn xy_norm(self) -> f64 {
        (self.x * self.x + self.y * self.y).sqrt()
    }
    #[inline]
    pub fn normalized(self) -> V3 {
        let n = self.norm();
        if n > 0.0 { self / n } else { self }
    }
    /// Polar angle in the XY plane.
    #[inline]
    pub fn angle(self) -> f64 {
        self.y.atan2(self.x)
    }
    /// Rotate about the Z axis by `a` radians.
    #[inline]
    pub fn rot_z(self, a: f64) -> V3 {
        let (s, c) = a.sin_cos();
        v3(c * self.x - s * self.y, s * self.x + c * self.y, self.z)
    }
    /// Rotate about Z using precomputed cos/sin.
    #[inline]
    pub fn rot_cs(self, c: f64, s: f64) -> V3 {
        v3(c * self.x - s * self.y, s * self.x + c * self.y, self.z)
    }
    #[inline]
    pub fn with_y(self, y: f64) -> V3 {
        V3 { y, ..self }
    }
    pub fn with_z(self, z: f64) -> V3 {
        v3(self.x, self.y, z)
    }
    #[inline]
    pub fn dist(self, o: V3) -> f64 {
        (self - o).norm()
    }
    #[inline]
    pub fn lerp(self, o: V3, t: f64) -> V3 {
        self + (o - self) * t
    }
}

impl Add for V3 {
    type Output = V3;
    #[inline]
    fn add(self, o: V3) -> V3 {
        v3(self.x + o.x, self.y + o.y, self.z + o.z)
    }
}
impl AddAssign for V3 {
    #[inline]
    fn add_assign(&mut self, o: V3) {
        self.x += o.x;
        self.y += o.y;
        self.z += o.z;
    }
}
impl Sub for V3 {
    type Output = V3;
    #[inline]
    fn sub(self, o: V3) -> V3 {
        v3(self.x - o.x, self.y - o.y, self.z - o.z)
    }
}
impl Mul<f64> for V3 {
    type Output = V3;
    #[inline]
    fn mul(self, s: f64) -> V3 {
        v3(self.x * s, self.y * s, self.z * s)
    }
}
impl Div<f64> for V3 {
    type Output = V3;
    #[inline]
    fn div(self, s: f64) -> V3 {
        v3(self.x / s, self.y / s, self.z / s)
    }
}
impl Neg for V3 {
    type Output = V3;
    #[inline]
    fn neg(self) -> V3 {
        v3(-self.x, -self.y, -self.z)
    }
}

/// Rigid placement of a part: rotate about Z, tilt Z into the direction of the axis, then translate.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Placement {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub rot: f64,
    /// Direction of the axis (length 1). The tilt takes the shortest way from Z to it.
    pub axis: V3,
}

impl Default for Placement {
    fn default() -> Self {
        Placement::upright(0.0, 0.0, 0.0, 0.0)
    }
}

impl Placement {
    /// Axis parallel to Z.
    pub fn upright(x: f64, y: f64, z: f64, rot: f64) -> Placement {
        Placement { x, y, z, rot, axis: V3::Z }
    }

    /// The part's Z points along `axis` and its X along `xdir`, which is at a right angle to it.
    pub fn facing(origin: V3, axis: V3, xdir: V3) -> Placement {
        let mut p = Placement { x: origin.x, y: origin.y, z: origin.z, rot: 0.0, axis };
        let [x, y, _] = p.frame();
        p.rot = xdir.dot(y).atan2(xdir.dot(x));
        p
    }

    /// The same directions around another origin.
    pub fn at(self, origin: V3) -> Placement {
        Placement { x: origin.x, y: origin.y, z: origin.z, ..self }
    }

    pub fn is_upright(&self) -> bool {
        self.axis == V3::Z
    }

    /// Where the part's own X, Y and Z axes point.
    pub(crate) fn frame(&self) -> [V3; 3] {
        let (s, c) = self.rot.sin_cos();
        let n = self.axis;
        if n.z < -1.0 + 1e-12 {
            // half a turn around X
            return [v2(c, -s), v2(-s, -c), n];
        }
        // Rodrigues' formula for the rotation from Z to n
        let k = 1.0 / (1.0 + n.z);
        let tilt = |x: f64, y: f64| {
            let across = (n.x * x + n.y * y) * k;
            v3(x - across * n.x, y - across * n.y, -(n.x * x + n.y * y))
        };
        if self.is_upright() { [v2(c, s), v2(-s, c), V3::Z] } else { [tilt(c, s), tilt(-s, c), n] }
    }

    pub fn apply(&self, p: V3) -> V3 {
        self.mover()(p)
    }
    pub fn apply_dir(&self, d: V3) -> V3 {
        let [x, y, z] = self.frame();
        x * d.x + y * d.y + z * d.z
    }
    /// The same as `apply` for many points.
    pub fn mover(&self) -> impl Fn(V3) -> V3 {
        let ([x, y, z], to) = (self.frame(), v3(self.x, self.y, self.z));
        move |p| x * p.x + y * p.y + z * p.z + to
    }
}

/// Chord tolerance of arcs of the radius `r`. Those of kilometers get a coarser one than `tol`, which is
/// still finer than the numbers of an STL file.
pub fn tolerance_at(r: f64, tol: f64) -> f64 {
    tol.max(1e-8 * r)
}

/// Number of segments needed so that an arc of radius `r` spanning `sweep`
/// radians deviates less than `tol` from its chords.
pub fn arc_segments(r: f64, sweep: f64, tol: f64, max_step: f64) -> usize {
    let (sweep, tol) = (sweep.abs(), tolerance_at(r, tol));
    if sweep <= 0.0 {
        return 1;
    }
    // the chord of an arc of the angle `step` is off by 2 r sin^2(step / 4)
    let step = if r <= tol { max_step } else { (4.0 * (0.5 * tol / r).sqrt().asin()).min(max_step) };
    ((sweep / step).ceil() as usize).max(1)
}

/// Text with a fixed number of decimals, without a sign in front of a zero.
pub fn fixed(v: f64, decimals: usize) -> String {
    let s = format!("{v:.decimals$}");
    match s.strip_prefix('-') {
        Some(t) if t.bytes().all(|b| matches!(b, b'0' | b'.')) => t.to_string(),
        _ => s,
    }
}

/// Number rounded to at most this many decimals, without zeros at its end.
pub fn plain(v: f64, decimals: i32) -> String {
    let k = 10f64.powi(decimals);
    ((v * k).round() / k + 0.0).to_string()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parts_can_face_anywhere() {
        let origin = v3(1.0, 2.0, 3.0);
        for (axis, xdir) in [(V3::Y, V3::Z), (-V3::Y, V3::X), (-V3::Z, V3::Y), (V3::X, v3(0.0, 0.6, 0.8)), (v3(0.0, 0.6, -0.8), V3::X), (V3::Z, -V3::X)] {
            let p = Placement::facing(origin, axis, xdir);
            for (own, there) in [(V3::Z, axis), (V3::X, xdir), (V3::Y, axis.cross(xdir))] {
                assert!(p.apply_dir(own).dist(there) < 1e-12 && p.apply(own).dist(origin + there) < 1e-12, "{axis:?} {xdir:?}");
            }
        }
    }

    #[test]
    fn numbers_as_people_write_them() {
        assert_eq!([plain(12.0, 3), plain(1.23456, 3), plain(-0.0001, 3)], ["12", "1.235", "0"]);
        assert_eq!([fixed(-0.001, 2), fixed(1.0, 2)], ["0.00", "1.00"]);
    }

    #[test]
    fn placements_tilt_the_axis() {
        let p = Placement { x: 1.0, y: 2.0, z: 3.0, rot: 0.3, axis: V3::Y };
        assert!(p.apply(V3::Z * 5.0).dist(v3(1.0, 7.0, 3.0)) < 1e-12);
        assert!((p.apply_dir(V3::X).cross(p.apply_dir(V3::Y))).dist(V3::Y) < 1e-12);
    }
}
