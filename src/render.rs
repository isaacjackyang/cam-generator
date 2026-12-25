//! Software 3D renderer (multi-threaded z-buffer rasterizer, no GPU needed).
//! Smooth shading inside every B-rep face, feature edges drawn on top.
//! Used by the GUI preview and by the `render` CLI command / MCP tool.

use crate::brep::Surface;
use crate::geom::{Placement, V3};
use crate::model::Model;
use crate::params::CamKind;
use std::collections::HashMap;
use std::f64::consts::TAU;

#[derive(Clone, Copy)]
struct Tri {
    p: [[f32; 3]; 3],
    n: [[f32; 3]; 3],
}

/// Triangles and visible edges of a part in its own frame.
struct Body {
    tris: Vec<Tri>,
    edges: Vec<[[f32; 3]; 2]>,
    color: [f32; 3],
}

/// What is needed to draw a model at any angle of the cam.
pub struct Scene {
    bodies: Vec<Body>,
    /// Points around the whole space that the cam and the follower need during a turn, first those of the cam.
    around: [Vec<[f32; 3]>; 2],
    center: [f32; 3],
    pub radius: f32,
    barrel: bool,
}

/// Positions of the parts, and which of them are drawn.
pub struct Pose {
    pub places: Vec<Placement>,
    /// Whether the follower is shown.
    pub follower: bool,
}

fn f3(v: V3) -> [f32; 3] {
    [v.x as f32, v.y as f32, v.z as f32]
}

pub(crate) fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn norm(a: [f32; 3]) -> [f32; 3] {
    let l = dot(a, a).sqrt();
    if l > 0.0 { [a[0] / l, a[1] / l, a[2] / l] } else { [0.0, 0.0, 1.0] }
}

/// Display color of a part.
pub fn part_color(name: &str) -> [f32; 3] {
    match name {
        "cam" => [0.33, 0.56, 0.84],
        _ if name.starts_with("roller") => [0.93, 0.60, 0.25],
        _ => [0.62, 0.66, 0.70],
    }
}

impl Scene {
    pub fn from_model(m: &Model) -> Scene {
        let bodies = m.parts.iter().map(|part| {
            let mut tris = Vec::new();
            let mut edges = Vec::new();
            // edges of the first of their two triangles, with its face and its unit normal
            let mut open: HashMap<([u64; 3], [u64; 3]), (usize, [f32; 3])> = HashMap::new();
            let key = |v: V3| [v.x, v.y, v.z].map(|c| (c + 0.0).to_bits());
            for (fi, f) in part.mesh.faces.iter().enumerate() {
                let face = &part.solid.faces[fi];
                let round = if let Surface::Cylinder { origin, axis, .. } = &face.surface { Some((*origin, *axis)) } else { None };
                let mut vn = vec![V3::default(); f.pts.len()];
                let mut tn = Vec::with_capacity(f.tris.len());
                for t in &f.tris {
                    let [a, b, c] = t.map(|i| f.pts[i as usize]);
                    let n = (b - a).cross(c - a);
                    for &i in t {
                        vn[i as usize] += n;
                    }
                    tn.push(n.normalized());
                }
                // long triangles around a cylinder would leave streaks
                if let Some((origin, axis)) = round {
                    for (n, p) in vn.iter_mut().zip(&f.pts) {
                        let out = *p - origin;
                        let out = out - axis * out.dot(axis);
                        *n = if face.same_sense { out } else { -out };
                    }
                }
                for (t, n) in f.tris.iter().zip(&tn) {
                    tris.push(Tri { p: t.map(|i| f3(f.pts[i as usize])), n: t.map(|i| f3(vn[i as usize].normalized())) });
                    for k in 0..3 {
                        let (a, b) = (f.pts[t[k] as usize], f.pts[t[(k + 1) % 3] as usize]);
                        let (ka, kb) = (key(a), key(b));
                        match open.remove(&if ka < kb { (ka, kb) } else { (kb, ka) }) {
                            None => {
                                open.insert(if ka < kb { (ka, kb) } else { (kb, ka) }, (fi, f3(*n)));
                            }
                            // a visible edge between two faces
                            Some((other, m)) if other != fi && dot(m, f3(*n)) < 0.93 => edges.push([f3(a), f3(b)]),
                            Some(_) => {}
                        }
                    }
                }
            }
            Body { tris, edges, color: part_color(part.name) }
        });
        let bodies = bodies.collect();
        const POSITIONS: usize = 25;
        let slides = m.plan.spec.cam == CamKind::Linear;
        let mut around = [Vec::new(), Vec::new()];
        let poses: Vec<Vec<Placement>> = (0..POSITIONS).map(|k| m.places((TAU - 1e-9) * k as f64 / (POSITIONS - 1) as f64)).collect();
        for (i, part) in m.parts.iter().enumerate() {
            let (lo, hi) = part.mesh.bbox();
            if i == 0 && !slides {
                let r = part.mesh.faces.iter().flat_map(|f| &f.pts).map(|p| p.xy_norm()).fold(0.0, f64::max);
                let rim = (0..48).map(|k| V3::X.rot_z(TAU * k as f64 / 48.0) * r);
                around[0].extend(rim.flat_map(|p| [f3(p.with_z(lo.z)), f3(p.with_z(hi.z))]));
                continue;
            }
            let corners = (0..8).map(|k| V3 {
                x: if k & 1 == 0 { lo.x } else { hi.x },
                y: if k & 2 == 0 { lo.y } else { hi.y },
                z: if k & 4 == 0 { lo.z } else { hi.z },
            });
            let corners: Vec<V3> = corners.collect();
            around[i.min(1)].extend(poses.iter().flat_map(|p| corners.iter().map(|c| f3(p[i].apply(*c)))));
        }
        let mut lo = [f32::MAX; 3];
        let mut hi = [f32::MIN; 3];
        for p in around.iter().flatten() {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        let center = [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0, (lo[2] + hi[2]) / 2.0];
        let radius = (dot(sub(hi, lo), sub(hi, lo)).sqrt() / 2.0).max(1e-3);
        Scene { bodies, around, center, radius, barrel: m.plan.spec.cam == CamKind::Barrel }
    }

    /// Camera of a named view direction.
    pub fn camera(&self, view: View) -> Camera {
        match view {
            View::Iso if self.barrel => Camera::looking(-36.0, 24.0),
            View::Iso => Camera::looking(32.0, 22.0),
            View::IsoBack if self.barrel => Camera::looking(144.0, 24.0),
            View::IsoBack => Camera::looking(212.0, 22.0),
            View::Front => Camera::looking(0.0, 0.0),
            View::Back => Camera::looking(180.0, 0.0),
            View::Side => Camera::looking(-90.0, 0.0),
        }
    }

    pub fn triangle_count(&self) -> usize {
        self.bodies.iter().map(|b| b.tris.len()).sum()
    }
}

/// Orbit camera. The Y axis, on which the follower stands, points up.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Camera {
    /// 0 = looking at the front (from +Z), 90 deg = from +X.
    pub yaw: f32,
    /// Height of the viewer above the horizontal plane.
    pub pitch: f32,
    /// Scale relative to a view that shows the bounding sphere.
    pub zoom: f32,
    /// View-plane offset [mm].
    pub pan: [f32; 2],
}

impl Default for Camera {
    fn default() -> Self {
        Camera::looking(32.0, 22.0)
    }
}

impl Camera {
    fn looking(yaw_deg: f32, pitch_deg: f32) -> Self {
        Camera { yaw: yaw_deg.to_radians(), pitch: pitch_deg.to_radians(), zoom: 1.0, pan: [0.0, 0.0] }
    }
    /// (right, up, toward-viewer) basis.
    pub fn basis(&self) -> ([f32; 3], [f32; 3], [f32; 3]) {
        let (sy, cy) = self.yaw.sin_cos();
        let (sp, cp) = self.pitch.sin_cos();
        let (d, right) = ([cp * sy, sp, cp * cy], [cy, 0.0, -sy]);
        (right, cross(d, right), d)
    }
}

/// Named view directions for the command line and the MCP server.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize, schemars::JsonSchema, clap::ValueEnum)]
#[serde(rename_all = "snake_case")]
pub enum View {
    /// 3D view of the front from above.
    #[default]
    Iso,
    /// The same from the other end.
    IsoBack,
    /// Along the axis from +Z, with the follower above.
    Front,
    /// Along the axis from -Z.
    Back,
    /// From the side, with the axis horizontal and the front on the right.
    Side,
}

impl Scene {
    /// Same view direction, with zoom and pan chosen so that the model fills a `w x h` picture during the whole turn.
    pub fn fitted(&self, cam: Camera, w: f32, h: f32, follower: bool) -> Camera {
        let (right, up, _) = cam.basis();
        let (mut lo, mut hi) = ([f32::MAX; 2], [f32::MIN; 2]);
        for p in self.around[..1 + follower as usize].iter().flatten() {
            let v = sub(*p, self.center);
            for (k, a) in [right, up].into_iter().enumerate() {
                let q = dot(v, a);
                lo[k] = lo[k].min(q);
                hi[k] = hi[k].max(q);
            }
        }
        let s = (w / (hi[0] - lo[0]).max(1e-6)).min(h / (hi[1] - lo[1]).max(1e-6)) * 0.88;
        Camera { zoom: s * 2.2 * self.radius / w.min(h), pan: [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0], ..cam }
    }
}

/// A placement for single-precision points.
struct Mover {
    axes: [[f32; 3]; 3],
    to: [f32; 3],
}

impl Mover {
    fn new(p: &Placement) -> Mover {
        Mover { axes: [V3::X, V3::Y, V3::Z].map(|a| f3(p.apply_dir(a))), to: [p.x as f32, p.y as f32, p.z as f32] }
    }
    fn dir(&self, d: [f32; 3]) -> [f32; 3] {
        [0, 1, 2].map(|k| self.axes[0][k] * d[0] + self.axes[1][k] * d[1] + self.axes[2][k] * d[2])
    }
    fn point(&self, p: [f32; 3]) -> [f32; 3] {
        let d = self.dir(p);
        [d[0] + self.to[0], d[1] + self.to[1], d[2] + self.to[2]]
    }
}

struct Proj {
    x: [f32; 3],
    y: [f32; 3],
    z: [f32; 3],
    c: [[f32; 3]; 3],
    area: f32,
    y0: i32,
    y1: i32,
}

impl Proj {
    /// First and last pixel that the triangle can cover in a row at the height `y`, with a bit of room.
    fn span(&self, y: f32) -> [i32; 2] {
        let (mut from, mut to) = (f32::MAX, f32::MIN);
        for i in 0..3 {
            let (a, b) = (i, (i + 1) % 3);
            let (ya, yb) = (self.y[a] - y, self.y[b] - y);
            // the pixels at the ends reach a bit further than their centers
            if ya.min(yb) > 1.0 || ya.max(yb) < -1.0 {
                continue;
            }
            for t in [-1.0, 1.0].map(|d| if ya == yb { 0.5 + 0.5 * d } else { ((ya - d) / (ya - yb)).clamp(0.0, 1.0) }) {
                let x = self.x[a] + (self.x[b] - self.x[a]) * t;
                (from, to) = (from.min(x), to.max(x));
            }
        }
        // far too large numbers are cut off
        [from.floor() as i32, to.ceil() as i32]
    }
}

/// Renders the scene into an RGB image (row-major, `w * h` pixels).
pub fn render(scene: &Scene, pose: &Pose, cam: &Camera, w: usize, h: usize, ss: f32, edges: bool, dark: bool) -> Vec<[u8; 3]> {
    let (right, up, d) = cam.basis();
    let s = cam.zoom * (w.min(h) as f32) / (2.2 * scene.radius);
    let (cx, cy) = (w as f32 / 2.0, h as f32 / 2.0);
    let c = scene.center;
    let proj = |p: [f32; 3]| -> (f32, f32, f32) {
        let v = sub(p, c);
        (cx + (dot(v, right) - cam.pan[0]) * s, cy - (dot(v, up) - cam.pan[1]) * s, dot(v, d))
    };
    // lights in view space (x right, y up, z toward the viewer)
    let key_l = norm([-0.35, 0.55, 0.75]);
    let half = norm([key_l[0], key_l[1], key_l[2] + 1.0]);
    let shade = |n: [f32; 3], col: [f32; 3]| -> [f32; 3] {
        let nv = [dot(n, right), dot(n, up), dot(n, d)];
        let nv = if nv[2] < 0.0 { [nv[0], nv[1], -nv[2] * 0.2] } else { nv };
        let diff = dot(nv, key_l).max(0.0);
        let fill = nv[2].max(0.0);
        let spec = dot(nv, half).max(0.0).powi(48) * 0.35;
        let k = 0.24 + 0.58 * diff + 0.22 * fill;
        [col[0] * k + spec, col[1] * k + spec, col[2] * k + spec]
    };
    let w_i = w as i32;
    let h_i = h as i32;
    let shown = if pose.follower { scene.bodies.len() } else { 1 };
    let bodies: Vec<(&Body, Mover)> = scene.bodies.iter().zip(&pose.places).take(shown).map(|(b, p)| (b, Mover::new(p))).collect();
    let mut projs: Vec<Proj> = Vec::with_capacity(scene.triangle_count() / 2);
    for (t, body, mover) in bodies.iter().flat_map(|(b, m)| b.tris.iter().map(move |t| (t, b, m))) {
        let [a, b, cc] = t.p.map(|p| proj(mover.point(p)));
        // screen y points down: front faces have negative signed area
        let area = (b.0 - a.0) * (cc.1 - a.1) - (cc.0 - a.0) * (b.1 - a.1);
        if area >= 0.0 {
            continue;
        }
        let xs = [a.0, b.0, cc.0];
        let ys = [a.1, b.1, cc.1];
        let minx = xs[0].min(xs[1]).min(xs[2]);
        let maxx = xs[0].max(xs[1]).max(xs[2]);
        let miny = ys[0].min(ys[1]).min(ys[2]);
        let maxy = ys[0].max(ys[1]).max(ys[2]);
        if maxx < 0.0 || minx >= w as f32 || maxy < 0.0 || miny >= h as f32 {
            continue;
        }
        projs.push(Proj {
            x: xs,
            y: ys,
            z: [a.2, b.2, cc.2],
            c: t.n.map(|n| shade(mover.dir(n), body.color)),
            area,
            y0: (miny.floor() as i32).max(0),
            y1: (maxy.ceil() as i32).min(h_i - 1),
        });
    }

    let (top, bot) = if dark { ([0.24, 0.25, 0.27], [0.13, 0.14, 0.15]) } else { ([0.95, 0.96, 0.97], [0.80, 0.83, 0.87]) };
    let mut color = vec![[0f32; 3]; w * h];
    let mut zbuf = vec![f32::MIN; w * h];
    for y in 0..h {
        let t = y as f32 / h.max(1) as f32;
        let bg = [top[0] + (bot[0] - top[0]) * t, top[1] + (bot[1] - top[1]) * t, top[2] + (bot[2] - top[2]) * t];
        color[y * w..(y + 1) * w].fill(bg);
    }

    let threads = std::thread::available_parallelism().map(|n| n.get()).unwrap_or(4).clamp(1, 16);
    let band = h.div_ceil(threads).max(1);
    std::thread::scope(|sc| {
        for (bi, (cband, zband)) in color.chunks_mut(band * w).zip(zbuf.chunks_mut(band * w)).enumerate() {
            let projs = &projs;
            sc.spawn(move || {
                let y_lo = (bi * band) as i32;
                let y_hi = y_lo + (cband.len() / w) as i32 - 1;
                for p in projs.iter() {
                    if p.y1 < y_lo || p.y0 > y_hi {
                        continue;
                    }
                    let x0 = (p.x[0].min(p.x[1]).min(p.x[2]).floor() as i32).max(0);
                    let x1 = (p.x[0].max(p.x[1]).max(p.x[2]).ceil() as i32).min(w_i - 1);
                    let inv = 1.0 / p.area;
                    for py in p.y0.max(y_lo)..=p.y1.min(y_hi) {
                        let fy = py as f32 + 0.5;
                        let row = (py - y_lo) as usize * w;
                        // long slanted triangles fill only little of their frame
                        let [from, to] = p.span(fy);
                        for px in x0.max(from)..=x1.min(to) {
                            let fx = px as f32 + 0.5;
                            let w0 = ((p.x[2] - p.x[1]) * (fy - p.y[1]) - (fx - p.x[1]) * (p.y[2] - p.y[1])) * inv;
                            let w1 = ((p.x[0] - p.x[2]) * (fy - p.y[2]) - (fx - p.x[2]) * (p.y[0] - p.y[2])) * inv;
                            let w2 = 1.0 - w0 - w1;
                            if w0 < -1e-6 || w1 < -1e-6 || w2 < -1e-6 {
                                continue;
                            }
                            let z = w0 * p.z[0] + w1 * p.z[1] + w2 * p.z[2];
                            let i = row + px as usize;
                            if z > zband[i] {
                                zband[i] = z;
                                cband[i] = [
                                    w0 * p.c[0][0] + w1 * p.c[1][0] + w2 * p.c[2][0],
                                    w0 * p.c[0][1] + w1 * p.c[1][1] + w2 * p.c[2][1],
                                    w0 * p.c[0][2] + w1 * p.c[1][2] + w2 * p.c[2][2],
                                ];
                            }
                        }
                    }
                }
            });
        }
    });

    if edges {
        let ink = if dark { [0.92, 0.93, 0.95] } else { [0.10, 0.11, 0.13] };
        let alpha = 0.75;
        let bias = 2.5 * ss / s + scene.radius * 2e-4;
        let width = if ss >= 2.0 { 2 } else { 1 };
        for (e, mover) in bodies.iter().flat_map(|(b, m)| b.edges.iter().map(move |e| (e, m))) {
            let [a, b] = e.map(|p| proj(mover.point(p)));
            let n = ((b.0 - a.0).abs().max((b.1 - a.1).abs()).ceil() as usize).clamp(1, 4096);
            let steep = (b.1 - a.1).abs() > (b.0 - a.0).abs();
            for k in 0..=n {
                let t = k as f32 / n as f32;
                let x = a.0 + (b.0 - a.0) * t;
                let y = a.1 + (b.1 - a.1) * t;
                let z = a.2 + (b.2 - a.2) * t;
                for o in 0..width {
                    let (xi, yi) = if steep { (x as i32 + o, y as i32) } else { (x as i32, y as i32 + o) };
                    if xi < 0 || yi < 0 || xi >= w_i || yi >= h_i {
                        continue;
                    }
                    let i = yi as usize * w + xi as usize;
                    if z + bias >= zbuf[i] && zbuf[i] > f32::MIN {
                        let c = &mut color[i];
                        for ch in 0..3 {
                            c[ch] = c[ch] * (1.0 - alpha) + ink[ch] * alpha;
                        }
                    }
                }
            }
        }
    }

    color
        .iter()
        .map(|c| {
            let q = |v: f32| (v.clamp(0.0, 1.0).powf(1.0 / 1.15) * 255.0 + 0.5) as u8;
            [q(c[0]), q(c[1]), q(c[2])]
        })
        .collect()
}

/// Renders with 2x2 supersampling and averages down to `w x h`.
pub fn render_aa(scene: &Scene, pose: &Pose, cam: &Camera, w: usize, h: usize, edges: bool, dark: bool) -> Vec<[u8; 3]> {
    let big = render(scene, pose, cam, 2 * w, 2 * h, 2.0, edges, dark);
    let mut out = Vec::with_capacity(w * h);
    for y in 0..h {
        for x in 0..w {
            let mut acc = [0u32; 3];
            for (dx, dy) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                let p = big[(2 * y + dy) * 2 * w + 2 * x + dx];
                for k in 0..3 {
                    acc[k] += p[k] as u32;
                }
            }
            out.push([(acc[0] / 4) as u8, (acc[1] / 4) as u8, (acc[2] / 4) as u8]);
        }
    }
    out
}

/// PNG encoding of an 8-bit RGB or RGBA image.
pub fn encode_png(w: usize, h: usize, data: &[u8], rgba: bool) -> Result<Vec<u8>, String> {
    let mut buf = Vec::new();
    {
        let mut enc = png::Encoder::new(&mut buf, w as u32, h as u32);
        enc.set_color(if rgba { png::ColorType::Rgba } else { png::ColorType::Rgb });
        enc.set_depth(png::BitDepth::Eight);
        let mut wr = enc.write_header().map_err(|e| e.to_string())?;
        wr.write_image_data(data).map_err(|e| e.to_string())?;
    }
    Ok(buf)
}

/// Renders a model at a cam angle [rad] to PNG bytes.
pub fn render_png(model: &Model, view: View, (w, h): (usize, usize), angle: f64, follower: bool) -> Result<Vec<u8>, String> {
    let (w, h) = (w.clamp(64, 4096), h.clamp(64, 4096));
    let scene = Scene::from_model(model);
    let cam = scene.fitted(scene.camera(view), w as f32, h as f32, follower);
    let px = render_aa(&scene, &Pose { places: model.places(angle), follower }, &cam, w, h, true, false);
    encode_png(w, h, px.as_flattened(), false)
}
