//! Solids of the cam and its follower, their positions at any angle of the cam, and the files made of them.

use crate::barrel::Track;
use crate::brep::*;
use crate::drawing;
use crate::geom::*;
use crate::gui::page;
use crate::kinematics::{Drive, Guide};
use crate::mesh::{mesh_solid, write_stl, SolidMesh};
use crate::params::*;
use crate::plan::{Form, Plan, Second};
use crate::solids::{finished, flat, plate, revolve, walls, Path as Outline, Seg};
use crate::spatial::{Body, Pose, Way};
use crate::step::{write_assembly, write_part, Component};
use serde::Serialize;
use std::f64::consts::FRAC_PI_2;
use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::sync::{Arc, LazyLock};

/// A part with its exact solid and its mesh, in its own frame.
pub struct Part {
    pub name: &'static str,
    pub label: &'static str,
    pub solid: Solid,
    pub mesh: SolidMesh,
    carrier: Carrier,
}

/// What a part moves with.
#[derive(Clone, Copy, PartialEq)]
enum Carrier {
    Cam,
    /// Its origin is where the follower touches the cam or where the roller has its middle, at the height `z`. The axis of parts
    /// that are turned lies parallel to that of the cam, or points up.
    Follower { z: f64, up: bool },
    /// The same at the second roller of a conjugate cam or a ridge.
    Second { z: f64 },
    /// It turns around the pivot of the arms.
    Pivot { z: f64 },
    /// It is drawn as seen from the front, `up` above the upper face that touches a cam of constant breadth.
    Frame { up: f64 },
    /// At the lower roller of a cam of constant diameter.
    Below { z: f64 },
    /// Roller of a turret.
    Station { k: usize },
    /// Disc of a turret, along its own axis.
    Turret { z: f64 },
    /// In the plane of the pin of a sphere cam and a roller, which is `below` the first one; its origin is the middle of the sphere.
    Yoke { below: f64 },
    /// Along the pin of a sphere cam.
    Pin { z: f64 },
}

/// Finished model.
pub struct Model {
    pub plan: Arc<Plan>,
    /// The cam comes first.
    pub parts: Vec<Part>,
    /// Chord tolerance of the meshes [mm].
    pub tolerance: f64,
}

/// Chord tolerance of meshes: a ten-thousandth of the size unless one is given.
pub fn mesh_tolerance(plan: &Plan, given: Option<f64>) -> Result<f64, String> {
    let wanted = match given {
        Some(t) if !(1e-4..=1.0).contains(&t) => return Err("網格精度必須在 0.0001 ~ 1 mm 之間 (tolerance must be between 0.0001 and 1)".into()),
        Some(t) => t,
        None => {
            let radius = if let Form::Barrel(t) = &plan.form { t.largest() } else { plan.dims.largest };
            (2e-4 * radius).clamp(0.002, 0.05)
        }
    };
    // walls that lie close to each other must not touch as polylines
    let narrow = [plan.step().map(|s| 0.2 * s.relief), (plan.dims.roller > 0.0).then_some(0.1 * plan.dims.roller)];
    Ok(narrow.into_iter().flatten().fold(wanted, f64::min))
}

/// The cam itself.
pub fn build_cam(plan: &Plan, tol: f64) -> Result<Solid, String> {
    let s = &mut Solid::default();
    let top = plan.dims.length;
    // the hub, bore and holes of a cam with a ridge begin at the foot of the ridge, those of an end cam at the disc
    let mut front = top;
    // outlines of the end faces; inside of the last list are the hubs and holes
    let mut faces: [Vec<Vec<OEdge>>; 2] = match &plan.form {
        Form::Barrel(track) => {
            front = track.foot.unwrap_or(top);
            track.build(s, tol)?.map(|o| vec![o])
        }
        Form::Disc { second: Some(c), thickness, .. } => {
            let sides = plan.outlines();
            // the first cam lies in front
            let [back, back_front] = walls(s, &sides[1], [0.0, *thickness], true, tol);
            let [front_back, front] = walls(s, &sides[0], [thickness + c.gap, top], true, tol);
            let [low, high] = walls(s, &Outline::circle(V3::ZERO, c.neck), [*thickness, thickness + c.gap], true, tol);
            flat(s, *thickness, true, vec![back_front, low]);
            flat(s, thickness + c.gap, false, vec![front_back, high]);
            [vec![back], vec![front]]
        }
        Form::Disc { ridge: Some(r), .. } => {
            front = top - r.height;
            let [below, rim] = walls(s, &Outline::circle(V3::ZERO, r.outer), [0.0, front], true, tol);
            let sides = plan.outlines();
            let [outer_low, outer_high] = walls(s, &sides[0], [front, top], true, tol);
            let [inner_low, inner_high] = walls(s, &sides[1], [front, top], false, tol);
            flat(s, front, true, vec![rim, outer_low]);
            flat(s, top, true, vec![outer_high, inner_high]);
            [vec![below], vec![inner_low]]
        }
        Form::Disc { groove: None, .. } => walls(s, &plan.outlines()[0], [0.0, top], true, tol).map(|o| vec![o]),
        Form::Disc { groove: Some(g), .. } => {
            let [below, rim] = walls(s, &Outline::circle(V3::ZERO, g.outer), [0.0, top], true, tol);
            let floor = top - g.depth;
            let sides = plan.outlines();
            let below_step = top - g.step.map_or(g.depth, |c| c.depth);
            let [mut inner_low, inner_high] = walls(s, &sides[0], [below_step, top], true, tol);
            let [mut outer_low, outer_high] = walls(s, &sides[1], [below_step, top], false, tol);
            if g.step.is_some() {
                let [inner, inner_ledge] = walls(s, &sides[2], [floor, below_step], true, tol);
                let [outer, outer_ledge] = walls(s, &sides[3], [floor, below_step], false, tol);
                flat(s, below_step, true, vec![outer_low, outer_ledge]);
                flat(s, below_step, true, vec![inner_ledge, inner_low]);
                (inner_low, outer_low) = (inner, outer);
            }
            flat(s, floor, true, vec![outer_low, inner_low]);
            flat(s, top, true, vec![rim, outer_high]);
            [vec![below], vec![inner_high]]
        }
    };
    for hole in plan.bolts.iter().flat_map(|b| b.paths().collect::<Vec<_>>()) {
        for (face, rim) in faces.iter_mut().zip(walls(s, &hole, [0.0, front], false, tol)) {
            face.push(rim);
        }
    }
    let [left, right] = plan.hubs.map(|h| h.map_or(0.0, |h| h.1));
    let bore_end = if right > 0.0 { top + right } else { front };
    let bore = plan.bore.map(|b| walls(s, &b.path(), [-left, bore_end], false, tol));
    for (i, mut face) in faces.into_iter().enumerate() {
        let (up, z) = (i == 1, i as f64 * front);
        let opening = bore.as_ref().map(|b| b[i].clone());
        let end = match plan.hubs[i] {
            None => {
                face.extend(opening);
                flat(s, z, up, face);
                continue;
            }
            Some((r, length)) => {
                let end = if up { top + length } else { z - length };
                let rims = walls(s, &Outline::circle(V3::ZERO, r), [z.min(end), z.max(end)], true, tol);
                face.push(rims[1 - i].clone());
                flat(s, z, up, face);
                (end, rims[i].clone())
            }
        };
        flat(s, end.0, up, std::iter::once(end.1).chain(opening).collect());
    }
    finished(std::mem::take(s))
}

/// The follower as simple parts: enough to see how it moves and to check the space it needs.
fn build_follower(plan: &Plan, tol: f64) -> Result<Vec<(&'static str, &'static str, Solid, Carrier)>, String> {
    let d = &plan.dims;
    let (r, w) = (d.roller, d.roller_width);
    let stud = 0.3 * 2.0 * r;
    let c = (0.12 * r).min(0.25 * w);
    let step = plan.step();
    // the stud passes through the larger roller of a conjugate groove
    let (low, stud) = step.map_or((r, stud), |s| (s.roller, stud.min(0.65 * s.roller)));
    let c = c.min(0.12 * low);
    let roller = |shank: f64| revolve(&[(low - c, 0.0), (low, c), (low, w - c), (low - c, w), (stud, w), (stud, w + shank)], tol);
    let large = || plate(&Outline::circle(V3::ZERO, r), &[Outline::circle(V3::ZERO, stud + 0.05)], [0.0, w], tol);
    let above = w + d.gap;
    let (drive, groove) = match &plan.form {
        Form::Disc { drive, second: Some(c), .. } => return build_frame(plan, drive, c, tol),
        Form::Barrel(t) => return build_runner(plan, t, tol),
        Form::Disc { drive, groove, .. } => (drive, groove),
    };
    let middle = 0.5 * d.length;
    match plan.spec.follower.tip {
        Tip::Flat if plan.dims.pivot > 0.0 => {
            let Guide::Tilt { offset, sense, .. } = drive.guide else { unreachable!("a turning face") };
            let r = plan.blade();
            // in the lowest position, seen from the pivot
            let [from, to] = [d.shoe[0] - 0.5 * r, d.shoe[1] + 0.5 * r];
            let at = |x: f64, y: f64| v2(sense * x, y - offset);
            let mut shoe = vec![at(from, 0.0), at(to, 0.0), at(to, 2.0 * r), at(from, 2.0 * r)];
            if sense < 0.0 {
                shoe.reverse();
            }
            let front = plan.bars()[0];
            let arm = Outline::around(&[V3::ZERO, at(from + r, r), at(to - r, r)], r);
            let pin = Outline::circle(V3::ZERO, 0.5 * r);
            Ok(vec![
                ("shoe", "平底", plate(&Outline::polygon(&shoe), &[], [0.0, front], tol)?, Carrier::Pivot { z: 0.0 }),
                ("follower", "搖臂", plate(&arm, &[pin], [0.0, (0.8 * r).max(2.0)], tol)?, Carrier::Pivot { z: front }),
            ])
        }
        Tip::Flat if d.twin > 0.0 => {
            // a frame around the cam; its origin is the middle of the upper face
            let wall = (0.2 * d.largest).clamp(2.0, 12.0);
            let side = d.largest + 1.0;
            let rectangle = |x: f64, low: f64, high: f64| Outline::polygon(&[v2(-x, low), v2(x, low), v2(x, high), v2(-x, high)]);
            let frame = plate(&rectangle(side + wall, -d.twin - wall, wall), &[rectangle(side, -d.twin, 0.0)], [0.0, d.length], tol)?;
            let rod = plate(&rectangle(wall, 0.0, plan.course.range[1] + 4.0 * wall), &[], [0.0, d.length], tol)?;
            Ok(vec![("frame", "框架", frame, Carrier::Frame { up: 0.0 }), ("rod", "推桿", rod, Carrier::Frame { up: wall })])
        }
        Tip::Roller if d.twin > 0.0 => {
            let bar = plan.bars()[0];
            let thickness = (0.8 * r).max(2.0);
            let from = 0.5 * (d.length - w);
            let shank = bar + thickness - from - w;
            // the shaft and the hub pass through a slot in the bar
            let shaft = plan.hubs[1].map_or(plan.bore.map_or(0.0, |b| b.reach()), |h| h.0) + 1.0;
            let half = shaft + (0.4 * r).max(2.0);
            let (above, lift) = (half.max(r) + 3.0 * r, plan.course.range[1]);
            let slot = Outline::slot(lift, shaft).moved(v2(-d.prime - lift, 0.0));
            let long = Outline::slot(above + d.twin + 0.5 * half, half.max(r)).moved(v2(-d.twin - 0.5 * half, 0.0));
            let hole = |x: f64| Outline::circle(v2(x, 0.0), stud + 0.05);
            let at = |z: f64| Carrier::Follower { z, up: false };
            Ok(vec![
                ("roller_a", "滾子 A", roller(shank)?, at(from)),
                ("roller_b", "滾子 B", roller(shank)?, Carrier::Below { z: from }),
                ("follower", "從動桿", plate(&long, &[hole(0.0), hole(-d.twin), slot], [0.0, thickness], tol)?, at(bar)),
            ])
        }
        Tip::Flat => {
            let (rf, t) = (d.face, (0.15 * d.face).max(2.0));
            let stem = (0.3 * rf).max(1.5).min(0.6 * rf);
            let s = revolve(&[(rf, 0.0), (rf, t), (stem, t), (stem, t + 2.0 * rf)], tol)?;
            Ok(vec![("follower", "平底從動件", s, Carrier::Follower { z: middle, up: true })])
        }
        Tip::Knife => {
            let r = plan.blade();
            if let Guide::Arm { length, .. } = drive.guide {
                // a blade across the cam, which points in the direction of its movement, on an arm in front of the cam
                let bar = hold(drive, 0.0, 0.0);
                let away = v2(bar.x, bar.y).rot_z(-bar.rot).y.signum();
                let corners = if away > 0.0 { [V3::ZERO, v2(r, 2.6 * r), v2(-r, 2.6 * r)] } else { [V3::ZERO, v2(-r, -2.6 * r), v2(r, -2.6 * r)] };
                let from = plan.bars()[0];
                let arm = Outline::around(&[v2(0.0, away * 1.1 * r), v2(0.0, away * 2.2 * r), v2(length, 0.0)], r);
                let pivot = Outline::circle(v2(length, 0.0), 0.5 * r);
                let at = |z: f64| Carrier::Follower { z, up: false };
                return Ok(vec![
                    ("knife", "刀口", plate(&Outline::polygon(&corners), &[], [0.0, from], tol)?, at(0.0)),
                    ("follower", "搖臂", plate(&arm, &[pivot], [0.0, (0.8 * r).max(2.0)], tol)?, at(from)),
                ]);
            }
            let s = revolve(&[(0.05, 0.0), (r, 2.6 * r), (r, 6.0 * r)], tol)?;
            Ok(vec![("follower", "尖端從動件", s, Carrier::Follower { z: middle, up: true })])
        }
        Tip::Roller => {
            let ridge = if let Form::Disc { ridge, .. } = &plan.form { *ridge } else { None };
            let depth = groove.map(|g| g.depth).or(ridge.map(|c| c.height));
            let from = depth.map_or(0.5 * (d.length - w), |depth| d.length - depth + d.gap);
            // the bar in front of the cam that holds the roller
            let bar = plan.bars()[0];
            let thickness = (0.8 * r).max(2.0);
            let hole = Outline::circle(V3::ZERO, stud + 0.05);
            // middle of the second roller of a ridge, seen from the first one
            let other = ridge.map(|c| {
                let bar = hold(drive, 0.0, 0.0);
                (c.drive.state([0.0; 4]).p - v2(bar.x, bar.y)).rot_z(-bar.rot)
            });
            let (outline, mut holes) = match drive.guide {
                Guide::Arm { length, .. } if other.is_some() => {
                    let corners = [V3::ZERO, v2(length, 0.0), other.expect("two rollers")];
                    (Outline::around(&corners, r), vec![hole, Outline::circle(corners[1], stud + 0.05)])
                }
                Guide::Arm { length, .. } => {
                    let pivot = Outline::circle(v2(length, 0.0), stud + 0.05);
                    (Outline::slot(length, r), vec![hole, pivot])
                }
                _ => {
                    let clear = if depth.is_some() { plan.reach() - d.prime + 2.0 * r } else { 0.0 };
                    let below = other.map_or(0.0, |o| -o.x);
                    (Outline::slot(clear.max(5.0 * r) + below, r).moved(v2(-below, 0.0)), vec![hole])
                }
            };
            let label = if holes.len() == 2 { "搖臂" } else { "從動桿" };
            holes.extend(other.map(|o| Outline::circle(o, stud + 0.05)));
            let shank = bar + thickness - from - w;
            let at = |z: f64| Carrier::Follower { z, up: false };
            let mut parts = if step.is_some() {
                vec![("roller_a", "滾子 A", large()?, at(from + above)), ("roller_b", "滾子 B", roller(shank)?, at(from))]
            } else if ridge.is_some() {
                vec![("roller_a", "滾子 A", roller(shank)?, at(from)), ("roller_b", "滾子 B", roller(shank)?, Carrier::Second { z: from })]
            } else {
                vec![("roller", "滾子", roller(shank)?, at(from))]
            };
            parts.push(("follower", label, plate(&outline, &holes, [0.0, thickness], tol)?, at(bar)));
            Ok(parts)
        }
    }
}

/// Names of the rollers of a turret.
static STATIONS: LazyLock<Vec<String>> = LazyLock::new(|| (1..=*limits::STATIONS.end()).map(|k| format!("roller_{k}")).collect());

/// Rollers that run around a cam, and what holds them.
fn build_runner(plan: &Plan, t: &Track, tol: f64) -> Result<Vec<(&'static str, &'static str, Solid, Carrier)>, String> {
    let d = &plan.dims;
    let (r, w) = (d.roller, d.roller_width);
    // the stud passes through the larger roller of a conjugate groove
    let low = t.step.map_or(r, |s| s.roller);
    let stud = (0.6 * r).min(if t.step.is_some() { 0.65 * low } else { f64::MAX });
    let c = (0.12 * low).min(0.25 * w);
    let roller = |shank: f64| revolve(&[(low - c, 0.0), (low, c), (low, w - c), (low - c, w), (stud, w), (stud, w + shank)], tol);
    let hole = |at: V3| Outline::circle(at, stud + 0.05);
    // heights above the lower face of the roller: the outside of the cam, and that of a plate which clears it
    let outside = t.outer - t.floor - d.gap;
    let clear = (0.1 * r).max(0.5);
    let from = outside + clear;
    let thickness = (0.8 * r).max(2.0);
    let above = |z: f64| Carrier::Follower { z, up: true };
    let mut parts = Vec::new();
    if let (Some(index), Way::Swing { pivot, .. }) = (t.index, t.ride.way) {
        let globoid = t.is_globoid();
        let shank = if globoid { from - w } else { from + thickness - w };
        for k in 0..index.rollers {
            parts.push((STATIONS[k].as_str(), "滾子", roller(shank)?, Carrier::Station { k }));
        }
        let disc = if globoid {
            // the rollers stand on its rim
            let (rim, half) = (pivot.y - t.outer - clear, 1.2 * r);
            let disc = plate(&Outline::circle(V3::ZERO, rim), &[Outline::circle(V3::ZERO, 0.3 * rim)], [0.0, 2.0 * half], tol)?;
            (disc, Carrier::Turret { z: -half })
        } else {
            let arm = pivot.dist(t.ride.start);
            let studs = (0..index.rollers).map(|k| hole(V3::X.rot_z(k as f64 * index.pitch) * arm));
            let holes: Vec<Outline> = std::iter::once(Outline::circle(V3::ZERO, 0.3 * (arm - r))).chain(studs).collect();
            (plate(&Outline::circle(V3::ZERO, arm + 1.5 * r), &holes, [0.0, thickness], tol)?, Carrier::Turret { z: from })
        };
        parts.push(("follower", "轉盤", disc.0, disc.1));
        return Ok(parts);
    }
    let sphere = matches!(t.body, Body::Sphere { .. });
    let inside = t.outer.hypot(r) + clear;
    // length of the studs
    let shank = if sphere {
        (inside * inside - stud * stud).sqrt() - t.floor - d.gap - w
    } else if t.swings() || t.rib.is_some() {
        from + thickness - w
    } else {
        outside - w + 2.0 * r
    };
    if t.step.is_some() {
        let large = plate(&Outline::circle(V3::ZERO, r), &[hole(V3::ZERO)], [0.0, w], tol)?;
        parts.push(("roller_a", "滾子 A", large, above(w + d.gap)));
        parts.push(("roller_b", "滾子 B", roller(shank)?, above(0.0)));
    } else if t.rib.is_some() {
        parts.push(("roller_a", "滾子 A", roller(shank)?, above(0.0)));
        parts.push(("roller_b", "滾子 B", roller(shank)?, Carrier::Second { z: 0.0 }));
    } else {
        parts.push(("roller", "滾子", roller(shank)?, above(0.0)));
    }
    if sphere {
        // a quarter of a ring for every roller, and a pin through the middle of the sphere
        let thick = r.max(2.0);
        let around = inside + 1.6 * r;
        let pin = t.rib.map_or(0.0, |b| 0.55 * thick / (0.5 * b.spacing).tan()).max(0.8 * thick);
        let (turn, end) = (FRAC_PI_2 + (0.9 * r / inside).asin(), |at: f64| (pin / at).asin());
        let ring = Outline(vec![
            Seg::Arc { c: V3::ZERO, r: around, from: end(around), to: turn },
            Seg::Line { a: V3::X.rot_z(turn) * around, b: V3::X.rot_z(turn) * inside },
            Seg::Arc { c: V3::ZERO, r: inside, from: turn, to: end(inside) },
            Seg::Line { a: V3::X.rot_z(end(inside)) * inside, b: V3::X.rot_z(end(around)) * around },
        ]);
        let ring = || plate(&ring, &[], [-0.5 * thick, 0.5 * thick], tol);
        match t.rib {
            Some(b) => {
                parts.push(("arm_a", "搖臂 A", ring()?, Carrier::Yoke { below: 0.0 }));
                parts.push(("arm_b", "搖臂 B", ring()?, Carrier::Yoke { below: b.spacing }));
            }
            None => parts.push(("follower", "搖臂", ring()?, Carrier::Yoke { below: 0.0 })),
        }
        parts.push(("pivot", "樞軸", plate(&Outline::circle(V3::ZERO, pin), &[], [0.0, around - inside + 2.0 * r], tol)?, Carrier::Pin { z: inside }));
        return Ok(parts);
    }
    if let Way::Swing { pivot, .. } = t.ride.way {
        // the second roller, seen from the first one
        let other = t.rib.map(|b| {
            let [first, second] = [0.0, b.spacing].map(|below| t.pose(0.0, below));
            let [x, y, _] = run(t, &first).frame();
            let off = second.start - first.start;
            v2(off.dot(x), off.dot(y))
        });
        let end = v2(pivot.dist(t.ride.start), 0.0);
        let outline = other.map_or_else(|| Outline::slot(end.x, r), |o| Outline::around(&[V3::ZERO, end, o], r));
        let holes: Vec<Outline> = [Some(V3::ZERO), Some(end), other].into_iter().flatten().map(hole).collect();
        parts.push(("follower", "搖臂", plate(&outline, &holes, [0.0, thickness], tol)?, above(from)));
    } else if let Some(b) = t.rib {
        // a slide above the ridge holds both rollers
        let slide = Outline::slot(b.spacing, r).rotated(FRAC_PI_2);
        parts.push(("slide", "滑座", plate(&slide, &[hole(V3::ZERO), hole(v2(0.0, b.spacing))], [0.0, thickness], tol)?, above(from)));
    }
    Ok(parts)
}

/// Frame at the axis of a roller, which is its Z. X points to the pivot of an arm.
fn run(t: &Track, pose: &Pose) -> Placement {
    let x = match t.ride.way {
        Way::Swing { pivot, .. } => (pivot - pose.start) - pose.axis * (pivot - pose.start).dot(pose.axis),
        Way::Slide(_) => V3::ZERO,
    };
    Placement::facing(pose.start, pose.axis, if x.norm() > 1e-6 { x.normalized() } else { V3::X })
}

/// Where a part of the follower is, for the position `s`.
fn runner(plan: &Plan, t: &Track, carrier: Carrier, s: f64) -> Option<Placement> {
    let at = |z: f64, below: f64| {
        let pose = t.pose(s, below);
        let h = t.floor + plan.dims.gap + z;
        run(t, &pose).at(pose.point(h))
    };
    let side = if plan.spec.follower.pivot_side == HandSide::Left { -V3::X } else { V3::X };
    Some(match (carrier, t.ride.way) {
        (Carrier::Follower { z, .. }, _) => at(z, 0.0),
        (Carrier::Second { z }, _) => at(z, t.rib.map_or(0.0, |r| r.spacing)),
        (Carrier::Station { k }, _) => at(0.0, -(k as f64) * t.index.map_or(0.0, |i| i.pitch)),
        (Carrier::Turret { z }, Way::Swing { pivot, .. }) if t.is_globoid() => Placement::facing(pivot + V3::X * z, V3::X, -t.pose(s, 0.0).axis),
        (Carrier::Turret { z }, Way::Swing { pivot, .. }) => {
            let out = (t.pose(s, 0.0).start - pivot).normalized();
            Placement::facing(pivot + V3::Y * (t.floor + plan.dims.gap + z), V3::Y, out)
        }
        (Carrier::Yoke { below }, _) => {
            let pose = t.pose(s, below);
            Placement::facing(pose.start, side.cross(pose.axis), side)
        }
        (Carrier::Pin { z }, _) => Placement::facing(t.ride.start + side * z, side, V3::Y),
        _ => return None,
    })
}

/// Follower of a conjugate cam: two rollers held together by a frame around the cam or by a double arm.
fn build_frame(plan: &Plan, drive: &Drive, c: &Second, tol: f64) -> Result<Vec<(&'static str, &'static str, Solid, Carrier)>, String> {
    let d = &plan.dims;
    let (r, w) = (d.roller, d.roller_width);
    let stud = 0.6 * r;
    let edge = (0.12 * r).min(0.25 * w);
    let thickness = (0.8 * r).max(2.0);
    let t = 0.5 * (d.length - c.gap);
    // the rollers may be wider or narrower than the cams
    let from = [d.length - 0.5 * (t + w), 0.5 * (t - w)];
    let [front, back] = plan.bars();
    let back = back - thickness;
    let shank = [front + thickness - from[0] - w, from[1] - back];
    let body = [(r - edge, 0.0), (r, edge), (r, w - edge), (r - edge, w)];
    let first = revolve(&[&body[..], &[(stud, w), (stud, w + shank[0])]].concat(), tol)?;
    let second = revolve(&[&[(stud, -shank[1]), (stud, 0.0)], &body[..]].concat(), tol)?;
    let hole = |at: f64| Outline::circle(v2(at, 0.0), stud + 0.05);
    let bar = [0.0, thickness];
    let between = [back + thickness, front];
    let mut parts = vec![
        ("roller_a", "滾子 A", first, Carrier::Follower { z: from[0], up: false }),
        ("roller_b", "滾子 B", second, Carrier::Second { z: from[1] }),
    ];
    if let Guide::Arm { length, .. } = drive.guide {
        let arm = || plate(&Outline::slot(length, r), &[hole(0.0), hole(length)], bar, tol);
        let sleeve = plate(&Outline::circle(V3::ZERO, r), &[hole(0.0)], [0.0, between[1] - between[0]], tol)?;
        parts.push(("arm_a", "搖臂 A", arm()?, Carrier::Follower { z: front, up: false }));
        parts.push(("arm_b", "搖臂 B", arm()?, Carrier::Second { z: back }));
        parts.push(("sleeve", "軸套", sleeve, Carrier::Pivot { z: between[0] }));
        return Ok(parts);
    }
    // both bars meet above the cams, where a block connects them
    let height = (d.largest - d.prime + 1.0).max(r + 1.0) + r;
    // the shaft passes through a slot in the bar at the back
    let shaft = plan.hubs[0].map_or(plan.bore.map_or(0.0, |b| b.reach()), |h| h.0) + 1.0;
    let (Guide::Line { x, y0 }, lift) = (drive.guide, plan.course.range[1]) else { unreachable!("arms are done") };
    let half = (shaft + x.abs() + (0.4 * r).max(2.0)).max(r);
    // the slot reaches from the axis of the cam in the lowest position to that in the highest one, seen from the first roller
    let slot = Outline::slot(lift, shaft).moved(v2(-y0 - lift, x));
    let long = Outline::slot(height + c.spacing, half).moved(v2(-c.spacing, 0.0));
    parts.push(("bar_a", "前框架", plate(&Outline::slot(height, r), &[hole(0.0)], bar, tol)?, Carrier::Follower { z: front, up: false }));
    parts.push(("bar_b", "後框架", plate(&long, &[slot, hole(-c.spacing)], bar, tol)?, Carrier::Follower { z: back, up: false }));
    let block = Outline::circle(v2(height, 0.0), 0.9 * r);
    parts.push(("block", "連接塊", plate(&block, &[], [0.0, between[1] - between[0]], tol)?, Carrier::Follower { z: between[0], up: false }));
    Ok(parts)
}

/// Bar that begins at the middle of a roller and runs up or to the pivot.
fn hold(drive: &Drive, s: f64, z: f64) -> Placement {
    let p = drive.state([s, 0.0, 0.0, 0.0]).p;
    let rot = if let Guide::Arm { pivot, .. } = drive.guide { (pivot - p).angle() } else { FRAC_PI_2 };
    Placement::upright(p.x, p.y, z, rot)
}

/// Where a part is when the cam has turned by `angle` [rad].
fn place(plan: &Plan, carrier: Carrier, angle: f64) -> Placement {
    if let Form::Barrel(t) = &plan.form {
        return runner(plan, t, carrier, t.jet(angle)[0]).unwrap_or_else(|| plan.cam_place(angle));
    }
    let s = plan.course.jet(angle)[0];
    let (z, up) = match (carrier, &plan.form) {
        (Carrier::Follower { z, up }, _) => (z, up),
        (Carrier::Second { z }, Form::Disc { .. }) => return hold(&plan.other_roller().expect("two rollers").0, s, z),
        (Carrier::Pivot { z }, Form::Disc { drive: Drive { guide: Guide::Arm { pivot, sense, .. } | Guide::Tilt { pivot, sense, .. }, .. }, .. }) => {
            return Placement::upright(pivot.x, pivot.y, z, sense * s);
        }
        (Carrier::Frame { up }, _) => return Placement::upright(0.0, plan.dims.prime + s + up, 0.0, 0.0),
        (Carrier::Below { z }, _) => return Placement::upright(0.0, plan.dims.prime + s - plan.dims.twin, z, 0.0),
        _ => return plan.cam_place(angle),
    };
    let axis = if up { V3::Y } else { V3::Z };
    match &plan.form {
        Form::Barrel(_) => unreachable!("placed above"),
        Form::Disc { drive, .. } => match drive.guide {
            Guide::Face { y0 } => Placement { x: 0.0, y: y0 + s, z, rot: 0.0, axis },
            Guide::Line { x, y0 } if up => Placement { x, y: y0 + s, z, rot: 0.0, axis },
            _ => hold(drive, s, z),
        },
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, serde::Deserialize, schemars::JsonSchema, clap::ValueEnum)]
#[serde(rename_all = "snake_case")]
pub enum Format {
    /// Exact solids for CAD.
    Step,
    /// Triangle mesh for 3D printing.
    Stl,
    /// 2D outline for laser and wire cutting; barrel cams: the unrolled groove.
    Dxf,
    /// Table of the motion and the outline.
    Csv,
    /// Program for milling the cam: with 3 axes, or with a fourth one that turns the cam.
    Gcode,
    /// Table of the calculated values, also a CSV file.
    Results,
    /// Page with charts of the motion and the calculated values.
    Pdf,
    /// The same page as a picture.
    Png,
    /// The same page as a picture made of lines and text.
    Svg,
}

impl Format {
    pub const ALL: [Format; 9] =
        [Format::Step, Format::Stl, Format::Dxf, Format::Gcode, Format::Csv, Format::Results, Format::Pdf, Format::Png, Format::Svg];

    pub fn ext(self) -> &'static str {
        match self {
            Format::Step => "step",
            Format::Stl => "stl",
            Format::Dxf => "dxf",
            Format::Gcode => "nc",
            Format::Csv | Format::Results => "csv",
            Format::Pdf => "pdf",
            Format::Png => "png",
            Format::Svg => "svg",
        }
    }

    /// A page whose contents can be chosen?
    pub fn is_page(self) -> bool {
        matches!(self, Format::Pdf | Format::Png | Format::Svg)
    }

    pub fn from_path(p: &Path) -> Option<Format> {
        match p.extension()?.to_str()?.to_ascii_lowercase().as_str() {
            "stp" => Some(Format::Step),
            "gcode" => Some(Format::Gcode),
            e => Format::ALL.into_iter().find(|f| f.ext() == e),
        }
    }
}

/// The format of a file with this name, and its path with an extension. A name that says something else than `wanted` is refused.
pub fn file_format(path: &Path, wanted: Option<Format>) -> Result<(Format, PathBuf), String> {
    let ext = path.extension().and_then(|e| e.to_str()).map(str::to_string);
    let named = Format::from_path(path);
    let known = || {
        let mut list: Vec<&str> = Format::ALL.iter().map(|f| f.ext()).collect();
        list.dedup();
        list.iter().map(|e| format!(".{e}")).collect::<Vec<_>>().join("、")
    };
    match (named, wanted) {
        // two formats have the same extension
        (Some(a), Some(b)) if a.ext() == b.ext() => Ok((b, path.into())),
        (Some(_), Some(b)) => {
            let (is, want) = (ext.unwrap_or_default(), b.ext());
            Err(format!("副檔名 .{is} 和要輸出的格式 {} 不同，請改用 .{want} (the extension .{is} does not fit the format, use .{want})", want.to_uppercase()))
        }
        (Some(a), None) => Ok((a, path.into())),
        (None, None) if ext.is_some() => {
            let ext = ext.unwrap_or_default();
            Err(format!("不認得副檔名 .{ext}，可以使用 {}，或另外指定格式 (unknown file extension .{ext}: use one of these or give the format)", known()))
        }
        (None, wanted) => {
            // what follows the last dot belongs to the name
            let format = wanted.unwrap_or(Format::Step);
            let mut name = path.as_os_str().to_owned();
            name.push(format!(".{}", format.ext()));
            Ok((format, name.into()))
        }
    }
}

/// Parts of the page in PDF, PNG and SVG files.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, serde::Deserialize, schemars::JsonSchema, clap::ValueEnum)]
#[serde(rename_all = "snake_case")]
#[value(rename_all = "snake_case")]
pub enum Content {
    /// Chart of the position over the cam angle.
    Position,
    /// Chart of the velocity.
    Velocity,
    /// Chart of the acceleration.
    Acceleration,
    /// Chart of the jerk.
    Jerk,
    /// Chart of the pressure angle.
    PressureAngle,
    /// Chart of the force between the cam and the follower.
    Force,
    /// Chart of the torque of the shaft.
    Torque,
    /// Front and side view of the cam with its dimensions.
    Drawing,
    /// The calculated values with warnings and notes.
    Results,
}

impl Content {
    pub const ALL: [Content; 9] = [
        Content::Position,
        Content::Velocity,
        Content::Acceleration,
        Content::Jerk,
        Content::PressureAngle,
        Content::Force,
        Content::Torque,
        Content::Drawing,
        Content::Results,
    ];

    pub fn label_zh(self) -> &'static str {
        match self {
            Content::Position => "位置",
            Content::Velocity => "速度",
            Content::Acceleration => "加速度",
            Content::Jerk => "躍度",
            Content::PressureAngle => "壓力角",
            Content::Force => "接觸力",
            Content::Torque => "扭矩",
            Content::Drawing => "尺寸圖",
            Content::Results => "計算結果",
        }
    }
}

/// What is written to a file.
#[derive(Clone, Debug)]
pub struct Output {
    pub format: Format,
    /// STEP and STL: also the follower, all at the cam angle 0.
    pub follower: bool,
    /// PDF, PNG and SVG: what the page shows.
    pub show: Vec<Content>,
}

impl Output {
    pub fn new(format: Format) -> Output {
        Output { format, follower: false, show: Content::ALL.into() }
    }
}

/// Writes a file and creates its folder if it is missing.
pub fn write_file(path: &Path, bytes: &[u8]) -> Result<(), String> {
    write_file_with(path, |out| out.write_all(bytes))
}

/// The same for contents that `write` produces piece by piece. A file that could not be finished, for example because the disk is
/// full, is removed.
fn write_file_with(path: &Path, write: impl FnOnce(&mut dyn Write) -> io::Result<()>) -> Result<(), String> {
    let error = |p: &Path, e: io::Error| format!("{}: {e}", p.display());
    if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
        std::fs::create_dir_all(dir).map_err(|e| error(dir, e))?;
    }
    let mut out = BufWriter::with_capacity(1 << 20, File::create(path).map_err(|e| error(path, e))?);
    let written = write(&mut out).and_then(|_| out.flush());
    // close the file before it is removed; what is left in the buffer after a failure is lost anyway
    drop(out.into_parts());
    written.map_err(|e| {
        let _ = std::fs::remove_file(path);
        error(path, e)
    })
}

impl Model {
    pub fn build(plan: Arc<Plan>, tolerance: Option<f64>) -> Result<Model, String> {
        let tolerance = mesh_tolerance(&plan, tolerance)?;
        let mut parts = vec![("cam", "凸輪", build_cam(&plan, tolerance)?, Carrier::Cam)];
        parts.extend(build_follower(&plan, tolerance)?);
        let meshed = |(name, label, mut solid, carrier)| {
            let mesh = mesh_solid(&mut solid).map_err(|e| format!("{label}的輪廓會互相重疊，無法做成實體；請加大基圓、滾子或搖臂等尺寸，或放慢急速的升降 (the outline of the part {name} crosses itself, {e})"))?;
            Ok(Part { name, label, solid, mesh, carrier })
        };
        let parts = parts.into_iter().map(meshed).collect::<Result<Vec<Part>, String>>()?;
        Ok(Model { plan, parts, tolerance })
    }

    pub fn of(spec: &CamSpec, tolerance: Option<f64>) -> Result<Model, String> {
        Model::build(Arc::new(Plan::new(spec)?), tolerance)
    }

    /// Positions of all parts when the cam has turned by `angle` [rad].
    pub fn places(&self, angle: f64) -> Vec<Placement> {
        self.parts.iter().map(|p| place(&self.plan, p.carrier, angle)).collect()
    }

    /// Volume of the cam [mm3].
    pub fn volume(&self) -> f64 {
        self.parts[0].mesh.volume()
    }

    /// Writes one file.
    pub fn export(&self, path: &Path, what: &Output) -> Result<PathBuf, String> {
        let name = path.file_stem().and_then(|s| s.to_str()).unwrap_or("cam");
        let (format, follower) = (what.format, what.follower);
        if format.is_page() {
            write_file(path, &page::file(self, name, format, &what.show)?)?;
            return Ok(path.to_path_buf());
        }
        let program = if format == Format::Gcode { crate::gcode::gcode(&self.plan)? } else { String::new() };
        let places = self.places(0.0);
        write_file_with(path, |out| match format {
            Format::Step if follower => {
                let parts = self.parts.iter().zip(&places);
                let components: Vec<Component> =
                    parts.map(|(p, place)| Component { name: p.name, solid: &p.solid, places: vec![(p.name, *place)] }).collect();
                write_assembly(out, &components, name)
            }
            Format::Step => write_part(out, &self.parts[0].solid, name),
            Format::Stl => {
                let count = if follower { self.parts.len() } else { 1 };
                let meshes: Vec<_> = self.parts.iter().zip(&places).take(count).map(|(p, place)| (&p.mesh, *place)).collect();
                write_stl(out, &meshes, name)
            }
            Format::Dxf => out.write_all(drawing::dxf(&self.plan).as_bytes()),
            Format::Gcode => out.write_all(program.as_bytes()),
            Format::Csv => out.write_all(drawing::csv(&self.plan, 1.0).as_bytes()),
            Format::Results => out.write_all(page::results_csv(self).as_bytes()),
            Format::Pdf | Format::Png | Format::Svg => unreachable!("written above"),
        })?;
        Ok(path.to_path_buf())
    }
}

#[cfg(test)]
mod tests {
    use crate::plan::Groove;
    use super::*;
    use std::f64::consts::TAU;

    #[test]
    fn examples_are_closed_solids() {
        for e in Example::ALL {
            let mut spec = e.spec();
            (spec.hub_left.enabled, spec.hub_right.enabled, spec.bolts.enabled) = (true, true, true);
            for shape in BoreShape::ALL {
                spec.bore.shape = shape;
                let m = Model::of(&spec, None).unwrap_or_else(|x| panic!("{e:?} {shape:?}: {x}"));
                for p in &m.parts {
                    assert_eq!(p.mesh.open_edges(), 0, "{e:?} {}", p.name);
                    assert!(p.mesh.volume() > 0.0);
                }
            }
        }
    }

    #[test]
    fn file_names_and_formats_agree() {
        let f = |name: &str, format| file_format(Path::new(name), format).map(|(f, p)| (f, p.display().to_string()));
        for (name, format, result, file) in [
            ("a.stl", None, Format::Stl, "a.stl"),
            ("a.STP", None, Format::Step, "a.STP"),
            ("a", None, Format::Step, "a.step"),
            ("a", Some(Format::Pdf), Format::Pdf, "a.pdf"),
            ("a.csv", Some(Format::Results), Format::Results, "a.csv"),
            ("cam v1.2", Some(Format::Dxf), Format::Dxf, "cam v1.2.dxf"),
        ] {
            assert_eq!(f(name, format), Ok((result, file.into())), "{name}");
        }
        assert!(f("a.txt", None).unwrap_err().contains(".step、.stl、.dxf"));
        assert!(f("a.stl", Some(Format::Step)).unwrap_err().contains("請改用 .step"));
    }

    /// Area of a cam with a flat follower: half of the integral of h^2 - h'^2 (Cauchy).
    #[test]
    fn volume_of_a_plate() {
        let mut spec = Example::PlateFlat.spec();
        (spec.bore.enabled, spec.body.thickness) = (false, 10.0);
        let m = Model::of(&spec, Some(1e-4)).unwrap();
        let n = 7200;
        let area: f64 = (0..n)
            .map(|i| m.plan.course.jet(TAU * (i as f64 + 0.5) / n as f64))
            .map(|j| 0.5 * ((m.plan.dims.base + j[0]).powi(2) - j[1] * j[1]) * TAU / n as f64)
            .sum();
        assert!((m.volume() / (10.0 * area) - 1.0).abs() < 2e-5, "{} {}", m.volume(), 10.0 * area);
    }

    /// The follower never enters the cam: no corner of the mesh of the cam lies inside of the roller.
    #[test]
    fn rollers_stay_outside() {
        for e in Example::ALL.into_iter().filter(|e| e.spec().follower.tip == Tip::Roller) {
            for direction in [Turn::Ccw, Turn::Cw] {
                let mut spec = e.spec();
                (spec.motion.direction, spec.follower.offset) = (direction, if spec.cam == CamKind::Constant { 0.0 } else { 5.0 });
                let m = Model::of(&spec, None).unwrap();
                let w = m.plan.dims.roller_width;
                let points: Vec<V3> = m.parts[0].mesh.faces.iter().flat_map(|f| f.pts.iter().copied()).collect();
                let rollers = m.parts.iter().filter(|p| p.name.starts_with("roller")).count();
                let mut closest = f64::MAX;
                for k in 0..72 * rollers {
                    let places = m.places(TAU * k as f64 / 72.0);
                    let roller = &places[1 + k / 72];
                    let axis = roller.apply_dir(V3::Z);
                    let middle = roller.apply(V3::ZERO);
                    let r = match (&m.plan.form, m.parts[1 + k / 72].name) {
                        (Form::Disc { groove: Some(Groove { step: Some(s), .. }), .. }, "roller_b") => s.roller,
                        (Form::Barrel(Track { step: Some(s), .. }), "roller_b") => s.roller,
                        _ => m.plan.dims.roller,
                    };
                    let to_place = places[0].mover();
                    for p in points.iter().map(|p| to_place(*p) - middle) {
                        let along = p.dot(axis);
                        if along > -1e-6 && along < w + 1e-6 {
                            closest = closest.min((p - axis * along).norm() - r);
                        }
                    }
                }
                let clearance = if spec.cam.is_grooved() && !spec.ridged() { 0.5 * spec.body.clearance } else { 0.0 };
                assert!((closest - clearance).abs() < 0.01, "{e:?} {direction:?}: {closest}");
            }
        }
    }
}
