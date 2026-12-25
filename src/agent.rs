//! Agent-facing interfaces: the command line (JSON in / JSON out) and an MCP server over stdio.

use crate::import::{self, Imported};
use crate::model::{file_format, write_file, Content, Format, Model, Output};
use crate::motion::Drawn;
use crate::params::*;
use crate::spatial::{Body, Way};
use crate::plan::{BoreShapeOf, Form, Plan};
use crate::render::{render_png, View};
use schemars::JsonSchema;
use serde::de::DeserializeOwned;
use serde::Deserialize;
use serde_json::{json, Value};
use std::io::{BufRead, Write};
use std::path::{Path, PathBuf};

pub const VERSION: &str = env!("CARGO_PKG_VERSION");

/// Text of a file or pipe. Windows PowerShell writes redirected output as UTF-16.
fn decode(bytes: &[u8]) -> Result<String, String> {
    let utf16 = |to_u16: fn([u8; 2]) -> u16| {
        let units: Vec<u16> = bytes[2..].chunks_exact(2).map(|c| to_u16([c[0], c[1]])).collect();
        String::from_utf16(&units).map_err(|e| e.to_string())
    };
    match bytes {
        [0xFF, 0xFE, ..] => utf16(u16::from_le_bytes),
        [0xFE, 0xFF, ..] => utf16(u16::from_be_bytes),
        [0xEF, 0xBB, 0xBF, rest @ ..] => String::from_utf8(rest.to_vec()).map_err(|e| e.to_string()),
        _ => String::from_utf8(bytes.to_vec()).map_err(|e| e.to_string()),
    }
}

fn parse_spec(text: &str) -> Result<CamSpec, String> {
    serde_json::from_str(text).map_err(|e| format!("spec JSON: {e}"))
}

/// Read a spec from a file path, "-" (stdin) or inline JSON.
pub fn load_spec(arg: &str) -> Result<CamSpec, String> {
    if arg == "-" {
        let mut b = Vec::new();
        std::io::Read::read_to_end(&mut std::io::stdin(), &mut b).map_err(|e| e.to_string())?;
        parse_spec(&decode(&b)?)
    } else if arg.trim_start().starts_with('{') {
        parse_spec(arg)
    } else {
        read_spec(Path::new(arg))
    }
}

/// Read a parameter file.
pub fn read_spec(path: &Path) -> Result<CamSpec, String> {
    let text = std::fs::read(path).map_err(|e| e.to_string()).and_then(|b| decode(&b));
    parse_spec(&text.map_err(|e| format!("{}: {e}", path.display()))?)
}

/// Reads a table with cam angles and positions, for the position diagram.
pub fn import_motion(path: &Path, cycle: Cycle) -> Result<Imported, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    // names in an old encoding do no harm
    let text = decode(&bytes).unwrap_or_else(|_| String::from_utf8_lossy(&bytes).into_owned());
    import::motion(&text, cycle)
}

/// The spec with the motion of a table, and what has been read.
pub fn with_motion(mut spec: CamSpec, path: &Path) -> Result<Value, String> {
    let got = import_motion(path, spec.cam.cycle())?;
    let text = got.text(spec.unit());
    (spec.motion.source, spec.motion.diagram) = (MotionSource::Diagram, got.diagram);
    Ok(json!({ "ok": true, "rows": got.rows, "stroke": r(got.stroke), "largest_deviation": r(got.deviation), "note": text, "spec": spec }))
}

/// Write a parameter file, which the window, the command line and the MCP server can read.
pub fn write_spec(spec: &CamSpec, path: &Path) -> Result<(), String> {
    write_file(path, serde_json::to_string_pretty(spec).map_err(|e| e.to_string())?.as_bytes())
}

pub fn schema_of<T: JsonSchema>() -> Value {
    // the defaults of nested objects only repeat what their own definitions say
    let shorten = schemars::transform::RecursiveTransform(|s: &mut schemars::Schema| {
        if s.get("default").is_some_and(|d| d.is_object()) {
            s.remove("default");
        }
    });
    schemars::generate::SchemaSettings::draft2020_12()
        .with_transform(shorten)
        .into_generator()
        .into_root_schema_for::<T>()
        .to_value()
}

/// Rounded to 6 decimals, which is finer than any use of the number; nothing if it is infinite.
fn r(v: f64) -> Value {
    if v.is_finite() { json!((v * 1e6).round() / 1e6 + 0.0) } else { Value::Null }
}

/// All dimensions of a cam and what its motion is like. The solid adds the volume.
pub fn report(plan: &Plan, model: Option<&Model>) -> Value {
    let (d, p, spec) = (&plan.dims, &plan.peaks, &plan.spec);
    let mut size = json!({ "length": r(d.length) });
    let mut set = |key: &str, v: f64| size[key] = r(v);
    match &plan.form {
        Form::Disc { groove, ridge, second, .. } => {
            if let Some(c) = second {
                set("thickness_of_each_cam", 0.5 * (d.length - c.gap));
                set("gap_between_cams", c.gap);
            }
            if d.travel > 0.0 {
                set("base_height", d.base);
            } else {
                set("base_diameter", 2.0 * d.base);
            }
            if d.roller > 0.0 {
                set("prime_circle_diameter", 2.0 * d.prime);
            }
            // inside of a ridge the second roller goes around
            set(if ridge.is_some() { "free_radius_inside" } else { "smallest_profile_radius" }, d.smallest);
            set("largest_profile_radius", d.largest);
            if let Some(g) = groove {
                set("outer_diameter", 2.0 * g.outer);
                set("groove_depth", g.depth);
                set("groove_width", 2.0 * g.half + g.step.map_or(0.0, |s| s.relief));
            }
            if let Some(c) = ridge {
                set("outer_diameter", 2.0 * c.outer);
                set("ridge_height", c.height);
                set("smallest_ridge_thickness", d.ridge);
            }
        }
        Form::Barrel(t) if t.rib.is_some() => {
            set("outer_diameter", plan.outer_diameter());
            if matches!(t.body, Body::Cylinder) {
                set("core_diameter", 2.0 * t.floor);
            }
            set("ridge_height", t.outer - t.floor);
            set("smallest_ridge_thickness", d.ridge);
            if t.index.is_none() {
                set("roller_a_lowest_z", t.center(0.0, 0.0, 0.0).y);
            }
        }
        Form::Barrel(t) if t.foot.is_some() => {
            set("outer_diameter", 2.0 * t.outer);
            set("inner_diameter", 2.0 * t.floor);
            set("roller_lowest_z", t.pose(0.0, 0.0).start.z);
        }
        Form::Barrel(t) => {
            set("outer_diameter", plan.outer_diameter());
            set("groove_depth", t.outer - t.floor);
            set("groove_width", 2.0 * t.half + t.step.map_or(0.0, |s| s.relief));
            set("groove_center_lowest_z", t.pose(0.0, 0.0).point(t.outer).z);
        }
    }
    let step = plan.step();
    if let Some(s) = step {
        set("upper_groove_depth", s.depth);
        set("lower_groove_width", 2.0 * s.half + s.relief);
        set("relief", s.relief);
    }
    if let Some(b) = &plan.bore {
        set("bore", 2.0 * b.r);
        if let BoreShapeOf::Keyway { half, top } = b.shape {
            set("keyway_width", 2.0 * half);
            set("keyway_depth", top - b.r);
        }
    }
    if let Some(b) = &plan.bolts {
        set("bolt_circle_diameter", 2.0 * b.circle);
    }
    if let Some(m) = model {
        set("volume_cm3", m.volume() / 1000.0);
        set("mass_kg", plan.mass(m.volume()));
    }
    let k = if spec.oscillating() { 180.0 / std::f64::consts::PI } else { 1.0 };
    let unit = if spec.oscillating() { "deg" } else { "mm" };
    let mut follower = json!({ "stroke": r(plan.course.range[1] * k), "unit": unit });
    if d.roller > 0.0 {
        (follower["roller_diameter"], follower["roller_width"]) = (r(2.0 * d.roller), r(d.roller_width));
    }
    if let Some(s) = step {
        follower["second_roller_diameter"] = r(2.0 * s.roller);
    }
    if let Some((_, spacing)) = plan.other_roller() {
        follower["roller_spacing"] = r(spacing * k);
    } else if let Form::Barrel(t) = &plan.form
        && let Some(c) = t.rib
    {
        follower["roller_spacing"] = r(c.spacing * k);
    }
    if let Form::Barrel(t) = &plan.form
        && let (Some(index), Way::Swing { pivot, .. }) = (t.index, t.ride.way)
    {
        follower["stations"] = index.rollers.into();
        let at = if t.is_globoid() { pivot.y - 0.5 * (t.outer + t.floor) } else { pivot.dist(t.ride.start) };
        follower["turret_radius"] = r(at);
    }
    if d.travel > 0.0 {
        follower["cam_travel"] = r(d.travel);
    }
    if d.twin > 0.0 {
        follower["distance_between_contacts"] = r(d.twin);
    }
    if d.pivot > 0.0 {
        follower["pivot_distance"] = r(d.pivot);
    }
    if d.face > 0.0 {
        follower["flat_face_diameter"] = r(2.0 * d.face);
    }
    let l = &plan.loads;
    let at = |(v, a): (f64, f64)| json!({ "value": r(v), "at_deg": r(a.to_degrees()) });
    let mut loads = json!({
        "cam_material": spec.load.cam_material,
        "follower_material": spec.load.follower_material,
        "max_contact_force_N": at(l.normal),
        "max_contact_stress_MPa": l.stress.map(at),
        "allowable_contact_stress_MPa": r(l.allowable),
        "without": "friction",
    });
    let names = if d.travel > 0.0 { ["max_push_force_N", "min_push_force_N"] } else { ["max_torque_Nm", "min_torque_Nm"] };
    names.into_iter().zip(l.torque).for_each(|(name, t)| loads[name] = at(t));
    if let Some([rate, preload]) = l.spring {
        loads["spring"] = json!({ "rate_N_per_mm": r(rate), "preload_N": r(preload) });
    }
    let mut notes = plan.msg.notes.clone();
    let m = &spec.motion;
    if m.source == MotionSource::Segments && !m.diagram.points.is_empty() {
        notes.push("使用的是 motion.segments；要使用位置圖請設定 motion.source = diagram (motion.diagram is ignored)".into());
    }
    let mut motion = json!({
        "source": m.source,
        "rpm": spec.motion.rpm,
        "max_pressure_angle_deg": r(p.pressure_angle.to_degrees()),
        "wanted_pressure_angle_deg": r(p.wanted.to_degrees()),
        "min_convex_radius": r(p.convex),
        "min_concave_radius": r(p.hollow),
        format!("max_velocity_{unit}_per_s"): r(p.velocity * k),
        format!("max_acceleration_{unit}_per_s2"): r(p.acceleration * k),
        format!("max_jerk_{unit}_per_s3"): r(p.jerk * k),
        "acceleration_jumps_at_deg": plan.jumps().iter().map(|a| r(a.to_degrees())).collect::<Vec<_>>(),
    });
    if m.source == MotionSource::Diagram
        && let Ok(d) = Drawn::of(&m.diagram, 1.0, spec.cam.cycle())
    {
        motion["rounding_at_points_deg"] = d.rounding.iter().take(m.diagram.points.len()).map(|a| r(a[0].max(a[1]).to_degrees())).collect();
    }
    json!({
        "cam": spec.cam,
        "size": size,
        "follower": follower,
        "motion": motion,
        "loads": loads,
        "notes": notes,
        "warnings": plan.msg.warnings,
    })
}

pub fn calculate(spec: &CamSpec) -> Result<Value, String> {
    let m = Model::of(spec, None)?;
    Ok(json!({ "ok": true, "report": report(&m.plan, Some(&m)) }))
}

/// Position, velocity and so on at some cam angles [deg].
pub fn positions(spec: &CamSpec, step: f64) -> Result<Value, String> {
    if !(1.0..=90.0).contains(&step) {
        return Err("step 必須在 1 ~ 90 度之間 (step must be between 1 and 90 degrees)".into());
    }
    let plan = Plan::new(spec)?;
    let k = if spec.oscillating() { 180.0 / std::f64::consts::PI } else { 1.0 };
    let n = (360.0 / step).round() as usize;
    let rows = (0..n).map(|i| {
        let a = 360.0 * i as f64 / n as f64;
        let s = plan.sample_at(a.to_radians());
        let mut row = vec![r(a), r(s.jet[0] * k), r(s.pressure_angle.to_degrees()), r(s.radius), r(s.touch.x), r(s.touch.y)];
        if let Some((pressure, radius, _, touch)) = s.second {
            row.extend([r(pressure.to_degrees()), r(radius), r(touch.x), r(touch.y)]);
        }
        json!(row)
    });
    let unit = if spec.oscillating() { "deg" } else { "mm" };
    let mut columns: Vec<String> = ["cam_angle_deg", &format!("position_{unit}"), "pressure_angle_deg", "curvature_radius_mm", "x_mm", "y_mm"].map(String::from).into();
    if spec.cam == CamKind::Conjugate || spec.stepped() || spec.ridged() {
        columns.extend(["pressure_angle_b_deg", "curvature_radius_b_mm", "x_b_mm", "y_b_mm"].map(String::from));
    }
    Ok(json!({
        "ok": true,
        "columns": columns,
        "rows": rows.collect::<Vec<_>>(),
    }))
}

/// Writes a file. A page shows everything if `show` is empty.
pub fn generate(
    spec: &CamSpec,
    out: &Path,
    format: Option<Format>,
    follower: bool,
    show: Vec<Content>,
    tolerance: Option<f64>,
) -> Result<Value, String> {
    let (format, path) = file_format(out, format)?;
    let m = Model::of(spec, tolerance)?;
    let show = if show.is_empty() { Content::ALL.into() } else { show };
    let file = m.export(&path, &Output { format, follower, show })?;
    Ok(json!({ "ok": true, "format": format.ext(), "file": absolute(&file), "report": report(&m.plan, Some(&m)) }))
}

fn absolute(p: &Path) -> String {
    let s = std::fs::canonicalize(p).unwrap_or_else(|_| p.to_path_buf()).display().to_string();
    s.trim_start_matches(r"\\?\").to_string()
}

/// Path given by an agent. It may not know the name of the user: `~` stands for the home folder.
fn agent_path(p: &str) -> PathBuf {
    let rest = p.strip_prefix("~/").or_else(|| p.strip_prefix("~\\"));
    match (rest, std::env::home_dir()) {
        (Some(rest), Some(home)) => home.join(rest),
        _ => p.into(),
    }
}

/// How an agent starts this very program as an MCP server: the settings most of them read, and
/// the command that registers it in Claude Code.
pub fn connection() -> [String; 2] {
    let exe = std::env::current_exe().map_or_else(|_| "cam-gen.exe".into(), |p| p.display().to_string());
    let command = json!(exe);
    let settings = format!(
        r#"{{
  "mcpServers": {{
    "cam-gen": {{
      "command": {command},
      "args": ["mcp"]
    }}
  }}
}}"#
    );
    [settings, format!("claude mcp add --scope user cam-gen -- \"{exe}\" mcp")]
}

/// Picture size of `cam-gen render` and the cam_render tool.
pub const PICTURE_SIZE: (usize, usize) = (1024, 768);

/// What a picture shows.
#[derive(Clone, Copy)]
pub struct Shot {
    pub view: View,
    pub size: (usize, usize),
    /// Angle by which the cam has turned [deg].
    pub angle: f64,
    pub follower: bool,
}

/// Shaded preview picture. Returns the PNG data and a JSON summary; also saves it if `out` is given.
pub fn picture(spec: &CamSpec, shot: Shot, out: Option<&Path>) -> Result<(Vec<u8>, Value), String> {
    if !shot.angle.is_finite() {
        return Err("angle must be a number".into());
    }
    let out = out.map(|p| file_format(p, Some(Format::Png))).transpose()?.map(|f| f.1);
    let m = Model::of(spec, None)?;
    let png = render_png(&m, shot.view, shot.size, shot.angle.rem_euclid(360.0).to_radians(), shot.follower)?;
    let mut info = json!({ "ok": true, "notes": m.plan.msg.notes, "warnings": m.plan.msg.warnings });
    if let Some(p) = out {
        write_file(&p, &png)?;
        info["file"] = absolute(&p).into();
    }
    Ok((png, info))
}

fn base64(data: &[u8]) -> String {
    const ABC: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(data.len().div_ceil(3) * 4);
    for c in data.chunks(3) {
        let n = (c[0] as u32) << 16 | (*c.get(1).unwrap_or(&0) as u32) << 8 | *c.get(2).unwrap_or(&0) as u32;
        for k in 0..4 {
            out.push(if k <= c.len() { ABC[(n >> (18 - 6 * k)) as usize & 63] as char } else { '=' });
        }
    }
    out
}

// ---------------------------------------------------------------------------
// MCP server

fn yes() -> bool {
    true
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct ExampleArgs {
    /// plate_roller, plate_flat, plate_knife (plate cam with a translating roller, flat face or knife edge), plate_arm (roller on a
    /// swinging arm), groove, groove_arm (face cam with a closed groove), barrel (cylinder cam that moves a roller along its axis),
    /// conjugate or conjugate_arm (two plate cams on one shaft and two rollers that hold them between each other, without a spring), groove_conjugate or barrel_conjugate (a stepped groove with two rollers on one
    /// stud, each on one side of the groove, without play), groove_ridge or barrel_ridge (a ridge clamped between two rollers).
    kind: Example,
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct CalcArgs {
    /// Cam spec (start from cam_example). Units: mm and degrees.
    spec: CamSpec,
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct TableArgs {
    /// Cam spec, same format as in cam_calculate.
    #[schemars(with = "serde_json::Map<String, Value>")]
    spec: CamSpec,
    /// Step of the cam angle in degrees, 1 to 90.
    #[serde(default = "ten")]
    step: f64,
}

fn ten() -> f64 {
    10.0
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct GenArgs {
    /// Cam spec, same format as in cam_calculate.
    #[schemars(with = "serde_json::Map<String, Value>")]
    spec: CamSpec,
    /// Absolute output file path, e.g. C:/work/cam.step or ~/Desktop/cam.step (~ is the user's home folder). The extension picks
    /// the format when `format` is omitted.
    output_path: String,
    /// step (exact B-rep solid, for CAD), stl (triangle mesh, for 3D printing), dxf (2D outline for laser or wire cutting; barrel
    /// cams: the unrolled groove), gcode (.nc, milling program with the settings of spec.machining: 3 axes, or a fourth one that turns
    /// the cam), csv (table of motion and outline), results (CSV table of the calculated values), or pdf (A4), png
    /// or svg (page with charts of the motion and forces, the calculated values and a drawing with dimensions, in Traditional Chinese).
    #[serde(default)]
    format: Option<Format>,
    /// step and stl: also write the roller and its arm or rod, in their positions at cam angle 0.
    #[serde(default)]
    follower: bool,
    /// pdf, png and svg: which charts and values the page shows (default: all).
    #[serde(default)]
    show: Vec<Content>,
    /// STL chord tolerance in mm (default: from the size of the cam).
    #[serde(default)]
    tolerance: Option<f64>,
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct RenderArgs {
    /// Cam spec, same format as in cam_calculate.
    #[schemars(with = "serde_json::Map<String, Value>")]
    spec: CamSpec,
    #[serde(default)]
    view: View,
    /// Angle by which the cam has turned, in degrees.
    #[serde(default)]
    angle: f64,
    /// Whether the follower is shown.
    #[serde(default = "yes")]
    follower: bool,
    /// Optional path of a PNG file to save the picture to as well.
    #[serde(default)]
    output_path: Option<String>,
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct ImportArgs {
    /// Cam spec whose motion is replaced, same format as in cam_calculate.
    #[schemars(with = "serde_json::Map<String, Value>")]
    spec: CamSpec,
    /// Absolute path of the CSV or text file; ~ is the user's home folder.
    path: String,
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct LoadArgs {
    /// Absolute path of the parameter file (JSON); ~ is the user's home folder.
    path: String,
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct SaveArgs {
    /// Cam spec, same format as in cam_calculate.
    #[schemars(with = "serde_json::Map<String, Value>")]
    spec: CamSpec,
    /// Absolute path of the parameter file to write, e.g. C:/work/cam.json; ~ is the user's home folder.
    output_path: String,
}

const INSTRUCTIONS: &str = "Cam generator. Workflow: 1) cam_example to get a valid spec. Kinds of cams (field cam): plate (the follower runs on \
the outer edge) with a roller, flat face or knife edge that moves along a line or on a swinging arm; constant (constant breadth between two \
flat faces of a frame, or constant diameter between two rollers; no spring); conjugate (two plate cams in one piece with two rollers fixed to \
one follower, no spring; the first cam, A, lies in front and lifts, the second one, B, brings it back); groove (disc with a closed groove in its \
face); linear (a plate that slides instead of turning); barrel (cylinder with a groove that moves a roller along the axis or swings an arm); \
end (pipe whose uneven end pushes a roller along the axis); cone and sphere (with a groove around them); index (cylindrical or globoidal cam \
that turns a turret with body.stations rollers by one station in every turn). Groove, barrel, cone and sphere cams become conjugate, too, with \
body.conjugate = true: with body.conjugate_form stepped they have a stepped groove in which two rollers on one stud touch opposite sides, with \
ridge a ridge that two equal rollers hold between each other; 2) edit it. motion.segments describes one turn: every segment has an angle \
by which the cam turns, the position `to` at its end (mm, or degrees for oscillating followers, sphere and index cams) and a law; the angles \
add up to 360, the lowest position is 0, a segment that ends where the one before ended is a dwell, and the turn starts at the end position of \
the last segment. Three kinds differ: constant: the angles add up to 180 and the motion goes from 0 to its highest position, the second half of \
the turn follows from the first; linear: 360 stands for the way of the plate, the motion starts at 0 and may end at any height; index: the \
motion starts at 0, never goes back and ends at 360 / body.stations degrees. Laws: cycloidal, modified_sine (heavy loads), modified_trapezoid (lowest peak acceleration), poly_345, poly_4567 are \
smooth; harmonic and parabolic have jumps in the acceleration and suit low speeds; constant_velocity has smooth ends. Instead of segments the \
position can be drawn over the cam angle: with motion.source = diagram, motion.diagram.points (angle from 0 to below 360, position) are connected by \
lines: straight, curve (smooth through the points) or law (from rest to rest). Corners where different lines meet are rounded: lines \
speed up and slow down over motion.diagram.rounding degrees, or the rounding of the point itself, with a continuous acceleration, while the motion \
still passes exactly through all points and never beyond them; the example diagram shows it, and motion.diagram works with every kind of cam and follower. Dimensions \
that are 0 are chosen automatically, first of all body.base_diameter (barrel, end, cone, sphere, index: body.outer_diameter; linear: \
body.travel), which becomes as small as the \
pressure angle, curvature and bore allow. Bore round / keyway (DIN 6885) / square / hex, hubs on both sides (left = back = -Z, right = \
front = +Z), bolt holes. load holds the materials, the mass, a constant force and the spring, from which contact forces, contact pressure and \
torque follow; machining the cutter, feeds and depths for G-code; cam_import_motion reads a motion from a CSV file; 3) cam_calculate to check \
sizes, pressure angle, curvature, velocity, acceleration, forces and warnings, cam_table for \
single positions, cam_render to look at the result; 4) cam_generate to write STEP (exact solids), STL, DXF (2D outline or \
unrolled groove), G-code or CSV, or a PDF, PNG or SVG page with charts of the motion and the forces, a dimensioned drawing and the calculated \
values. All \
lengths in mm, angles in degrees. The axis of the cam is Z and the follower stands above it at +Y at cam angle 0; the direction of \
rotation is as seen from the front (+Z); a linear cam slides along X, to the left for ccw. Errors are returned as text explaining what to change. The user may also work in the window of \
this program: cam_load_spec reads the parameter files saved there, cam_save_spec writes files that the window opens.";

fn tools() -> Value {
    let read_only = json!({ "readOnlyHint": true, "openWorldHint": false });
    let writes_file = json!({ "readOnlyHint": false, "destructiveHint": true, "idempotentHint": true, "openWorldHint": false });
    json!([
        {
            "name": "cam_example",
            "title": "取得範例參數",
            "description": "Return a complete, valid example cam spec (JSON). Use it as the starting point for cam_calculate / cam_generate.",
            "inputSchema": schema_of::<ExampleArgs>(),
            "annotations": read_only,
        },
        {
            "name": "cam_calculate",
            "title": "計算凸輪尺寸",
            "description": "Validate a cam spec and compute its dimensions (base circle, prime circle, groove, bore), stroke, largest pressure angle, smallest curvature radii, peak velocity, acceleration and jerk, contact force, contact pressure, torque and spring, volume and mass. Checks for undercut and for collisions of the roller with the rest of the cam. `warnings` lists problems to fix. Writes no files.",
            "inputSchema": schema_of::<CalcArgs>(),
            "annotations": read_only,
        },
        {
            "name": "cam_table",
            "title": "查詢各角度的位置",
            "description": "Position of the follower, pressure angle, curvature radius and contact point on the cam for cam angles in equal steps.",
            "inputSchema": schema_of::<TableArgs>(),
            "annotations": read_only,
        },
        {
            "name": "cam_render",
            "title": "產生預覽圖",
            "description": "Return a shaded PNG picture of the cam and its follower at any cam angle, to check the design by eye. The follower stands above the cam.",
            "inputSchema": schema_of::<RenderArgs>(),
            "annotations": { "readOnlyHint": false, "destructiveHint": false, "idempotentHint": true, "openWorldHint": false },
        },
        {
            "name": "cam_generate",
            "title": "輸出模型、輪廓、圖表或計算結果",
            "description": "Build the cam and write STEP (exact B-rep solid), STL (mesh), DXF (2D outline made of tangent arcs, or the unrolled groove), G-code (3 axes, or a fourth one that turns the cam), CSV (motion and outline, or the calculated values) or a PDF, PNG or SVG page with charts, a dimensioned drawing and the calculated values to output_path, replacing an existing file. Returns the file path and the calculation report.",
            "inputSchema": schema_of::<GenArgs>(),
            "annotations": writes_file,
        },
        {
            "name": "cam_import_motion",
            "title": "匯入運動曲線",
            "description": "Read the motion from a table: a CSV or text file with a column of cam angles in degrees (radians if its name contains rad) and one of positions in mm (degrees for oscillating followers), or with positions only in equal steps. Returns the spec with the curve as motion.diagram and how far it is from the table.",
            "inputSchema": schema_of::<ImportArgs>(),
            "annotations": read_only,
        },
        {
            "name": "cam_load_spec",
            "title": "開啟參數檔",
            "description": "Read a parameter file that the user saved in the window of this program (儲存參數) or that cam_save_spec wrote. Returns the complete cam spec for the other tools.",
            "inputSchema": schema_of::<LoadArgs>(),
            "annotations": read_only,
        },
        {
            "name": "cam_save_spec",
            "title": "儲存參數檔",
            "description": "Check a cam spec and write it to a parameter file (JSON), replacing an existing file. The user can open it in the window of this program (開啟參數).",
            "inputSchema": schema_of::<SaveArgs>(),
            "annotations": writes_file,
        }
    ])
}

fn text_content(v: &Value) -> Value {
    json!({ "type": "text", "text": serde_json::to_string_pretty(v).unwrap_or_default() })
}

/// Content blocks of a result, and the data in structured form.
type ToolResult = Result<(Vec<Value>, Option<Value>), String>;

/// Nothing if there is no such tool.
fn run_tool(name: &str, mut a: Value) -> Option<ToolResult> {
    fn args<T: DeserializeOwned>(v: Value) -> Result<T, String> {
        serde_json::from_value(v).map_err(|e| format!("arguments: {e}"))
    }
    let data = |r: Result<Value, String>| r.map(|v| (vec![text_content(&v)], Some(v)));
    // some agents pass the spec as text
    if let Some(spec) = a.get("spec").and_then(Value::as_str).and_then(|t| serde_json::from_str::<Value>(t).ok()) {
        a["spec"] = spec;
    }
    Some(match name {
        "cam_example" => data(args(a).map(|a: ExampleArgs| json!(a.kind.spec()))),
        "cam_calculate" => data(args(a).and_then(|a: CalcArgs| calculate(&a.spec))),
        "cam_table" => data(args(a).and_then(|a: TableArgs| positions(&a.spec, a.step))),
        "cam_generate" => data(
            args(a).and_then(|a: GenArgs| generate(&a.spec, &agent_path(&a.output_path), a.format, a.follower, a.show, a.tolerance)),
        ),
        "cam_import_motion" => data(args(a).and_then(|a: ImportArgs| with_motion(a.spec, &agent_path(&a.path)))),
        "cam_load_spec" => data(args(a).and_then(|a: LoadArgs| Ok(json!(read_spec(&agent_path(&a.path))?)))),
        "cam_save_spec" => data(args(a).and_then(|a: SaveArgs| {
            let mut path = agent_path(&a.output_path);
            if Format::from_path(&path).is_some() {
                return Err("參數檔的副檔名請用 .json；要輸出模型請用 cam_generate (parameter files end with .json, models are written by cam_generate)".into());
            }
            if path.extension().is_none() {
                path.set_extension("json");
            }
            Plan::new(&a.spec)?;
            write_spec(&a.spec, &path)?;
            Ok(json!({ "ok": true, "file": absolute(&path) }))
        })),
        "cam_render" => args(a).and_then(|a: RenderArgs| {
            let out = a.output_path.as_deref().map(agent_path);
            let shot = Shot { view: a.view, size: PICTURE_SIZE, angle: a.angle, follower: a.follower };
            let (png, info) = picture(&a.spec, shot, out.as_deref())?;
            let image = json!({ "type": "image", "data": base64(&png), "mimeType": "image/png" });
            // not in structured form: clients that prefer it would leave out the picture
            Ok((vec![image, text_content(&info)], None))
        }),
        _ => return None,
    })
}

fn call_tool(params: &Value) -> Result<Value, (i64, String)> {
    let name = params.get("name").and_then(|v| v.as_str()).unwrap_or("");
    let a = params.get("arguments").cloned().unwrap_or(json!({}));
    let res = std::panic::catch_unwind(|| run_tool(name, a))
        .unwrap_or_else(|_| Some(Err("internal error while building the model".into())));
    match res {
        None => Err((-32602, format!("Unknown tool: {name}"))),
        Some(Ok((content, data))) => {
            let mut r = json!({ "content": content, "isError": false });
            if let Some(v) = data {
                r["structuredContent"] = v;
            }
            Ok(r)
        }
        Some(Err(e)) => Ok(json!({ "content": [{ "type": "text", "text": format!("Error: {e}") }], "isError": true })),
    }
}

/// Protocol revisions whose tool messages this server speaks, newest first.
const PROTOCOLS: [&str; 4] = ["2025-11-25", "2025-06-18", "2025-03-26", "2024-11-05"];

fn handle(msg: &Value) -> Option<Value> {
    let id = msg.get("id").cloned()?;
    let method = msg.get("method").and_then(|v| v.as_str()).unwrap_or("");
    let params = msg.get("params").cloned().unwrap_or(json!({}));
    let res: Result<Value, (i64, String)> = match method {
        "initialize" => Ok(json!({
            "protocolVersion": params
                .get("protocolVersion")
                .and_then(|v| v.as_str())
                .filter(|v| PROTOCOLS.contains(v))
                .unwrap_or(PROTOCOLS[0]),
            "capabilities": { "tools": { "listChanged": false } },
            "serverInfo": { "name": "cam-gen", "title": "凸輪產生器 Cam Generator", "version": VERSION },
            "instructions": INSTRUCTIONS
        })),
        "ping" => Ok(json!({})),
        "tools/list" => Ok(json!({ "tools": tools() })),
        "tools/call" => call_tool(&params),
        "resources/list" => Ok(json!({ "resources": [] })),
        "prompts/list" => Ok(json!({ "prompts": [] })),
        _ => Err((-32601, format!("Method not found: {method}"))),
    };
    Some(match res {
        Ok(r) => json!({ "jsonrpc": "2.0", "id": id, "result": r }),
        Err((code, m)) => json!({ "jsonrpc": "2.0", "id": id, "error": { "code": code, "message": m } }),
    })
}

pub fn run_mcp() -> std::io::Result<()> {
    serve(std::io::stdin().lock(), std::io::stdout().lock())
}

/// Answers messages, one per line, until the input ends.
fn serve(mut input: impl BufRead, mut out: impl Write) -> std::io::Result<()> {
    let mut line = Vec::new();
    while input.read_until(b'\n', &mut line)? > 0 {
        let reply = match serde_json::from_slice::<Value>(&line) {
            _ if line.trim_ascii().is_empty() => None,
            Ok(Value::Array(batch)) => {
                let replies: Vec<Value> = batch.iter().filter_map(handle).collect();
                (!replies.is_empty()).then_some(Value::Array(replies))
            }
            Ok(v) => handle(&v),
            Err(e) => Some(json!({ "jsonrpc": "2.0", "id": null, "error": { "code": -32700, "message": e.to_string() } })),
        };
        if let Some(r) = reply {
            writeln!(out, "{r}")?;
            out.flush()?;
        }
        line.clear();
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn call(name: &str, arguments: Value) -> Value {
        let msg = json!({ "jsonrpc": "2.0", "id": 1, "method": "tools/call", "params": { "name": name, "arguments": arguments } });
        handle(&msg).unwrap()["result"].clone()
    }

    #[test]
    fn window_and_agent_exchange_parameter_files() {
        let dir = std::env::temp_dir().join(format!("cam-gen-agent-{}", std::process::id()));
        let path = dir.join("new folder").join("凸輪 1.json");
        let mut spec = call("cam_example", json!({ "kind": "groove" }))["structuredContent"].clone();
        spec["body"]["thickness"] = 15.5.into();
        // some agents send the spec as text
        for spec in [spec.clone(), spec.to_string().into()] {
            let r = call("cam_save_spec", json!({ "spec": spec, "output_path": path }));
            assert_eq!(r["isError"], false, "{r}");
            assert!(Path::new(r["structuredContent"]["file"].as_str().unwrap()).is_file());
        }
        let r = call("cam_load_spec", json!({ "path": path }));
        assert_eq!(r["structuredContent"], spec);

        // nothing is written for cams that cannot be made
        spec["body"]["base_diameter"] = 1.into();
        let bad = dir.join("bad.json");
        let r = call("cam_save_spec", json!({ "spec": spec, "output_path": bad }));
        assert_eq!((r["isError"].as_bool(), bad.exists()), (Some(true), false), "{r}");
        assert_eq!(call("cam_load_spec", json!({ "path": bad }))["isError"], true);
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn the_settings_for_agents_are_valid() {
        let v: Value = serde_json::from_str(&connection()[0]).unwrap();
        let server = &v["mcpServers"]["cam-gen"];
        assert_eq!(Path::new(server["command"].as_str().unwrap()), std::env::current_exe().unwrap());
        assert_eq!(server["args"], json!(["mcp"]));
    }

    #[test]
    fn the_home_folder_can_be_abbreviated() {
        let home = std::env::home_dir().unwrap();
        assert_eq!(agent_path("~/Desktop/a.step"), home.join("Desktop/a.step"));
        assert_eq!(agent_path("~\\a.step"), home.join("a.step"));
        for p in ["C:/work/~/a.step", "~a.step", "a.step"] {
            assert_eq!(agent_path(p), Path::new(p));
        }
    }

    #[test]
    fn the_server_survives_bad_input() {
        let ping = |id: u32| format!("{}\r\n", json!({ "jsonrpc": "2.0", "id": id, "method": "ping" })).into_bytes();
        let unknown = json!({ "jsonrpc": "2.0", "id": 2, "method": "tools/call", "params": { "name": "cam", "arguments": {} } });
        let input = [
            &ping(1)[..],
            b"not json\n\n",
            b"{\"jsonrpc\":\"2.0\",\"id\":7,\"method\":\"\xff\"}\n",
            b"{\"jsonrpc\":\"2.0\",\"method\":\"notifications/initialized\"}\n",
            format!("{unknown}\n").as_bytes(),
            &ping(3),
        ]
        .concat();
        let mut out = Vec::new();
        serve(&input[..], &mut out).unwrap();
        let replies: Vec<Value> = String::from_utf8(out).unwrap().lines().map(|l| serde_json::from_str(l).unwrap()).collect();
        let summary: Vec<_> = replies.iter().map(|r| (r["id"].as_u64(), r["error"]["code"].as_i64())).collect();
        assert_eq!(summary, [(Some(1), None), (None, Some(-32700)), (None, Some(-32700)), (Some(2), Some(-32602)), (Some(3), None)]);
    }

    #[test]
    fn spec_files_in_any_windows_encoding() {
        let json = serde_json::to_string(&Example::Conjugate.spec()).unwrap();
        let le: Vec<u8> = [0xFF, 0xFE].into_iter().chain(json.encode_utf16().flat_map(u16::to_le_bytes)).collect();
        let be: Vec<u8> = [0xFE, 0xFF].into_iter().chain(json.encode_utf16().flat_map(u16::to_be_bytes)).collect();
        let bom: Vec<u8> = [0xEF, 0xBB, 0xBF].into_iter().chain(json.bytes()).collect();
        for b in [json.clone().into_bytes(), le, be, bom] {
            assert_eq!(decode(&b).unwrap(), json);
        }
    }

    #[test]
    fn base64_padding() {
        assert_eq!(["", "f", "fo", "foo", "foob"].map(|s| base64(s.as_bytes())), ["", "Zg==", "Zm8=", "Zm9v", "Zm9vYg=="]);
    }

    #[test]
    fn example_then_calculate_then_render() {
        let mut spec = call("cam_example", json!({ "kind": "plate_arm" }))["structuredContent"].clone();
        spec["bore"]["shape"] = "keyway".into();
        spec["motion"]["direction"] = "cw".into();
        let r = call("cam_calculate", json!({ "spec": spec }));
        assert_eq!(r["isError"], false, "{r}");
        let report = &r["structuredContent"]["report"];
        assert_eq!([&report["follower"]["unit"], &report["size"]["keyway_width"]], [&json!("deg"), &json!(4.0)]);
        let r = call("cam_render", json!({ "spec": spec, "view": "front", "angle": 40 }));
        assert_eq!(r["content"][0]["mimeType"], "image/png");
        assert!(r["content"][0]["data"].as_str().unwrap().starts_with("iVBORw0KGgo"));
        assert!(r.get("structuredContent").is_none());
    }

    #[test]
    fn a_motion_can_be_drawn() {
        let mut spec = call("cam_example", json!({ "kind": "diagram" }))["structuredContent"].clone();
        spec["motion"]["diagram"]["points"][2]["rounding"] = 20.into();
        let r = call("cam_calculate", json!({ "spec": spec }));
        assert_eq!(r["isError"], false, "{r}");
        let motion = &r["structuredContent"]["report"]["motion"];
        assert_eq!(motion["rounding_at_points_deg"], json!([0.0, 15.0, 20.0, 0.0, 0.0, 0.0, 0.0]));
        assert_eq!(motion["acceleration_jumps_at_deg"], json!([]));
        // as short as it can be
        let spec = json!({ "motion": { "source": "diagram", "diagram": { "points": [{ "angle": 0, "position": 0 }, { "angle": 150, "position": 9 }] } } });
        assert_eq!(call("cam_calculate", json!({ "spec": spec }))["isError"], false);
        let mut wrong = spec.clone();
        wrong["motion"]["diagram"]["points"][1]["line"] = "wavy".into();
        assert!(call("cam_calculate", json!({ "spec": wrong }))["content"][0]["text"].as_str().unwrap().contains("straight"));
        // points that are not used are mentioned
        let mut unused = spec;
        unused["motion"]["source"] = "segments".into();
        let r = call("cam_calculate", json!({ "spec": unused }));
        assert!(r["structuredContent"]["report"]["notes"].to_string().contains("motion.diagram is ignored"), "{r}");
    }

    #[test]
    fn conjugate_cams() {
        let mut spec = call("cam_example", json!({ "kind": "conjugate" }))["structuredContent"].clone();
        spec["body"]["gap"] = 5.into();
        let r = call("cam_calculate", json!({ "spec": spec }));
        assert_eq!(r["isError"], false, "{r}");
        let report = r["structuredContent"]["report"].clone();
        assert_eq!([&report["size"]["length"], &report["size"]["gap_between_cams"]], [29.0, 5.0]);
        // both cams have the same base circle
        let spacing = report["follower"]["roller_spacing"].as_f64().unwrap();
        assert!((spacing - report["size"]["prime_circle_diameter"].as_f64().unwrap() - 15.0).abs() < 1e-6, "{report}");

        // the middles of both rollers are that far apart and in line with the axis at all angles: seen from the axis they touch in
        // opposite directions where the follower rests
        let r = call("cam_table", json!({ "spec": spec, "step": 30 }));
        let t = &r["structuredContent"];
        assert_eq!(t["columns"].as_array().unwrap().len(), 10, "{r}");
        let row: Vec<f64> = serde_json::from_value(t["rows"][5].clone()).unwrap();
        let reach = [row[4].hypot(row[5]), row[8].hypot(row[9])];
        assert!(row[0] == 150.0 && (reach[0] + reach[1] + 16.0 - spacing).abs() < 1e-5, "{row:?}");

        // the rollers have to be on both sides of the axis
        spec["follower"]["roller_spacing"] = 20.into();
        let r = call("cam_calculate", json!({ "spec": spec }));
        assert_eq!(r["isError"], true, "{r}");
        spec["follower"] = json!({ "tip": "flat" });
        let r = call("cam_calculate", json!({ "spec": spec }));
        assert!(r["content"][0]["text"].as_str().unwrap().contains("needs follower.tip roller"), "{r}");
    }

    #[test]
    fn files_are_written_in_every_format() {
        let dir = std::env::temp_dir().join(format!("cam-gen-files-{}", std::process::id()));
        for ext in ["step", "stl", "dxf", "csv"] {
            let path = dir.join(format!("cam.{ext}"));
            let r = call("cam_generate", json!({ "spec": Example::Conjugate.spec(), "output_path": path, "follower": true }));
            assert_eq!(r["isError"], false, "{r}");
            assert!(std::fs::metadata(&path).unwrap().len() > 1000);
        }
        // the calculated values, and pages with some charts
        for (name, more) in [
            ("values.csv", json!({ "format": "results" })),
            ("page.pdf", json!({})),
            ("page.png", json!({ "show": ["position", "pressure_angle"] })),
            ("page.svg", json!({ "show": ["results"] })),
        ] {
            let path = dir.join(name);
            let mut args = json!({ "spec": Example::Conjugate.spec(), "output_path": path });
            args.as_object_mut().unwrap().extend(more.as_object().unwrap().clone());
            let r = call("cam_generate", args);
            assert_eq!(r["isError"], false, "{r}");
            assert!(std::fs::metadata(&path).unwrap().len() > 400, "{name}");
        }
        // names that promise something else
        for (name, format) in [("cam.txt", None), ("other.stl", Some("step"))] {
            let r = call("cam_generate", json!({ "spec": Example::Groove.spec(), "output_path": dir.join(name), "format": format }));
            assert!(r["isError"] == true && !dir.join(name).exists(), "{r}");
        }
        for (tool, name) in [("cam_render", "picture.jpg"), ("cam_save_spec", "cam.step")] {
            let r = call(tool, json!({ "spec": Example::Groove.spec(), "output_path": dir.join(name) }));
            assert_eq!(r["isError"], tool == "cam_save_spec", "{r}");
        }
        assert!(dir.join("picture.jpg.png").exists());
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn misspelled_fields_are_reported() {
        for spec in [json!({ "body": { "tickness": 15 } }), json!({ "cam": "plate", "roller": 3 }), json!({ "motion": { "segments": [{ "angle": 360, "to": 0, "laws": "harmonic" }] } })] {
            let r = call("cam_calculate", json!({ "spec": spec }));
            assert_eq!(r["isError"], true, "{spec}");
            assert!(r["content"][0]["text"].as_str().unwrap().contains("unknown field"), "{r}");
        }
    }
}
