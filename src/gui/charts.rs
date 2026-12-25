//! Charts of the motion over one turn, and the calculated values.

use crate::barrel::Step;
use crate::geom::plain;
use crate::model::Content;
use crate::params::{CamKind, MotionSource, Segment, Tip};
use crate::spatial::{Body, Way};
use crate::plan::{Form, Plan, Sample};
use eframe::egui::{self, pos2, vec2, Align2, Color32, FontId, Rect, RichText, Sense, Shape, Stroke, Ui};
use std::f64::consts::PI;

/// The first and second roller.
pub(super) const SERIES: [Color32; 2] = [Color32::from_rgb(0x25, 0x7d, 0xe0), Color32::from_rgb(0xf4, 0x72, 0x30)];
const GRID: Color32 = Color32::from_rgb(228, 230, 233);
const INK: Color32 = Color32::from_rgb(60, 63, 68);
pub(super) const INK_2: Color32 = Color32::from_rgb(105, 109, 116);

/// Factor from the positions of a plan (mm or rad) to those shown (mm or deg).
pub(super) fn per_unit(plan: &Plan) -> f64 {
    if plan.spec.oscillating() { 180.0 / PI } else { 1.0 }
}

type Value<'a> = Box<dyn Fn(&Sample) -> [Option<f64>; 2] + 'a>;

struct Chart<'a> {
    what: Content,
    symbol: &'static str,
    unit: String,
    /// One value for every roller.
    value: Value<'a>,
    /// Name and value of a dashed line.
    limit: Option<(&'static str, f64)>,
}

impl Chart<'_> {
    fn title(&self) -> &'static str {
        // the drive of a cam that slides
        if self.what == Content::Torque && self.unit == "N" { "推動力" } else { self.what.label_zh() }
    }
}

fn charts(plan: &Plan) -> Vec<Chart<'_>> {
    let (k, omega) = (per_unit(plan), plan.spec.motion.rpm * PI / 30.0);
    let unit = plan.spec.unit();
    // two rollers on one stud of a disc cam, or beside a ridge on a cylinder, always have the same pressure angle
    let swings = matches!(&plan.form, Form::Barrel(t) if t.swings());
    let own = if plan.spec.ridged() { plan.spec.cam == CamKind::Groove || swings } else { plan.spec.cam != CamKind::Groove };
    let (_, force, per) = plan.drive();
    let jet = move |i: usize| -> Value { Box::new(move |s| [Some(s.jet[i] * k * omega.powi(i as i32)), None]) };
    vec![
        Chart { what: Content::Position, symbol: "s", unit: unit.into(), value: jet(0), limit: None },
        Chart { what: Content::Velocity, symbol: "v", unit: format!("{unit}/s"), value: jet(1), limit: None },
        Chart { what: Content::Acceleration, symbol: "a", unit: format!("{unit}/s²"), value: jet(2), limit: None },
        Chart { what: Content::Jerk, symbol: "j", unit: format!("{unit}/s³"), value: jet(3), limit: None },
        Chart {
            what: Content::PressureAngle,
            symbol: "α",
            unit: "°".into(),
            value: Box::new(move |s| [Some(s.pressure_angle.to_degrees()), s.second.filter(|_| own).map(|c| c.0.to_degrees())]),
            limit: (plan.spec.follower.tip != Tip::Flat).then_some(("目標", plan.peaks.wanted.to_degrees())),
        },
        Chart { what: Content::Force, symbol: "F", unit: "N".into(), value: Box::new(|s| [Some(plan.force(s, plan.loads.spring).normal), None]), limit: None },
        Chart { what: Content::Torque, symbol: force, unit: per.into(), value: Box::new(|s| [Some(plan.force(s, plan.loads.spring).torque), None]), limit: None },
    ]
}

/// A number that fits beside an axis.
fn short(v: f64) -> String {
    let a = v.abs();
    if a < 1e-9 {
        "0".into()
    } else if a >= 1e6 {
        format!("{v:.1e}")
    } else if a >= 100.0 {
        let digits = format!("{:.0}", a);
        let cut = digits.len().saturating_sub(3);
        let sign = if v < 0.0 { "-" } else { "" };
        if cut > 0 { format!("{sign}{},{}", &digits[..cut], &digits[cut..]) } else { format!("{sign}{digits}") }
    } else {
        plain(v, if a >= 10.0 { 1 } else { 2 })
    }
}

/// Round step so that about `count` of them fit into the range.
pub(super) fn step(range: f64, count: f64) -> f64 {
    let raw = range / count;
    let power = 10f64.powf(raw.log10().floor());
    [1.0, 2.0, 5.0, 10.0].into_iter().map(|m| m * power).find(|s| *s >= raw * 0.999).unwrap_or(raw)
}

/// Charts in the window for the motion and for the forces.
pub(super) const MOTION: [Content; 5] = [Content::Position, Content::Velocity, Content::Acceleration, Content::Jerk, Content::PressureAngle];
pub(super) const FORCES: [Content; 3] = [Content::Position, Content::Force, Content::Torque];

/// Draws the wanted charts below each other in the space that is left, with a line at the cam angle [deg]. Returns the cam angle
/// [deg] on which the user clicks.
pub(super) fn paint(ui: &mut Ui, plan: &Plan, show: &[Content], angle: Option<f64>) -> Option<f64> {
    let mut charts = charts(plan);
    charts.retain(|c| show.contains(&c.what));
    let size = vec2(ui.available_width(), (ui.available_height() - 4.0).max(40.0 * charts.len() as f32));
    let (rect, resp) = ui.allocate_exact_size(size, Sense::click_and_drag());
    let p = ui.painter_at(rect);
    let small = FontId::proportional(11.0);
    let bottom = 16.0;
    let each = (rect.height() - bottom) / charts.len() as f32;
    let (left, right) = (rect.left() + 50.0, rect.right() - 8.0);
    let x = |deg: f64| left + (right - left) * (deg / 360.0) as f32;
    let m = &plan.spec.motion;
    let ends: Vec<f64> = if m.source == MotionSource::Diagram {
        m.diagram.points.iter().map(|p| p.angle).chain([0.0, 360.0]).collect()
    } else {
        let sum = |at: &mut f64, s: &Segment| {
            *at += s.angle;
            Some(*at)
        };
        [0.0].into_iter().chain(m.segments.iter().scan(0.0, sum)).collect()
    };
    for (i, c) in charts.iter().enumerate() {
        let top = rect.top() + each * i as f32;
        let area = Rect::from_min_max(pos2(left, top + 20.0), pos2(right, top + each - 5.0));
        let values: Vec<(f64, [Option<f64>; 2])> = plan.samples.iter().map(|s| (s.angle.to_degrees(), (c.value)(s))).collect();
        let all = || values.iter().flat_map(|v| v.1).flatten().filter(|v| v.is_finite());
        let (mut lo, mut hi) = all().chain(c.limit.map(|l| l.1)).fold((0.0f64, 0.0f64), |r, v| (r.0.min(v), r.1.max(v)));
        if hi - lo < 1e-9 {
            hi = lo + 1.0;
        }
        let grid = step(hi - lo, (area.height() as f64 / 22.0).clamp(1.5, 4.0));
        let room = 0.06 * (hi - lo);
        lo -= if lo < 0.0 { room } else { 0.0 };
        hi += room;
        let y = |v: f64| area.bottom() - area.height() * ((v - lo) / (hi - lo)) as f32;
        // where the parts of the motion begin and end
        for deg in ends.iter().copied() {
            p.vline(x(deg), area.y_range(), Stroke::new(1.0_f32, GRID));
        }
        for n in (lo / grid).ceil() as i64..=(hi / grid).floor() as i64 {
            let v = n as f64 * grid;
            let color = if n == 0 { Color32::from_rgb(170, 174, 180) } else { GRID };
            p.hline(area.x_range(), y(v), Stroke::new(1.0_f32, color));
            p.text(pos2(left - 5.0, y(v).max(area.top() + 3.0)), Align2::RIGHT_CENTER, short(v), small.clone(), INK_2);
        }
        if let Some((name, v)) = c.limit {
            p.extend(Shape::dashed_line(&[pos2(left, y(v)), pos2(right, y(v))], Stroke::new(1.5_f32, INK_2), 5.0, 4.0));
            p.text(pos2(right, y(v) + 1.0), Align2::RIGHT_TOP, format!("{name} {}°", short(v)), small.clone(), INK_2);
        }
        for (k, color) in SERIES.into_iter().enumerate().rev() {
            let line: Vec<_> = values.iter().filter_map(|(deg, v)| v[k].map(|v| pos2(x(*deg), y(v)))).collect();
            if line.len() > 1 {
                p.add(Shape::line(line, Stroke::new(2.0_f32, color)));
            }
        }
        let title = p.text(pos2(rect.left() + 2.0, top + 1.0), Align2::LEFT_TOP, format!("{} {} ({})", c.title(), c.symbol, c.unit), FontId::proportional(12.5), INK);
        if values.iter().any(|v| v.1[1].is_some()) {
            // which color is which cam
            let mut at = title.right() + 14.0;
            let names = if plan.spec.cam == CamKind::Conjugate { ["凸輪 A", "凸輪 B"] } else { ["滾子 A", "滾子 B"] };
            for (name, color) in names.into_iter().zip(SERIES) {
                p.hline(at..=at + 14.0, title.center().y, Stroke::new(2.0_f32, color));
                at = p.text(pos2(at + 18.0, title.center().y), Align2::LEFT_CENTER, name, small.clone(), INK_2).right() + 10.0;
            }
        }
        let peak = all().fold(0.0f64, |m, v| if v.abs() > m.abs() { v } else { m });
        p.text(pos2(right, top + 1.0), Align2::RIGHT_TOP, format!("最大 {}", short(peak.abs())), FontId::proportional(12.0), INK_2);
    }
    for deg in (0..=360).step_by(if right - left > 260.0 { 60 } else { 90 }) {
        let align = if deg == 360 { Align2::RIGHT_BOTTOM } else { Align2::CENTER_BOTTOM };
        let at = pos2(if deg == 360 { right + 6.0 } else { x(deg as f64) }, rect.bottom());
        p.text(at, align, format!("{deg}°"), small.clone(), INK_2);
    }
    // not through the titles
    let line = |deg: f64, color| {
        for i in 0..charts.len() {
            let top = rect.top() + each * i as f32;
            p.vline(x(deg), top + 20.0..=top + each - 5.0, Stroke::new(1.0_f32, color));
        }
    };
    if let Some(angle) = angle {
        line(angle, INK);
    }

    let pointer = resp.hover_pos().or(resp.interact_pointer_pos())?;
    let deg = (360.0 * ((pointer.x - left) / (right - left)) as f64).clamp(0.0, 360.0);
    line(deg, INK_2);
    let s = plan.sample_at(deg.to_radians());
    let clicked = resp.clicked() || resp.dragged();
    resp.on_hover_ui_at_pointer(|ui| {
        ui.label(RichText::new(format!("凸輪角度 {deg:.1}°")).strong());
        egui::Grid::new("values").spacing([10.0, 2.0]).show(ui, |ui| {
            for c in &charts {
                let v = (c.value)(&s);
                for (k, value) in v.into_iter().enumerate().filter_map(|(k, v)| Some((k, v?))) {
                    let cam = if v[1].is_some() { ["　A", "　B"][k] } else { "" };
                    ui.weak(format!("{}{cam}", c.what.label_zh()));
                    ui.label(format!("{} {}", short(value), c.unit));
                    ui.end_row();
                }
            }
        });
    });
    clicked.then_some(deg)
}

/// A calculated value.
pub(super) struct Item {
    pub name: &'static str,
    pub text: String,
    /// Names, numbers and units for spreadsheets.
    pub cells: Vec<(&'static str, f64, String)>,
}

/// The calculated values. The solid adds the volume.
pub(super) fn results(plan: &Plan, volume: Option<f64>) -> Vec<Item> {
    let (d, peaks, unit) = (&plan.dims, &plan.peaks, plan.spec.unit());
    let k = per_unit(plan);
    let item = |name, text: String, value: f64, unit: &str| Item { name, text, cells: vec![(name, value, unit.into())] };
    let mm = |name, v: f64| item(name, format!("{} mm", plain(v, 3)), v, "mm");
    let deg = |name, v: f64| item(name, format!("{}°", plain(v, 3)), v, "°");
    let mut out = Vec::new();
    let width = |half: f64, step: Option<Step>| 2.0 * half + step.map_or(0.0, |s| s.relief);
    let groove = |half: f64, step: Option<Step>, depth: f64| {
        let width = width(half, step);
        let both = format!("{} × {} mm", plain(width, 3), plain(depth, 3));
        let mut out = vec![Item { name: "溝槽寬 × 深", text: both, cells: vec![("溝槽寬", width, "mm".into()), ("溝槽深", depth, "mm".into())] }];
        if let Some(s) = step {
            out.push(mm("上層深度", s.depth));
            out.push(mm("下層溝槽寬", 2.0 * s.half + s.relief));
            out.push(mm("小滾子直徑", 2.0 * s.roller));
            out.push(mm("非接觸側退讓", s.relief));
        }
        out
    };
    match &plan.form {
        Form::Disc { groove: channel, ridge, second, .. } => {
            if d.travel > 0.0 {
                out.push(mm("全長行程", d.travel));
                out.push(mm("底部高度", d.base));
                out.push(mm("總高", d.largest));
            } else {
                out.push(mm("基圓直徑", 2.0 * d.base));
            }
            if d.twin > 0.0 {
                out.push(mm(if d.roller > 0.0 { "兩滾子的距離" } else { "兩平面的距離" }, d.twin));
            }
            if let Some(g) = channel {
                out.push(mm("外徑", 2.0 * g.outer));
                out.extend(groove(g.half, g.step, g.depth));
            } else if let Some(c) = ridge {
                out.push(mm("外徑", 2.0 * c.outer));
                out.push(mm("凸脊高度", c.height));
                out.push(mm("凸脊最小厚度", d.ridge));
            } else if d.travel == 0.0 {
                out.push(mm("輪廓最小半徑", d.smallest));
                out.push(mm("輪廓最大半徑", d.largest));
            }
            if let Some(c) = second {
                out.push(mm("兩片間距", c.gap));
            }
            if let Some((_, spacing)) = plan.other_roller() {
                out.push(match (plan.spec.oscillating(), ridge) {
                    (true, None) => deg("兩臂夾角", spacing.to_degrees()),
                    (true, _) => deg("兩滾子夾角", spacing.to_degrees()),
                    _ => mm("滾子中心距", spacing),
                });
            }
        }
        Form::Barrel(t) => {
            let (diameter, length) = match t.body {
                Body::Cylinder => ("圓柱外徑", "圓柱長度"),
                Body::Cone { .. } => ("大端直徑", "本體長度"),
                Body::Sphere { .. } => ("球直徑", "本體長度"),
                Body::Globoid { .. } => ("中央外徑", "本體長度"),
            };
            out.push(mm(diameter, plan.outer_diameter()));
            out.push(mm(length, t.length));
            if let Body::Cone { angle } = t.body {
                out.push(mm("小端直徑", 2.0 * t.end(1)));
                out.push(deg("錐面與軸的夾角", angle.to_degrees()));
            }
            if let (Some(index), Way::Swing { pivot, .. }) = (t.index, t.ride.way) {
                let radius = if t.is_globoid() { pivot.y - 0.5 * (t.outer + t.floor) } else { pivot.dist(t.ride.start) };
                out.push(item("工位數", index.rollers.to_string(), index.rollers as f64, ""));
                out.push(mm("轉盤半徑", radius));
                out.push(mm("凸脊高度", t.outer - t.floor));
                out.push(mm("凸脊最小厚度", d.ridge));
            } else if t.foot.is_some() {
                out.push(mm("內徑", 2.0 * t.floor));
            } else if let Some(r) = t.rib {
                out.push(mm("凸脊高度", t.outer - t.floor));
                out.push(mm("凸脊最小厚度", d.ridge));
                out.push(if t.swings() { deg("兩滾子夾角", r.spacing.to_degrees()) } else { mm("滾子中心距", r.spacing) });
            } else {
                out.extend(groove(t.half, t.step, t.outer - t.floor));
            }
        }
    }
    if d.pivot > 0.0 {
        out.push(mm(if plan.spec.cam == CamKind::Index { "兩軸的距離" } else { "擺臂樞軸距離" }, d.pivot));
    }
    if d.face > 0.0 {
        out.push(mm(if d.twin > 0.0 { "平面寬度" } else { "平底直徑" }, 2.0 * d.face));
    }
    if d.shoe[1] > 0.0 {
        out.push(mm("平底長度", d.shoe[1] - d.shoe[0]));
    }
    let stroke = plan.course.range[1] * k;
    out.push(if plan.spec.oscillating() { deg("行程", stroke) } else { mm("行程", stroke) });
    if plan.spec.follower.tip != Tip::Flat {
        let mark = if peaks.pressure_angle > peaks.wanted + 1e-3 { "⚠" } else { "✔" };
        let (largest, wanted) = (peaks.pressure_angle.to_degrees(), peaks.wanted.to_degrees());
        out.push(Item {
            name: "最大壓力角",
            text: format!("{largest:.1}° {mark} (目標 {}°)", plain(wanted, 1)),
            cells: vec![("最大壓力角", largest, "°".into()), ("目標壓力角", wanted, "°".into())],
        });
    }
    // of a groove the unrolled middle
    let bend = |name, v: f64| item(name, if v < 1e6 { format!("{v:.2} mm") } else { "無".into() }, v, "mm");
    if let Form::Barrel(t) = &plan.form {
        out.push(bend(if t.rib.is_some() { "凸脊最小曲率半徑" } else if t.foot.is_some() { "端面最小曲率半徑" } else { "溝槽最小曲率半徑" }, peaks.convex));
    } else {
        out.push(bend("凸部最小曲率半徑", peaks.convex));
        out.push(bend("凹部最小曲率半徑", peaks.hollow));
    }
    for (name, v, per) in [("最大速度", peaks.velocity, "s"), ("最大加速度", peaks.acceleration, "s²"), ("最大躍度", peaks.jerk, "s³")] {
        let unit = format!("{unit}/{per}");
        out.push(item(name, format!("{} {unit}", short(v * k)), v * k, &unit));
    }
    let l = &plan.loads;
    if let Some([rate, preload]) = l.spring {
        out.push(item("彈簧係數", format!("{} N/mm", plain(rate, 3)), rate, "N/mm"));
        out.push(item("彈簧預壓", format!("{} N", plain(preload, 2)), preload, "N"));
    }
    out.push(item("最大接觸力", format!("{} N", short(l.normal.0)), l.normal.0, "N"));
    if let Some((stress, _)) = l.stress {
        let mark = if stress > l.allowable { "⚠" } else { "✔" };
        out.push(Item {
            name: "最大接觸應力",
            text: format!("{} MPa {mark} (≤ {})", short(stress), short(l.allowable)),
            cells: vec![("最大接觸應力", stress, "MPa".into()), ("容許接觸應力", l.allowable, "MPa".into())],
        });
    }
    // small cams need little
    let (drive, _, per) = plan.drive();
    let torque = |v: f64| if per == "N" { (short(v), per) } else if l.torque[0].0.max(-l.torque[1].0) < 1.0 { (short(1000.0 * v), "N·mm") } else { (short(v), "N·m") };
    let ([most, least], unit) = (l.torque.map(|t| torque(t.0).0), torque(0.0).1);
    let text = format!("{most} ~ {least} {unit}");
    let names = if per == "N" { ["最大推動力", "最小推動力"] } else { ["最大驅動扭矩", "最小驅動扭矩"] };
    out.push(Item { name: drive, text, cells: vec![(names[0], l.torque[0].0, per.into()), (names[1], l.torque[1].0, per.into())] });
    if let Some(v) = volume {
        out.push(item("凸輪體積", format!("{:.2} cm³", v / 1000.0), v / 1000.0, "cm³"));
        out.push(item("凸輪重量", format!("{:.3} kg", plan.mass(v)), plan.mass(v), "kg"));
        out.push(Item { name: "凸輪材料", text: plan.spec.load.cam_material.label_zh().into(), cells: Vec::new() });
    }
    out
}

/// Shows the calculated values in as many columns as fit, then warnings and notes.
pub(super) fn results_ui(ui: &mut Ui, plan: &Plan, volume: Option<f64>) {
    const GAP: f32 = 8.0;
    let values = results(plan, volume);
    let font = egui::TextStyle::Body.resolve(ui.style());
    let wide = |text: &str| ui.painter().layout_no_wrap(text.into(), font.clone(), INK).size().x;
    let widths: Vec<[f32; 2]> = values.iter().map(|i| [wide(i.name), wide(&i.text)]).collect();
    let most = |items: &[[f32; 2]], k: usize| items.iter().map(|w| w[k]).fold(0.0, f32::max);
    let needed = |rows: usize| widths.chunks(rows).map(|c| most(c, 0) + most(c, 1) + GAP).sum::<f32>() + 2.5 * GAP * widths.len().div_ceil(rows).saturating_sub(1) as f32;
    let rows = (1..=4).rev().map(|columns| values.len().div_ceil(columns)).find(|rows| needed(*rows) <= ui.available_width()).unwrap_or(values.len());
    egui::Grid::new("results").spacing([GAP, 3.0]).show(ui, |ui| {
        for row in 0..rows {
            for (column, item) in values.iter().skip(row).step_by(rows).enumerate() {
                if column > 0 {
                    ui.add_space(0.5 * GAP);
                }
                ui.weak(item.name);
                ui.label(RichText::new(&item.text).strong());
            }
            ui.end_row();
        }
    });
    ui.add_space(3.0);
    for w in &plan.msg.warnings {
        ui.colored_label(super::WARN, format!("⚠ {w}"));
    }
    for n in &plan.msg.notes {
        ui.weak(format!("• {n}"));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers_beside_the_axis() {
        let texts = [0.0, 0.25, -12.34, 100.0, -999.6, 1234.0, 345678.0, 2.5e6].map(short);
        assert_eq!(texts, ["0", "0.25", "-12.3", "100", "-1,000", "1,234", "345,678", "2.5e6"]);
        assert_eq!([0.9, 15.0, 700.0].map(|r| step(r, 3.0)), [0.5, 5.0, 500.0]);
    }
}
