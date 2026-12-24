//! Charts of the motion over one turn, and the calculated values.

use crate::barrel::Step;
use crate::geom::plain;
use crate::params::{CamKind, MotionSource, Segment, Tip};
use crate::plan::{Form, Plan, Sample};
use eframe::egui::{self, pos2, vec2, Align2, Color32, FontId, Rect, RichText, Sense, Shape, Stroke, Ui};
use std::f64::consts::PI;

/// The first and second roller.
pub(super) const SERIES: [Color32; 2] = [Color32::from_rgb(0x25, 0x7d, 0xe0), Color32::from_rgb(0xf4, 0x72, 0x30)];
const GRID: Color32 = Color32::from_rgb(228, 230, 233);
const INK: Color32 = Color32::from_rgb(60, 63, 68);
const INK_2: Color32 = Color32::from_rgb(105, 109, 116);

/// Factor from the positions of a plan (mm or rad) to those shown (mm or deg).
pub(super) fn per_unit(plan: &Plan) -> f64 {
    if plan.spec.oscillating() { 180.0 / PI } else { 1.0 }
}

struct Chart {
    title: &'static str,
    symbol: &'static str,
    unit: String,
    /// One value for every roller.
    value: Box<dyn Fn(&Sample) -> [Option<f64>; 2]>,
    /// Name and value of a dashed line.
    limit: Option<(&'static str, f64)>,
}

fn charts(plan: &Plan) -> Vec<Chart> {
    let (k, omega) = (per_unit(plan), plan.spec.motion.rpm * PI / 30.0);
    let unit = plan.spec.unit();
    // two rollers on one stud of a disc cam, or beside a ridge on a cylinder, always have the same pressure angle
    let own = if plan.spec.ridged() { plan.spec.cam == CamKind::Groove } else { plan.spec.cam != CamKind::Groove };
    let jet = move |i: usize| -> Box<dyn Fn(&Sample) -> [Option<f64>; 2]> { Box::new(move |s| [Some(s.jet[i] * k * omega.powi(i as i32)), None]) };
    vec![
        Chart { title: "位置", symbol: "s", unit: unit.into(), value: jet(0), limit: None },
        Chart { title: "速度", symbol: "v", unit: format!("{unit}/s"), value: jet(1), limit: None },
        Chart { title: "加速度", symbol: "a", unit: format!("{unit}/s²"), value: jet(2), limit: None },
        Chart { title: "躍度", symbol: "j", unit: format!("{unit}/s³"), value: jet(3), limit: None },
        Chart {
            title: "壓力角",
            symbol: "α",
            unit: "°".into(),
            value: Box::new(move |s| [Some(s.pressure_angle.to_degrees()), s.second.filter(|_| own).map(|c| c.0.to_degrees())]),
            limit: (plan.spec.follower.tip != Tip::Flat).then_some(("目標", plan.peaks.wanted.to_degrees())),
        },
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

/// Draws all charts below each other in the space that is left. Returns the cam angle [deg] on which the user clicks.
pub(super) fn paint(ui: &mut Ui, plan: &Plan, angle: f64) -> Option<f64> {
    let charts = charts(plan);
    let size = vec2(ui.available_width(), (ui.available_height() - 4.0).max(200.0));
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
        let title = p.text(pos2(rect.left() + 2.0, top + 1.0), Align2::LEFT_TOP, format!("{} {} ({})", c.title, c.symbol, c.unit), FontId::proportional(12.5), INK);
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
    line(angle, INK);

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
                    ui.weak(format!("{}{cam}", c.title));
                    ui.label(format!("{} {}", short(value), c.unit));
                    ui.end_row();
                }
            }
        });
    });
    clicked.then_some(deg)
}

/// Names and values for the panel below the preview.
pub(super) fn results(plan: &Plan, volume: Option<f64>) -> Vec<(&'static str, String)> {
    let (d, peaks, unit) = (&plan.dims, &plan.peaks, plan.spec.unit());
    let k = per_unit(plan);
    let space = if plan.spec.oscillating() { "" } else { " " };
    let mm = |v: f64| format!("{} mm", plain(v, 3));
    let mut out = Vec::new();
    let width = |half: f64, step: Option<Step>| 2.0 * half + step.map_or(0.0, |s| s.relief);
    let stepped = |out: &mut Vec<(&'static str, String)>, step: Option<Step>| {
        if let Some(s) = step {
            out.push(("上層深度", mm(s.depth)));
            out.push(("下層溝槽寬", mm(2.0 * s.half + s.relief)));
            out.push(("小滾子直徑", mm(2.0 * s.roller)));
            out.push(("非接觸側退讓", mm(s.relief)));
        }
    };
    match &plan.form {
        Form::Disc { groove, ridge, second, .. } => {
            out.push(("基圓直徑", mm(2.0 * d.base)));
            if let Some(g) = groove {
                out.push(("外徑", mm(2.0 * g.outer)));
                out.push(("溝槽寬 × 深", format!("{} × {} mm", plain(width(g.half, g.step), 3), plain(g.depth, 3))));
                stepped(&mut out, g.step);
            } else if let Some(c) = ridge {
                out.push(("外徑", mm(2.0 * c.outer)));
                out.push(("凸脊高度", mm(c.height)));
                out.push(("凸脊最小厚度", mm(d.ridge)));
            } else {
                out.push(("輪廓最小半徑", mm(d.smallest)));
                out.push(("輪廓最大半徑", mm(d.largest)));
            }
            if let Some(c) = second {
                out.push(("兩片間距", mm(c.gap)));
            }
            if let Some((_, spacing)) = plan.other_roller() {
                let name = match (plan.spec.oscillating(), ridge) {
                    (true, None) => "兩臂夾角",
                    (true, _) => "兩滾子夾角",
                    _ => "滾子中心距",
                };
                out.push((name, if plan.spec.oscillating() { format!("{}°", plain(spacing.to_degrees(), 3)) } else { mm(spacing) }));
            }
        }
        Form::Barrel(t) => {
            out.push(("圓柱外徑", mm(2.0 * t.outer)));
            out.push(("圓柱長度", mm(t.length)));
            if let Some(r) = t.rib {
                out.push(("凸脊高度", mm(t.outer - t.floor)));
                out.push(("凸脊最小厚度", mm(d.ridge)));
                out.push(("滾子中心距", mm(r.spacing)));
            } else {
            out.push(("溝槽寬 × 深", format!("{} × {} mm", plain(width(t.half, t.step), 3), plain(t.outer - t.floor, 3))));
            stepped(&mut out, t.step);
            }
        }
    }
    if d.pivot > 0.0 {
        out.push(("擺臂樞軸距離", mm(d.pivot)));
    }
    if d.face > 0.0 {
        out.push(("平底直徑", mm(2.0 * d.face)));
    }
    out.push(("行程", format!("{}{space}{unit}", plain(plan.course.range[1] * k, 3))));
    if plan.spec.follower.tip != Tip::Flat {
        let mark = if peaks.pressure_angle > peaks.wanted + 1e-6 { "⚠" } else { "✔" };
        out.push(("最大壓力角", format!("{:.1}° {mark} (目標 {}°)", peaks.pressure_angle.to_degrees(), plain(peaks.wanted.to_degrees(), 1))));
    }
    // of a groove the unrolled middle
    let bend = |v: f64| if v < 1e6 { format!("{v:.2} mm") } else { "無".into() };
    if plan.spec.cam == CamKind::Barrel {
        out.push((if plan.spec.ridged() { "凸脊最小曲率半徑" } else { "溝槽最小曲率半徑" }, bend(peaks.convex)));
    } else {
        out.push(("凸部最小曲率半徑", bend(peaks.convex)));
        out.push(("凹部最小曲率半徑", bend(peaks.hollow)));
    }
    out.push(("最大速度", format!("{} {unit}/s", short(peaks.velocity * k))));
    out.push(("最大加速度", format!("{} {unit}/s²", short(peaks.acceleration * k))));
    out.push(("最大躍度", format!("{} {unit}/s³", short(peaks.jerk * k))));
    if let Some(v) = volume {
        out.push(("凸輪體積", format!("{:.2} cm³", v / 1000.0)));
        out.push(("重量 (鋼)", format!("{:.3} kg", v * 7.85e-6)));
    }
    out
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
