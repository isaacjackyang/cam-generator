//! Editor for drawn motions: the position over the cam angle as points with lines between them. Points can be moved, added and
//! removed, and a stretch can be drawn by hand.

use super::charts::{step, SERIES};
use super::editor::{choices, deg, grid, mark, named, number, round_to, MOTIONS};
use super::{App, ACCENT};
use crate::geom::plain;
use crate::motion::Drawn;
use crate::params::*;
use eframe::egui::{self, pos2, vec2, Align2, Color32, CursorIcon, FontId, Key, PointerButton, Pos2, Rect, Response, RichText, Sense, Shape, Stroke, Ui, WidgetInfo, WidgetType};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
enum Tool {
    /// Points are moved, added and removed.
    #[default]
    Points,
    /// A line is drawn by hand.
    Pencil,
}

/// State of the editor.
#[derive(Default)]
pub(super) struct Editor {
    tool: Tool,
    selected: Option<usize>,
    /// The point that is being moved, and whether it is the one at 360 degrees.
    dragged: Option<(usize, bool)>,
    /// Hand-drawn line [deg, position].
    stroke: Vec<[f64; 2]>,
    snap: bool,
    /// It takes the place of the 3D view.
    pub large: bool,
    /// Highest position shown; it stays while the pointer is down.
    top: f64,
    undo: Vec<Diagram>,
    redo: Vec<Diagram>,
    /// Changes belong to one step until the pointer is released.
    open: bool,
}

/// Steps that can be taken back.
const HISTORY: usize = 100;

impl Editor {
    /// Remembers what the diagram was before a change. `held`: the pointer is still down.
    pub fn note(&mut self, before: &Diagram, after: &Diagram, held: bool) {
        if before != after && !self.open && !before.points.is_empty() {
            self.undo.push(before.clone());
            if self.undo.len() > HISTORY {
                self.undo.remove(0);
            }
            self.redo.clear();
        }
        self.open = held && (self.open || before != after);
    }

    /// Another cam is edited.
    pub fn forget(&mut self) {
        (self.undo, self.redo) = Default::default();
        (self.selected, self.dragged, self.open) = (None, None, false);
        self.stroke.clear();
    }

    fn back(&mut self, d: &mut Diagram, forward: bool) {
        let (from, to) = if forward { (&mut self.redo, &mut self.undo) } else { (&mut self.undo, &mut self.redo) };
        if let Some(old) = from.pop() {
            to.push(std::mem::replace(d, old));
            // the change is not a new step
            self.open = true;
            self.selected = None;
        }
    }
}

/// Names of the lines in the order of the list: straight, curve and all laws.
fn line_name(p: &DiagramPoint) -> &'static str {
    match p.line {
        LineKind::Straight => "直線",
        LineKind::Curve => "平滑曲線",
        LineKind::Law => p.law.label_zh(),
    }
}

/// The line that a stroke of the hand means: values for every degree, smoothed, with only as many points as it needs.
/// Returns angles [deg] and positions, or nothing if the stroke is too short. `height`: of the diagram.
fn tidy_stroke(stroke: &[[f64; 2]], height: f64, most: usize) -> Vec<[f64; 2]> {
    let mut at = [None; 361];
    let mut before: Option<[f64; 2]> = None;
    for &[a, p] in stroke {
        let a = a.clamp(0.0, 360.0);
        let [b, q] = before.unwrap_or([a, p]);
        // what is drawn last counts
        let (lo, hi) = (a.min(b).round() as usize, a.max(b).round() as usize);
        for (k, slot) in at.iter_mut().enumerate().take(hi + 1).skip(lo) {
            let t = if (a - b).abs() < 1e-9 { 1.0 } else { ((k as f64 - b) / (a - b)).clamp(0.0, 1.0) };
            *slot = Some((q + (p - q) * t).max(0.0));
        }
        before = Some([a, p]);
    }
    let Some(first) = at.iter().position(|v| v.is_some()) else { return Vec::new() };
    let mut v: Vec<f64> = at[first..].iter().map_while(|v| *v).collect();
    let n = v.len();
    if n < 6 {
        return Vec::new();
    }
    if first == 0 && n == 361 {
        // a whole turn closes
        let gap = v[0] - v[360];
        (0..=40).for_each(|k| v[320 + k] = (v[320 + k] + gap * k as f64 / 40.0).max(0.0));
    }
    for _ in 0..3 {
        // the ends stay where they are
        v = (0..n).map(|i| { let w = i.min(n - 1 - i).min(3); v[i - w..=i + w].iter().sum::<f64>() / (2 * w + 1) as f64 }).collect();
    }
    // points are added where the curve through them is farthest from the line, until it is close enough
    let whole = first == 0 && n == 361;
    let mut keep = vec![0, n - 1];
    loop {
        let point = |&i: &usize| DiagramPoint { angle: i as f64, position: v[i], line: LineKind::Curve, law: Law::default(), rounding: 0.0 };
        let mut points: Vec<DiagramPoint> = keep.iter().map(point).collect();
        if whole {
            points.pop();
        } else {
            points[keep.len() - 1].line = LineKind::Straight;
        }
        let curve = if points.len() > 1 { Drawn::new(&Diagram { points, ..Diagram::default() }, 1.0).ok() } else { None };
        let off = |k: usize, i: usize| (v[i] - curve.as_ref().map_or(v[0], |c| c.height(k, (i as f64).to_radians()))).abs();
        // points that are very close to each other make a restless motion
        let between = keep.windows(2).enumerate().flat_map(|(k, w)| (w[0] + 5..(w[1] + 1).saturating_sub(5)).map(move |i| (k, i)));
        let far = between.max_by(|a, b| off(a.0, a.1).total_cmp(&off(b.0, b.1))).filter(|&(k, i)| off(k, i) > 0.01 * height);
        match far.filter(|_| keep.len() < most) {
            Some((k, i)) => keep.insert(k + 1, i),
            None => return keep.into_iter().map(|i| [(first + i) as f64, round_to(v[i], 0.001)]).collect(),
        }
    }
}

/// Puts a hand-drawn line into a diagram in place of what was there.
fn draw_into(d: &mut Diagram, stroke: &[[f64; 2]], height: f64) {
    let mut line = tidy_stroke(stroke, height, limits::POINTS / 2);
    let (Some(&[from, _]), Some(&[to, _])) = (line.first(), line.last()) else { return };
    // 360 degrees is where the first point comes again
    let closed = to >= 360.0;
    if closed {
        line.pop();
    }
    // the line that went on behind the stroke does so from its end
    let point = |p: &DiagramPoint| p.angle <= to;
    let after = d.points.iter().rev().find(|p| point(p)).or(d.points.last()).cloned();
    let room = limits::MIN_ANGLE.max(2.0);
    d.points.retain(|p| p.angle < from - room || p.angle > to + room);
    if closed {
        // the end of the stroke is the beginning of the turn
        d.points.retain(|p| p.angle >= room || p.angle > 0.0 && from < room);
        if from >= room {
            let position = tidy_stroke(stroke, height, limits::POINTS / 2).last().map_or(0.0, |p| p[1]);
            let line = after.as_ref().map_or(LineKind::Straight, |p| p.line);
            d.points.insert(0, DiagramPoint { angle: 0.0, position, line, law: Law::default(), rounding: 0.0 });
        }
    }
    let count = line.len();
    for i in 0..count {
        let [angle, position] = line[i];
        let mut p = DiagramPoint { angle, position, line: LineKind::Curve, law: Law::default(), rounding: 0.0 };
        if i + 1 == count && !closed
            && let Some(old) = &after
        {
            (p.line, p.law) = (old.line, old.law);
        }
        // a line that is meant to be level becomes a dwell
        if i + 1 < count && line[i + 1][0] - angle >= 12.0 && (line[i + 1][1] - position).abs() < 0.025 * height {
            line[i + 1][1] = position;
            p.line = LineKind::Straight;
        }
        d.points.push(p);
    }
    d.points.sort_by(|a, b| a.angle.total_cmp(&b.angle));
    // too close to each other after all
    let mut last = f64::NEG_INFINITY;
    d.points.retain(|p| { let good = p.angle - last >= limits::MIN_ANGLE; if good { last = p.angle } good });
    while d.points.len() > limits::POINTS {
        d.points.pop();
    }
}

/// Moves a point, not beyond its neighbors.
fn move_point(d: &mut Diagram, i: usize, angle: f64, position: f64) {
    let n = d.points.len();
    let gap = limits::MIN_ANGLE;
    let lo = if i > 0 { d.points[i - 1].angle + gap } else if n > 1 { (d.points[n - 1].angle - 360.0 + gap).max(0.0) } else { 0.0 };
    let hi = if i + 1 < n { d.points[i + 1].angle - gap } else { (d.points[0].angle + 360.0 - gap).min(360.0 - gap) };
    (d.points[i].angle, d.points[i].position) = (angle.min(hi).max(lo), position);
}

/// Adds a point; the line it lies on is divided. Returns its index.
fn add_point(d: &mut Diagram, angle: f64, position: f64) -> Option<usize> {
    let i = d.points.partition_point(|p| p.angle < angle);
    let n = d.points.len();
    let near = |p: &DiagramPoint| { let off = (p.angle - angle).abs(); off.min(360.0 - off) < limits::MIN_ANGLE };
    if n >= limits::POINTS || !(0.0..360.0).contains(&angle) || d.points.iter().any(near) {
        return None;
    }
    let (line, law) = d.points.get((i + n - 1) % n).map_or(Default::default(), |p| (p.line, p.law));
    d.points.insert(i, DiagramPoint { angle, position, line, law, rounding: 0.0 });
    Some(i)
}

impl App {
    pub(super) fn draws(&self) -> bool {
        self.spec.motion.source == MotionSource::Diagram
    }

    /// Choice between segments and a drawn diagram.
    pub(super) fn source_ui(&mut self, ui: &mut Ui) {
        let m = &mut self.spec.motion;
        ui.horizontal(|ui| {
            for (source, label, hint) in [
                (MotionSource::Segments, "分段設定", "每一段輸入角度、終點位置和運動曲線"),
                (MotionSource::Diagram, "手繪位置圖", "在圖上畫出位置與角度的關係：拖曳點、選擇線條，或直接用滑鼠手繪，轉折處自動圓滑"),
            ] {
                if ui.radio_value(&mut m.source, source, label).on_hover_text(hint).changed() && source == MotionSource::Diagram && m.diagram.points.is_empty() {
                    m.diagram = Diagram::from_segments(&m.segments);
                }
            }
        });
    }

    /// The numbers of the diagram, in the left panel.
    pub(super) fn points_ui(&mut self, ui: &mut Ui) {
        let unit = if self.spec.oscillating() { "°" } else { " mm" };
        let (d, hl) = (&mut self.spec.motion.diagram, &mut self.hl);
        let drawn = Drawn::new(d, 1.0).ok();
        grid(ui, "diagram", |ui| {
            let l = ui.label("常用圖形");
            choices(ui, "usual diagram", "常用圖形", "選擇…", 122.0, |ui| {
                for (name, parts) in MOTIONS {
                    if ui.selectable_label(false, name).clicked() {
                        let top = d.points.iter().map(|p| p.position).fold(0.0, f64::max).max(1.0);
                        let segments: Vec<Segment> = parts.iter().map(|(angle, up)| Segment { angle: *angle, to: if *up { top } else { 0.0 }, law: Law::default() }).collect();
                        d.points = Diagram::from_segments(&segments).points;
                        d.points.iter_mut().for_each(|p| p.line = LineKind::Straight);
                    }
                }
            });
            l.on_hover_text("以直線組成，轉折處用下面的圓滑設定");
            ui.end_row();
            let hint = "線條在離轉折點多少凸輪角度內平滑加速或減速，加速度連續。設定的點、停歇和最高最低位置都不會改變；越大越平順，但中段會快一點。線段太短時會自動縮小";
            let l = ui.label("轉折圓滑").on_hover_text(hint);
            ui.horizontal(|ui| {
                ui.spacing_mut().slider_width = 120.0;
                let slider = egui::Slider::new(&mut d.rounding, 1.0..=60.0).step_by(0.5).show_value(false).clamping(egui::SliderClamping::Never);
                named(ui.add(slider), "轉折圓滑滑桿".into()).on_hover_text(hint);
                ui.add(deg(&mut d.rounding, limits::ROUNDING, 0.5)).labelled_by(l.id).on_hover_text(hint);
            });
            ui.end_row();
            let highest = d.points.iter().map(|p| p.position).fold(0.0, f64::max);
            let mut height = highest;
            let l = ui.label("最高位置");
            let r = ui.add(number(&mut height, limits::MIN_STEP..=limits::MAX_LENGTH, 0.1, unit)).labelled_by(l.id).on_hover_text("整張圖依比例放大或縮小");
            mark(hl, "S", &r);
            if r.changed() && highest > 0.0 {
                d.points.iter_mut().for_each(|p| p.position = round_to(p.position * height / highest, 1e-6));
            }
            ui.end_row();
        });
        ui.add_space(3.0);
        let count = d.points.len();
        let mut removed = None;
        egui::Grid::new("points").num_columns(6).spacing([5.0, 4.0]).show(ui, |ui| {
            for title in ["點", "角度", "位置", "到下一點", "圓滑", ""] {
                ui.weak(title);
            }
            ui.end_row();
            for i in 0..count {
                let name = format!("第 {} 點", i + 1);
                let chosen = self.draw.selected == Some(i);
                let number_label = RichText::new(format!("{}", i + 1)).color(ACCENT).strong();
                if ui.selectable_label(chosen, number_label).clicked() {
                    self.draw.selected = if chosen { None } else { Some(i) };
                }
                let (mut angle, position) = (d.points[i].angle, d.points[i].position);
                if named(ui.add_sized([58.0, 20.0], deg(&mut angle, 0.0..=359.0, 0.5)), format!("{name}角度")).changed() {
                    move_point(d, i, angle, position);
                }
                let p = &mut d.points[i];
                let r = named(ui.add_sized([72.0, 20.0], number(&mut p.position, 0.0..=limits::MAX_LENGTH, 0.1, unit)), format!("{name}位置"));
                mark(hl, "S", &r);
                choices(ui, ("line", i), &format!("{name}線條"), line_name(p), 88.0, |ui| line_choice(ui, p));
                if drawn.as_ref().is_some_and(|d| d.rounding[i] != [0.0; 2]) {
                    let shown = |v: f64, _| if v == 0.0 { "共用".into() } else { format!("{}°", plain(v, 1)) };
                    let r = egui::DragValue::new(&mut p.rounding).range(0.0..=*limits::ROUNDING.end()).speed(0.25).max_decimals(1).custom_formatter(shown);
                    let r = named(ui.add_sized([44.0, 20.0], r), format!("{name}圓滑"));
                    r.on_hover_text("這個轉折自己的圓滑角度，0 = 使用共用的設定");
                    if p.rounding > 0.0 {
                        p.rounding = p.rounding.max(*limits::ROUNDING.start());
                    }
                } else {
                    ui.weak("平順").on_hover_text("兩側的線條已經平順相接");
                }
                let r = ui.add_enabled(count > 2, egui::Button::new(RichText::new("×").size(15.0)).small());
                if named(r, format!("刪除{name}")).clicked() {
                    removed = Some(i);
                }
                ui.end_row();
            }
        });
        if let Some(i) = removed {
            d.points.remove(i);
            self.draw.selected = None;
        }
    }

    /// The diagram with its tools.
    pub(super) fn diagram_panel(&mut self, ui: &mut Ui) {
        let unit = self.spec.unit();
        let (e, d) = (&mut self.draw, &mut self.spec.motion.diagram);
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("位置圖").size(15.0).strong());
            ui.selectable_value(&mut e.tool, Tool::Points, "編輯點").on_hover_text("拖曳點來移動；雙擊加一點；在點上按右鍵或按 Delete 刪除");
            ui.selectable_value(&mut e.tool, Tool::Pencil, "手繪").on_hover_text("按住左鍵畫線，放開後取代那一段。畫出的線會自動修順");
            ui.separator();
            ui.checkbox(&mut e.snap, "貼齊格線");
            if ui.add_enabled(!e.undo.is_empty(), egui::Button::new("復原")).on_hover_text("Ctrl+Z").clicked() {
                e.back(d, false);
            }
            if ui.add_enabled(!e.redo.is_empty(), egui::Button::new("重做")).on_hover_text("Ctrl+Y").clicked() {
                e.back(d, true);
            }
            if let Some(p) = e.selected.and_then(|i| d.points.get_mut(i)) {
                ui.separator();
                ui.label(format!("第 {} 點之後", e.selected.unwrap_or(0) + 1));
                choices(ui, "line of the selected point", "選取的線條", line_name(p), 92.0, |ui| line_choice(ui, p));
            }
            if ui.button(if e.large { "縮小" } else { "放大" }).on_hover_text("用整個中間的區域畫圖").clicked() {
                e.large = !e.large;
            }
        });
        // not while a number is being typed
        if !ui.ctx().egui_wants_keyboard_input() {
            let keys = ui.input(|i| [i.modifiers.command && !i.modifiers.shift && i.key_pressed(Key::Z), i.modifiers.command && (i.key_pressed(Key::Y) || i.modifiers.shift && i.key_pressed(Key::Z)), i.key_pressed(Key::Delete)]);
            if keys[0] || keys[1] {
                e.back(d, keys[1]);
            }
            if let Some(i) = e.selected.filter(|_| keys[2] && d.points.len() > 2) {
                d.points.remove(i);
                e.selected = None;
            }
        }
        let size = vec2(ui.available_width(), ui.available_height().max(90.0));
        let (rect, resp) = ui.allocate_exact_size(size, Sense::click_and_drag());
        resp.widget_info(|| WidgetInfo::labeled(WidgetType::Other, true, "位置圖畫布"));
        canvas(ui, rect, &resp, e, d, unit, self.angle);
    }
}

fn line_choice(ui: &mut Ui, p: &mut DiagramPoint) {
    for (kind, hint) in [(LineKind::Straight, "等速；兩點一樣高就是停歇"), (LineKind::Curve, "通過各點的平滑曲線，相鄰的曲線連成一條，不會超出設定的最高最低點")] {
        let label = line_name(&DiagramPoint { line: kind, ..p.clone() });
        ui.selectable_value(&mut p.line, kind, label).on_hover_text(hint);
    }
    ui.separator();
    for law in Law::ALL {
        if ui.selectable_label(p.line == LineKind::Law && p.law == law, law.label_zh()).on_hover_text(format!("從靜止到靜止。{}", law.hint_zh())).clicked() {
            (p.line, p.law) = (LineKind::Law, law);
        }
    }
}

fn canvas(ui: &Ui, rect: Rect, resp: &Response, e: &mut Editor, d: &mut Diagram, unit: &str, cam_angle: f64) {
    let p = ui.painter_at(rect);
    let small = FontId::proportional(11.0);
    let ink = Color32::from_rgb(105, 109, 116);
    p.rect_filled(rect, 4.0, Color32::WHITE);
    let area = Rect::from_min_max(rect.min + vec2(44.0, 12.0), rect.max - vec2(16.0, 20.0));
    let highest = d.points.iter().map(|p| p.position).fold(0.0, f64::max).max(0.1);
    let held = ui.input(|i| i.pointer.any_down());
    if !held || e.top < highest {
        // room to pull points higher
        e.top = 1.25 * highest;
    }
    let top = e.top;
    let to = |a: f64, v: f64| pos2(area.left() + area.width() * (a / 360.0) as f32, area.bottom() - area.height() * (v / top) as f32);
    let every = step(top, (area.height() as f64 / 26.0).clamp(2.0, 8.0));
    let snap = e.snap;
    // angle and position under the pointer
    let value = |q: Pos2| {
        let a = 360.0 * ((q.x - area.left()) / area.width()) as f64;
        let v = top * ((area.bottom() - q.y) / area.height()) as f64;
        let (da, dv) = if snap { (5.0, 0.5 * every) } else { (0.1, 0.01f64.max(10f64.powf((top * 1e-3).log10().floor()))) };
        [round_to(a.clamp(0.0, 360.0), da), round_to(v.clamp(0.0, top), dv).max(0.0)]
    };

    // grid
    let faint = Stroke::new(1.0_f32, Color32::from_rgb(232, 234, 237));
    let mut v = 0.0;
    while v <= top * 1.0001 {
        p.hline(area.x_range(), to(0.0, v).y, faint);
        p.text(pos2(area.left() - 5.0, to(0.0, v).y), Align2::RIGHT_CENTER, plain(v, 3), small.clone(), ink);
        v += every;
    }
    let every = if area.width() > 560.0 { 30 } else { 60 };
    for a in (0..=360).step_by(every) {
        p.vline(to(a as f64, 0.0).x, area.y_range(), faint);
        p.text(pos2(to(a as f64, 0.0).x, area.bottom() + 4.0), Align2::CENTER_TOP, format!("{a}°"), small.clone(), ink);
    }
    p.text(rect.left_top() + vec2(4.0, 0.0), Align2::LEFT_TOP, unit, small.clone(), ink);
    p.line_segment([area.left_bottom(), area.right_bottom()], Stroke::new(1.2_f32, ink));
    p.vline(to(cam_angle, 0.0).x, area.y_range(), Stroke::new(1.0_f32, Color32::from_rgb(170, 174, 180)));

    // lines [rad, position], which may go on in the next turn
    let within = p.with_clip_rect(area.expand2(vec2(1.0, 8.0)));
    let paint = |line: &[[f64; 2]], draw: &dyn Fn(Vec<Pos2>)| {
        for turn in [0.0, 360.0] {
            if line.first().is_some_and(|q| q[0].to_degrees() < turn + 360.0) && line.last().is_some_and(|q| q[0].to_degrees() > turn) {
                draw(line.iter().map(|q| to(q[0].to_degrees() - turn, q[1])).collect());
            }
        }
    };
    let drawn = Drawn::new(d, 1.0);
    let count = d.points.len();
    match &drawn {
        Ok(lines) => {
            // the reach of the rounding
            for (q, r) in d.points.iter().zip(&lines.rounding) {
                for turn in [-360.0, 0.0, 360.0] {
                    let band = [q.angle - r[0].to_degrees() + turn, q.angle + r[1].to_degrees() + turn].map(|a| a.clamp(0.0, 360.0));
                    if band[1] > band[0] {
                        within.rect_filled(Rect::from_min_max(to(band[0], top), to(band[1], 0.0)), 0.0, Color32::from_rgba_unmultiplied(244, 114, 48, 26));
                    }
                }
            }
            for i in 0..count {
                let chosen = e.selected == Some(i);
                let stroke = Stroke::new(if chosen { 1.6_f32 } else { 1.0 }, if chosen { SERIES[1] } else { Color32::from_rgb(140, 145, 152) });
                paint(&lines.line(i, 0.02), &|l| within.extend(Shape::dashed_line(&l, stroke, 5.0, 3.0)));
            }
            paint(&lines.motion(0.01), &|l| { within.add(Shape::line(l, Stroke::new(2.2_f32, SERIES[0]))); });
        }
        Err(_) => { within.add(Shape::line(d.points.iter().map(|q| to(q.angle, q.position)).collect(), Stroke::new(1.0_f32, ink))); }
    }

    // points; the first one comes again at 360 degrees
    let mut places: Vec<(usize, bool, Pos2)> = d.points.iter().enumerate().map(|(i, q)| (i, false, to(q.angle, q.position))).collect();
    if let Some(q) = d.points.first().filter(|q| q.angle == 0.0) {
        places.push((0, true, to(360.0, q.position)));
    }
    let pointer = resp.interact_pointer_pos().or(resp.hover_pos());
    let nearest = |q: Pos2, reach: f32| {
        let off = |c: &&(usize, bool, Pos2)| c.2.distance(q);
        places.iter().filter(|c| off(c) < reach).min_by(|a, b| off(a).total_cmp(&off(b))).map(|c| (c.0, c.1))
    };
    let under = pointer.filter(|_| e.tool == Tool::Points).and_then(|q| nearest(q, 11.0));
    for (i, again, at) in &places {
        let hot = e.dragged.or(under) == Some((*i, *again));
        let chosen = e.selected == Some(*i);
        let fill = if chosen { ACCENT } else { Color32::WHITE };
        p.circle(*at, if hot { 6.5 } else { 5.0 }, if *again { Color32::from_rgb(235, 238, 242) } else { fill }, Stroke::new(1.8_f32, ACCENT));
        if !again && (area.width() / count as f32) > 18.0 {
            p.text(*at + vec2(0.0, -8.0), Align2::CENTER_BOTTOM, format!("{}", i + 1), small.clone(), ink);
        }
    }

    // ---- the pointer
    if let Some(q) = pointer.filter(|q| rect.contains(*q)) {
        let [a, v] = value(q);
        p.text(rect.right_top() + vec2(-8.0, 2.0), Align2::RIGHT_TOP, format!("{}°，{} {unit}", plain(a, 1), plain(v, 2)), small.clone(), ink);
    }
    let start = ui.input(|i| i.pointer.press_origin());
    match e.tool {
        Tool::Points => {
            if resp.hovered() || resp.dragged() {
                let over = e.dragged.is_some() || under.is_some();
                ui.ctx().set_cursor_icon(if !over { CursorIcon::Crosshair } else if e.dragged.is_some() { CursorIcon::Grabbing } else { CursorIcon::Grab });
            }
            if resp.drag_started_by(PointerButton::Primary) {
                e.dragged = start.and_then(|q| nearest(q, 12.0));
                if let Some((i, _)) = e.dragged {
                    e.selected = Some(i);
                }
            }
            if let (Some((i, again)), Some(q)) = (e.dragged.filter(|c| c.0 < count), pointer) {
                let [a, v] = value(q);
                let old = d.points[i].angle;
                move_point(d, i, if again { old } else { a }, v);
            }
            if resp.drag_stopped() || !held {
                e.dragged = None;
            }
            if let Some(q) = resp.interact_pointer_pos() {
                let [a, v] = value(q);
                if resp.double_clicked() && under.is_none() {
                    e.selected = add_point(d, a, v).or(e.selected);
                } else if resp.secondary_clicked() {
                    if let Some((i, _)) = under.filter(|_| count > 2) {
                        d.points.remove(i);
                        e.selected = None;
                    }
                } else if resp.clicked() {
                    // a point, or the line that begins at it
                    let on = || {
                        let line = (0..count).rev().find(|i| d.points[*i].angle <= a).unwrap_or(count - 1);
                        let points = drawn.as_ref().ok()?.line(line, 0.02);
                        let near = |w: &[[f64; 2]]| {
                            [0.0, 360.0].into_iter().any(|turn| {
                                let [s, t] = [w[0], w[1]].map(|c| to(c[0].to_degrees() - turn, c[1]));
                                let along = ((q - s).dot(t - s) / (t - s).length_sq().max(1e-6)).clamp(0.0, 1.0);
                                (s + (t - s) * along).distance(q) < 9.0
                            })
                        };
                        points.windows(2).any(near).then_some(line)
                    };
                    e.selected = under.map(|c| c.0).or_else(on);
                }
            }
        }
        Tool::Pencil => {
            if resp.hovered() || resp.dragged() {
                ui.ctx().set_cursor_icon(CursorIcon::Crosshair);
            }
            if resp.drag_started_by(PointerButton::Primary) {
                e.stroke = start.map(value).into_iter().collect();
            }
            if resp.dragged_by(PointerButton::Primary)
                && let Some(q) = pointer
            {
                let q = value(q);
                if e.stroke.last() != Some(&q) {
                    e.stroke.push(q);
                }
            }
            let line: Vec<Pos2> = e.stroke.iter().map(|q| to(q[0], q[1])).collect();
            within.add(Shape::line(line, Stroke::new(2.5_f32, SERIES[1])));
            if resp.drag_stopped() {
                draw_into(d, &std::mem::take(&mut e.stroke), top);
                e.selected = None;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion::Course;

    fn trapezoid() -> Diagram {
        let mut d = Diagram::from_segments(&Motion::default().segments);
        d.points.iter_mut().for_each(|p| p.line = LineKind::Straight);
        d
    }

    fn course(d: &Diagram) -> Course {
        Course::new(&Motion { source: MotionSource::Diagram, diagram: d.clone(), ..Motion::default() }, 1.0).unwrap()
    }

    /// A shaky line over the whole turn becomes a calm motion close to it.
    #[test]
    fn a_whole_turn_by_hand() {
        let wanted = |a: f64| 10.0 - 10.0 * (a.to_radians()).cos();
        let stroke: Vec<[f64; 2]> = (0..=180).map(|i| 2.0 * i as f64).map(|a| [a, wanted(a) + 0.15 * (a * 1.3).sin()]).collect();
        let mut d = trapezoid();
        draw_into(&mut d, &stroke, 25.0);
        assert!((2..=24).contains(&d.points.len()), "{:?}", d.points);
        let c = course(&d);
        for a in 0..360 {
            let s = c.jet((a as f64).to_radians())[0] + c.lowest;
            assert!((s - wanted(a as f64)).abs() < 0.6, "{a}: {s} {}", wanted(a as f64));
        }
    }

    #[test]
    fn a_part_by_hand_keeps_the_rest() {
        let mut d = trapezoid();
        // from the right to the left, over the dwell at the top
        let stroke: Vec<[f64; 2]> = (0..=40).map(|i| 170.0 - i as f64).map(|a| [a, 15.0 - 5.0 * ((a - 150.0) / 20.0 * std::f64::consts::FRAC_PI_2).cos()]).collect();
        draw_into(&mut d, &stroke, 19.0);
        let c = course(&d);
        let at = |a: f64| c.jet(a.to_radians())[0] + c.lowest;
        assert!((at(150.0) - 10.0).abs() < 0.4 && (at(60.0) - 7.5).abs() < 1e-9 && (at(240.0) - 7.5).abs() < 0.2 && at(330.0).abs() < 1e-9, "{:?}", d.points);
        // too short to mean anything
        let before = d.clone();
        draw_into(&mut d, &[[10.0, 5.0], [12.0, 6.0]], 19.0);
        assert_eq!(d, before);
        // a level line is a dwell
        draw_into(&mut d, &[[200.0, 6.0], [260.0, 6.1]], 19.0);
        let i = d.points.iter().position(|p| p.angle == 200.0).unwrap();
        assert!(d.points[i].line == LineKind::Straight && d.points[i].position == d.points[i + 1].position, "{:?}", d.points);
    }

    /// Whatever is drawn, the points stay in order and far enough from each other.
    #[test]
    fn any_stroke_is_valid() {
        let mut seed = 7u64;
        let mut dice = move || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (seed >> 40) as f64 / (1u64 << 24) as f64
        };
        let mut d = trapezoid();
        for i in 0..400 {
            let n = 2 + (dice() * 12.0) as usize;
            let stroke: Vec<[f64; 2]> = (0..n).map(|_| [(dice() * 400.0 - 20.0).clamp(0.0, 360.0), dice() * 20.0]).collect();
            draw_into(&mut d, &stroke, 25.0);
            if let Some(k) = add_point(&mut d, dice() * 360.0, 3.0) {
                move_point(&mut d, k, dice() * 360.0, 4.0);
            }
            crate::motion::Drawn::new(&d, 1.0).unwrap_or_else(|e| panic!("{i}: {e} {:?}", d.points));
        }
    }
}
