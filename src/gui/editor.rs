//! Left panel: kinds of cams, parameter inputs and export settings. Inputs report the symbol in the drawing they belong to, so that
//! the drawing can mark it.

use super::{App, ACCENT, ERR, WARN};
use crate::geom::plain;
use crate::model::{mesh_tolerance, Format};
use crate::params::*;
use crate::plan::{standard_key, Form, Plan};
use eframe::egui::{self, vec2, Align2, Color32, DragValue, FontId, Grid, Response, RichText, Sense, Stroke, Ui, WidgetInfo, WidgetType};
use std::ops::RangeInclusive;

/// Symbol in the drawing of the input under the pointer.
pub(super) type Hl = Option<&'static str>;

const LENGTH: RangeInclusive<f64> = limits::MIN_STEP..=limits::MAX_LENGTH;

pub(super) fn mark(hl: &mut Hl, sym: &'static str, r: &Response) {
    if r.hovered() || r.dragged() || r.has_focus() {
        *hl = Some(sym);
    }
}

/// Gives an input a name of its own for people who only hear it, because the label beside it is short or used several times.
pub(super) fn named(r: Response, name: String) -> Response {
    r.ctx.accesskit_node_builder(r.id, |node| node.set_label(name));
    r
}

/// Label + number input. A value from a file that is out of range stays as it is (and is reported) instead of being changed silently.
fn field(ui: &mut Ui, hl: &mut Hl, sym: &'static str, label: &str, w: DragValue<'_>) -> Response {
    let l = ui.label(label);
    let r = ui.add(w.clamp_existing_to_range(false)).labelled_by(l.id);
    mark(hl, sym, &l);
    mark(hl, sym, &r);
    r
}

pub(super) fn number<'a>(v: &'a mut f64, range: RangeInclusive<f64>, speed: f64, unit: &'a str) -> DragValue<'a> {
    DragValue::new(v).range(range).clamp_existing_to_range(false).speed(speed).max_decimals(3).suffix(unit)
}

fn mm(v: &mut f64, range: RangeInclusive<f64>, speed: f64) -> DragValue<'_> {
    number(v, range, speed, " mm")
}

pub(super) fn deg(v: &mut f64, range: RangeInclusive<f64>, speed: f64) -> DragValue<'_> {
    number(v, range, speed, "°")
}

pub(super) fn round_to(v: f64, step: f64) -> f64 {
    let v = (v / step).round() * step;
    (v * 1e6).round() / 1e6
}

/// A number that is chosen automatically while it is 0, as a row of a grid. `present`: what it is then.
#[allow(clippy::too_many_arguments)]
fn auto_row(ui: &mut Ui, hl: &mut Hl, sym: &'static str, label: &str, v: &mut f64, unit: &str, range: RangeInclusive<f64>, present: Option<f64>, hint: &str) {
    let l = ui.label(label);
    mark(hl, sym, &l);
    ui.horizontal(|ui| {
        let mut auto = *v == 0.0;
        let r = named(ui.checkbox(&mut auto, "自動").on_hover_text(hint), format!("{label} 自動"));
        mark(hl, sym, &r);
        if r.changed() {
            *v = if auto { 0.0 } else { round_to(present.unwrap_or(10.0), 0.01).clamp(*range.start(), *range.end()) };
        }
        if auto {
            ui.weak(present.map_or(String::new(), |v| format!("{}{unit}", plain(v, 3))));
        } else {
            let r = ui.add(number(v, range, 0.1, unit)).labelled_by(l.id);
            mark(hl, sym, &r);
        }
    });
    ui.end_row();
}

fn section(ui: &mut Ui, num: &str, title: &str) {
    ui.add_space(5.0);
    ui.horizontal(|ui| {
        ui.label(RichText::new(num).size(16.0).strong().color(ACCENT));
        ui.label(RichText::new(title).size(16.0).strong());
    });
    ui.add(egui::Separator::default().spacing(3.0));
}

pub(super) fn grid(ui: &mut Ui, id: &str, rows: impl FnOnce(&mut Ui)) {
    Grid::new(id).num_columns(2).spacing([10.0, 5.0]).min_col_width(96.0).show(ui, rows);
}

/// Drop-down list. `name` is for people who only hear it.
pub(super) fn choices(ui: &mut Ui, id: impl std::hash::Hash, name: &str, text: &str, width: f32, items: impl FnOnce(&mut Ui)) -> Response {
    let r = egui::ComboBox::from_id_salt(id).selected_text(text).width(width).show_ui(ui, items).response;
    r.widget_info(|| WidgetInfo::labeled(WidgetType::ComboBox, true, name));
    r
}

/// Background, border and text color of the picture buttons.
fn card_style(ui: &Ui, resp: &Response, selected: bool) -> (Color32, Stroke, Color32) {
    let v = ui.visuals();
    if selected {
        (Color32::from_rgb(228, 239, 252), Stroke::new(1.8_f32, ACCENT), ACCENT)
    } else if resp.hovered() || resp.has_focus() {
        (v.widgets.hovered.weak_bg_fill, Stroke::new(1.0_f32, ACCENT), v.text_color())
    } else {
        (v.extreme_bg_color, v.widgets.noninteractive.bg_stroke, v.text_color())
    }
}

/// Usual motions: angles and whether the follower is up at the end.
pub(super) const MOTIONS: [(&str, &[(f64, bool)]); 4] = [
    ("升 → 停 → 降 → 停", &[(120.0, true), (60.0, true), (120.0, false), (60.0, false)]),
    ("升 → 降 → 停", &[(120.0, true), (120.0, false), (120.0, false)]),
    ("升 → 停 → 降", &[(150.0, true), (60.0, true), (150.0, false)]),
    ("升 → 降", &[(180.0, true), (180.0, false)]),
];

/// The segment after the changed one makes up for the difference, before the last one the others stay as they are.
fn balance(segments: &mut [Segment], changed: usize, before: f64) {
    let other = if changed + 1 < segments.len() { changed + 1 } else { changed.saturating_sub(1) };
    let angle = round_to(segments[other].angle + before - segments[changed].angle, 1e-6);
    if other != changed && angle >= limits::MIN_ANGLE {
        segments[other].angle = angle;
    }
}

impl App {
    pub(super) fn editor_panel(&mut self, ui: &mut Ui) {
        egui::Panel::bottom("export").resizable(false).frame(egui::Frame::NONE).show_inside(ui, |ui| self.export_ui(ui));
        egui::CentralPanel::no_frame().show_inside(ui, |ui| {
            egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
                // keep the content clear of the floating scroll bar
                ui.set_max_width(ui.available_width() - 8.0);
                section(ui, "①", "凸輪類型");
                self.kind_cards(ui);
                section(ui, "②", "從動件");
                self.follower_ui(ui);
                section(ui, "③", "運動");
                self.motion_ui(ui);
                section(ui, "④", "凸輪本體");
                self.body_ui(ui);
                ui.add_space(10.0);
            });
        });
    }

    fn kind_cards(&mut self, ui: &mut Ui) {
        let gap = 5.0;
        let w = (ui.available_width() - 3.0 * gap) / 4.0;
        let mut clicked = None;
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = gap;
            for (i, k) in CamKind::ALL.into_iter().enumerate() {
                let selected = self.spec.cam == k;
                let (rect, resp) = ui.allocate_exact_size(vec2(w, 92.0), Sense::click());
                resp.widget_info(|| WidgetInfo::selected(WidgetType::RadioButton, true, selected, k.label_zh()));
                let (bg, border, ink) = card_style(ui, &resp, selected);
                let p = ui.painter_at(rect);
                p.rect(rect.shrink(1.0), 7.0, bg, border, egui::StrokeKind::Middle);
                self.art[i].paint(&p, egui::Rect::from_min_max(rect.min + vec2(7.0, 7.0), rect.max - vec2(7.0, 24.0)));
                p.text(rect.center_bottom() - vec2(0.0, 12.0), Align2::CENTER_CENTER, k.label_zh(), FontId::proportional(13.0), ink);
                let resp = resp.on_hover_text(match k {
                    CamKind::Plate => "從動件沿著外緣滑動，靠彈簧或重力保持接觸。最簡單、最常用",
                    CamKind::Conjugate => "兩片凸輪同軸做成一體，兩個滾子從兩側夾住凸輪，升降都由凸輪驅動，不需要彈簧",
                    CamKind::Groove => "滾子在圓盤端面的封閉溝槽裡，兩側都受引導，不需要彈簧",
                    CamKind::Barrel => "圓柱面上的溝槽，帶動滾子沿著凸輪軸的方向移動",
                });
                if resp.clicked() {
                    clicked = Some(k);
                }
            }
        });
        if let Some(k) = clicked {
            self.switch_kind(k);
        }
    }

    fn follower_ui(&mut self, ui: &mut Ui) {
        let plan = self.plan.as_ref().ok().cloned();
        let dims = plan.as_ref().map(|p| p.dims);
        let (cam, hl) = (self.spec.cam, &mut self.hl);
        let f = &mut self.spec.follower;
        if cam != CamKind::Barrel {
            grid(ui, "follower", |ui| {
                ui.label("運動方式");
                ui.horizontal(|ui| {
                    for m in Movement::ALL {
                        let hint = ["沿直線移動", "裝在搖臂上，繞樞軸擺動。位置的單位是角度"][m as usize];
                        if ui.radio_value(&mut f.movement, m, m.label_zh()).on_hover_text(hint).changed() {
                            self.spec.motion.max_pressure_angle = 0.0;
                            if m == Movement::Oscillating && f.tip == Tip::Flat {
                                f.tip = Tip::Roller;
                            }
                        }
                    }
                });
                ui.end_row();
                if cam == CamKind::Plate {
                    ui.label("接觸端");
                    ui.horizontal(|ui| {
                        for t in Tip::ALL {
                            let possible = t != Tip::Flat || f.movement == Movement::Translating;
                            ui.add_enabled_ui(possible, |ui| ui.radio_value(&mut f.tip, t, t.label_zh())).response.on_disabled_hover_text("平底只能用於直動從動件");
                        }
                    });
                    ui.end_row();
                }
            });
        }
        let oscillating = f.movement == Movement::Oscillating && cam != CamKind::Barrel;
        let b = &mut self.spec.body;
        let grooved = matches!(cam, CamKind::Groove | CamKind::Barrel);
        if grooved {
            grid(ui, "groove kind", |ui| {
                ui.label("型式");
                ui.horizontal(|ui| {
                    for (conjugate, label, hint) in [
                        (false, "單滾子", "一個滾子在溝槽裡，需要一點間隙"),
                        (true, "共軛雙滾子", "兩個滾子各貼一側：沒有背隙，滾子也不會反轉打滑"),
                    ] {
                        if ui.radio_value(&mut b.conjugate, conjugate, label).on_hover_text(hint).changed() {
                            b.clearance = if conjugate { 0.0 } else { Body::default().clearance };
                            // room for two rollers
                            let least = round_to(1.5 * f.roller_diameter, 0.5);
                            if conjugate && b.conjugate_form == ConjugateForm::Stepped && cam == CamKind::Groove && b.thickness < least {
                                b.thickness = least;
                            }
                        }
                    }
                });
                ui.end_row();
                if b.conjugate {
                    ui.label("結構");
                    ui.horizontal(|ui| {
                        for form in ConjugateForm::ALL {
                            let hint = match form {
                                ConjugateForm::Stepped => "同一支軸上有大小兩個滾子，在階梯溝槽裡各貼一側。較省空間，從動件只需要一支軸",
                                ConjugateForm::Ridge => "凸輪上是一道凸脊，兩個一樣大的滾子從兩側夾住。中心距可調整，容易施加預壓",
                            };
                            if ui.radio_value(&mut b.conjugate_form, form, form.label_zh()).on_hover_text(hint).changed() {
                                // the sizes of one form mean nothing for the other one
                                (f.roller_spacing, b.groove_depth) = (0.0, 0.0);
                                let least = round_to(1.5 * f.roller_diameter, 0.5);
                                if form == ConjugateForm::Stepped && cam == CamKind::Groove && b.thickness < least {
                                    b.thickness = least;
                                }
                            }
                        }
                    });
                    ui.end_row();
                }
            });
        }
        let ridged = grooved && b.conjugate && b.conjugate_form == ConjugateForm::Ridge;
        let conjugate = grooved && b.conjugate && !ridged;
        grid(ui, "follower sizes", |ui| {
            if f.tip == Tip::Roller {
                field(ui, hl, "dr", if conjugate { "大滾子直徑 dr" } else { "滾子直徑 dr" }, mm(&mut f.roller_diameter, LENGTH, 0.1));
                ui.end_row();
                if conjugate {
                    let small = plan.as_ref().and_then(|p| p.step());
                    auto_row(ui, hl, "ds", "小滾子直徑 ds", &mut f.second_roller_diameter, " mm", LENGTH, small.map(|s| 2.0 * s.roller), "在溝槽下層，約是大滾子的 0.75 倍，讓下層比上層窄、可以從上方加工");
                }
                auto_row(ui, hl, "br", "滾子寬度 br", &mut f.roller_width, " mm", LENGTH, dims.map(|d| d.roller_width), "和凸輪一樣厚，或依溝槽深度");
            }
            if oscillating {
                field(ui, hl, "L", "搖臂長度 L", mm(&mut f.arm_length, LENGTH, 0.2));
                ui.end_row();
                auto_row(ui, hl, "A", "樞軸距離 A", &mut f.pivot_distance, " mm", LENGTH, dims.map(|d| d.pivot), "搖臂在行程中間時，垂直於它和凸輪軸的連線");
                let l = ui.label("樞軸位置");
                mark(hl, "A", &l);
                ui.horizontal(|ui| {
                    for (side, label) in [(HandSide::Left, "左側"), (HandSide::Right, "右側")] {
                        let r = ui.radio_value(&mut f.pivot_side, side, label);
                        mark(hl, "A", &r);
                    }
                });
                ui.end_row();
            } else if cam != CamKind::Barrel && f.tip != Tip::Flat {
                field(ui, hl, "e", "偏置 e", mm(&mut f.offset, -limits::MAX_LENGTH..=limits::MAX_LENGTH, 0.1))
                    .on_hover_text("從動件的直線與凸輪軸的距離，正值在右側。方向正確時可以減小升程的壓力角");
                ui.end_row();
            }
            if cam == CamKind::Conjugate || ridged {
                let present = plan.as_ref().and_then(|p| match &p.form {
                    Form::Barrel(t) => t.rib.map(|r| r.spacing),
                    _ => p.other_roller().map(|(_, c)| if oscillating { c.to_degrees() } else { c }),
                });
                let (label, unit, range) = if oscillating { (if ridged { "兩滾子夾角 C" } else { "兩臂夾角 C" }, "°", 1.0..=350.0) } else { ("滾子中心距 C", " mm", LENGTH) };
                auto_row(ui, hl, "C", label, &mut f.roller_spacing, unit, range, present, if ridged { "凸脊最薄處約是滾子直徑的 1/4 以上" } else { "兩片凸輪的基圓一樣大" });
            }
        });
    }

    fn motion_ui(&mut self, ui: &mut Ui) {
        self.source_ui(ui);
        if self.draws() { self.points_ui(ui) } else { self.segments_ui(ui) }
        ui.add_space(2.0);
        let hl = &mut self.hl;
        let m = &mut self.spec.motion;
        let wanted = self.plan.as_ref().ok().map(|p| p.peaks.wanted.to_degrees());
        grid(ui, "motion", |ui| {
            let l = ui.label("轉向 (由正面看)");
            mark(hl, "ω", &l);
            ui.horizontal(|ui| {
                for (turn, label) in [(Turn::Ccw, "逆時針"), (Turn::Cw, "順時針")] {
                    let r = ui.radio_value(&mut m.direction, turn, label);
                    mark(hl, "ω", &r);
                }
            });
            ui.end_row();
            field(ui, hl, "ω", "轉速", DragValue::new(&mut m.rpm).range(limits::RPM).speed(1.0).max_decimals(2).suffix(" rpm")).on_hover_text("只用來計算速度、加速度、躍度，不影響形狀");
            ui.end_row();
            auto_row(ui, hl, "", "目標壓力角", &mut m.max_pressure_angle, "°", limits::PRESSURE_ANGLE, wanted, "直動 30°、擺動 45°。自動尺寸會大到壓力角不超過目標");
        });
    }

    fn segments_ui(&mut self, ui: &mut Ui) {
        let unit = self.spec.unit();
        let oscillating = self.spec.oscillating();
        let hl = &mut self.hl;
        let m = &mut self.spec.motion;
        ui.horizontal(|ui| {
            ui.label("從最低位置算起，單位");
            ui.strong(unit);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let mut chosen = None;
                choices(ui, "usual", "常用運動", "常用運動", 92.0, |ui| {
                    for (name, parts) in MOTIONS {
                        if ui.selectable_label(false, name).clicked() {
                            chosen = Some(parts);
                        }
                    }
                });
                if let Some(parts) = chosen {
                    let top = m.segments.iter().map(|s| s.to).fold(0.0, f64::max).max(1.0);
                    let law = m.segments.first().map_or(Law::default(), |s| s.law);
                    m.segments = parts.iter().map(|(angle, up)| Segment { angle: *angle, to: if *up { top } else { 0.0 }, law }).collect();
                }
            });
        });
        let count = m.segments.len();
        let mut removed = None;
        let mut turned = None;
        Grid::new("segments").num_columns(5).spacing([6.0, 4.0]).show(ui, |ui| {
            for title in ["段", "角度", "終點位置", "運動曲線", ""] {
                ui.weak(title);
            }
            ui.end_row();
            let mut before = m.segments.last().map_or(0.0, |s| s.to);
            for (i, s) in m.segments.iter_mut().enumerate() {
                let name = format!("第 {} 段", i + 1);
                ui.label(RichText::new(format!("{}", i + 1)).color(ACCENT).strong());
                let old = s.angle;
                let r = named(ui.add_sized([66.0, 20.0], deg(&mut s.angle, limits::MIN_ANGLE..=359.0, 0.5)), format!("{name}角度"));
                if r.changed() {
                    turned = Some((i, old));
                }
                let r = named(ui.add_sized([84.0, 20.0], number(&mut s.to, 0.0..=limits::MAX_LENGTH, 0.1, if oscillating { "°" } else { " mm" })), format!("{name}終點位置"));
                mark(hl, "S", &r);
                if (s.to - before).abs() < 1e-9 {
                    ui.weak("停歇");
                } else {
                    choices(ui, ("law", i), &format!("{name}運動曲線"), s.law.label_zh(), 122.0, |ui| {
                        for law in Law::ALL {
                            ui.selectable_value(&mut s.law, law, law.label_zh()).on_hover_text(law.hint_zh());
                        }
                    })
                    .on_hover_text(s.law.hint_zh());
                }
                before = s.to;
                let r = ui.add_enabled(count > 2, egui::Button::new(RichText::new("×").size(15.0)).small()).on_hover_text("刪除這一段，角度併入前一段");
                if named(r, format!("刪除{name}")).clicked() {
                    removed = Some(i);
                }
                ui.end_row();
            }
        });
        if let Some((i, old)) = turned {
            balance(&mut m.segments, i, old);
        }
        if let Some(i) = removed {
            let gone = m.segments.remove(i);
            m.segments[i.saturating_sub(1)].angle += gone.angle;
        }
        ui.horizontal(|ui| {
            let r = ui.add_enabled(count < limits::SEGMENTS, egui::Button::new("＋ 加一段").small()).on_hover_text("把最後一段分成兩半");
            if r.clicked()
                && let Some(last) = m.segments.last_mut()
            {
                last.angle = round_to(0.5 * last.angle, 1e-6);
                let new = last.clone();
                m.segments.push(new);
            }
            let sum: f64 = m.segments.iter().map(|s| s.angle).sum();
            if (sum - 360.0).abs() < 1e-6 {
                ui.weak("合計 360°");
            } else {
                ui.colored_label(ERR, format!("合計 {}°，必須是 360°", plain(sum, 3)));
                let last = m.segments.last_mut().expect("there are segments");
                let angle = last.angle + 360.0 - sum;
                if angle >= limits::MIN_ANGLE && ui.small_button("調整最後一段").clicked() {
                    last.angle = round_to(angle, 1e-6);
                }
            }
        });
    }

    fn body_ui(&mut self, ui: &mut Ui) {
        let plan = self.plan.as_ref().ok().cloned();
        let plan = plan.as_deref();
        let hl = &mut self.hl;
        let cam = self.spec.cam;
        let b = &mut self.spec.body;
        let dims = plan.map(|p| p.dims);
        let ridged = b.conjugate && b.conjugate_form == ConjugateForm::Ridge;
        let groove = plan.and_then(|p| match &p.form {
            Form::Disc { groove: Some(g), .. } => Some([2.0 * g.outer, g.depth]),
            Form::Disc { ridge: Some(r), .. } => Some([2.0 * r.outer, r.height]),
            Form::Barrel(t) => Some([2.0 * t.outer, t.outer - t.floor]),
            _ => None,
        });
        grid(ui, "body", |ui| {
            if cam == CamKind::Barrel {
                auto_row(ui, hl, "D", "圓柱外徑 D", &mut b.outer_diameter, " mm", LENGTH, groove.map(|g| g[0]), "依目標壓力角、曲率和軸孔，取最小的尺寸");
                auto_row(ui, hl, "LB", "圓柱長度 L", &mut b.length, " mm", LENGTH, dims.map(|d| d.length), "行程加上溝槽寬度與兩側的厚度");
            } else {
                auto_row(ui, hl, "Db", "基圓直徑 Db", &mut b.base_diameter, " mm", LENGTH, dims.map(|d| 2.0 * d.base), "依目標壓力角、曲率和軸孔，取最小的尺寸");
                field(ui, hl, "t", if cam == CamKind::Conjugate { "每片厚度 t" } else { "厚度 t" }, mm(&mut b.thickness, LENGTH, 0.1));
                ui.end_row();
            }
            if cam == CamKind::Conjugate {
                let gap = plan.and_then(|p| if let Form::Disc { second: Some(c), .. } = &p.form { Some(c.gap) } else { None });
                auto_row(ui, hl, "g", "兩片間距 g", &mut b.gap, " mm", LENGTH, gap, "厚度的 0.3 倍，至少 2 mm");
            }
            if cam == CamKind::Groove {
                auto_row(ui, hl, "D", "圓盤外徑 D", &mut b.outer_diameter, " mm", LENGTH, groove.map(|g| g[0]), if ridged { "凸脊外側再加上邊緣" } else { "溝槽外側再加上邊緣" });
            }
            if matches!(cam, CamKind::Groove | CamKind::Barrel) {
                auto_row(ui, hl, "dg", if ridged { "凸脊高度 h" } else { "溝槽深度 dg" }, &mut b.groove_depth, " mm", LENGTH, groove.map(|g| g[1]), "依滾子直徑和本體的厚度");
            }
            if cam != CamKind::Plate {
                let (label, hint) = if cam == CamKind::Conjugate {
                    ("滾子間隙", "由第二片凸輪 (B) 扣除。實際的組裝常用 0，再用偏心軸銷調整")
                } else if ridged {
                    ("滾子間隙", "由滾子 B 接觸的一側扣除。實際的組裝常用 0，再用偏心軸銷調整")
                } else {
                    ("溝槽間隙", if b.conjugate { "兩個滾子的間隙合計。共軛型式常用 0，再用偏心軸銷調整" } else { "溝槽比滾子寬多少" })
                };
                field(ui, hl, "dg", label, mm(&mut b.clearance, limits::CLEARANCE, 0.005)).on_hover_text(hint);
                ui.end_row();
            }
        });
        ui.add_space(4.0);
        self.bore_ui(ui);
        self.hubs_ui(ui, plan);
        if cam != CamKind::Barrel {
            self.bolts_ui(ui, plan);
        }
    }

    fn bore_ui(&mut self, ui: &mut Ui) {
        let hl = &mut self.hl;
        let b = &mut self.spec.bore;
        let r = ui.checkbox(&mut b.enabled, RichText::new("軸孔").strong());
        mark(hl, "B", &r);
        if !b.enabled {
            return;
        }
        ui.indent("bore", |ui| {
            grid(ui, "bore", |ui| {
                ui.label("形狀");
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 6.0;
                    for shape in BoreShape::ALL {
                        let r = ui.radio_value(&mut b.shape, shape, shape.label_zh());
                        mark(hl, "B", &r);
                    }
                });
                ui.end_row();
                let round = matches!(b.shape, BoreShape::Round | BoreShape::Keyway);
                field(ui, hl, "B", if round { "孔徑 B" } else { "對邊寬 B" }, mm(&mut b.size, LENGTH, 0.05));
                ui.end_row();
                if b.shape == BoreShape::Keyway {
                    let (width, depth) = standard_key(b.size);
                    auto_row(ui, hl, "B", "鍵槽寬", &mut b.key_width, " mm", LENGTH, Some(width), "DIN 6885 / JIS B 1301");
                    auto_row(ui, hl, "B", "鍵槽深", &mut b.key_depth, " mm", LENGTH, Some(depth), "超出孔徑的深度 t2，DIN 6885 / JIS B 1301");
                }
                if b.shape != BoreShape::Round {
                    field(ui, hl, "B", "孔的方向", deg(&mut b.angle, -360.0..=360.0, 0.5)).on_hover_text("從凸輪角度 0° 時從動件的方向，逆時針量");
                    ui.end_row();
                }
            });
        });
    }

    fn hubs_ui(&mut self, ui: &mut Ui, plan: Option<&Plan>) {
        let hl = &mut self.hl;
        // a hub that has just been switched on is larger than the bore
        let inside = plan.and_then(|p| p.bore).map_or(0.0, |b| b.reach());
        let s = &mut self.spec;
        for (hub, name, [d, l]) in [(&mut s.hub_right, "正面輪轂", ["D2", "H2"]), (&mut s.hub_left, "背面輪轂", ["D1", "H1"])] {
            let r = ui.checkbox(&mut hub.enabled, RichText::new(name).strong());
            mark(hl, d, &r);
            if r.changed() && hub.enabled && 0.5 * hub.diameter < 1.2 * inside {
                hub.diameter = round_to(3.2 * inside, 1.0);
            }
            if hub.enabled {
                ui.indent(name, |ui| {
                    ui.horizontal(|ui| {
                        let r = field(ui, hl, d, &format!("直徑 {d}"), mm(&mut hub.diameter, LENGTH, 0.1));
                        named(r, format!("{name}直徑"));
                        ui.add_space(8.0);
                        let r = field(ui, hl, l, &format!("長度 {l}"), mm(&mut hub.length, LENGTH, 0.1));
                        named(r, format!("{name}長度"));
                    });
                });
            }
        }
    }

    fn bolts_ui(&mut self, ui: &mut Ui, plan: Option<&Plan>) {
        let hl = &mut self.hl;
        let b = &mut self.spec.bolts;
        let r = ui.checkbox(&mut b.enabled, RichText::new("螺絲孔").strong()).on_hover_text("環繞軸孔的貫穿孔");
        mark(hl, "dh", &r);
        if !b.enabled {
            return;
        }
        ui.indent("bolts", |ui| {
            ui.horizontal(|ui| {
                field(ui, hl, "dh", "孔數", DragValue::new(&mut b.count).range(limits::BOLTS).speed(0.05));
                ui.add_space(8.0);
                field(ui, hl, "dh", "孔徑 dh", mm(&mut b.diameter, LENGTH, 0.05)).on_hover_text("例如 M4 螺絲用 4.5 mm");
            });
            grid(ui, "bolts", |ui| {
                let present = plan.and_then(|p| p.bolts.as_ref()).map(|b| 2.0 * b.circle);
                auto_row(ui, hl, "Dh", "節圓直徑 Dh", &mut b.circle_diameter, " mm", LENGTH, present, "在軸孔 (或輪轂) 和輪廓之間");
                field(ui, hl, "dh", "第一孔方向", deg(&mut b.angle, -360.0..=360.0, 0.5)).on_hover_text("從凸輪角度 0° 時從動件的方向，逆時針量");
                ui.end_row();
            });
        });
    }

    fn export_ui(&mut self, ui: &mut Ui) {
        section(ui, "⑤", "輸出檔案");
        ui.horizontal(|ui| {
            for (format, label, hint) in [
                (Format::Step, "STEP", "精確曲面實體，給 CAD / CAM 使用"),
                (Format::Stl, "STL", "三角網格，給 3D 列印使用"),
                (Format::Dxf, "DXF", "2D 輪廓 (相切圓弧)，給雷射或線切割使用；圓柱凸輪是溝槽展開圖"),
                (Format::Csv, "CSV", "每 1° 的位置、速度、加速度、壓力角和輪廓座標"),
            ] {
                ui.radio_value(&mut self.fmt, format, label).on_hover_text(hint);
            }
            if matches!(self.fmt, Format::Step | Format::Stl) {
                ui.checkbox(&mut self.with_follower, "含從動件").on_hover_text("一起輸出滾子與推桿 (或搖臂)，位置是凸輪角度 0°");
            }
        });
        if self.fmt == Format::Stl {
            ui.horizontal(|ui| {
                let l = ui.label("網格精度");
                ui.checkbox(&mut self.tol_auto, "自動");
                if self.tol_auto {
                    self.tol = self.plan.as_ref().ok().and_then(|p| mesh_tolerance(p, None).ok()).unwrap_or(self.tol);
                    ui.weak(format!("{} mm", plain(self.tol, 4)));
                } else {
                    ui.add(DragValue::new(&mut self.tol).range(0.001..=1.0).speed(0.0005).max_decimals(4).suffix(" mm")).labelled_by(l.id);
                }
            })
            .response
            .on_hover_text("網格與真實曲面的最大弦高誤差；數值越小檔案越大");
        }
        if self.fmt == Format::Dxf && self.spec.cam == CamKind::Conjugate {
            ui.colored_label(WARN, "兩片凸輪並排輸出，圖層 PROFILE 是 A、PROFILE_B 是 B");
        }
        ui.add_space(4.0);
        let blocked = self.export_blocked();
        let label = format!("匯出 {}…", self.fmt.ext().to_uppercase());
        let fill = if blocked.is_none() { ACCENT } else { Color32::from_gray(150) };
        let button = egui::Button::new(RichText::new(label).size(16.0).strong().color(Color32::WHITE)).fill(fill);
        let size = vec2(ui.available_width(), 36.0);
        let r = ui.add_enabled_ui(blocked.is_none(), |ui| ui.add_sized(size, button)).inner;
        if r.on_disabled_hover_text(blocked.unwrap_or_default()).clicked() {
            self.export();
        }
        ui.add_space(6.0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Whoever enters the angles from the first to the last never gets a wrong sum on the way.
    #[test]
    fn the_angles_add_up() {
        let mut segments = Motion::default().segments;
        for (i, angle) in [90.0, 100.0, 80.0].into_iter().enumerate() {
            let before = std::mem::replace(&mut segments[i].angle, angle);
            balance(&mut segments, i, before);
            assert_eq!(segments.iter().map(|s| s.angle).sum::<f64>(), 360.0);
        }
        assert_eq!(segments.iter().map(|s| s.angle).collect::<Vec<_>>(), [90.0, 100.0, 80.0, 90.0]);
        let before = std::mem::replace(&mut segments[3].angle, 100.0);
        balance(&mut segments, 3, before);
        assert_eq!(segments[2].angle, 70.0);
    }
}
