//! 3D preview widget: the software renderer drawn into an egui texture, with orbit / pan / zoom.

use crate::geom::Placement;
use crate::render::{dot, render, Camera, Pose, Scene, View};
use eframe::egui::{self, Color32, ColorImage, Pos2, Rect, Sense, TextureHandle, TextureOptions, Vec2};
use std::time::{Duration, Instant};

#[derive(Clone, PartialEq)]
struct RenderKey {
    w: usize,
    h: usize,
    cam: Camera,
    edges: bool,
    follower: bool,
    /// Angle of the cam.
    angle: f64,
    ss: u32,
    scene: u64,
    dark: bool,
}

pub struct View3D {
    cam: Camera,
    pub show_edges: bool,
    pub show_follower: bool,
    /// Keep the model fitted to the view until the user zooms or pans.
    auto_fit: bool,
    fitted_size: Vec2,
    scene: Option<Scene>,
    scene_gen: u64,
    fitted_gen: u64,
    tex: Option<TextureHandle>,
    rendered: Option<RenderKey>,
    /// Duration of the last full quality picture.
    full_cost: Duration,
}

impl Default for View3D {
    fn default() -> Self {
        View3D {
            cam: Camera::default(),
            show_edges: true,
            show_follower: true,
            auto_fit: true,
            fitted_size: Vec2::ZERO,
            scene: None,
            scene_gen: 0,
            fitted_gen: 0,
            tex: None,
            rendered: None,
            full_cost: Duration::ZERO,
        }
    }
}

impl View3D {
    pub fn set_scene(&mut self, scene: Scene, reset_camera: bool) {
        self.scene = Some(scene);
        self.scene_gen += 1;
        if reset_camera {
            self.look(View::Iso);
        }
    }

    /// Draws the picture again: it was in the memory of a window that does not exist any more.
    pub fn forget_picture(&mut self) {
        (self.tex, self.rendered) = (None, None);
    }

    /// Turn to a view direction and fit the model.
    pub fn look(&mut self, view: View) {
        let Some(scene) = &self.scene else { return };
        self.cam = scene.camera(view);
        self.auto_fit = true;
        self.fitted_gen = 0;
    }

    pub fn scene(&self) -> Option<&Scene> {
        self.scene.as_ref()
    }

    /// Fits the model again if the user has not zoomed or moved it.
    pub fn refit(&mut self) {
        self.fitted_gen = 0;
    }

    /// Draws the view in the given size and handles orbit / pan / zoom. `places`: of the parts when the cam has turned by `angle`;
    /// `moving`: the next picture follows at once.
    pub fn ui(&mut self, ui: &mut egui::Ui, size: Vec2, angle: f64, places: Vec<Placement>, moving: bool) -> egui::Response {
        let size = size.max(Vec2::splat(64.0));
        let (rect, resp) = ui.allocate_exact_size(size, Sense::click_and_drag());
        if let Some(scene) = &self.scene {
            if self.auto_fit && (self.fitted_gen != self.scene_gen || self.fitted_size != size) {
                self.cam = scene.fitted(self.cam, size.x, size.y, self.show_follower);
                self.fitted_gen = self.scene_gen;
                self.fitted_size = size;
            }
        }
        let radius = self.scene.as_ref().map(|s| s.radius).unwrap_or(1.0);
        let s_log = self.cam.zoom * rect.width().min(rect.height()) / (2.2 * radius);
        let mut interacting = moving;
        if resp.dragged_by(egui::PointerButton::Primary) {
            let d = resp.drag_delta();
            self.cam.yaw -= d.x * 0.008;
            self.cam.pitch = (self.cam.pitch + d.y * 0.008).clamp(-std::f32::consts::FRAC_PI_2, std::f32::consts::FRAC_PI_2);
            interacting = true;
        }
        if resp.dragged_by(egui::PointerButton::Secondary) || resp.dragged_by(egui::PointerButton::Middle) {
            let d = resp.drag_delta();
            self.cam.pan[0] -= d.x / s_log;
            self.cam.pan[1] += d.y / s_log;
            self.auto_fit = false;
            interacting = true;
        }
        if resp.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll != 0.0 {
                let old = self.cam.zoom;
                let new = (old * (scroll * 0.0025).exp()).clamp(0.05, 200.0);
                // keep the point under the cursor fixed
                if let Some(m) = resp.hover_pos() {
                    let c = rect.center();
                    let s_old = s_log;
                    let s_new = s_log * new / old;
                    let q = [self.cam.pan[0] + (m.x - c.x) / s_old, self.cam.pan[1] - (m.y - c.y) / s_old];
                    self.cam.pan = [q[0] - (m.x - c.x) / s_new, q[1] + (m.y - c.y) / s_new];
                }
                self.cam.zoom = new;
                self.auto_fit = false;
                interacting = true;
            }
        }
        if resp.double_clicked() {
            self.look(View::Iso);
            ui.ctx().request_repaint();
        }

        let painter = ui.painter_at(rect);
        let dark = ui.visuals().dark_mode;
        if let Some(scene) = &self.scene {
            let ppp = ui.ctx().pixels_per_point();
            // drop the antialiasing while moving only if the full picture is slow
            let ss: u32 = if interacting && self.full_cost > Duration::from_millis(22) { 1 } else { 2 };
            let w = ((rect.width() * ppp * ss as f32).round() as usize).max(8);
            let h = ((rect.height() * ppp * ss as f32).round() as usize).max(8);
            let key = RenderKey { w, h, cam: self.cam, edges: self.show_edges, follower: self.show_follower, angle, ss, scene: self.scene_gen, dark };
            if self.rendered.as_ref() != Some(&key) {
                let t0 = Instant::now();
                let pose = Pose { places, follower: self.show_follower };
                let px = render(scene, &pose, &self.cam, w, h, ss as f32, self.show_edges, dark);
                let img = ColorImage::new([w, h], px.into_iter().map(|p| Color32::from_rgb(p[0], p[1], p[2])).collect());
                match &mut self.tex {
                    Some(t) => t.set(img, TextureOptions::LINEAR),
                    None => self.tex = Some(ui.ctx().load_texture("view3d", img, TextureOptions::LINEAR)),
                }
                self.rendered = Some(key);
                if ss == 2 {
                    self.full_cost = t0.elapsed();
                } else {
                    ui.ctx().request_repaint_after(Duration::from_millis(120));
                }
            }
            if let Some(t) = &self.tex {
                painter.image(t.id(), rect, Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)), Color32::WHITE);
            }
            self.draw_axes(&painter, rect, dark);
        } else {
            painter.rect_filled(rect, 0.0, ui.visuals().extreme_bg_color);
        }
        resp
    }

    fn draw_axes(&self, painter: &egui::Painter, rect: Rect, dark: bool) {
        let (right, up, _) = self.cam.basis();
        let o = Pos2::new(rect.left() + 46.0, rect.bottom() - 44.0);
        let axes = [
            ([1.0, 0.0, 0.0], "X", Color32::from_rgb(214, 60, 60)),
            ([0.0, 1.0, 0.0], "Y", Color32::from_rgb(60, 160, 70)),
            ([0.0, 0.0, 1.0], "Z", Color32::from_rgb(60, 100, 220)),
        ];
        for (a, name, col) in axes {
            let v = Vec2::new(dot(a, right), -dot(a, up)) * 26.0;
            painter.line_segment([o, o + v], egui::Stroke::new(2.0_f32, col));
            painter.text(
                o + v + v.normalized() * 11.0,
                egui::Align2::CENTER_CENTER,
                name,
                egui::FontId::proportional(11.0),
                if dark { Color32::WHITE } else { col },
            );
        }
    }
}
