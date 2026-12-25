//! Graphical user interface (egui): cam types with illustrations, parameter editor, 3D preview with the turning cam, dimensioned
//! drawing, motion charts and export.

mod charts;
mod diagram;
mod editor;
pub(crate) mod page;
mod sheet;
mod view3d;
mod window;

use crate::agent;
use crate::model::{Content, Format, Model, Output};
use crate::params::*;
use crate::plan::{unless_stopped, Form, Plan};
use crate::render::{encode_png, Scene, View};
use eframe::egui::{self, vec2, Align2, Color32, FontData, FontFamily, FontId, RichText, Stroke};
use sheet::{Art, Sheet};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc, OnceLock};
use std::time::{Duration, Instant};
use view3d::View3D;

pub use window::run;

/// Start-up options.
#[derive(Default)]
pub struct Options {
    /// Spec to open (default: a plate cam).
    pub spec: Option<CamSpec>,
    /// Save a picture of the window to this PNG file once the model is shown, then quit.
    pub screenshot: Option<PathBuf>,
}

/// What a job in the background has finished, and how many seconds it took.
enum Done {
    /// The dimensions for a version of the parameters.
    Plan { version: u64, result: Result<Arc<Plan>, String> },
    /// The model of a version of the parameters, with its picture.
    Model { version: u64, result: Result<(Arc<Model>, Scene), String>, seconds: f64 },
    File { result: Result<PathBuf, String>, seconds: f64 },
}

/// Runs `job` in the background and sends what it returns.
fn spawn(ctx: &egui::Context, tx: &mpsc::Sender<Done>, job: impl FnOnce() -> Done + Send + 'static) {
    let (tx, ctx) = (tx.clone(), ctx.clone());
    std::thread::spawn(move || {
        let _ = tx.send(job());
        ctx.request_repaint();
    });
}

/// The result of `f` and its duration in seconds. A defect of the program is reported instead of leaving the window waiting forever.
fn timed<T>(f: impl FnOnce() -> Result<T, String>) -> (Result<T, String>, f64) {
    let t0 = Instant::now();
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(f));
    (result.unwrap_or_else(|_| Err("內部錯誤 (internal error)".into())), t0.elapsed().as_secs_f64())
}

/// How long the window waits for dimensions. Almost all of them are ready by then, so that nothing flickers; the others follow.
const PATIENCE: Duration = Duration::from_millis(40);

/// What waits for an answer, because it throws away parameters that have not been saved.
#[derive(Clone, Copy, PartialEq)]
enum Step {
    Close,
    Open,
    Reset,
}

/// Seconds that a turn takes in the animation.
const TURN_SECONDS: f64 = 6.0;

const ACCENT: Color32 = Color32::from_rgb(25, 105, 200);
const WARN: Color32 = Color32::from_rgb(176, 110, 0);
const ERR: Color32 = Color32::from_rgb(200, 30, 30);
const OK: Color32 = Color32::from_rgb(20, 130, 60);

pub struct App {
    ctx: egui::Context,
    spec: CamSpec,
    /// Last edited parameters of every kind, so switching between them keeps the settings.
    stash: Vec<Option<CamSpec>>,
    /// Last motion of the kinds that turn, of those with half a turn, and of indexing cams.
    motions: [Option<Motion>; 3],
    /// The last cam with a shaft, and the last one with holes for bolts.
    shaft: Option<CamSpec>,
    bolts: Option<Bolts>,
    /// Kinds whose parameters the user has changed since they were saved or opened.
    edited: Vec<bool>,
    /// The parameters have been replaced as a whole in this frame.
    replaced: bool,
    /// Question about them that is on screen.
    asked: Option<Step>,
    /// The user wants to close the window without saving them.
    careless: bool,
    /// Dimensions of the current parameters; while they are calculated, those from before.
    plan: Result<Arc<Plan>, String>,
    /// Stops the calculation of the dimensions in the background.
    planning: Option<Arc<AtomicBool>>,
    /// Drawing of the current cam, or of the last valid one.
    sheet: Option<Sheet>,
    version: u64,
    /// The version for which a build was started, or which does not need one.
    requested: u64,
    building: bool,
    changed_at: Option<Instant>,
    model: Option<Arc<Model>>,
    model_gen: u64,
    build_err: Option<String>,
    build_secs: f64,
    /// A file is being written.
    exporting: bool,
    /// The window gets closed when it is finished.
    leaving: bool,
    tx: mpsc::Sender<Done>,
    rx: mpsc::Receiver<Done>,
    view: View3D,
    /// What the camera looks at. Other cams and followers have another size and place.
    looked_at: Option<(CamKind, bool)>,
    art: Vec<Art>,
    /// Which charts are shown.
    show_forces: bool,
    /// Angle by which the cam has turned [deg].
    angle: f64,
    playing: bool,
    /// What the next file contains.
    out: Output,
    tol_auto: bool,
    tol: f64,
    /// Editor for drawn motions.
    draw: diagram::Editor,
    /// Symbol in the drawing of the input under the pointer.
    hl: editor::Hl,
    status: String,
    status_err: bool,
    /// The dialog about AI agents is open.
    agent_help: bool,
    screenshot: Option<PathBuf>,
    /// Whether the picture of the window could be saved, as soon as this is known.
    shot: Option<Result<(), String>>,
    settled_frames: u32,
}

/// Fonts for Traditional Chinese in the order of preference.
const FONTS: [&str; 7] = [
    "msjh.ttc",
    "msyh.ttc",
    "mingliu.ttc",
    "kaiu.ttf",
    "/System/Library/Fonts/PingFang.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc",
];

/// The fonts of egui have no Chinese characters: one of the system comes first.
fn fonts() -> egui::FontDefinitions {
    static SYSTEM: OnceLock<Option<Arc<FontData>>> = OnceLock::new();
    let system = SYSTEM.get_or_init(|| {
        let folder = PathBuf::from(std::env::var_os("WINDIR").unwrap_or("C:\\Windows".into())).join("Fonts");
        // an absolute path replaces the folder
        FONTS.iter().find_map(|name| std::fs::read(folder.join(name)).ok()).map(|data| Arc::new(FontData::from_owned(data)))
    });
    let mut fonts = egui::FontDefinitions::default();
    if let Some(font) = system {
        fonts.font_data.insert("system".into(), font.clone());
        fonts.families.entry(FontFamily::Proportional).or_default().insert(0, "system".into());
        fonts.families.entry(FontFamily::Monospace).or_default().push("system".into());
    }
    fonts
}

/// Parameters a kind starts with.
fn start(kind: CamKind) -> CamSpec {
    match kind {
        CamKind::Plate => Example::PlateRoller,
        CamKind::Conjugate => Example::Conjugate,
        CamKind::Constant => Example::ConstantBreadth,
        CamKind::Linear => Example::Linear,
        CamKind::Groove => Example::Groove,
        CamKind::Barrel => Example::Barrel,
        CamKind::End => Example::End,
        CamKind::Cone => Example::Cone,
        CamKind::Sphere => Example::Sphere,
        CamKind::Index => Example::IndexCylindrical,
    }
    .spec()
}

fn index(kind: CamKind) -> usize {
    CamKind::ALL.iter().position(|k| *k == kind).unwrap()
}

/// Name for new files.
fn file_name(kind: CamKind) -> String {
    format!("{}_cam", kind.name())
}

impl App {
    pub fn new(ctx: &egui::Context, opts: Options) -> Self {
        let mut app = App::closed(opts);
        app.attach(ctx);
        app
    }

    /// Everything but a window.
    fn closed(opts: Options) -> Self {
        let (tx, rx) = mpsc::channel();
        let mut app = App {
            ctx: egui::Context::default(),
            spec: CamSpec::default(),
            stash: vec![None; CamKind::ALL.len()],
            motions: Default::default(),
            shaft: None,
            bolts: None,
            edited: vec![false; CamKind::ALL.len()],
            replaced: false,
            asked: None,
            careless: false,
            plan: Err(String::new()),
            planning: None,
            sheet: None,
            version: 0,
            requested: 0,
            building: false,
            changed_at: None,
            model: None,
            model_gen: 0,
            build_err: None,
            build_secs: 0.0,
            exporting: false,
            leaving: false,
            tx,
            rx,
            view: View3D::default(),
            looked_at: None,
            art: CamKind::ALL.map(|k| Art::new(&start(k))).into(),
            show_forces: false,
            angle: 0.0,
            playing: false,
            out: Output::new(Format::Step),
            tol_auto: true,
            tol: 0.02,
            draw: diagram::Editor::default(),
            hl: None,
            status: "就緒。選擇凸輪類型並設定運動，完成後按「匯出」。".into(),
            status_err: false,
            agent_help: false,
            screenshot: opts.screenshot,
            shot: None,
            settled_frames: 0,
        };
        app.set_spec(opts.spec.unwrap_or_default());
        app
    }

    /// Goes on in the window of `ctx`.
    fn attach(&mut self, ctx: &egui::Context) {
        ctx.set_theme(egui::Theme::Light);
        ctx.set_fonts(fonts());
        self.ctx = ctx.clone();
        self.view.forget_picture();
        self.settled_frames = 0;
    }

    pub fn spec(&self) -> &CamSpec {
        &self.spec
    }

    pub fn set_spec(&mut self, spec: CamSpec) {
        self.draw.forget();
        self.spec = spec;
        self.replaced = true;
        self.on_change();
    }

    /// Angle by which the cam has turned [deg].
    pub fn angle(&self) -> f64 {
        self.angle
    }

    /// True when nothing is left to do: the model (or the error) for the current parameters is on screen and all files are written.
    pub fn settled(&self) -> bool {
        self.planning.is_none() && !self.building && !self.exporting && self.requested == self.version
    }

    /// Error message for the current parameters, if any.
    pub fn error(&self) -> Option<&str> {
        self.plan.as_ref().err().filter(|_| self.planning.is_none()).or(self.build_err.as_ref()).map(String::as_str)
    }

    fn tolerance(&self) -> Option<f64> {
        if self.tol_auto { None } else { Some(self.tol) }
    }

    fn on_change(&mut self) {
        self.version += 1;
        self.build_err = None;
        self.changed_at = Some(Instant::now());
        match &self.planning {
            // the next calculation starts when this one has given up
            Some(stop) => stop.store(true, Ordering::Relaxed),
            None => {
                self.start_plan();
                let until = Instant::now() + PATIENCE;
                while self.planning.is_some()
                    && let Ok(done) = self.rx.recv_timeout(until.saturating_duration_since(Instant::now()))
                {
                    self.take(done);
                }
            }
        }
    }

    /// Calculates the dimensions for the current parameters in the background.
    fn start_plan(&mut self) {
        let (version, spec, stop) = (self.version, self.spec.clone(), Arc::new(AtomicBool::new(false)));
        self.planning = Some(stop.clone());
        spawn(&self.ctx, &self.tx, move || Done::Plan { version, result: timed(|| unless_stopped(&stop, || Plan::new(&spec)).map(Arc::new)).0 });
    }

    fn model_current(&self) -> Option<&Arc<Model>> {
        self.model.as_ref().filter(|_| self.model_gen == self.version && self.build_err.is_none())
    }

    fn poll(&mut self) {
        while let Ok(done) = self.rx.try_recv() {
            self.take(done);
        }
    }

    fn take(&mut self, done: Done) {
        match done {
            Done::Plan { version, result } => {
                self.planning = None;
                if version != self.version {
                    return self.start_plan();
                }
                self.plan = result;
                if let Ok(plan) = &self.plan {
                    self.sheet = Some(Sheet::new(plan.clone()));
                }
            }
            Done::Model { version, result, seconds } => {
                self.building = false;
                if version == self.version {
                    self.show(result, seconds);
                }
            }
            Done::File { result, seconds } => {
                self.exporting = false;
                match result {
                    Ok(file) => self.set_status(format!("已匯出 {} ({seconds:.1} s)", file.display()), false),
                    Err(e) => {
                        self.leaving = false;
                        self.set_status(format!("匯出失敗: {e}"), true);
                    }
                }
            }
        }
    }

    /// Takes over the finished model of the current parameters.
    fn show(&mut self, result: Result<(Arc<Model>, Scene), String>, seconds: f64) {
        self.model_gen = self.version;
        match result {
            Ok((model, scene)) => {
                let what = Some((model.plan.spec.cam, model.plan.spec.oscillating()));
                self.view.set_scene(scene, self.looked_at != what);
                self.looked_at = what;
                self.build_secs = seconds;
                self.model = Some(model);
            }
            Err(e) => self.build_err = Some(e),
        }
    }

    fn schedule(&mut self) {
        if self.building || self.planning.is_some() || self.requested == self.version {
            return;
        }
        if self.plan.is_err() {
            // the error is shown instead
            self.requested = self.version;
            return;
        }
        let Some(t) = self.changed_at else { return };
        let wait = Duration::from_millis(220).saturating_sub(t.elapsed());
        if wait.is_zero() {
            self.build();
        } else {
            self.ctx.request_repaint_after(wait);
        }
    }

    /// Builds the model of the current parameters in the background.
    fn build(&mut self) {
        let Ok(plan) = self.plan.clone() else { return };
        let (version, tolerance) = (self.version, self.tolerance());
        self.requested = version;
        self.building = true;
        spawn(&self.ctx, &self.tx, move || {
            let (result, seconds) = timed(|| {
                let model = Model::build(plan, tolerance)?;
                let scene = Scene::from_model(&model);
                Ok((Arc::new(model), scene))
            });
            Done::Model { version, result, seconds }
        });
    }

    /// The motion, the bore, the hubs and the roller stay the same as far as they are possible.
    fn switch_kind(&mut self, kind: CamKind) {
        let from = self.spec.cam;
        if from == kind {
            return;
        }
        let mut new = self.stash[index(kind)].take().unwrap_or_else(|| start(kind));
        let old = self.spec.clone();
        // motions over half a turn and those of a turret mean something else
        let group = |k: CamKind| match k {
            CamKind::Constant => 1,
            CamKind::Index => 2,
            _ => 0,
        };
        self.motions[group(from)] = Some(old.motion.clone());
        if let Some(motion) = &self.motions[group(kind)] {
            new.motion = motion.clone();
        }
        let m = &mut new.motion;
        (m.source, m.direction, m.rpm, m.max_pressure_angle) = (old.motion.source, old.motion.direction, old.motion.rpm, old.motion.max_pressure_angle);
        if m.source == MotionSource::Diagram && m.diagram.points.is_empty() {
            m.diagram = diagram::from_segments(&m.segments, kind.cycle());
        }
        if kind.cycle() == Cycle::Turn && m.segments.iter().all(|s| s.to > 1e-9) {
            // that of a cam that slides need not come back
            m.segments.last_mut().expect("there are segments").to = 0.0;
        }
        if new.oscillating() != old.oscillating() || group(from) != group(kind) {
            // the wanted pressure angle belongs to the movement
            new.motion.max_pressure_angle = 0.0;
        }
        if from != CamKind::Linear {
            self.shaft = Some(old.clone());
        }
        let bolted = |k: CamKind| k != CamKind::Linear && (!k.is_spatial() || k == CamKind::End);
        if bolted(from) {
            self.bolts = Some(old.bolts.clone());
        }
        if let Some(s) = self.shaft.as_ref().filter(|_| kind != CamKind::Linear) {
            (new.bore, new.hub_left, new.hub_right) = (s.bore.clone(), s.hub_left.clone(), s.hub_right.clone());
        }
        if let Some(b) = self.bolts.as_ref().filter(|_| bolted(kind)) {
            new.bolts = b.clone();
        }
        new.follower.roller_diameter = old.follower.roller_diameter;
        new.load = old.load.clone();
        self.stash[index(from)] = Some(old);
        self.spec = new;
    }

    fn set_status(&mut self, msg: impl Into<String>, err: bool) {
        self.status = msg.into();
        self.status_err = err;
    }

    // ---------------------------------------------------------------- files

    /// Kinds with parameters that would be lost.
    fn unsaved(&self) -> Vec<&'static str> {
        CamKind::ALL.iter().zip(&self.edited).filter(|(_, e)| **e).map(|(k, _)| k.label_zh()).collect()
    }

    /// Opens a file or resets the parameters, or asks first if the current ones have not been saved.
    fn replace(&mut self, step: Step) {
        if self.edited[index(self.spec.cam)] { self.asked = Some(step) } else { self.go_on(step) }
    }

    /// What the user has decided to do.
    fn go_on(&mut self, step: Step) {
        self.asked = None;
        match step {
            Step::Open => self.load_spec(),
            Step::Reset => {
                let kind = self.spec.cam;
                self.set_spec(start(kind));
                self.edited[index(kind)] = false;
                self.set_status(format!("{}已恢復為預設範例", kind.label_zh()), false);
            }
            Step::Close => {
                self.careless = true;
                self.ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            }
        }
    }

    /// Asks whether parameters are to be saved.
    fn question(&mut self, ctx: &egui::Context) {
        let Some(step) = self.asked else { return };
        let current = self.spec.cam;
        let kinds = if step == Step::Close { self.unsaved() } else { vec![current.label_zh()] };
        let frame = egui::Frame::popup(&ctx.global_style()).inner_margin(18);
        let r = egui::Modal::new(egui::Id::new("unsaved")).frame(frame).show(ctx, |ui| {
            ui.set_width(430.0);
            ui.label(RichText::new("設定還沒有儲存").size(18.0).strong());
            ui.add_space(4.0);
            let what = match step {
                Step::Close => "關閉視窗後，修改過的設定會消失",
                Step::Open => "開啟別的參數檔後，目前的設定會被取代",
                Step::Reset => "重設後，目前的設定會恢復為預設範例",
            };
            ui.label(format!("{}：{what}。", kinds.join("、")));
            if step == Step::Close && kinds.len() > 1 {
                ui.label("「儲存參數」一次儲存一種，會依序詢問每一種的檔名。");
            }
            ui.add_space(12.0);
            ui.horizontal(|ui| {
                let save = ui.button(RichText::new("儲存參數…").strong()).clicked();
                let go = ui.button(match step {
                    Step::Close => "不儲存，直接關閉",
                    Step::Open => "不儲存，開啟檔案",
                    Step::Reset => "不儲存，直接重設",
                });
                (save, go.clicked(), ui.button("取消").clicked())
            })
            .inner
        });
        let (save, go, cancel) = r.inner;
        if save {
            // the first one of several kinds stays asked about
            self.asked = None;
            if !self.edited[index(current)]
                && let Some(kind) = CamKind::ALL.into_iter().find(|k| self.edited[index(*k)])
            {
                self.switch_to_stashed(kind);
            }
            if self.save_spec() {
                if step == Step::Close && !self.unsaved().is_empty() { self.asked = Some(step) } else { self.go_on(step) }
            }
        } else if go {
            self.go_on(step);
        } else if cancel || r.should_close() {
            self.asked = None;
        }
    }

    /// Shows the parameters of another kind as they were left.
    fn switch_to_stashed(&mut self, kind: CamKind) {
        if let Some(spec) = self.stash[index(kind)].take() {
            self.stash[index(self.spec.cam)] = Some(self.spec.clone());
            self.set_spec(spec);
        }
    }

    fn load_spec(&mut self) {
        let Some(p) = rfd::FileDialog::new().set_title("開啟參數檔").add_filter("凸輪參數 JSON", &["json"]).pick_file() else {
            return;
        };
        match agent::read_spec(&p) {
            Ok(s) => {
                self.edited[index(s.cam)] = false;
                self.set_spec(s);
                self.set_status(format!("已載入 {}", p.display()), false);
            }
            Err(e) => self.set_status(format!("無法讀取參數檔: {e}"), true),
        }
    }

    fn import_motion(&mut self) {
        let dialog = rfd::FileDialog::new().set_title("匯入運動曲線").add_filter("表格 (CSV、TXT)", &["csv", "txt", "tsv", "dat"]).add_filter("所有檔案", &["*"]);
        if let Some(p) = dialog.pick_file() {
            self.import_from(&p);
        }
    }

    /// Reads a table with angles and positions into the position diagram.
    pub fn import_from(&mut self, p: &Path) {
        match agent::import_motion(p, self.spec.cam.cycle()) {
            Ok(got) => {
                let text = got.text(self.spec.unit());
                self.spec.motion.diagram = got.diagram;
                self.spec.motion.source = MotionSource::Diagram;
                self.draw.selected = None;
                self.on_change();
                self.set_status(text, false);
            }
            Err(e) => self.set_status(format!("無法匯入：{e}"), true),
        }
    }

    fn save_spec(&mut self) -> bool {
        let name = format!("{}.json", file_name(self.spec.cam));
        let dialog = rfd::FileDialog::new().set_title("儲存參數檔").add_filter("凸輪參數 JSON", &["json"]).set_file_name(&name);
        dialog.save_file().is_some_and(|p| self.save_spec_to(&p))
    }

    /// Writes the parameters to a file. Returns whether this has worked.
    pub fn save_spec_to(&mut self, p: &Path) -> bool {
        let written = agent::write_spec(&self.spec, p);
        match &written {
            Ok(()) => {
                self.edited[index(self.spec.cam)] = false;
                self.set_status(format!("已儲存 {}", p.display()), false);
            }
            Err(e) => self.set_status(format!("無法儲存: {e}"), true),
        }
        written.is_ok()
    }

    /// Why nothing can be exported now.
    fn export_blocked(&self) -> Option<&'static str> {
        if self.exporting {
            Some("正在匯出")
        } else if self.error().is_some() {
            Some("請先修正參數錯誤")
        } else if self.model_current().is_none() {
            Some("模型計算中")
        } else if self.out.format.is_page() && self.out.show.is_empty() {
            Some("請至少勾選一項內容")
        } else {
            None
        }
    }

    fn export(&mut self) {
        let format = self.out.format;
        let (filter, exts): (&str, &[&str]) = match format {
            Format::Step => ("STEP (AP214)", &["step", "stp"]),
            Format::Stl => ("STL (binary)", &["stl"]),
            Format::Dxf => ("DXF (2D)", &["dxf"]),
            Format::Gcode => ("G-code", &["nc", "gcode"]),
            Format::Csv | Format::Results => ("CSV", &["csv"]),
            Format::Pdf => ("PDF", &["pdf"]),
            Format::Png => ("PNG", &["png"]),
            Format::Svg => ("SVG", &["svg"]),
        };
        // both tables may be wanted
        let name = format!("{}{}.{}", file_name(self.spec.cam), if format == Format::Results { "_results" } else { "" }, format.ext());
        let Some(path) = rfd::FileDialog::new().set_title("匯出").add_filter(filter, exts).set_file_name(&name).save_file() else {
            return;
        };
        self.export_to(&path);
    }

    /// Writes the table of the motion and the outline to `path`, in the background.
    pub fn export_table_to(&mut self, path: &Path) {
        let selected = std::mem::replace(&mut self.out.format, Format::Csv);
        self.export_to(path);
        self.out.format = selected;
    }

    /// Writes the current model to `path` in the selected format, in the background.
    pub fn export_to(&mut self, path: &Path) {
        let (Some(model), None) = (self.model_current().cloned(), self.export_blocked()) else {
            let why = self.export_blocked().unwrap_or("模型計算中");
            return self.set_status(format!("無法匯出：{why}"), true);
        };
        let path = PathBuf::from(path);
        self.exporting = true;
        self.set_status(format!("正在匯出 {} …", path.display()), false);
        let what = self.out.clone();
        spawn(&self.ctx, &self.tx, move || {
            let (result, seconds) = timed(|| model.export(&path, &what));
            Done::File { result, seconds }
        });
    }

    // ---------------------------------------------------------------- panels

    fn top_bar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.add_space(4.0);
            ui.label(RichText::new("凸輪產生器").size(20.0).strong());
            ui.label(RichText::new("Cam Generator · STEP / STL / DXF / G-code / PDF").weak());
            ui.separator();
            if ui.button("開啟參數…").on_hover_text("載入參數檔 (JSON，與命令列、AI agent 相同格式)").clicked() {
                self.replace(Step::Open);
            }
            if ui.button("儲存參數…").on_hover_text("將目前設定存成參數檔 (JSON)，命令列、AI agent 也能使用").clicked() {
                self.save_spec();
            }
            if ui.button("重設此類型").on_hover_text("恢復為此類型的預設範例").clicked() {
                self.replace(Step::Reset);
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.add_space(6.0);
                if ui.button("AI agent…").on_hover_text("讓 AI agent 透過 MCP 使用本程式").clicked() {
                    self.agent_help = true;
                }
            });
        });
    }

    /// How an AI agent starts this program.
    fn agent_dialog(&mut self, ctx: &egui::Context) {
        let frame = egui::Frame::popup(&ctx.global_style()).inner_margin(16);
        let r = egui::Modal::new(egui::Id::new("agent")).frame(frame).show(ctx, |ui| {
            ui.set_width(660.0);
            ui.label(RichText::new("讓 AI agent 使用本程式").size(18.0).strong());
            ui.label("AI agent 可以透過 MCP 計算尺寸、看預覽圖、開啟與儲存參數檔，並輸出 STEP、STL、DXF、CSV，以及圖表與計算結果。");
            let [settings, command] = agent::connection();
            for (title, hint, text, copy) in [
                ("MCP 設定檔", "加入後重新啟動 agent。Claude Desktop：Settings → Developer → Edit Config", settings, "複製設定"),
                ("Claude Code", "在終端機執行一次", command, "複製指令"),
            ] {
                ui.add_space(10.0);
                ui.horizontal(|ui| {
                    ui.label(RichText::new(title).size(15.0).strong());
                    ui.weak(hint);
                });
                egui::Frame::new().fill(ui.visuals().faint_bg_color).inner_margin(8).corner_radius(4).show(ui, |ui| {
                    ui.set_width(ui.available_width());
                    ui.label(RichText::new(&text).monospace());
                });
                if ui.button(copy).clicked() {
                    ui.ctx().copy_text(text);
                    self.set_status("已複製到剪貼簿", false);
                }
            }
            ui.add_space(10.0);
            ui.weak("搬移這個程式或更改檔名後，請更新設定裡的路徑。");
            ui.vertical_centered(|ui| ui.button("關閉").clicked()).inner
        });
        if r.inner || r.should_close() {
            self.agent_help = false;
        }
    }

    fn status_bar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            let col = if self.status_err { ERR } else { ui.visuals().text_color() };
            ui.label(RichText::new(&self.status).color(col));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if self.exporting {
                    ui.label("匯出中…");
                    ui.add(egui::Spinner::new());
                } else if self.planning.is_some() {
                    ui.label("尺寸計算中…");
                    ui.add(egui::Spinner::new());
                } else if self.building || self.requested != self.version && self.plan.is_ok() {
                    ui.label("模型計算中…");
                    ui.add(egui::Spinner::new());
                } else if let Some(m) = self.model_current() {
                    let triangles: usize = m.parts.iter().map(|p| p.mesh.triangle_count()).sum();
                    let text = format!(
                        "✔ 模型就緒：{} 個零件 · {triangles} 三角面 · 網格精度 {:.3} mm · {:.2} s",
                        m.parts.len(),
                        m.tolerance,
                        self.build_secs
                    );
                    ui.label(RichText::new(text).color(OK));
                }
            });
        });
    }

    fn view_ui(&mut self, ui: &mut egui::Ui) {
        let width = ui.available_width();
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("3D 預覽").size(15.0).strong());
            for (label, v) in ["立體", "另一側", "正面", "背面", "側面"].into_iter().zip([View::Iso, View::IsoBack, View::Front, View::Back, View::Side]) {
                if ui.button(label).clicked() {
                    self.view.look(v);
                }
            }
            ui.checkbox(&mut self.view.show_edges, "邊線");
            if ui.checkbox(&mut self.view.show_follower, "從動件").changed() {
                self.view.refit();
            }
        });
        let size = vec2(width, ui.available_height() - 32.0);
        let places = self.model.as_ref().map_or(Vec::new(), |m| m.places(self.angle.to_radians()));
        let rect = self.view.ui(ui, size, self.angle, places, self.playing).rect;
        self.play_bar(ui);
        let painter = ui.painter_at(rect);
        let weak = ui.visuals().weak_text_color();
        if self.view.scene().is_some() {
            let hint = "左鍵旋轉 · 右鍵平移 · 滾輪縮放 · 雙擊重設";
            painter.text(rect.right_bottom() - vec2(10.0, 8.0), Align2::RIGHT_BOTTOM, hint, FontId::proportional(12.0), weak);
        }
        if let Some(e) = self.error() {
            let stale = if self.view.scene().is_some() { "\n(畫面為上一個有效的模型)" } else { "" };
            let galley = painter.layout(format!("✖ {e}{stale}"), FontId::proportional(15.0), ERR, rect.width() - 60.0);
            let r = egui::Rect::from_min_size(rect.left_top() + vec2(16.0, 14.0), galley.size());
            painter.rect(r.expand(8.0), 6.0, Color32::from_rgb(255, 240, 240), Stroke::new(1.0_f32, ERR), egui::StrokeKind::Middle);
            painter.galley(r.min, galley, ERR);
        } else if self.building || self.requested != self.version {
            painter.text(rect.right_top() + vec2(-14.0, 14.0), Align2::RIGHT_TOP, "計算中…", FontId::proportional(15.0), weak);
        }
    }

    /// Turns the cam.
    fn play_bar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            let label = if self.playing { "⏸ 暫停" } else { "▶ 播放" };
            if ui.add_sized([76.0, 24.0], egui::Button::new(label)).on_hover_text("讓凸輪轉動，看從動件的運動").clicked() {
                self.playing = !self.playing;
            }
            let l = ui.label("凸輪角度");
            ui.spacing_mut().slider_width = (ui.available_width() - 330.0).clamp(60.0, 420.0);
            let slider = egui::Slider::new(&mut self.angle, 0.0..=360.0).fixed_decimals(1).suffix("°");
            if ui.add(slider).labelled_by(l.id).dragged() {
                self.playing = false;
            }
            if let Some(sheet) = &self.sheet {
                let s = sheet.plan.sample_at(self.angle.to_radians());
                let unit = sheet.plan.spec.unit();
                let position = s.jet[0] * charts::per_unit(&sheet.plan);
                let pressure = s.second.map_or(s.pressure_angle, |c| c.0.max(s.pressure_angle)).to_degrees();
                let text = format!("位置 {position:.2} {unit}　壓力角 {pressure:.1}°");
                ui.add(egui::Label::new(RichText::new(text).weak()).truncate());
            }
        });
    }

    fn animate(&mut self, ctx: &egui::Context) {
        if self.playing {
            // a window that was hidden does not jump
            let dt = ctx.input(|i| i.stable_dt).min(0.1) as f64;
            self.angle = (self.angle + 360.0 * dt / TURN_SECONDS).rem_euclid(360.0);
            ctx.request_repaint();
        }
    }

    fn drawing_panel(&mut self, ui: &mut egui::Ui) {
        // the panel keeps its size while there is nothing to draw
        ui.set_min_width(ui.available_width());
        let Some(sheet) = &self.sheet else { return };
        let stale = self.plan.is_err();
        ui.horizontal(|ui| {
            let title = match (&sheet.plan.form, sheet.plan.spec.cam) {
                (Form::Disc { .. }, _) => "正面圖與側視圖",
                (_, CamKind::End) => "端面展開圖與側視圖",
                (_, CamKind::Index) => "凸脊展開圖與側視圖",
                _ if sheet.plan.spec.ridged() => "凸脊展開圖與側視圖",
                _ => "溝槽展開圖與側視圖",
            };
            ui.label(RichText::new(title).size(15.0).strong());
            if stale {
                ui.colored_label(WARN, "上一個有效的設計");
            }
        });
        let w = ui.available_width();
        let tall = (ui.available_height() * 0.5).clamp(230.0, 1.1 * w + 90.0);
        sheet.paint(ui, vec2(w, tall), self.angle.to_radians(), self.hl);
        ui.add_space(4.0);
        ui.horizontal(|ui| {
            ui.label(RichText::new("曲線").size(15.0).strong());
            for (forces, label, hint) in [(false, "運動", "位置、速度、加速度、躍度與壓力角"), (true, "受力", "位置、接觸力與驅動扭矩")] {
                ui.selectable_value(&mut self.show_forces, forces, label).on_hover_text(hint);
            }
            let hint = format!("{} rpm · 點擊可轉到該角度", crate::geom::plain(sheet.plan.spec.motion.rpm, 2));
            ui.add(egui::Label::new(RichText::new(hint).weak()).truncate());
        });
        let show: &[Content] = if self.show_forces { &charts::FORCES } else { &charts::MOTION };
        if let Some(angle) = charts::paint(ui, &sheet.plan, show, Some(self.angle)) {
            (self.angle, self.playing) = (angle, false);
            ui.ctx().request_repaint();
        }
    }

    fn results_panel(&mut self, ui: &mut egui::Ui) {
        ui.add_space(3.0);
        ui.label(RichText::new("計算結果").size(15.0).strong());
        egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
            if let Some(e) = self.error() {
                ui.colored_label(ERR, format!("✖ {e}"));
                return;
            }
            let Ok(plan) = &self.plan else { return };
            charts::results_ui(ui, plan, self.model_current().map(|m| m.volume()));
        });
    }

    /// Keeps the window open until the user has decided about parameters that are not saved.
    fn ask_first(&mut self) {
        if !self.careless && self.screenshot.is_none() && !self.unsaved().is_empty() && self.ctx.input(|i| i.viewport().close_requested()) {
            self.ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            self.asked = Some(Step::Close);
        }
    }

    /// Keeps the window open until the file is complete, unless the user insists.
    fn finish_files_first(&mut self) {
        if self.asked == Some(Step::Close) {
            return;
        }
        if self.leaving && !self.exporting {
            self.ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        } else if self.exporting && !self.leaving && self.ctx.input(|i| i.viewport().close_requested()) {
            self.leaving = true;
            self.ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            self.set_status("正在匯出，完成後會自動關閉視窗；再關閉一次會中斷匯出", true);
        }
    }

    /// `--screenshot`: once everything is on screen, save the window contents and quit.
    fn self_portrait(&mut self, ctx: &egui::Context) {
        let Some(path) = &self.screenshot else { return };
        if self.shot.is_some() {
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            return;
        }
        self.settled_frames = if self.settled() { self.settled_frames + 1 } else { 0 };
        ctx.request_repaint();
        if self.settled_frames == 10 {
            ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(Default::default()));
        }
        let picture = ctx.input(|i| i.events.iter().find_map(|e| if let egui::Event::Screenshot { image, .. } = e { Some(image.clone()) } else { None }));
        if let Some(image) = picture {
            let [w, h] = image.size;
            let data: Vec<u8> = image.pixels.iter().flat_map(|c| c.to_array()).collect();
            let saved = encode_png(w, h, &data, true).and_then(|b| std::fs::write(path, b).map_err(|e| e.to_string()));
            self.shot = Some(saved.map_err(|e| format!("{}: {e}", path.display())));
        }
    }

    /// After the window has been closed: has the picture been saved, if one was wanted?
    fn portrait_result(&mut self) -> Result<(), String> {
        let missing = || Err("視窗在存圖前就關閉了 (the window was closed before the picture was saved)".into());
        self.shot.take().unwrap_or_else(|| if self.screenshot.is_some() { missing() } else { Ok(()) })
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        self.poll();
        self.animate(&ctx);
        let before = (self.spec.clone(), self.tolerance());
        self.replaced = false;

        egui::Panel::top("top").show_inside(ui, |ui| {
            ui.add_space(4.0);
            self.top_bar(ui);
            ui.add_space(2.0);
        });
        egui::Panel::bottom("status").show_inside(ui, |ui| {
            ui.add_space(2.0);
            self.status_bar(ui);
            ui.add_space(2.0);
        });
        self.hl = None;
        let w = ui.available_width();
        egui::Panel::left("params").resizable(true).default_size(384.0).min_size(372.0).show_inside(ui, |ui| self.editor_panel(ui));
        let right = (0.26 * w).clamp(300.0, 420.0);
        egui::Panel::right("drawing").resizable(true).default_size(right).min_size(290.0).show_inside(ui, |ui| self.drawing_panel(ui));
        egui::Panel::bottom("results").resizable(true).default_size(176.0).min_size(60.0).show_inside(ui, |ui| self.results_panel(ui));
        if self.draws() && self.draw.large {
            egui::CentralPanel::default().show_inside(ui, |ui| self.diagram_panel(ui));
        } else {
            if self.draws() {
                let height = (0.45 * ui.available_height()).clamp(150.0, 330.0);
                egui::Panel::bottom("diagram").resizable(true).default_size(height).min_size(130.0).show_inside(ui, |ui| self.diagram_panel(ui));
            }
            egui::CentralPanel::default().show_inside(ui, |ui| self.view_ui(ui));
        }
        if before.0.cam == self.spec.cam {
            if before.0 != self.spec && !self.replaced {
                self.edited[index(self.spec.cam)] = true;
            }
            let held = ctx.input(|i| i.pointer.any_down());
            self.draw.note(&before.0.motion.diagram, &self.spec.motion.diagram, held);
        } else {
            self.draw.forget();
        }

        if (self.spec.clone(), self.tolerance()) != before {
            self.on_change();
        }
        if self.agent_help {
            self.agent_dialog(&ctx);
        }
        self.ask_first();
        self.question(&ctx);
        self.schedule();
        self.finish_files_first();
        self.self_portrait(&ctx);
    }
}
