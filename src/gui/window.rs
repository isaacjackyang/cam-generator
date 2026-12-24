//! The window: on which graphics card it is drawn, and what happens when that card stops working.

use super::{App, Options, ACCENT};
use crate::mesh::point_in_poly;
use crate::params::Example;
use crate::plan::Plan;
use eframe::egui::{self, vec2, Vec2};
use eframe::egui_wgpu::WgpuSetup;
use eframe::wgpu::{Adapter, AdapterInfo, Backend, Backends, DeviceType, PowerPreference, PresentMode, Surface};
use std::cell::{Cell, RefCell};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::rc::Rc;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// Interfaces to the graphics cards in the order to try them, and whether the processor may draw
/// instead of a card. The interface of the operating system comes first: the others depend on what
/// the maker of the card and other programs have installed.
const INTERFACES: [(Backends, bool); 4] = [
    (Backends::DX12.union(Backends::METAL), false),
    (Backends::VULKAN, false),
    (Backends::GL, false),
    (Backends::all(), true),
];

/// A card that fails within this time is not used again.
const SOON: Duration = Duration::from_secs(30);

/// Interface, name and place of a graphics card.
type Card = (Backend, String, String);

fn name(info: &AdapterInfo) -> Card {
    (info.backend, info.name.clone(), info.device_pci_bus_id.clone())
}

/// What stays when the window is opened again.
struct Kept {
    app: RefCell<App>,
    size: Cell<Vec2>,
    maximized: Cell<bool>,
}

/// Shows the program in a window.
struct Shown(Rc<Kept>);

impl eframe::App for Shown {
    fn ui(&mut self, ui: &mut egui::Ui, frame: &mut eframe::Frame) {
        let (size, maximized) = ui.ctx().input(|i| (i.viewport().inner_rect.map(|r| r.size()), i.viewport().maximized));
        if let Some(maximized) = maximized {
            self.0.maximized.set(maximized);
        }
        if let Some(size) = size.filter(|_| maximized != Some(true)) {
            self.0.size.set(size);
        }
        self.0.app.borrow_mut().ui(ui, frame);
    }
}

/// Opens the window and waits until the user closes it.
///
/// A graphics card can stop working at any time: a laptop may switch it off while it sleeps, and
/// updates of its driver restart it. The window then opens again with everything it has shown, and
/// uses another card if this one fails at once.
pub fn run(opts: Options) -> Result<(), String> {
    let kept = Rc::new(Kept {
        app: RefCell::new(App::closed(opts)),
        size: Cell::new(vec2(1480.0, 920.0)),
        maximized: Cell::new(false),
    });
    // WGPU_BACKEND (dx12, vulkan or gl) allows only this interface
    let interfaces = Backends::from_env().map_or(INTERFACES.to_vec(), |own| vec![(own, true)]);
    let mut failed = Vec::new();
    let mut reason = None;
    for (backends, processor) in interfaces {
        loop {
            let opened = Instant::now();
            let Err((card, error)) = open(&kept, backends, processor, &failed) else {
                return kept.app.borrow_mut().portrait_result();
            };
            match card {
                // nothing is left that has this interface
                None => {
                    reason.get_or_insert(error);
                    break;
                }
                Some(card) if opened.elapsed() < SOON => {
                    failed.push(card);
                    reason = Some(error);
                }
                Some(_) => kept.app.borrow_mut().set_status("顯示卡停止運作，視窗已重新開啟，所有設定都還在", true),
            }
        }
    }
    Err(format!("無法顯示視窗 (cannot show the window): {}", reason.unwrap_or_default()))
}

/// Shows the window until it gets closed. If something fails, returns the reason and the card that
/// was in use, if there was one.
fn open(kept: &Rc<Kept>, backends: Backends, processor: bool, failed: &[Card]) -> Result<(), (Option<Card>, String)> {
    let used: Arc<Mutex<Option<Card>>> = Arc::default();
    let mut options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("凸輪產生器 Cam Generator")
            .with_icon(icon())
            .with_inner_size(kept.size.get())
            .with_min_inner_size([1000.0, 600.0])
            .with_maximized(kept.maximized.get()),
        ..Default::default()
    };
    if kept.app.borrow().screenshot.is_some() {
        // the screen may be switched off
        options.wgpu_options.present_mode = PresentMode::AutoNoVsync;
    }
    if let WgpuSetup::CreateNew(setup) = &mut options.wgpu_options.wgpu_setup {
        let (used, failed) = (used.clone(), failed.to_vec());
        let fast = PowerPreference::from_env() == Some(PowerPreference::HighPerformance);
        setup.instance_descriptor.backends = backends;
        setup.native_adapter_selector = Some(Arc::new(move |cards: &[Adapter], surface: Option<&Surface<'_>>| {
            let usable = |(info, card): &(AdapterInfo, &Adapter)| {
                (processor || info.device_type != DeviceType::Cpu)
                    && !failed.contains(&name(info))
                    && surface.is_none_or(|s| card.is_surface_supported(s))
            };
            let cards = cards.iter().map(|card| (card.get_info(), card)).filter(usable);
            let best = cards.min_by_key(|(info, _)| rank(info.device_type, fast));
            let (info, card) = best.ok_or("沒有可用的顯示卡 (no usable graphics card)")?;
            *used.lock().unwrap() = Some(name(&info));
            Ok(card.clone())
        }));
    }
    // giving back a card that has stopped working can end the program
    let held = RefCell::new(None);
    let closed = catch_unwind(AssertUnwindSafe(|| {
        let create = |cc: &eframe::CreationContext<'_>| {
            held.replace(cc.wgpu_render_state.as_ref().map(|r| (r.device.clone(), r.queue.clone())));
            kept.app.borrow_mut().attach(&cc.egui_ctx);
            Ok(Box::new(Shown(kept.clone())) as Box<dyn eframe::App>)
        };
        eframe::run_native("cam-gen", options, Box::new(create))
    }));
    let reason = match closed {
        Ok(Ok(())) => return Ok(()),
        Ok(Err(e)) => e.to_string(),
        Err(panic) => match panic.downcast::<String>() {
            Ok(text) => *text,
            Err(panic) => panic.downcast_ref::<&str>().map_or("?".into(), |text| text.to_string()),
        },
    };
    std::mem::forget(held);
    let used = used.lock().unwrap().take();
    Err((used, reason))
}

/// The card with the lowest number shows the window. The program calculates its pictures itself and
/// needs little of a card, and the one in the processor keeps working when a laptop switches off
/// the other one. `fast`: the user prefers the fast one (WGPU_POWER_PREF=high).
fn rank(kind: DeviceType, fast: bool) -> u8 {
    match kind {
        DeviceType::IntegratedGpu => u8::from(fast),
        DeviceType::DiscreteGpu => u8::from(!fast),
        DeviceType::VirtualGpu | DeviceType::Other => 2,
        DeviceType::Cpu => 3,
    }
}

/// Window icon: a cam with a bore.
fn icon() -> egui::IconData {
    const SIZE: usize = 64;
    const SUB: usize = 4;
    let plan = Plan::new(&Example::PlateRoller.spec()).expect("the example is valid");
    let cam: Vec<(f64, f64)> = plan.outlines()[0].polyline(0.05).iter().map(|p| (p.x, p.y)).collect();
    let bore = 0.35 * plan.dims.smallest;
    let around = |k: fn(&(f64, f64)) -> f64| {
        let (lo, hi) = cam.iter().map(k).fold((f64::MAX, f64::MIN), |r, v| (r.0.min(v), r.1.max(v)));
        (0.5 * (lo + hi), 0.5 * (hi - lo))
    };
    let ((cx, rx), (cy, ry)) = (around(|p| p.0), around(|p| p.1));
    let r = 1.03 * rx.max(ry);
    let at = |i: usize| ((i as f64 + 0.5) / (SIZE * SUB) as f64 * 2.0 - 1.0) * r;
    let mut rgba = Vec::with_capacity(4 * SIZE * SIZE);
    for i in 0..SIZE * SIZE {
        let (x, y) = (i % SIZE * SUB, i / SIZE * SUB);
        let covered = (0..SUB * SUB)
            .map(|k| (cx + at(x + k % SUB), cy - at(y + k / SUB)))
            .filter(|p| p.0.hypot(p.1) > bore && point_in_poly(*p, &cam))
            .count();
        rgba.extend([ACCENT.r(), ACCENT.g(), ACCENT.b(), (covered * 255 / (SUB * SUB)) as u8]);
    }
    egui::IconData { rgba, width: SIZE as u32, height: SIZE as u32 }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::CamKind;
    use egui_kittest::Harness;

    #[test]
    fn the_sparing_card_shows_the_window() {
        use DeviceType::*;
        let order = |fast: bool| {
            let mut kinds = [Cpu, Other, DiscreteGpu, IntegratedGpu];
            kinds.sort_by_key(|k| rank(*k, fast));
            kinds
        };
        assert_eq!(order(false), [IntegratedGpu, DiscreteGpu, Other, Cpu]);
        assert_eq!(order(true), [DiscreteGpu, IntegratedGpu, Other, Cpu]);
        // the processor only draws if no interface has a card
        assert!(INTERFACES.iter().rev().skip(1).all(|(_, processor)| !processor) && INTERFACES[3].1);
    }

    /// The next window shows what the last one has shown, without calculating the model again.
    #[test]
    fn everything_is_there_in_the_next_window() {
        let mut spec = Example::Conjugate.spec();
        assert_eq!(spec.cam, CamKind::Conjugate);
        spec.body.thickness = 9.5;
        let kept = Rc::new(Kept {
            app: RefCell::new(App::closed(Options { spec: Some(spec.clone()), screenshot: None })),
            size: Cell::new(Vec2::ZERO),
            maximized: Cell::new(false),
        });
        let window = || {
            let kept = kept.clone();
            let mut h = Harness::builder().with_size([1480.0, 920.0]).build_eframe(move |cc| {
                kept.app.borrow_mut().attach(&cc.egui_ctx);
                Shown(kept)
            });
            let t0 = Instant::now();
            while h.ctx.input(|i| i.time) == 0.0 || !h.state().0.app.borrow().settled() {
                assert!(t0.elapsed() < Duration::from_secs(60));
                h.step();
                std::thread::sleep(Duration::from_millis(5));
            }
            h.run_steps(3);
            h
        };
        let first = window();
        let model = kept.app.borrow().model_current().unwrap().clone();
        drop(first);
        let second = window();
        let app = kept.app.borrow();
        assert_eq!(*app.spec(), spec);
        assert!(Arc::ptr_eq(app.model_current().unwrap(), &model));
        assert!(second.ctx.tex_manager().read().allocated().any(|(_, texture)| texture.name == "view3d"));
    }
}
