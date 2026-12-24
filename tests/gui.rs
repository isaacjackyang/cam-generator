//! Drives the real GUI without opening a window (egui_kittest).

use cam_gen::gui::{App, Options};
use cam_gen::params::*;
use eframe::egui;
use egui::accesskit::{Action, ActionData, ActionRequest, Role, TreeId};
use egui_kittest::kittest::{NodeT, Queryable};
use egui_kittest::Harness;
use std::time::{Duration, Instant};

const SIZE: [f32; 2] = [1480.0, 920.0];

fn open(size: [f32; 2], spec: Option<CamSpec>) -> Harness<'static, App> {
    let mut h = Harness::builder()
        .with_size(size)
        .with_theme(egui::Theme::Light)
        .build_eframe(|cc| App::new(&cc.egui_ctx, Options { spec, screenshot: None }));
    settle(&mut h);
    h
}

/// Runs frames until the model for the current parameters is on screen.
fn settle(h: &mut Harness<'static, App>) {
    let t0 = Instant::now();
    h.run_steps(3);
    while !h.state().settled() {
        assert!(t0.elapsed() < Duration::from_secs(60), "model build did not finish");
        std::thread::sleep(Duration::from_millis(15));
        h.step();
    }
    h.run_steps(3);
}

/// Clicks the button, radio button or checkbox with this label.
fn click(h: &mut Harness<'static, App>, label: &str) {
    let find = |h: &Harness<'static, App>, scroll: bool| {
        let n = h.get_all_by_label(label).find(|n| n.accesskit_node().role() != Role::Label);
        let n = n.unwrap_or_else(|| panic!("{label} is not a button"));
        if scroll { n.scroll_to_me() } else { n.click() }
    };
    find(h, true);
    settle(h);
    h.run_steps(30);
    find(h, false);
    settle(h);
    assert_eq!(h.state().error(), None, "after clicking {label}");
}

/// Enters a number into the (last) input with this label.
fn enter(h: &mut Harness<'static, App>, label: &str, value: f64) {
    let n = h.get_all_by_label(label).filter(|n| n.accesskit_node().role() == Role::SpinButton).last();
    let target_node = n.unwrap_or_else(|| panic!("{label} is not an input")).accesskit_node().locate().0;
    let data = Some(ActionData::NumericValue(value));
    h.event(egui::Event::AccessKitActionRequest(ActionRequest { action: Action::SetValue, target_tree: TreeId::ROOT, target_node, data }));
    settle(h);
}

fn spec(h: &Harness<'static, App>) -> CamSpec {
    h.state().spec().clone()
}

/// Every kind of cam, movement and tip can be chosen, and the settings come back with the kind.
#[test]
fn all_kinds() {
    let mut h = open(SIZE, None);
    enter(&mut h, "厚度 t", 9.0);
    enter(&mut h, "滾子直徑 dr", 14.0);
    for kind in [CamKind::Conjugate, CamKind::Groove, CamKind::Barrel, CamKind::Plate] {
        click(&mut h, kind.label_zh());
        assert_eq!((spec(&h).cam, spec(&h).follower.roller_diameter), (kind, 14.0));
        if kind != CamKind::Barrel {
            click(&mut h, "擺動");
            assert!(spec(&h).oscillating());
            click(&mut h, "右側");
            click(&mut h, "直動");
        }
    }
    assert_eq!(spec(&h).body.thickness, 9.0);
    for (label, tip) in [("平底", Tip::Flat), ("尖端", Tip::Knife), ("滾子", Tip::Roller)] {
        click(&mut h, label);
        assert_eq!(spec(&h).follower.tip, tip);
    }
}

#[test]
fn conjugate_cam_with_everything() {
    let mut h = open(SIZE, Some(Example::Conjugate.spec()));
    for label in ["鍵槽孔", "正面輪轂", "背面輪轂", "螺絲孔", "順時針", "兩片間距 g 自動", "滾子中心距 C 自動"] {
        click(&mut h, label);
    }
    let s = spec(&h);
    assert!(s.hub_left.enabled && s.hub_right.enabled && s.bolts.enabled && s.bore.shape == BoreShape::Keyway);
    assert_eq!((s.body.gap, s.motion.direction), (3.6, Turn::Cw));
    // the automatic distance is taken over, and one that cannot work is reported
    assert!(s.follower.roller_spacing > 40.0, "{}", s.follower.roller_spacing);
    enter(&mut h, "滾子中心距 C", 10.0);
    assert!(h.state().error().is_some());
}

/// Two rollers in a stepped groove, for both kinds of grooves.
#[test]
fn conjugate_grooves() {
    let mut h = open(SIZE, None);
    for kind in [CamKind::Groove, CamKind::Barrel] {
        click(&mut h, kind.label_zh());
        click(&mut h, "共軛雙滾子");
        let s = spec(&h);
        assert!(s.stepped() && s.body.clearance == 0.0 && (kind == CamKind::Barrel || s.body.thickness == 24.0));
        click(&mut h, "小滾子直徑 ds 自動");
        assert_eq!(spec(&h).follower.second_roller_diameter, 12.0);
        // the lower part of the groove has to be narrower
        enter(&mut h, "小滾子直徑 ds", 16.0);
        assert!(h.state().error().unwrap().contains("小滾子直徑最多"));
        enter(&mut h, "小滾子直徑 ds", 10.0);
        // the other arrangement
        click(&mut h, "凸脊夾持");
        assert!(spec(&h).ridged() && h.state().error().is_none(), "{:?}", h.state().error());
        click(&mut h, "滾子中心距 C 自動");
        assert!(spec(&h).follower.roller_spacing > 16.0);
        enter(&mut h, "滾子中心距 C", 16.1);
        assert!(h.state().error().unwrap().contains("凸脊太薄"));
        click(&mut h, "階梯溝槽");
        assert!(spec(&h).stepped() && spec(&h).follower.roller_spacing == 0.0 && h.state().error().is_none());
        click(&mut h, "單滾子");
        assert_eq!(spec(&h).body.clearance, 0.05);
    }
}

/// Presses the left button at the first of these places in the canvas, moves over the others and releases it. The places are cam
/// angles [deg] and shares of the height from below.
fn drag(h: &mut Harness<'static, App>, places: &[(f32, f32)]) {
    let r = h.get_by_label("位置圖畫布").rect();
    let area = egui::Rect::from_min_max(r.min + egui::vec2(44.0, 12.0), r.max - egui::vec2(16.0, 20.0));
    let at = |p: &(f32, f32)| egui::pos2(area.left() + area.width() * p.0 / 360.0, area.bottom() - area.height() * p.1);
    let button = |pos, pressed| egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
    h.event(egui::Event::PointerMoved(at(&places[0])));
    h.step();
    h.event(button(at(&places[0]), true));
    h.step();
    for p in &places[1..] {
        h.event(egui::Event::PointerMoved(at(p)));
        h.step();
    }
    h.event(button(at(places.last().unwrap()), false));
    settle(h);
}

/// Points are dragged, added and removed, a line is drawn by hand, corners are rounded, and every step can be taken back.
#[test]
fn a_motion_can_be_drawn() {
    let mut h = open(SIZE, None);
    click(&mut h, "手繪位置圖");
    let points = |h: &Harness<'static, App>| spec(h).motion.diagram.points;
    assert_eq!(points(&h).iter().map(|p| (p.angle, p.position)).collect::<Vec<_>>(), [(0.0, 0.0), (120.0, 15.0), (180.0, 15.0), (300.0, 0.0)]);
    // the second point: 80% of the height is the top
    drag(&mut h, &[(120.0, 0.8), (110.0, 0.7), (90.0, 0.4)]);
    let p = points(&h)[1].clone();
    assert!((p.angle - 90.0).abs() < 1.0 && (p.position - 7.5).abs() < 0.2, "{p:?}");
    // a double click adds one; here every frame takes a quarter of a second, and earlier clicks must be long ago
    h.ctx.options_mut(|o| o.input_options.max_double_click_delay = 5.0);
    h.run_steps(100);
    for _ in 0..2 {
        drag(&mut h, &[(240.0, 0.9)]);
    }
    assert_eq!(points(&h).len(), 5, "{:?}", points(&h));
    h.get_by_label("第 4 點之後");
    // a click on a line selects it
    h.run_steps(100);
    drag(&mut h, &[(45.0, 0.2)]);
    h.get_by_label("第 1 點之後");
    let before = points(&h);
    click(&mut h, "手繪");
    let wave: Vec<(f32, f32)> = (0..=60).map(|i| (100.0 + i as f32, 0.5 + 0.2 * (i as f32 / 10.0).sin())).collect();
    drag(&mut h, &wave);
    assert!(points(&h).iter().filter(|p| p.line == LineKind::Curve).count() >= 3, "{:?}", points(&h));
    assert_eq!(h.state().error(), None);
    click(&mut h, "復原");
    assert_eq!(points(&h), before);
    click(&mut h, "重做");
    assert_ne!(points(&h), before);
    click(&mut h, "復原");
    click(&mut h, "刪除第 4 點");
    assert_eq!(points(&h).len(), 4);
    enter(&mut h, "轉折圓滑", 25.0);
    enter(&mut h, "最高位置", 30.0);
    let d = spec(&h).motion.diagram;
    assert!(d.rounding == 25.0 && d.points.iter().any(|p| p.position == 30.0), "{d:?}");
    click(&mut h, "放大");
    click(&mut h, "縮小");
    // the segments are still there
    click(&mut h, "分段設定");
    assert_eq!(spec(&h).motion.segments, Motion::default().segments);
}

#[test]
fn the_motion_can_be_edited() {
    let mut h = open(SIZE, None);
    enter(&mut h, "第 1 段角度", 90.0);
    assert_eq!(spec(&h).motion.segments.iter().map(|s| s.angle).collect::<Vec<_>>(), [90.0, 90.0, 120.0, 60.0]);
    click(&mut h, "＋ 加一段");
    enter(&mut h, "第 4 段終點位置", 5.0);
    let m = spec(&h).motion;
    assert_eq!((m.segments.len(), m.segments[3].angle, m.segments[3].to), (5, 30.0, 5.0));
    click(&mut h, "刪除第 4 段");
    assert_eq!(spec(&h).motion.segments.iter().map(|s| s.angle).collect::<Vec<_>>(), [90.0, 90.0, 150.0, 30.0]);
    // no position below the lowest one
    enter(&mut h, "第 1 段終點位置", 0.0);
    enter(&mut h, "第 2 段終點位置", 0.0);
    assert!(h.state().error().unwrap().contains("升程"));
}

#[test]
fn the_cam_turns_and_files_are_written() {
    let mut h = open(SIZE, Some(Example::Conjugate.spec()));
    click(&mut h, "▶ 播放");
    let before = h.state().angle();
    h.run_steps(20);
    assert!(h.state().angle() != before);
    click(&mut h, "⏸ 暫停");
    let dir = std::env::temp_dir().join(format!("cam-gen-gui-{}", std::process::id()));
    for ext in ["STEP", "STL", "DXF", "CSV"] {
        click(&mut h, ext);
        let path = dir.join(format!("凸輪.{}", ext.to_lowercase()));
        h.state_mut().export_to(&path);
        settle(&mut h);
        assert!(std::fs::metadata(&path).unwrap().len() > 1000, "{ext}");
    }
    std::fs::remove_dir_all(dir).unwrap();
}

// ---------------------------------------------------------------------------
// Pictures of the window, for checking the layout by eye:
// `cargo test --release --test gui pictures -- --ignored` writes them to target/gui/.

fn save(h: &mut Harness<'static, App>, name: &str) {
    std::fs::create_dir_all("target/gui").unwrap();
    h.render().unwrap().save(format!("target/gui/{name}.png")).unwrap();
}

#[test]
#[ignore]
fn pictures_of_all_examples() {
    for e in Example::ALL {
        save(&mut open(SIZE, Some(e.spec())), e.key());
    }
}

#[test]
#[ignore]
fn pictures_of_other_windows() {
    let mut h = open(SIZE, None);
    enter(&mut h, "偏置 e", 6.0);
    enter(&mut h, "厚度 t", 0.0);
    save(&mut h, "error");
    save(&mut open([1000.0, 600.0], Some(Example::ConjugateArm.spec())), "small_window");
    let mut h = open(SIZE, None);
    click(&mut h, "AI agent…");
    save(&mut h, "agent");
}

#[test]
#[ignore]
fn pictures_of_options() {
    let mut h = open(SIZE, Some(Example::Conjugate.spec()));
    for label in ["鍵槽孔", "正面輪轂", "背面輪轂", "螺絲孔", "順時針", "基圓直徑 Db 自動"] {
        click(&mut h, label);
    }
    h.get_by_label("正面輪轂直徑").focus();
    h.run_steps(5);
    save(&mut h, "tour_conjugate");
    let mut h = open(SIZE, Some(Example::Diagram.spec()));
    save(&mut h, "diagram");
    click(&mut h, "放大");
    save(&mut h, "diagram_large");
}
