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
    enter(&mut h, "孔徑 B", 11.0);
    click(&mut h, "螺絲孔");
    let has = |h: &Harness<'static, App>, label: &str| h.query_all_by_label(label).any(|n| n.accesskit_node().role() != Role::Label);
    for kind in CamKind::ALL.into_iter().rev() {
        click(&mut h, kind.label_zh());
        let s = spec(&h);
        assert_eq!((s.cam, s.follower.roller_diameter), (kind, 14.0));
        // what a sliding plate does not have comes back with the next kind
        assert_eq!((s.bore.enabled, has(&h, "軸孔")), (kind != CamKind::Linear, kind != CamKind::Linear), "{kind:?}");
        assert!(kind == CamKind::Linear || s.bore.size == 11.0);
        let bolted = !matches!(kind, CamKind::Linear | CamKind::Barrel | CamKind::Cone | CamKind::Sphere | CamKind::Index);
        assert_eq!((s.bolts.enabled, has(&h, "螺絲孔")), (bolted, bolted), "{kind:?}");
        let both = matches!(kind, CamKind::Plate | CamKind::Conjugate | CamKind::Groove | CamKind::Barrel | CamKind::End);
        assert_eq!(has(&h, "擺動"), both, "{kind:?}");
        if both {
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

/// The inputs that only some kinds have change the parameters they belong to.
#[test]
fn sizes_of_the_other_kinds() {
    let mut h = open(SIZE, None);
    click(&mut h, "等寬等徑凸輪");
    click(&mut h, "滾子（等徑）");
    enter(&mut h, "框架間隙", 0.2);
    assert_eq!((spec(&h).follower.tip, spec(&h).body.clearance), (Tip::Roller, 0.2));
    assert_eq!(spec(&h).motion.segments.iter().map(|s| s.angle).sum::<f64>(), 180.0);
    h.get_by_label("合計 180°");
    click(&mut h, "移動凸輪");
    click(&mut h, "全長行程 T 自動");
    assert!(spec(&h).body.base_height == 0.0 && spec(&h).body.travel > 50.0, "{:?}", spec(&h).body);
    click(&mut h, "底部高度 Hb 自動");
    enter(&mut h, "底部高度 Hb", 25.0);
    assert_eq!(spec(&h).body.base_height, 25.0);
    click(&mut h, "圓錐凸輪");
    enter(&mut h, "錐面角度", 45.0);
    assert_eq!(spec(&h).body.cone_angle, 45.0);
    click(&mut h, "端面凸輪");
    click(&mut h, "管壁厚度 dg 自動");
    enter(&mut h, "底板厚度 t", 10.0);
    assert!(spec(&h).body.groove_depth > 0.0 && spec(&h).body.thickness == 10.0);
    click(&mut h, "分度凸輪");
    enter(&mut h, "工位數", 6.0);
    click(&mut h, "弧面式");
    assert_eq!((spec(&h).body.stations, spec(&h).body.index_form), (6, IndexForm::Globoidal));
    click(&mut h, "轉盤半徑 自動");
    assert!(spec(&h).follower.arm_length > 20.0);
    // the size of the other form is chosen again
    click(&mut h, "圓柱式");
    assert_eq!(spec(&h).follower.arm_length, 0.0);
    assert_eq!(h.state().error(), None);
}

/// Motions over half a turn and those of a turret do not replace those of the other kinds.
#[test]
fn motions_stay_with_their_kinds() {
    let mut h = open(SIZE, None);
    enter(&mut h, "第 1 段角度", 90.0);
    let turn = spec(&h).motion.segments;
    click(&mut h, "分度凸輪");
    assert!(spec(&h).motion.segments.windows(2).all(|w| w[1].to >= w[0].to));
    click(&mut h, "等寬等徑凸輪");
    enter(&mut h, "第 2 段終點位置", 12.0);
    enter(&mut h, "第 3 段終點位置", 12.0);
    click(&mut h, "溝槽凸輪");
    assert_eq!(spec(&h).motion.segments, turn);
    click(&mut h, "等寬等徑凸輪");
    assert_eq!(spec(&h).motion.segments[2].to, 12.0);
    // a table can be read for each of them
    for kind in [CamKind::Constant, CamKind::Linear, CamKind::Index, CamKind::Sphere] {
        click(&mut h, kind.label_zh());
        let dir = std::env::temp_dir().join(format!("cam-gen-table-{}", std::process::id()));
        let path = dir.join("motion.csv");
        h.state_mut().export_table_to(&path);
        settle(&mut h);
        h.state_mut().import_from(&path);
        settle(&mut h);
        std::fs::remove_dir_all(dir).unwrap();
        assert!(spec(&h).motion.source == MotionSource::Diagram && h.state().error().is_none(), "{kind:?} {:?}", h.state().error());
        click(&mut h, "分段設定");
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

/// Asks before parameters are thrown away that have not been saved.
#[test]
fn unsaved_parameters_are_not_lost() {
    let mut h = open(SIZE, None);
    let asked = |h: &Harness<'static, App>| h.query_by_label("設定還沒有儲存").is_some();
    // nothing has been changed
    click(&mut h, "重設此類型");
    assert!(!asked(&h));
    enter(&mut h, "厚度 t", 9.0);
    click(&mut h, "重設此類型");
    assert!(asked(&h));
    click(&mut h, "取消");
    assert!(!asked(&h) && spec(&h).body.thickness == 9.0);
    click(&mut h, "重設此類型");
    click(&mut h, "不儲存，直接重設");
    assert!(!asked(&h) && spec(&h).body.thickness == 12.0);
    // the same when the window is closed, also for a kind that is not on screen
    let close = |h: &mut Harness<'static, App>| {
        let events = |h: &mut Harness<'static, App>, e| h.input_mut().viewports.entry(egui::ViewportId::ROOT).or_default().events = e;
        events(h, vec![egui::ViewportEvent::Close]);
        h.step();
        events(h, vec![]);
        h.run_steps(3);
    };
    close(&mut h);
    assert!(!asked(&h));
    enter(&mut h, "厚度 t", 9.0);
    click(&mut h, "圓柱凸輪");
    close(&mut h);
    assert!(asked(&h));
    h.get_by_label("盤形凸輪：關閉視窗後，修改過的設定會消失。");
    click(&mut h, "取消");
    // a saved file is enough
    click(&mut h, "盤形凸輪");
    let path = std::env::temp_dir().join(format!("cam-gen-saved-{}.json", std::process::id()));
    assert!(h.state_mut().save_spec_to(&path));
    std::fs::remove_file(path).unwrap();
    close(&mut h);
    assert!(!asked(&h));
}

/// The window goes on while dimensions take long.
#[test]
fn long_calculations_do_not_stop_the_window() {
    let mut h = open(SIZE, None);
    let slow = SLOW.replace('\n', "");
    let slow: CamSpec = serde_json::from_str(&slow).unwrap();
    let t0 = Instant::now();
    h.state_mut().set_spec(slow);
    h.step();
    assert!(t0.elapsed() < Duration::from_millis(1500), "{:?}", t0.elapsed());
    // a new value ends the calculation
    h.state_mut().set_spec(CamSpec::default());
    settle(&mut h);
    assert!(h.state().error().is_none() && t0.elapsed() < Duration::from_secs(20), "{:?}", t0.elapsed());
}

/// Has to try many sizes.
const SLOW: &str = r#"{"cam":"groove","follower":{"movement":"oscillating","roller_diameter":3,"arm_length":300},
"motion":{"segments":[{"angle":50,"to":0,"law":"constant_velocity"},{"angle":1,"to":14.78,"law":"poly_4567"},{"angle":175,"to":24.9},{"angle":48,"to":28.8},{"angle":86,"to":19.9}]},
"body":{"conjugate":true,"conjugate_form":"ridge","thickness":24,"clearance":0}}"#;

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

/// Labels to click for every type of cam and follower, one after the other.
const TYPES: [(&str, &[&str]); 34] = [
    ("plate_roller", &["盤形凸輪", "直動", "滾子"]),
    ("plate_flat", &["平底"]),
    ("plate_knife", &["尖端"]),
    ("plate_knife_arm", &["擺動"]),
    ("plate_arm", &["滾子"]),
    ("plate_flat_arm", &["平底"]),
    ("constant_breadth", &["等寬等徑凸輪", "平面（等寬）"]),
    ("constant_diameter", &["滾子（等徑）"]),
    ("conjugate", &["共軛凸輪", "直動"]),
    ("conjugate_arm", &["擺動"]),
    ("groove", &["溝槽凸輪", "直動", "單滾子"]),
    ("groove_arm", &["擺動"]),
    ("groove_conjugate_arm", &["共軛雙滾子", "階梯溝槽"]),
    ("groove_conjugate", &["直動"]),
    ("groove_ridge", &["凸脊夾持"]),
    ("groove_ridge_arm", &["擺動"]),
    ("linear", &["移動凸輪", "滾子"]),
    ("linear_knife", &["尖端"]),
    ("barrel", &["圓柱凸輪", "直動", "單滾子"]),
    ("barrel_conjugate", &["共軛雙滾子", "階梯溝槽"]),
    ("barrel_ridge", &["凸脊夾持"]),
    ("barrel_ridge_arm", &["擺動"]),
    ("barrel_conjugate_arm", &["階梯溝槽"]),
    ("barrel_arm", &["單滾子"]),
    ("end", &["端面凸輪", "直動"]),
    ("end_arm", &["擺動"]),
    ("cone", &["圓錐凸輪", "單滾子"]),
    ("cone_conjugate", &["共軛雙滾子", "階梯溝槽"]),
    ("cone_ridge", &["凸脊夾持"]),
    ("sphere", &["球面凸輪", "單滾子"]),
    ("sphere_conjugate", &["共軛雙滾子", "階梯溝槽"]),
    ("sphere_ridge", &["凸脊夾持"]),
    ("index_cylindrical", &["分度凸輪", "圓柱式"]),
    ("index_globoidal", &["弧面式"]),
];

/// The diagram stays when another type is chosen, and can be drawn on in each of them. `done` sees the window for every type.
fn draw_with(types: &[(&str, &[&str])], mut done: impl FnMut(&mut Harness<'static, App>, &str)) {
    let mut h = open(SIZE, None);
    click(&mut h, "手繪位置圖");
    click(&mut h, "手繪");
    // motions over half a turn and those of a turret are others
    let own = |s: &CamSpec| match s.cam {
        CamKind::Constant => 1,
        CamKind::Index => 2,
        _ => 0,
    };
    let mut before = vec![spec(&h).motion.diagram, Diagram::default(), Diagram::default()];
    for (i, (name, labels)) in types.iter().enumerate() {
        labels.iter().for_each(|l| click(&mut h, l));
        let s = spec(&h);
        let known = &mut before[own(&s)];
        assert!(s.motion.source == MotionSource::Diagram && (s.motion.diagram == *known || known.points.is_empty()), "{name}");
        let shift = (i % 8) as f32;
        let wave = |t: f32| if s.cam == CamKind::Index { (20.0 + shift + 80.0 * t, 0.12 + 0.55 * t) } else { (185.0 + shift + 110.0 * t, 0.78 - 0.6 * t + 0.08 * (6.0 * t + shift).sin()) };
        let line: Vec<(f32, f32)> = (0..=40).map(|k| wave(k as f32 / 40.0)).collect();
        drag(&mut h, &line);
        assert_ne!(spec(&h).motion.diagram, s.motion.diagram, "{name}");
        *known = spec(&h).motion.diagram;
        assert_eq!(h.state().error(), None, "{name}: {:?}", known.points);
        done(&mut h, name);
    }
}

#[test]
fn every_type_can_be_drawn_1() {
    draw_with(&TYPES[..10], |_, _| ());
}

#[test]
fn every_type_can_be_drawn_2() {
    draw_with(&TYPES[10..18], |_, _| ());
}

#[test]
fn every_type_can_be_drawn_3() {
    draw_with(&TYPES[18..26], |_, _| ());
}

#[test]
fn every_type_can_be_drawn_4() {
    draw_with(&TYPES[26..], |_, _| ());
}

#[test]
#[ignore = "writes pictures"]
fn pictures_of_drawn_motions() {
    std::thread::scope(|scope| {
        // a part begins where the labels name everything
        for part in [&TYPES[..10], &TYPES[10..18], &TYPES[18..26], &TYPES[26..]] {
            scope.spawn(move || draw_with(part, |h, name| save(h, &format!("drawn_{name}"))));
        }
    });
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
    let write = |h: &mut Harness<'static, App>, name: &str| {
        let path = dir.join(name);
        h.state_mut().export_to(&path);
        settle(h);
        std::fs::read(&path)
    };
    for label in ["STEP", "STL", "DXF", "G-code", "PDF", "PNG", "SVG", "運動與輪廓 CSV", "計算結果 CSV"] {
        click(&mut h, label);
        assert!(write(&mut h, label).unwrap().len() > 400, "{label}");
    }
    // only what is ticked
    click(&mut h, "SVG");
    for label in ["輸出位置", "輸出加速度", "輸出躍度", "輸出接觸力", "輸出扭矩", "輸出尺寸圖", "輸出計算結果"] {
        click(&mut h, label);
    }
    let text = String::from_utf8(write(&mut h, "some.svg").unwrap()).unwrap();
    let found = ["位置 s", "速度 v", "加速度 a", "躍度 j", "壓力角 α", "計算結果"].map(|t| text.contains(&format!(">{t}")));
    assert_eq!(found, [false, true, false, false, true, false]);
    for label in ["輸出速度", "輸出壓力角"] {
        click(&mut h, label);
    }
    assert!(write(&mut h, "nothing.svg").is_err());
    h.get_by_label("無法匯出：請至少勾選一項內容");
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
    std::thread::scope(|scope| {
        for part in Example::ALL.chunks(6) {
            scope.spawn(move || part.iter().for_each(|e| save(&mut open(SIZE, Some(e.spec())), e.key())));
        }
    });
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
    let mut h = open(SIZE, Some(Example::Groove.spec()));
    click(&mut h, "PDF");
    click(&mut h, "輸出躍度");
    save(&mut h, "page");
}
