//! Page with the charts of the motion and the calculated values as PDF, PNG or SVG file. egui lays it out with the code of the
//! window, but without one, so that the command line and the MCP server can write it, too.

use super::sheet::{legend, Sheet};
use super::{charts, fonts};
use crate::geom::plain;
use crate::model::{Content, Format, Model};
use crate::params::{CamKind, ConjugateForm, Tip, Turn};
use crate::plan::Plan;
use crate::render::encode_png;
use eframe::egui::{self, pos2, vec2, Align, Color32, Layout, Pos2, Rect, RichText, Shape, Stroke, Ui};
use eframe::epaint::{ColorMode, TextShape};
use resvg::tiny_skia::{Pixmap, Transform};
use resvg::usvg::{fontdb, Options, Tree};
use std::fmt::Write;
use std::sync::{Arc, OnceLock};

/// A4 at 96 dpi.
const PAPER: [f32; 2] = [794.0, 1123.0];
const MARGIN: f32 = 44.0;
/// Heights of a chart: in pictures, and on paper, where the charts share the space that is left.
const CHART: f32 = 150.0;
const ON_PAPER: [f32; 2] = [86.0, 210.0];
/// Height of the drawing in pictures; on paper it has its own page.
const DRAWING: f32 = 620.0;
/// Pixels of a PNG file per unit of the page: 192 dpi.
const SCALE: f32 = 2.0;

/// What the cam and its follower are.
fn title(plan: &Plan) -> String {
    let spec = &plan.spec;
    let form = match spec.body.conjugate_form {
        _ if !spec.stepped() && !spec.ridged() => String::new(),
        form => format!("共軛{}", ConjugateForm::label_zh(form)),
    };
    let movement = if spec.oscillating() { "擺動" } else { "直動" };
    let (cam, follower) = match (spec.cam, spec.follower.tip) {
        (CamKind::Constant, Tip::Flat) => ("等寬凸輪", "平面框架從動件".into()),
        (CamKind::Constant, _) => ("等徑凸輪", "雙滾子從動件".into()),
        (CamKind::Index, _) => (spec.cam.label_zh(), format!("{} · {} 工位轉盤", spec.body.index_form.label_zh(), spec.body.stations)),
        (CamKind::Plate | CamKind::Linear, tip) => (spec.cam.label_zh(), format!("{movement}{}從動件", tip.label_zh())),
        _ if spec.cam == CamKind::Conjugate || !form.is_empty() => (spec.cam.label_zh(), format!("{movement}雙滾子從動件")),
        _ => (spec.cam.label_zh(), format!("{movement}{}從動件", Tip::Roller.label_zh())),
    };
    [cam, &form, &follower].into_iter().filter(|t| !t.is_empty()).collect::<Vec<_>>().join(" · ")
}

fn turning(plan: &Plan) -> (&'static str, String) {
    (if plan.spec.motion.direction == Turn::Cw { "順時針" } else { "逆時針" }, format!("{} rpm", plain(plan.spec.motion.rpm, 2)))
}

/// Draws the page and returns its height.
fn draw(ui: &mut Ui, model: &Model, name: &str, show: &[Content], paper: bool) -> f32 {
    let plan = &model.plan;
    let area = Rect::from_min_size(pos2(MARGIN, MARGIN), vec2(PAPER[0] - 2.0 * MARGIN, f32::INFINITY));
    let mut ui = ui.new_child(egui::UiBuilder::new().max_rect(area).layout(Layout::top_down(Align::Min)));
    let ui = &mut ui;
    // the gray of the window is too pale on paper
    ui.visuals_mut().weak_text_color = Some(charts::INK_2);
    ui.horizontal(|ui| {
        ui.label(RichText::new(title(plan)).size(20.0).strong());
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| ui.add(egui::Label::new(RichText::new(name).weak()).truncate()));
    });
    let rule = |ui: &mut Ui| {
        ui.add_space(4.0);
        let y = ui.cursor().top();
        ui.painter().hline(area.x_range(), y, Stroke::new(1.0_f32, Color32::from_gray(170)));
        ui.add_space(8.0);
    };
    rule(ui);
    if show.contains(&Content::Drawing) {
        ui.horizontal(|ui| {
            ui.label(RichText::new("尺寸圖").size(15.0).strong());
            ui.weak(format!("單位 mm · 材料 {} · 凸輪角度 0°", plan.spec.load.cam_material.label_zh()));
        });
        let size = vec2(area.width(), if paper { PAPER[1] - MARGIN - 44.0 - ui.cursor().top() } else { DRAWING });
        Sheet::for_paper(plan.clone()).paint(ui, size, 0.0, None);
        ui.weak(legend(plan));
        if show.len() > 1 {
            rule(ui);
        }
    }
    if show.contains(&Content::Results) {
        ui.label(RichText::new("計算結果").size(15.0).strong());
        ui.add_space(4.0);
        charts::results_ui(ui, plan, Some(model.volume()));
    }
    let count = show.iter().filter(|c| !matches!(c, Content::Results | Content::Drawing)).count();
    if count > 0 {
        if show.contains(&Content::Results) {
            rule(ui);
        }
        ui.horizontal(|ui| {
            ui.label(RichText::new("運動曲線").size(15.0).strong());
            let (direction, speed) = turning(plan);
            ui.weak(format!("橫軸是凸輪角度 · {direction} · {speed}"));
        });
        let left = (PAPER[1] - MARGIN - ui.cursor().top()) / count as f32;
        let each = if paper { left.clamp(ON_PAPER[0], ON_PAPER[1]) } else { CHART };
        // `paint` leaves some space below and needs some for the angles
        ui.allocate_ui(vec2(area.width(), each * count as f32), |ui| charts::paint(ui, plan, show, None));
    }
    ui.min_rect().bottom() + MARGIN
}

/// The font of the window as bytes that both libraries share.
struct Bytes(Arc<egui::FontData>);

impl AsRef<[u8]> for Bytes {
    fn as_ref(&self) -> &[u8] {
        &self.0.font
    }
}

/// The fonts of the window, and the name of the first one.
fn typefaces() -> &'static (Arc<fontdb::Database>, String) {
    static FACES: OnceLock<(Arc<fontdb::Database>, String)> = OnceLock::new();
    FACES.get_or_init(|| {
        let (mut db, mut fonts) = (fontdb::Database::new(), fonts());
        let order = fonts.families.remove(&egui::FontFamily::Proportional).unwrap_or_default();
        for font in order.iter().filter_map(|name| fonts.font_data.remove(name)) {
            db.load_font_source(fontdb::Source::Binary(Arc::new(Bytes(font))));
        }
        let first = db.faces().next().and_then(|f| f.families.first()).map_or("sans-serif".into(), |f| f.0.clone());
        (Arc::new(db), first)
    })
}

fn escape(text: &str) -> String {
    text.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;").replace('"', "&quot;")
}

/// Value of a `fill` or `stroke` attribute, with the opacity.
fn paint(what: &str, color: Color32) -> String {
    let [r, g, b, a] = color.to_srgba_unmultiplied();
    let opacity = if a < 255 { format!(" {what}-opacity=\"{}\"", plain(a as f64 / 255.0, 3)) } else { String::new() };
    if a == 0 { format!(" {what}=\"none\"") } else { format!(" {what}=\"#{r:02x}{g:02x}{b:02x}\"{opacity}") }
}

fn outline(stroke: Stroke) -> String {
    if stroke.is_empty() { String::new() } else { format!("{} stroke-width=\"{}\"", paint("stroke", stroke.color), stroke.width) }
}

fn number(v: f32) -> String {
    plain(v as f64, 2)
}

/// Appends a shape of egui as SVG elements.
fn element(out: &mut String, shape: &Shape) {
    let polyline = |points: &[Pos2]| points.iter().map(|p| format!("{},{}", number(p.x), number(p.y))).collect::<Vec<_>>().join(" ");
    let _ = match shape {
        Shape::Vec(shapes) => return shapes.iter().for_each(|s| element(out, s)),
        Shape::LineSegment { points, stroke } => writeln!(out, "<polyline points=\"{}\" fill=\"none\"{}/>", polyline(points), outline(*stroke)),
        Shape::Path(p) => {
            let color = if let ColorMode::Solid(c) = p.stroke.color { c } else { Color32::BLACK };
            let kind = if p.closed { "polygon" } else { "polyline" };
            let line = outline(Stroke::new(p.stroke.width, color));
            writeln!(out, "<{kind} points=\"{}\"{}{line} stroke-linejoin=\"round\"/>", polyline(&p.points), paint("fill", p.fill))
        }
        Shape::Rect(r) => {
            let (at, size) = (r.rect.min, r.rect.size());
            let place = format!("x=\"{}\" y=\"{}\" width=\"{}\" height=\"{}\"", number(at.x), number(at.y), number(size.x), number(size.y));
            writeln!(out, "<rect {place}{}{}/>", paint("fill", r.fill), outline(r.stroke))
        }
        Shape::Circle(c) => {
            let place = format!("cx=\"{}\" cy=\"{}\" r=\"{}\"", number(c.center.x), number(c.center.y), number(c.radius));
            writeln!(out, "<circle {place}{}{}/>", paint("fill", c.fill), outline(c.stroke))
        }
        // one path, so that nothing shows between the triangles
        Shape::Mesh(m) if !m.vertices.is_empty() => {
            let at = |i: &u32| m.vertices[*i as usize].pos;
            let corner = |i: &u32| format!("{},{}", number(at(i).x), number(at(i).y));
            let flat = |t: &&[u32]| ((at(&t[1]) - at(&t[0])).x * (at(&t[2]) - at(&t[0])).y - (at(&t[1]) - at(&t[0])).y * (at(&t[2]) - at(&t[0])).x).abs() < 1e-6;
            let d: String = m.indices.chunks_exact(3).filter(|t| !flat(t)).map(|t| format!("M{} L{} L{}Z", corner(&t[0]), corner(&t[1]), corner(&t[2]))).collect();
            writeln!(out, "<path d=\"{d}\"{}/>", paint("fill", m.vertices[0].color))
        }
        Shape::Text(t) => return words(out, t),
        Shape::Noop => return,
        other => {
            debug_assert!(false, "{other:?} is missing in the file");
            return;
        }
    };
}

fn words(out: &mut String, t: &TextShape) {
    let Some(format) = t.galley.job.sections.first().map(|s| &s.format) else { return };
    let color = t.override_text_color.unwrap_or(if format.color == Color32::PLACEHOLDER { t.fallback_color } else { format.color });
    for row in &t.galley.rows {
        let text: String = row.glyphs.iter().map(|g| g.chr).collect();
        let Some(first) = row.glyphs.first().filter(|_| !text.trim().is_empty()) else { continue };
        let at = t.pos + row.pos.to_vec2() + first.pos.to_vec2();
        let place = format!("x=\"{}\" y=\"{}\" font-size=\"{}\"", number(at.x), number(at.y), format.font_id.size);
        let _ = writeln!(out, "<text {place}{}>{}</text>", paint("fill", color), escape(&text));
    }
}

/// The page as SVG.
fn svg(model: &Model, name: &str, show: &[Content], paper: bool) -> String {
    let ctx = egui::Context::default();
    ctx.set_theme(egui::Theme::Light);
    ctx.set_fonts(fonts());
    // finer places for the text
    ctx.set_pixels_per_point(SCALE);
    let screen = Some(Rect::from_min_size(Pos2::ZERO, vec2(PAPER[0], 4.0 * PAPER[1])));
    let mut height = 0.0;
    // the columns of a table have their final width only when it is shown again
    let mut run = || ctx.run_ui(egui::RawInput { screen_rect: screen, ..Default::default() }, |ui| height = draw(ui, model, name, show, paper));
    let _ = run();
    let shapes = run().shapes;
    if paper {
        height = height.max(PAPER[1]);
    }
    let (width, height) = (PAPER[0], height.ceil());
    let family = escape(&typefaces().1);
    let mut out = format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{width}\" height=\"{height}\" viewBox=\"0 0 {width} {height}\" \
         font-family=\"'{family}', 'Microsoft JhengHei', 'PingFang TC', 'Noto Sans CJK TC', sans-serif\" xml:space=\"preserve\">\n\
         <title>{}</title>\n<rect width=\"{width}\" height=\"{height}\" fill=\"#ffffff\"/>\n",
        escape(&title(&model.plan))
    );
    let mut clips = 0;
    for s in &shapes {
        let (clip, needs) = (s.clip_rect, s.shape.visual_bounding_rect());
        // only a few lines of drawings reach beyond their area
        let cut = needs.is_finite() && !clip.expand(1.0).contains_rect(needs) && !matches!(s.shape, Shape::Text(_));
        if cut {
            clips += 1;
            let (at, size) = (clip.min, clip.size());
            let _ = write!(
                out,
                "<clipPath id=\"c{clips}\"><rect x=\"{}\" y=\"{}\" width=\"{}\" height=\"{}\"/></clipPath>\n<g clip-path=\"url(#c{clips})\">\n",
                number(at.x), number(at.y), number(size.x), number(size.y)
            );
        }
        element(&mut out, &s.shape);
        if cut {
            out += "</g>\n";
        }
    }
    out + "</svg>\n"
}

/// What stands on every sheet of paper.
fn pages(show: &[Content]) -> Vec<Vec<Content>> {
    let (drawing, rest): (Vec<Content>, Vec<Content>) = show.iter().partition(|c| **c == Content::Drawing);
    [drawing, rest].into_iter().filter(|p| !p.is_empty()).collect()
}

/// A file with one page for every picture.
fn pdf(trees: &[Tree]) -> Result<Vec<u8>, String> {
    use pdf_writer::{Content as Drawn, Finish, Name, Pdf, Rect as Area, Ref};
    // points per unit of the page
    const POINT: f32 = 0.75;
    let mut last = Ref::new(1);
    let (catalog, list) = (last.bump(), last.bump());
    let mut out = Pdf::new();
    let mut kids = Vec::new();
    for tree in trees {
        let (chunk, picture) = svg2pdf::to_chunk(tree, Default::default()).map_err(|e| e.to_string())?;
        let mut known = std::collections::HashMap::new();
        let chunk = chunk.renumber(|old| *known.entry(old).or_insert_with(|| last.bump()));
        let picture = known[&picture];
        let (page, content) = (last.bump(), last.bump());
        let (w, h) = (tree.size().width() * POINT, tree.size().height() * POINT);
        let mut p = out.page(page);
        p.media_box(Area::new(0.0, 0.0, w, h)).parent(list).contents(content);
        p.resources().x_objects().pair(Name(b"S"), picture);
        p.finish();
        let mut drawn = Drawn::new();
        drawn.save_state().transform([w, 0.0, 0.0, h, 0.0, 0.0]).x_object(Name(b"S")).restore_state();
        out.stream(content, &drawn.finish());
        out.extend(&chunk);
        kids.push(page);
    }
    out.catalog(catalog).pages(list);
    out.pages(list).count(kids.len() as i32).kids(kids);
    Ok(out.finish())
}

/// Contents of a PDF, PNG or SVG file. `name` stands in the corner of the page.
pub fn file(model: &Model, name: &str, format: Format, show: &[Content]) -> Result<Vec<u8>, String> {
    if show.is_empty() {
        return Err("請至少選擇一項內容 (choose at least one content of the page)".into());
    }
    let (db, family) = typefaces();
    let options = Options { fontdb: db.clone(), font_family: family.clone(), ..Default::default() };
    let read = |text: &str| Tree::from_str(text, &options).map_err(|e| e.to_string());
    if format == Format::Pdf {
        return pdf(&pages(show).iter().map(|show| read(&svg(model, name, show, true))).collect::<Result<Vec<_>, _>>()?);
    }
    let text = svg(model, name, show, false);
    if format == Format::Svg {
        return Ok(text.into_bytes());
    }
    let tree = read(&text)?;
    let size = tree.size().to_int_size().scale_by(SCALE).ok_or("the picture is empty")?;
    let mut picture = Pixmap::new(size.width(), size.height()).ok_or("the picture is too large")?;
    resvg::render(&tree, Transform::from_scale(SCALE, SCALE), &mut picture.as_mut());
    encode_png(size.width() as usize, size.height() as usize, picture.data(), true)
}

/// Table of the calculated values with warnings and notes.
pub fn results_csv(model: &Model) -> String {
    let plan = &model.plan;
    // spreadsheets recognize the encoding by the mark at the beginning
    let mut out = String::from("\u{feff}項目,數值,單位\r\n");
    let mut line = |name: &str, value: &str, unit: &str| {
        let quoted = if value.contains([',', '"', '\n']) { format!("\"{}\"", value.replace('"', "\"\"")) } else { value.into() };
        let _ = write!(out, "{name},{quoted},{unit}\r\n");
    };
    line("種類", &title(plan), "");
    line("轉動方向", turning(plan).0, "");
    line("轉速", &plain(plan.spec.motion.rpm, 4), "rpm");
    line("凸輪材料", plan.spec.load.cam_material.label_zh(), "");
    line("滾子材料", plan.spec.load.follower_material.label_zh(), "");
    line("從動件質量", &plain(plan.spec.load.mass, 4), "kg");
    line("外力", &plain(plan.spec.load.force, 4), "N");
    for (name, value, unit) in charts::results(plan, Some(model.volume())).into_iter().flat_map(|item| item.cells) {
        // the radius of a straight or missing part
        if value < 1e6 || !name.contains("曲率半徑") { line(name, &plain(value, 4), &unit) } else { line(name, "無", "") }
    }
    plan.msg.warnings.iter().for_each(|w| line("警告", w, ""));
    plan.msg.notes.iter().for_each(|n| line("說明", n, ""));
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::Example;
    use resvg::usvg::{Group, Node};

    fn tree(text: &str) -> Tree {
        let (db, family) = typefaces();
        Tree::from_str(text, &Options { fontdb: db.clone(), font_family: family.clone(), ..Default::default() }).unwrap()
    }

    /// Words of all texts and the places they cover.
    fn texts(group: &Group, out: &mut Vec<(String, resvg::usvg::Rect)>) {
        for node in group.children() {
            match node {
                Node::Group(g) => texts(g, out),
                Node::Text(t) => out.push((t.chunks().iter().map(|c| c.text()).collect(), t.abs_bounding_box())),
                _ => {}
            }
        }
    }

    /// For every kind of cam all values and charts are on one page of paper, and no text covers another one or leaves the page.
    #[test]
    fn everything_fits_on_the_paper() {
        for e in Example::ALL {
            let model = Model::of(&e.spec(), None).unwrap();
            let drawing = tree(&svg(&model, "a cam", &[Content::Drawing], true));
            assert_eq!(drawing.size().height(), PAPER[1], "{e:?}");
            let mut words = Vec::new();
            texts(drawing.root(), &mut words);
            assert!(words.len() > 6 && words.iter().all(|w| w.1.right() < PAPER[0] - MARGIN + 8.0 && w.1.bottom() < PAPER[1] - 20.0), "{e:?} {words:?}");
            let page = tree(&svg(&model, "a cam", &pages(&Content::ALL)[1], true));
            assert_eq!((page.size().width(), page.size().height()), (PAPER[0], PAPER[1]), "{e:?}");
            let mut found = Vec::new();
            texts(page.root(), &mut found);
            for item in charts::results(&model.plan, Some(model.volume())) {
                assert!(found.iter().any(|t| t.0 == item.name) && found.iter().any(|t| t.0 == item.text), "{e:?}: {} {}", item.name, item.text);
            }
            for (i, (text, a)) in found.iter().enumerate() {
                let inside = a.left() > MARGIN - 1.0 && a.right() < PAPER[0] - MARGIN + 8.0 && a.top() > MARGIN - 8.0 && a.bottom() < PAPER[1] - 20.0;
                assert!(inside, "{e:?}: {text} at {a:?}");
                for (other, b) in &found[..i] {
                    // boxes include the space above and below the letters
                    let [wide, high] = [a.right().min(b.right()) - a.left().max(b.left()), a.bottom().min(b.bottom()) - a.top().max(b.top())];
                    assert!(wide < 1.0 || high < 7.0, "{e:?}: {text} covers {other}, {wide} x {high}");
                }
            }
        }
    }

    #[test]
    fn only_the_wanted_contents() {
        let model = Model::of(&Example::GrooveConjugate.spec(), None).unwrap();
        let mut heights = Vec::new();
        for what in Content::ALL {
            let text = svg(&model, "cam", &[what], false);
            let has = |c: Content| text.contains(&format!(">{}", c.label_zh()));
            assert_eq!(Content::ALL.map(has), Content::ALL.map(|c| c == what), "{what:?}");
            heights.push(tree(&text).size().height());
        }
        // pictures are as high as their contents
        assert!(heights.iter().zip(Content::ALL).all(|(h, c)| *h > 200.0 && *h < if c == Content::Drawing { 820.0 } else { 400.0 }), "{heights:?}");
        assert!(file(&model, "cam", Format::Png, &[]).is_err());
    }

    #[test]
    fn pages_in_every_format() {
        let model = Model::of(&Example::Diagram.spec(), None).unwrap();
        let get = |format| file(&model, "<R&D>", format, &[Content::Position, Content::Results]).unwrap();
        let pdf = get(Format::Pdf);
        let count = |data: &[u8]| data.windows(12).filter(|w| w == b"/Type /Page\n").count();
        assert_eq!([count(&pdf), count(&file(&model, "two", Format::Pdf, &Content::ALL).unwrap())], [1, 2]);
        assert!(pdf.starts_with(b"%PDF-") && pdf.len() > 10_000 && pdf.len() < 300_000, "{}", pdf.len());
        let svg = String::from_utf8(get(Format::Svg)).unwrap();
        assert!(svg.contains("&lt;R&amp;D&gt;"));
        let png = get(Format::Png);
        let mut reader = png::Decoder::new(std::io::Cursor::new(&png)).read_info().unwrap();
        let mut data = vec![0; reader.output_buffer_size().unwrap()];
        let info = reader.next_frame(&mut data).unwrap();
        assert_eq!((info.width as f32, info.height as f32), (SCALE * PAPER[0], SCALE * tree(&svg).size().height()));
        // white around it, and the blue line in between
        assert_eq!(data[..4], [255; 4]);
        let blue = charts::SERIES[0].to_array();
        assert!(data.chunks(4).filter(|p| *p == blue).count() > 1000);
    }

    /// Three columns, and the numbers are those of the calculation.
    #[test]
    fn values_for_spreadsheets() {
        for e in Example::ALL {
            let model = Model::of(&e.spec(), None).unwrap();
            let text = results_csv(&model);
            let lines: Vec<Vec<&str>> = text.trim_start_matches('\u{feff}').lines().map(|l| l.split(',').collect()).collect();
            assert!(lines.len() > 12 && lines.iter().all(|l| l.len() == 3 || l[1].starts_with('"')), "{text}");
            let get = |name: &str| lines.iter().find(|l| l[0] == name).unwrap_or_else(|| panic!("{name}: {text}"))[1].parse::<f64>().unwrap();
            assert!((get("凸輪體積") - model.volume() / 1000.0).abs() < 1e-4);
            let k = charts::per_unit(&model.plan);
            assert!((get("行程") - model.plan.course.range[1] * k).abs() < 1e-4 && (get("最大速度") - model.plan.peaks.velocity * k).abs() < 1e-4);
        }
    }
}
