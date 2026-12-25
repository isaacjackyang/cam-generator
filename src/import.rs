//! Motion curves from tables: a CSV or text file with cam angles and positions becomes a drawn position diagram.

use crate::motion::Drawn;
use crate::params::{limits, Cycle, Diagram, DiagramPoint, Law, LineKind};
use std::f64::consts::TAU;

/// A curve that has been read.
#[derive(Clone, Debug)]
pub struct Imported {
    pub diagram: Diagram,
    /// Rows of the table that were used.
    pub rows: usize,
    /// Largest distance between a row and the finished motion [units of the positions].
    pub deviation: f64,
    /// Difference between the highest and the lowest position.
    pub stroke: f64,
    /// How much the positions have been moved so that the lowest one is 0.
    pub moved: f64,
}

impl Imported {
    pub fn text(&self, unit: &str) -> String {
        let n = |v: f64| crate::geom::plain(v, 4);
        let moved = if self.moved.abs() > 1e-9 { format!("；最低點原本是 {} {unit}，已移到 0", n(-self.moved)) } else { String::new() };
        format!("已讀取 {} 列，用 {} 個點表示，行程 {} {unit}，和原始資料最多差 {} {unit}{moved}", self.rows, self.diagram.points.len(), n(self.stroke), n(self.deviation))
    }
}

/// Fields of a line. Tabs, semicolons, commas or spaces divide them; a comma may be a decimal mark if something else divides.
fn fields(line: &str) -> Vec<String> {
    // a unit in brackets belongs to the name before it
    let line = &line.replace(" (", "(").replace(" [", "[");
    let by = [';', '\t'].into_iter().find(|c| line.contains(*c));
    let parts: Vec<&str> = match by {
        Some(c) => line.split(c).collect(),
        None if line.contains(',') => line.split(',').collect(),
        None => line.split_whitespace().collect(),
    };
    let clean = |t: &str| t.trim().trim_matches('"').trim().to_string();
    parts.into_iter().map(|t| if by.is_some() { clean(t).replace(',', ".") } else { clean(t) }).collect()
}

fn number(text: &str) -> Option<f64> {
    text.trim_end_matches(['°', '度']).trim().parse::<f64>().ok().filter(|v| v.is_finite())
}

/// Columns of the angle and the position by the names in the first line.
fn columns(names: &[String]) -> (Option<usize>, Option<usize>, bool) {
    let names: Vec<String> = names.iter().map(|n| n.to_lowercase()).collect();
    let find = |words: &[&str], not: &[&str]| names.iter().position(|n| words.iter().any(|w| n.contains(w)) && !not.iter().any(|w| n.contains(w)));
    let angle = find(&["cam_angle", "角度", "angle", "theta", "θ", "deg", "rad", "phase", "相位"], &["壓力", "pressure", "position", "位置", "radius"]);
    let position = find(&["position", "位置", "位移", "displacement", "lift", "升程", "高度", "height", "stroke"], &[]).or_else(|| names.iter().position(|n| n == "s" || n == "y" || n.starts_with("s ") || n.starts_with("s(")));
    let radians = angle.is_some_and(|i| names[i].contains("rad") || names[i].contains("弧度"));
    (angle, position, radians)
}

/// Angles [deg] and positions of a table, in the order of the angles. `open`: 360 degrees is not the same place as 0.
fn table(text: &str, open: bool) -> Result<Vec<[f64; 2]>, String> {
    let lines: Vec<Vec<String>> = text.trim_start_matches('\u{feff}').lines().filter(|l| !l.trim().is_empty() && !l.trim_start().starts_with('#')).map(fields).collect();
    let numbers = |l: &Vec<String>| l.iter().filter(|f| number(f).is_some()).count();
    let start = lines.iter().position(|l| numbers(l) > 0 && number(&l[0]).is_some()).ok_or("檔案裡沒有數字 (no numbers found in the file)")?;
    let (angle, position, radians) = if start > 0 { columns(&lines[start - 1]) } else { (None, None, false) };
    let single = lines[start].len() == 1;
    let a = angle.unwrap_or(0);
    let p = position.unwrap_or(if single { 0 } else if a == 0 { 1 } else { 0 });
    let mut rows = Vec::new();
    for (i, l) in lines[start..].iter().enumerate() {
        let get = |k: usize| l.get(k).and_then(|f| number(f));
        let row = if single { get(0).map(|v| [i as f64, v]) } else { get(a).zip(get(p)).map(|(a, p)| [a, p]) };
        match row {
            Some(row) => rows.push(row),
            // remarks may follow the table
            None if numbers(l) == 0 => {}
            None => return Err(format!("第 {} 列看不懂：需要角度與位置兩個數字 (row {} needs an angle and a position)", start + i + 1, start + i + 1)),
        }
    }
    let count = rows.len();
    if count < 3 {
        return Err("至少需要 3 列資料 (at least 3 rows are needed)".into());
    }
    if single {
        rows.iter_mut().for_each(|r| r[0] *= 360.0 / if open { count - 1 } else { count } as f64);
    } else if radians {
        // without the traces of rounded radians
        rows.iter_mut().for_each(|r| r[0] = (r[0].to_degrees() * 1e3).round() / 1e3);
    }
    let first = rows.iter().map(|r| r[0]).fold(f64::INFINITY, f64::min);
    let last = rows.iter().map(|r| r[0]).fold(f64::NEG_INFINITY, f64::max);
    if last - first > 360.0 + 1e-6 {
        return Err(format!("角度的範圍是 {}°，超過一圈 360° (the angles span more than one turn)", crate::geom::plain(last - first, 3)));
    }
    if last - first < 30.0 {
        let hint = if last - first < 6.4 { "；如果是弧度，欄位名稱要含有 rad" } else { "" };
        return Err(format!("角度的範圍只有 {}°，單位必須是度{hint} (the angles must be in degrees and cover the turn)", crate::geom::plain(last - first, 3)));
    }
    if open {
        let shift = if first < 0.0 || last > 360.0 { first } else { 0.0 };
        rows.iter_mut().for_each(|r| r[0] = (((r[0] - shift) * 1e6).round() / 1e6).min(360.0));
    } else {
        rows.iter_mut().for_each(|r| r[0] = ((r[0].rem_euclid(360.0)) * 1e6).round() / 1e6 % 360.0);
    }
    rows.sort_by(|x, y| x[0].total_cmp(&y[0]));
    // 0 and 360 degrees are the same place
    rows.dedup_by(|x, y| (x[0] - y[0]).abs() < 1e-6);
    Ok(rows)
}

/// The rows below 180 degrees, and the same again as the follower comes back.
fn both_halves(rows: &[[f64; 2]]) -> Result<Vec<[f64; 2]>, String> {
    let first: Vec<[f64; 2]> = rows.iter().copied().filter(|r| r[0] < 180.0 - 1e-6).collect();
    let reaches = rows.iter().any(|r| r[0] > 180.0 - limits::MIN_ANGLE);
    if first.len() < 3 || !reaches {
        return Err("這種凸輪需要前半圈 0° ~ 180° 的資料 (the table has to cover the first half of the turn)".into());
    }
    // the position at 180 degrees belongs to it
    let known = rows.iter().take_while(|r| r[0] <= 180.0 + 1e-6).map(|r| r[1]);
    let (lo, hi) = known.fold((f64::INFINITY, f64::NEG_INFINITY), |m, v| (m.0.min(v), m.1.max(v)));
    Ok(first.iter().copied().chain(first.iter().map(|r| [r[0] + 180.0, lo + hi - r[1]])).collect())
}

/// Reads a table and finds as few points as possible whose curve follows it. `cycle`: what the angles stand for.
pub fn motion(text: &str, cycle: Cycle) -> Result<Imported, String> {
    let open = cycle == Cycle::Open;
    let mut read = table(text, open)?;
    let lowest = read.iter().map(|r| r[1]).fold(f64::INFINITY, f64::min);
    let stroke = read.iter().map(|r| r[1]).fold(f64::NEG_INFINITY, f64::max) - lowest;
    if !(stroke > 1e-6 && stroke <= limits::MAX_LENGTH) {
        return Err("位置沒有變化，從動件不會移動 (the positions do not change)".into());
    }
    read.iter_mut().for_each(|r| r[1] = ((r[1] - lowest) * 1e6).round() / 1e6);
    let rows = if cycle == Cycle::Half { both_halves(&read)? } else { read.clone() };
    // those before `count` can become points
    let n = rows.len();
    let count = if cycle == Cycle::Half { n / 2 } else { n };
    let same = |a: f64, b: f64| (a - b).abs() <= 2e-5 * stroke;
    let y = |i: usize| rows[i % n][1];
    let gap = |i: usize, k: usize| {
        let off = rows[k % n][0] - rows[i % n][0];
        // 0 and 360 degrees are different places of an open motion
        if open { off.abs() } else { off.rem_euclid(360.0) }
    };

    // the turning points and the ends of the dwells have to stay
    let mut chosen: Vec<usize> = Vec::new();
    for i in 0..count {
        if open && (i == 0 || i + 1 == n) {
            chosen.push(i);
            continue;
        }
        let (before, after) = (y(i + n - 1), y(i + 1));
        let level = [same(before, y(i)), same(after, y(i))];
        let turns = !level[0] && !level[1] && (y(i) - before) * (after - y(i)) < 0.0;
        // a dwell of two rows at least
        if turns || level[0] != level[1] {
            chosen.push(i);
        }
    }
    if chosen.is_empty() {
        chosen.push((0..count).min_by(|a, b| y(*a).total_cmp(&y(*b))).expect("rows"));
    }
    // neighbors that are too close together: rather the first one
    let mut kept: Vec<usize> = Vec::new();
    for i in chosen {
        if kept.last().is_none_or(|k| gap(*k, i) >= limits::MIN_ANGLE) {
            kept.push(i);
        } else if open && i + 1 == n && kept.len() > 1 {
            // but the end of an open motion has to stay
            kept.pop();
            kept.push(i);
        }
    }
    if !open && kept.len() > 1 && gap(kept[kept.len() - 1], kept[0] + count) < limits::MIN_ANGLE {
        kept.pop();
    }
    if kept.len() < 2 {
        let far = (0..count).filter(|i| gap(*i, kept[0]).min(gap(kept[0], *i)) >= limits::MIN_ANGLE);
        let far = far.max_by(|a, b| (y(*a) - y(kept[0])).abs().total_cmp(&(y(*b) - y(kept[0])).abs()));
        kept.push(far.ok_or("資料太少 (too few rows)")?);
        kept.sort();
    }
    if kept.len() > limits::POINTS {
        return Err(format!("曲線的轉折超過 {} 個，請先把資料平滑化 (the curve turns more than {} times: smooth the data first)", limits::POINTS, limits::POINTS));
    }

    let build = |kept: &[usize]| -> Diagram {
        let last = kept.len() - 1;
        let point = |k: usize| {
            let i = kept[k];
            // where the line ends that begins here; after the last point of an open motion nothing moves
            let next = if k < last { kept[k + 1] } else { kept[0] + count };
            let position = rows[i][1];
            // both ends of a dwell are equally high
            let dwell = open && k == last || same(position, y(next)) && (0..(next % n + n - i) % n).all(|s| same(y(i + s), position));
            let angle = if open { rows[i][0].min(360.0 - limits::MIN_ANGLE) } else { rows[i][0] };
            DiagramPoint { angle, position, line: if dwell { LineKind::Straight } else { LineKind::Curve }, law: Law::default(), rounding: 0.0 }
        };
        let mut points: Vec<DiagramPoint> = (0..kept.len()).map(point).collect();
        // the end of an open motion has been moved
        if open && last > 1 && points[last].angle - points[last - 1].angle < limits::MIN_ANGLE {
            points.remove(last - 1);
        }
        let turn = cycle == Cycle::Turn;
        for k in 0..if turn { points.len() } else { points.len() - 1 } {
            let next = (k + 1) % points.len();
            if points[k].line == LineKind::Straight {
                points[next].position = points[k].position;
            }
        }
        Diagram { points, ..Diagram::default() }
    };
    // where the finished motion is furthest from the table
    let worst = |kept: &[usize], diagram: &Diagram| -> Result<(f64, Option<usize>), String> {
        let drawn = Drawn::of(diagram, 1.0, cycle)?;
        let start = diagram.points[0].angle.to_radians();
        let off = |r: &[f64; 2]| {
            let angle = r[0].to_radians();
            (drawn.position(if angle < start - 1e-12 { angle + TAU } else { angle }) - r[1]).abs()
        };
        let most = read.iter().map(off).fold(0.0, f64::max);
        let (mut at, mut most_free) = (None, 0.0f64);
        for (i, r) in rows[..count].iter().enumerate() {
            let off = off(r);
            let near = |k: usize| gap(k, i).min(gap(i, k)) < limits::MIN_ANGLE;
            if off > most_free && !kept.iter().any(|k| near(*k) || !open && near(k + count)) {
                (most_free, at) = (off, Some(i));
            }
        }
        Ok((most, at.filter(|_| most_free > 0.0)))
    };
    let mut diagram = build(&kept);
    let (mut off, mut at) = worst(&kept, &diagram)?;
    let mut best = (off, diagram.clone());
    while off > 2e-4 * stroke && kept.len() < limits::POINTS {
        let Some(i) = at else { break };
        kept.insert(kept.partition_point(|k| *k < i), i);
        diagram = build(&kept);
        (off, at) = worst(&kept, &diagram)?;
        if off < best.0 {
            best = (off, diagram.clone());
        }
    }
    Ok(Imported { diagram: best.1, rows: read.len(), deviation: best.0, stroke, moved: -lowest })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drawing::csv;
    use crate::motion::Course;
    use crate::params::{CamSpec, Example, MotionSource};
    use crate::plan::Plan;

    /// The table that this program writes gives the same motion again.
    #[test]
    fn exported_tables_come_back() {
        for (e, limit) in [(Example::PlateRoller, 4e-3), (Example::Diagram, 1.5e-2), (Example::PlateArm, 4e-3), (Example::Barrel, 4e-3), (Example::ConstantBreadth, 4e-3), (Example::Linear, 6e-3), (Example::IndexCylindrical, 4e-3), (Example::IndexGloboidal, 4e-3)] {
            let spec = e.spec();
            let plan = Plan::new(&spec).unwrap();
            let got = motion(&csv(&plan, 1.0), spec.cam.cycle()).unwrap();
            assert_eq!(got.rows, if spec.cam.cycle() == Cycle::Open { 361 } else { 360 });
            let mut m = spec.motion.clone();
            (m.source, m.diagram) = (MotionSource::Diagram, got.diagram.clone());
            let unit = if spec.oscillating() { 1f64.to_radians() } else { 1.0 };
            let course = Course::of(&m, unit, spec.cam.cycle()).unwrap();
            let lift = plan.course.range[1];
            // a cam can be made from it
            Plan::new(&CamSpec { motion: m.clone(), ..spec.clone() }).unwrap_or_else(|x| panic!("{e:?}: {x}"));
            let off = (0..720).map(|i| i as f64 * 0.5f64.to_radians()).map(|a| (course.jet(a)[0] - plan.course.jet(a)[0]).abs()).fold(0.0, f64::max);
            assert!(off < limit * lift, "{e:?} {off} of {lift} with {} points, {}", got.diagram.points.len(), got.deviation);
        }
    }

    #[test]
    fn many_kinds_of_tables() {
        let wave = |i: usize| 5.0 - 5.0 * (TAU * i as f64 / 36.0).cos();
        let rows = |f: &dyn Fn(usize) -> String| (0..=36).map(f).collect::<Vec<_>>().join("\r\n");
        let tables = [
            rows(&|i| format!("{},{:.4}", i * 10, wave(i))),
            format!("位移 (mm)\t角度 (°)\n{}", rows(&|i| format!("{:.4}\t{}", wave(i) - 3.0, i * 10))),
            format!("angle;height\n{}", rows(&|i| format!("{};{}", i * 10, format!("{:.4}", wave(i)).replace('.', ",")))),
            format!("# a remark\ntheta (rad) s\n{}", rows(&|i| format!("{:.6} {:.4}", (i as f64 * 10.0).to_radians(), wave(i)))),
            (0..36).map(|i| format!("{:.4}", wave(i))).collect::<Vec<_>>().join("\n"),
        ];
        for t in tables {
            let got = motion(&t, Cycle::Turn).unwrap_or_else(|e| panic!("{e}: {t}"));
            assert!((got.stroke - 10.0).abs() < 1e-3 && got.deviation < 0.02 && got.rows == 36, "{got:?}");
            assert!(got.diagram.points.iter().any(|p| (p.angle - 180.0).abs() < 1e-3 && (p.position - 10.0).abs() < 1e-3), "{t}");
        }
    }

    #[test]
    fn useless_tables() {
        for (t, word) in [("", "沒有數字"), ("0,1\n1,2", "3 列"), ("0,1\n90,1\n180,1\n270,1", "沒有變化"), ("0,0\n3,1\n6.28,0", "rad"), ("0,0\n400,1\n500,0", "一圈"), ("0,0\n90,x\n180,1\n", "第 2 列")] {
            let e = motion(t, Cycle::Turn).unwrap_err();
            assert!(e.contains(word), "{e}");
        }
        // half a turn needs its end
        assert!(motion("0,0\n30,1\n60,3\n90,5", Cycle::Half).unwrap_err().contains("前半圈"));
    }

    /// Half a turn is enough where the other half follows from it, and an open motion ends where it likes.
    #[test]
    fn other_cycles() {
        let rise = |a: f64| 6.0 * (a / 180.0 - (TAU * a / 180.0).sin() / TAU);
        let half: String = (0..=36).map(|i| 5.0 * i as f64).map(|a| format!("{a},{:.5}\n", rise(a))).collect();
        let got = motion(&half, Cycle::Half).unwrap();
        assert!(got.rows == 37 && got.deviation < 0.02 && got.diagram.points.iter().all(|p| p.angle < 180.0), "{got:?}");
        let open: String = (0..=36).map(|i| 10.0 * i as f64).map(|a| format!("{a},{:.5}\n", rise(0.5 * a))).collect();
        let got = motion(&open, Cycle::Open).unwrap();
        assert!(got.rows == 37 && got.deviation < 0.02 && got.diagram.points.last().unwrap().position == 6.0, "{got:?}");
    }
}
