//! STEP AP214 writer for exact B-rep solids (MANIFOLD_SOLID_BREP with planes,
//! cylinders, cones, circles, ellipses, lines and B-spline curves / surfaces).

use crate::brep::*;
use crate::geom::*;
use std::fmt::Write as _;
use std::io::{self, Write};
use std::time::{SystemTime, UNIX_EPOCH};

/// Where the text of a file goes.
enum Out<'a> {
    File(&'a mut dyn Write),
    /// Nowhere, only its length is counted.
    Length(usize),
}

/// Writes one entity after the other, so that a file can be larger than the memory.
struct W<'a> {
    out: Out<'a>,
    next: usize,
    /// The first failure; nothing is written after it.
    failed: io::Result<()>,
}

/// A length [mm].
fn real(v: f64) -> String {
    if !v.is_finite() || v.abs() < 1e-14 {
        return "0.".into();
    }
    let mut s = format!("{:.9}", v);
    if s.contains('.') {
        while s.ends_with('0') {
            s.pop();
        }
    }
    if !s.contains('.') {
        s.push('.');
    }
    if s == "-0." {
        s = "0.".into();
    }
    s
}

/// Part of a direction, an angle or a parameter. The size of a body multiplies its rounding: with nine decimals the edges
/// of a part with a diameter of one meter would lie 2e-7 mm beside its faces, and CAD programs allow 1e-7 mm.
fn ratio(v: f64) -> String {
    let rounded = (v * 1e15).round() / 1e15;
    if !rounded.is_finite() || rounded == 0.0 {
        return "0.".into();
    }
    let mut s = rounded.to_string();
    if !s.contains('.') {
        s.push('.');
    }
    s
}

/// Number of decimal digits.
fn digits(n: usize) -> usize {
    n.checked_ilog10().map_or(1, |d| d as usize + 1)
}

/// Length of [`real`], much faster than writing the number.
fn real_length(v: f64) -> usize {
    let billionths = (v.abs() * 1e9).round();
    if !(billionths < 9e15) {
        return real(v).len();
    }
    let n = billionths as usize;
    if n == 0 {
        return 2;
    }
    let (whole, mut fraction) = (n / 1_000_000_000, n % 1_000_000_000);
    let mut decimals = if fraction == 0 { 0 } else { 9 };
    while decimals > 0 && fraction % 10 == 0 {
        (fraction, decimals) = (fraction / 10, decimals - 1);
    }
    (v < 0.0) as usize + digits(whole) + 1 + decimals
}

/// String contents in the ISO 10303-21 alphabet; other characters become `\X2\....\X0\`.
fn step_str(s: &str) -> String {
    let mut out = String::new();
    for c in s.chars() {
        match c {
            '\'' => out.push_str("''"),
            '\\' => out.push_str(r"\\"),
            ' '..='~' => out.push(c),
            c if c.is_control() => {}
            c if (c as u32) < 0x10000 => {
                let _ = write!(out, r"\X2\{:04X}\X0\", c as u32);
            }
            c => {
                let _ = write!(out, r"\X4\{:08X}\X0\", c as u32);
            }
        }
    }
    out
}

/// Current time (UTC) in ISO 8601 format.
fn timestamp() -> String {
    let secs = SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |d| d.as_secs());
    let (y, m, d) = civil_date(secs / 86400);
    let s = secs % 86400;
    format!("{y:04}-{m:02}-{d:02}T{:02}:{:02}:{:02}+00:00", s / 3600, s / 60 % 60, s % 60)
}

/// Year, month and day of a number of days since 1970-01-01.
fn civil_date(days: u64) -> (u64, u64, u64) {
    // count from 0000-03-01, so that the leap day is the last day of a year
    let days = days + 719_468;
    let (era, day) = (days / 146_097, days % 146_097);
    let year = (day - day / 1460 + day / 36_524 - day / 146_096) / 365;
    let day = day - (365 * year + year / 4 - year / 100);
    let month = (5 * day + 2) / 153;
    let d = day - (153 * month + 2) / 5 + 1;
    let m = if month < 10 { month + 3 } else { month - 9 };
    (era * 400 + year + (m <= 2) as u64, m, d)
}

impl W<'_> {
    fn text(&mut self, text: std::fmt::Arguments) {
        match &mut self.out {
            Out::File(out) if self.failed.is_ok() => self.failed = out.write_fmt(text),
            Out::File(_) => {}
            Out::Length(n) => *n += text.to_string().len(),
        }
    }
    fn add(&mut self, body: String) -> usize {
        let id = self.next;
        self.next += 1;
        self.text(format_args!("#{id}={body};\n"));
        id
    }
    fn point(&mut self, p: V3) -> usize {
        if let Out::Length(n) = &mut self.out {
            // files consist mostly of points
            *n += "#=CARTESIAN_POINT('',(,,));\n".len() + digits(self.next) + [p.x, p.y, p.z].map(real_length).iter().sum::<usize>();
            self.next += 1;
            return self.next - 1;
        }
        self.add(format!("CARTESIAN_POINT('',({},{},{}))", real(p.x), real(p.y), real(p.z)))
    }
    fn dir(&mut self, d: V3) -> usize {
        let d = d.normalized();
        self.add(format!("DIRECTION('',({},{},{}))", ratio(d.x), ratio(d.y), ratio(d.z)))
    }
    fn axis2(&mut self, o: V3, z: V3, x: V3) -> usize {
        let p = self.point(o);
        let a = self.dir(z);
        let r = self.dir(x);
        self.add(format!("AXIS2_PLACEMENT_3D('',#{p},#{a},#{r})"))
    }
    fn refs(&self, ids: &[usize]) -> String {
        if let Out::Length(_) = self.out {
            // "#12,#13"
            return " ".repeat(ids.iter().map(|i| digits(*i) + 2).sum::<usize>().saturating_sub(1));
        }
        ids.iter().map(|i| format!("#{i}")).collect::<Vec<_>>().join(",")
    }
}

fn knots_mults(k: &[f64]) -> (Vec<usize>, Vec<f64>) {
    let mut mults = Vec::new();
    let mut vals: Vec<f64> = Vec::new();
    for &x in k {
        if let Some(last) = vals.last() {
            if (x - last).abs() <= 1e-12 {
                *mults.last_mut().unwrap() += 1;
                continue;
            }
        }
        vals.push(x);
        mults.push(1);
    }
    (mults, vals)
}

fn list_usize(v: &[usize]) -> String {
    v.iter().map(|x| x.to_string()).collect::<Vec<_>>().join(",")
}
fn list_ratio(v: &[f64]) -> String {
    v.iter().map(|x| ratio(*x)).collect::<Vec<_>>().join(",")
}

fn write_solid(w: &mut W, s: &Solid, name: &str) -> usize {
    let vids: Vec<usize> = s
        .vertices
        .iter()
        .map(|&p| {
            let cp = w.point(p);
            w.add(format!("VERTEX_POINT('',#{cp})"))
        })
        .collect();
    let mut eids = Vec::with_capacity(s.edges.len());
    for e in &s.edges {
        let p0 = s.vertices[e.v0];
        let p1 = s.vertices[e.v1];
        let curve = match &e.curve {
            Curve::Line => {
                let cp = w.point(p0);
                let d = p1 - p0;
                let dd = w.dir(d);
                let vec = w.add(format!("VECTOR('',#{dd},{})", real(d.norm())));
                w.add(format!("LINE('',#{cp},#{vec})"))
            }
            Curve::Circle { center, axis, xdir, radius } => {
                let ax = w.axis2(*center, *axis, *xdir);
                w.add(format!("CIRCLE('',#{ax},{})", real(*radius)))
            }
            Curve::BSpline(b) => {
                let pts: Vec<usize> = b.ctrl.iter().map(|&p| w.point(p)).collect();
                let (m, k) = knots_mults(&b.knots);
                w.add(format!(
                    "B_SPLINE_CURVE_WITH_KNOTS('',{},({}),.UNSPECIFIED.,.F.,.F.,({}),({}),.UNSPECIFIED.)",
                    b.degree,
                    w.refs(&pts),
                    list_usize(&m),
                    list_ratio(&k)
                ))
            }
        };
        eids.push(w.add(format!("EDGE_CURVE('',#{},#{},#{curve},.T.)", vids[e.v0], vids[e.v1])));
    }
    let mut fids = Vec::with_capacity(s.faces.len());
    for f in &s.faces {
        let surf = match &f.surface {
            Surface::Plane { origin, normal, xdir } => {
                let ax = w.axis2(*origin, *normal, *xdir);
                w.add(format!("PLANE('',#{ax})"))
            }
            Surface::Cylinder { origin, axis, xdir, radius } => {
                let ax = w.axis2(*origin, *axis, *xdir);
                w.add(format!("CYLINDRICAL_SURFACE('',#{ax},{})", real(*radius)))
            }
            Surface::Cone { origin, axis, xdir, radius, half_angle } => {
                let ax = w.axis2(*origin, *axis, *xdir);
                w.add(format!("CONICAL_SURFACE('',#{ax},{},{})", real(*radius), ratio(*half_angle)))
            }
            Surface::Sphere { origin, axis, xdir, radius } => {
                let ax = w.axis2(*origin, *axis, *xdir);
                w.add(format!("SPHERICAL_SURFACE('',#{ax},{})", real(*radius)))
            }
            Surface::Torus { origin, axis, xdir, major, minor } => {
                let ax = w.axis2(*origin, *axis, *xdir);
                w.add(format!("TOROIDAL_SURFACE('',#{ax},{},{})", real(*major), real(*minor)))
            }
            Surface::BSpline(b) => {
                let rows: Vec<String> = b
                    .ctrl
                    .iter()
                    .map(|row| {
                        let ids: Vec<usize> = row.iter().map(|&p| w.point(p)).collect();
                        format!("({})", w.refs(&ids))
                    })
                    .collect();
                let (mu, ku) = knots_mults(&b.ku);
                let (mv, kv) = knots_mults(&b.kv);
                w.add(format!(
                    "B_SPLINE_SURFACE_WITH_KNOTS('',{},{},({}),.UNSPECIFIED.,.F.,.F.,.F.,({}),({}),({}),({}),.UNSPECIFIED.)",
                    b.du,
                    b.dv,
                    rows.join(","),
                    list_usize(&mu),
                    list_usize(&mv),
                    list_ratio(&ku),
                    list_ratio(&kv)
                ))
            }
        };
        let mut bounds = Vec::new();
        for (li, lp) in f.loops.iter().enumerate() {
            let oes: Vec<usize> = lp
                .iter()
                .map(|&(e, fwd)| {
                    w.add(format!("ORIENTED_EDGE('',*,*,#{},{})", eids[e], if fwd { ".T." } else { ".F." }))
                })
                .collect();
            let el = w.add(format!("EDGE_LOOP('',({}))", w.refs(&oes)));
            let kind = if li == 0 { "FACE_OUTER_BOUND" } else { "FACE_BOUND" };
            bounds.push(w.add(format!("{kind}('',#{el},.T.)")));
        }
        fids.push(w.add(format!(
            "ADVANCED_FACE('',({}),#{surf},{})",
            w.refs(&bounds),
            if f.same_sense { ".T." } else { ".F." }
        )));
    }
    let shell = w.add(format!("CLOSED_SHELL('',({}))", w.refs(&fids)));
    w.add(format!("MANIFOLD_SOLID_BREP('{}',#{shell})", step_str(name)))
}

/// One part of an assembly and the names and positions of its occurrences.
pub struct Component<'a> {
    pub name: &'a str,
    pub solid: &'a Solid,
    pub places: Vec<(&'a str, Placement)>,
}

/// Size [bytes] of a solid in a STEP file whose entities have numbers from `first` on.
pub fn size(solid: &Solid, first: usize) -> usize {
    let mut w = W { out: Out::Length(0), next: first, failed: Ok(()) };
    write_solid(&mut w, solid, "");
    if let Out::Length(n) = w.out { n } else { 0 }
}

/// STEP file with a single part.
pub fn write_part(out: &mut dyn Write, solid: &Solid, name: &str) -> io::Result<()> {
    let mut f = File::new(out, name);
    f.part(solid, name);
    f.finish()
}

/// STEP file with an assembly. Each component is stored once and placed as often as needed.
pub fn write_assembly(out: &mut dyn Write, components: &[Component], name: &str) -> io::Result<()> {
    let mut f = File::new(out, name);
    let parts: Vec<PartIds> = components.iter().map(|c| f.part(c.solid, c.name)).collect();

    let (asm, asm_shape) = f.product(name);
    let w = &mut f.w;
    let mut items = vec![w.axis2(V3::ZERO, V3::Z, V3::X)];
    let mut uses = Vec::new();
    for (c, part) in components.iter().zip(&parts) {
        for (occurrence, place) in &c.places {
            let at = w.axis2(place.apply(V3::ZERO), place.axis, place.apply_dir(V3::X));
            items.push(at);
            uses.push((part, *occurrence, at));
        }
    }
    let rep = w.add(format!("SHAPE_REPRESENTATION('{}',({}),#{})", step_str(name), w.refs(&items), f.ctx));
    w.add(format!("SHAPE_DEFINITION_REPRESENTATION(#{asm_shape},#{rep})"));
    for (i, (part, occurrence, at)) in uses.into_iter().enumerate() {
        let usage = w.add(format!(
            "NEXT_ASSEMBLY_USAGE_OCCURRENCE('{}','{}','',#{asm},#{},$)",
            i + 1,
            step_str(occurrence),
            part.definition
        ));
        let shape = w.add(format!("PRODUCT_DEFINITION_SHAPE('Placement','',#{usage})"));
        let transform = w.add(format!("ITEM_DEFINED_TRANSFORMATION('','',#{},#{at})", part.origin));
        let relation = w.add(format!(
            "(REPRESENTATION_RELATIONSHIP('','',#{},#{rep})REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#{transform})SHAPE_REPRESENTATION_RELATIONSHIP())",
            part.rep
        ));
        w.add(format!("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#{relation},#{shape})"));
    }
    f.finish()
}

/// Entity ids of a written part.
struct PartIds {
    definition: usize,
    rep: usize,
    origin: usize,
}

/// A STEP file with the entities that all products share.
struct File<'a> {
    w: W<'a>,
    product_ctx: usize,
    definition_ctx: usize,
    /// units and accuracy
    ctx: usize,
}

impl<'a> File<'a> {
    fn new(out: &'a mut dyn Write, name: &str) -> Self {
        let mut w = W { out: Out::File(out), next: 1, failed: Ok(()) };
        w.text(format_args!(
            "ISO-10303-21;\nHEADER;\n\
             FILE_DESCRIPTION(('cam-gen cam model'),'2;1');\n\
             FILE_NAME('{}.step','{}',(''),(''),'cam-gen {}','cam-gen','');\n\
             FILE_SCHEMA(('AUTOMOTIVE_DESIGN {{ 1 0 10303 214 1 1 1 1 }}'));\nENDSEC;\nDATA;\n",
            step_str(name),
            timestamp(),
            env!("CARGO_PKG_VERSION"),
        ));
        let app = w.add("APPLICATION_CONTEXT('core data for automotive mechanical design processes')".into());
        w.add(format!("APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#{app})"));
        let product_ctx = w.add(format!("PRODUCT_CONTEXT('',#{app},'mechanical')"));
        let definition_ctx = w.add(format!("PRODUCT_DEFINITION_CONTEXT('part definition',#{app},'design')"));
        let len = w.add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))".into());
        let ang = w.add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))".into());
        let sol = w.add("(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())".into());
        let unc = w.add(format!(
            "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-06),#{len},'distance_accuracy_value','confusion accuracy')"
        ));
        let ctx = w.add(format!(
            "(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{unc}))GLOBAL_UNIT_ASSIGNED_CONTEXT((#{len},#{ang},#{sol}))REPRESENTATION_CONTEXT('Context3D','3D Context with UNIT and UNCERTAINTY'))"
        ));
        File { w, product_ctx, definition_ctx, ctx }
    }

    /// Returns the ids of the product definition and of its shape.
    fn product(&mut self, name: &str) -> (usize, usize) {
        let (w, name) = (&mut self.w, step_str(name));
        let product = w.add(format!("PRODUCT('{name}','{name}','',(#{}))", self.product_ctx));
        w.add(format!("PRODUCT_RELATED_PRODUCT_CATEGORY('part',$,(#{product}))"));
        let formation = w.add(format!("PRODUCT_DEFINITION_FORMATION('','',#{product})"));
        let definition = w.add(format!("PRODUCT_DEFINITION('design','',#{formation},#{})", self.definition_ctx));
        let shape = w.add(format!("PRODUCT_DEFINITION_SHAPE('','',#{definition})"));
        (definition, shape)
    }

    fn part(&mut self, solid: &Solid, name: &str) -> PartIds {
        let (definition, shape) = self.product(name);
        let w = &mut self.w;
        let origin = w.axis2(V3::ZERO, V3::Z, V3::X);
        let brep = write_solid(w, solid, name);
        let rep = w.add(format!(
            "ADVANCED_BREP_SHAPE_REPRESENTATION('{}',(#{origin},#{brep}),#{})",
            step_str(name),
            self.ctx
        ));
        w.add(format!("SHAPE_DEFINITION_REPRESENTATION(#{shape},#{rep})"));
        PartIds { definition, rep, origin }
    }

    fn finish(mut self) -> io::Result<()> {
        self.w.text(format_args!("ENDSEC;\nEND-ISO-10303-21;\n"));
        self.w.failed
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bspline::BSplineSurface;

    #[test]
    fn strings_use_the_step_alphabet() {
        assert_eq!(step_str("it's a \\ cam"), "it''s a \\\\ cam");
        assert_eq!(step_str("凸輪1"), r"\X2\51F8\X0\\X2\8F2A\X0\1");
    }

    #[test]
    fn directions_and_parameters_have_all_digits() {
        let texts = [
            (0.0, "0."), (-0.0, "0."), (6.1e-17, "0."), (1.0, "1."), (-1.0, "-1."), (0.25, "0.25"), (1.0 / 3.0, "0.333333333333333"),
            (-0.000_002, "-0.000002"), (1234.5, "1234.5"), (2e12, "2000000000000."), (f64::NAN, "0."),
        ];
        for (v, text) in texts {
            assert_eq!(ratio(v), text);
        }
        for v in (0..1000).map(|i| (0.7 * i as f64).sin() * 6.0) {
            let read: f64 = ratio(v).parse().unwrap();
            assert!((read - v).abs() <= 1e-15, "{v}");
        }
    }

    #[test]
    fn the_length_is_known_without_writing() {
        for v in [0.0, -0.0, 5.0, -5.0, 10.25, 0.1, -0.000_000_25, 1e-10, -1e-15, 1.0 / 3.0, 99.999_999_999_9, 123_456.789, -9e6, 1e7 + 0.5, 2e12, f64::NAN] {
            assert_eq!(real_length(v), real(v).len(), "{v}");
        }
        // a barrel with curves of all kinds
        let mut solid = crate::solids::revolve(&[(3.0, 0.0), (4.1, 1.7), (4.1, 9.0 / 7.0 + 5.0)], 0.01).unwrap();
        let curve = BSplineSurface {
            du: 1,
            dv: 1,
            ku: vec![0.0, 0.0, 1.0, 1.0],
            kv: vec![0.0, 0.0, 1.0 / 7.0, 1.0, 1.0],
            ctrl: (0..2).map(|i| (0..3).map(|j| v3(i as f64 / 3.0, -7.0 * j as f64 / 9.0, 1e3)).collect()).collect(),
        };
        solid.faces[0].surface = Surface::BSpline(curve);
        for first in [1, 95, 123_456] {
            let mut text = Vec::new();
            write_solid(&mut W { out: Out::File(&mut text), next: first, failed: Ok(()) }, &solid, "");
            assert_eq!(size(&solid, first), text.len());
        }
    }

    #[test]
    fn dates() {
        assert_eq!(civil_date(0), (1970, 1, 1));
        assert_eq!(civil_date(19_782), (2024, 2, 29));
        assert_eq!(civil_date(20_453), (2025, 12, 31));
    }
}
