//! Forces between the cam and its follower over one turn, the pressure where they touch and the torque of the shaft. Friction is left
//! out, and everything that moves counts as a mass in the middle of the roller.

use crate::kinematics::Guide;
use crate::params::{Load, Material};
use crate::plan::{least_of, Form, Plan, Sample, STEP};
use std::f64::consts::{PI, TAU};

/// [m/s2]
const GRAVITY: f64 = 9.80665;

/// How much stronger than necessary an automatic spring is.
const SAFETY: f64 = 1.2;

/// Forces at one angle of the cam.
#[derive(Clone, Copy, Debug, Default)]
pub struct Force {
    /// Force of the cam on the follower in the direction in which it moves [N], negative where the cam has to pull it back.
    pub along: f64,
    /// Force at a right angle to the surface of the cam [N].
    pub normal: f64,
    /// Largest pressure where they touch [MPa]; nothing for a knife edge, whose radius is unknown.
    pub stress: Option<f64>,
    /// Torque that turns the cam [N m]; negative where the follower drives it.
    pub torque: f64,
}

/// A value and the cam angle where it occurs [rad].
pub type Peak = (f64, f64);

#[derive(Clone, Debug, Default)]
pub struct Loads {
    /// Rate [N/mm] and preload [N] of the spring.
    pub spring: Option<[f64; 2]>,
    /// One for every sample of the plan.
    pub rows: Vec<Force>,
    pub normal: Peak,
    pub stress: Option<Peak>,
    /// Largest and smallest torque.
    pub torque: [Peak; 2],
    /// Pressure that the materials bear [MPa].
    pub allowable: f64,
    /// Angle at which the follower leaves the cam [rad].
    pub lifts: Option<f64>,
}

impl Material {
    pub const ALL: [Material; 10] = [
        Material::HardenedSteel,
        Material::Steel,
        Material::StainlessSteel,
        Material::DuctileIron,
        Material::CastIron,
        Material::Bronze,
        Material::Aluminium,
        Material::Pom,
        Material::Nylon,
        Material::Pla,
    ];

    pub fn label_zh(self) -> &'static str {
        match self {
            Material::HardenedSteel => "淬硬鋼",
            Material::Steel => "調質鋼 S45C",
            Material::StainlessSteel => "不鏽鋼 304",
            Material::DuctileIron => "球墨鑄鐵 FCD600",
            Material::CastIron => "灰鑄鐵 FC250",
            Material::Bronze => "青銅",
            Material::Aluminium => "鋁合金 6061-T6",
            Material::Pom => "POM 塑鋼",
            Material::Nylon => "尼龍 PA6",
            Material::Pla => "PLA (3D 列印)",
        }
    }

    /// Density [g/cm3], modulus of elasticity [GPa], Poisson's ratio and a usual limit for the pressure of rolling contacts [MPa].
    fn values(self) -> [f64; 4] {
        match self {
            Material::HardenedSteel => [7.85, 206.0, 0.3, 1500.0],
            Material::Steel => [7.85, 206.0, 0.3, 700.0],
            Material::StainlessSteel => [7.93, 193.0, 0.3, 400.0],
            Material::DuctileIron => [7.1, 172.0, 0.28, 550.0],
            Material::CastIron => [7.2, 110.0, 0.26, 350.0],
            Material::Bronze => [8.8, 105.0, 0.34, 250.0],
            Material::Aluminium => [2.7, 69.0, 0.33, 200.0],
            Material::Pom => [1.41, 2.8, 0.37, 40.0],
            Material::Nylon => [1.14, 2.5, 0.39, 35.0],
            Material::Pla => [1.24, 3.3, 0.36, 25.0],
        }
    }

    /// [kg/mm3]
    pub fn density(self) -> f64 {
        self.values()[0] * 1e-6
    }

    /// Pressure that it bears for a long time where a roller runs on it [MPa].
    pub fn allowable(self) -> f64 {
        self.values()[3]
    }

    /// (1 - ν²) / E [1/MPa]
    fn compliance(self) -> f64 {
        let [_, e, nu, _] = self.values();
        (1.0 - nu * nu) / (1000.0 * e)
    }
}

/// Largest pressure [MPa] between two cylinders whose curvatures add up to `curvature` [1/mm] under a load per length [N/mm] (Hertz).
fn pressure(load: f64, curvature: f64, materials: [Material; 2]) -> f64 {
    let soft: f64 = materials.into_iter().map(Material::compliance).sum();
    (load * curvature.max(0.0) / (PI * soft)).sqrt()
}

/// Two decimal digits, rounded up.
fn handy(v: f64) -> f64 {
    if v <= 0.0 {
        return 0.0;
    }
    let unit = 10f64.powf(v.log10().floor() - 1.0);
    let n = (v / unit - 1e-9).ceil();
    // no traces of the division
    if unit >= 1.0 { n * unit } else { n / (1.0 / unit).round() }
}

impl Plan {
    /// Millimeters that the middle of the roller moves per unit of the motion.
    fn lever(&self) -> f64 {
        match &self.form {
            Form::Disc { drive, .. } => {
                match drive.guide {
                    Guide::Arm { length, .. } => length,
                    Guide::Tilt { .. } => self.spec.follower.arm_length,
                    _ => 1.0,
                }
            }
            Form::Barrel(t) => t.lever(),
        }
    }

    /// What drives the cam: name, letter and unit of `Force::torque`.
    pub fn drive(&self) -> (&'static str, &'static str, &'static str) {
        if self.dims.travel > 0.0 { ("推動力", "P", "N") } else { ("驅動扭矩", "T", "N·m") }
    }

    /// Whether only a force holds the follower against the cam.
    pub fn needs_spring(&self) -> bool {
        match &self.form {
            Form::Disc { groove, ridge, second, .. } => self.dims.twin == 0.0 && groove.is_none() && ridge.is_none() && second.is_none(),
            Form::Barrel(t) => t.foot.is_some(),
        }
    }

    /// Pressure angle, curvature of the cam [1/mm], radius of the roller and the length of the contact, where the cam pushes the
    /// follower up or pulls it back.
    fn contact(&self, s: &Sample, up: bool) -> (f64, f64, f64, f64) {
        let d = &self.dims;
        let (roller, width) = (if d.roller > 0.0 { d.roller } else { f64::INFINITY }, d.roller_width);
        if self.dims.twin > 0.0 && !up {
            // the lower face or roller touches the cam on the opposite side
            let s = self.sample_at((s.angle + PI).rem_euclid(TAU));
            return (s.pressure_angle, 1.0 / s.radius, roller, width.min(self.spec.body.thickness));
        }
        match (&self.form, s.second) {
            // the second roller, or the smaller one on the same stud
            (_, Some((angle, radius, ..))) if !up => (angle, 1.0 / radius, self.step().map_or(roller, |s| s.roller), width),
            // the other side of the groove
            (Form::Disc { groove: Some(g), .. }, _) if !up => (s.pressure_angle, -1.0 / (s.radius + 2.0 * g.half), roller, width),
            (Form::Disc { .. }, _) => (s.pressure_angle, 1.0 / s.radius, roller, width.min(self.spec.body.thickness)),
            (Form::Barrel(_), _) => (s.pressure_angle, 1.0 / s.radius, roller, width),
        }
    }

    /// Force on the follower along its way without the cam and without a spring, which the cam has to overcome [N].
    fn resistance(&self, s: &Sample) -> f64 {
        let (l, omega) = (&self.spec.load, self.spec.motion.rpm * TAU / 60.0);
        1e-3 * l.mass * self.lever() * s.jet[2] * omega * omega + l.force
    }

    /// Rate and preload of the spring; what is 0 is chosen so that the follower stays on the cam.
    fn spring(&self) -> Option<[f64; 2]> {
        let l = &self.spec.load;
        if !self.needs_spring() {
            return (l.spring_rate > 0.0 || l.preload > 0.0).then_some([l.spring_rate, l.preload]);
        }
        let (lever, lift) = (self.lever(), self.lever() * self.course.range[1]);
        // the follower may hang below the cam
        let need = |s: &Sample| SAFETY * (l.mass * GRAVITY - self.resistance(s));
        let most = |f: &dyn Fn(&Sample) -> f64| self.samples.iter().map(f).fold(0.0, f64::max);
        let [rate, preload] = match (l.spring_rate > 0.0, l.preload > 0.0) {
            (true, true) => [l.spring_rate, l.preload],
            (true, false) => [l.spring_rate, handy(most(&|s| need(s) - l.spring_rate * lever * s.jet[0]))],
            (false, true) => [handy(most(&|s| if lever * s.jet[0] > 0.02 * lift { (need(s) - l.preload) / (lever * s.jet[0]) } else { 0.0 })), l.preload],
            // pressed together by half of the stroke in the lowest position
            _ => {
                let rate = handy(most(&|s| need(s) / (lever * s.jet[0] + 0.5 * lift)));
                [rate, handy(0.5 * rate * lift)]
            }
        };
        (rate > 0.0 || preload > 0.0).then_some([rate, preload])
    }

    pub(crate) fn force(&self, s: &Sample, spring: Option<[f64; 2]>) -> Force {
        let lever = self.lever();
        let along = self.resistance(s) + spring.map_or(0.0, |[rate, preload]| preload + rate * lever * s.jet[0]);
        // a cam that slides is pushed
        let torque = along * lever * s.jet[1] * if self.dims.travel > 0.0 { TAU / self.dims.travel } else { 1e-3 };
        if along < 0.0 && self.needs_spring() {
            // nothing holds the follower
            return Force { along, normal: 0.0, stress: self.has_line_contact().then_some(0.0), torque };
        }
        let (angle, curvature, roller, width) = self.contact(s, along >= 0.0);
        let normal = match &self.form {
            // the push of a turning face counts at the place where it touches the cam
            Form::Disc { drive, .. } if matches!(drive.guide, Guide::Tilt { .. }) => {
                let Guide::Tilt { pivot, .. } = drive.guide else { unreachable!() };
                along.abs() * lever / (drive.state(s.jet).p.dist(pivot) * angle.cos())
            }
            _ => along.abs() / angle.cos(),
        };
        let l = &self.spec.load;
        let stress = self.has_line_contact().then(|| pressure(normal / width, curvature + 1.0 / roller, [l.cam_material, l.follower_material]));
        Force { along, normal, stress, torque }
    }

    fn has_line_contact(&self) -> bool {
        self.spec.follower.tip != crate::params::Tip::Knife
    }

    pub(crate) fn loads(&self) -> Loads {
        let spring = self.spring();
        let rows: Vec<Force> = self.samples.iter().map(|s| self.force(s, spring)).collect();
        // the largest value, and the angle of the sample that comes closest to it
        let peak = |f: &dyn Fn(&Force) -> f64| -> Peak {
            let value = -least_of(&self.course, STEP, &|p, a| -f(&self.force(&self.sample_on(p, a), spring)));
            let at = (0..rows.len()).max_by(|i, k| f(&rows[*i]).total_cmp(&f(&rows[*k]))).map_or(0.0, |i| self.samples[i].angle);
            (value, at)
        };
        let l = &self.spec.load;
        let allowable = if l.max_stress > 0.0 { l.max_stress } else { l.cam_material.allowable().min(l.follower_material.allowable()) };
        let (low, at) = peak(&|f| -f.torque);
        let away = peak(&|f| -f.along);
        Loads {
            normal: peak(&|f| f.normal),
            stress: self.has_line_contact().then(|| peak(&|f| f.stress.unwrap_or(0.0))),
            torque: [peak(&|f| f.torque), (-low, at)],
            allowable,
            lifts: (self.needs_spring() && away.0 > 1e-9).then_some(away.1),
            spring,
            rows,
        }
    }

    /// Forces at any cam angle [rad].
    pub fn force_at(&self, angle: f64) -> Force {
        self.force(&self.sample_at(angle), self.loads.spring)
    }

    /// Weight of the cam [kg] with this volume [mm3].
    pub fn mass(&self, volume: f64) -> f64 {
        volume * self.spec.load.cam_material.density()
    }
}

impl Load {
    /// Whether the numbers can be used.
    pub(crate) fn check(&self) -> Result<(), String> {
        let values = [
            ("從動件質量", "load.mass", self.mass, 1e5),
            ("彈簧係數", "load.spring_rate", self.spring_rate, 1e6),
            ("彈簧預壓", "load.preload", self.preload, 1e7),
            ("容許接觸應力", "load.max_stress", self.max_stress, 1e4),
        ];
        for (zh, en, v, most) in values {
            if !(0.0..=most).contains(&v) {
                return Err(format!("{zh}必須在 0 ~ {most} 之間，目前是 {v} ({en} must be between 0 and {most})"));
            }
        }
        if self.force.abs() <= 1e7 { Ok(()) } else { Err("外力必須在 ±10000000 N 之間 (load.force)".into()) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::*;

    /// Two steel rollers of the radius 10 mm under 100 N/mm: p = (F' E / (2 pi R (1 - nu^2)))^0.5 with 1/R = 1/10 + 1/10.
    #[test]
    fn hertz() {
        let p = pressure(100.0, 0.2, [Material::Steel; 2]);
        let expected = (100.0 * 0.2 * 206_000.0 / (2.0 * PI * 0.91)).sqrt();
        assert!((p - expected).abs() < 1e-6 && (800.0..900.0).contains(&p), "{p}");
    }

    /// The work of the shaft is what the follower gets: over a turn nothing is left, as everything returns to where it was.
    #[test]
    fn energy_is_kept() {
        for e in Example::ALL {
            let mut spec = e.spec();
            (spec.motion.rpm, spec.load.mass, spec.load.force) = (400.0, 2.0, 30.0);
            let plan = Plan::new(&spec).unwrap();
            let l = &plan.loads;
            let mut work = 0.0;
            let mut swing: f64 = 0.0;
            for (s, f) in plan.samples.windows(2).zip(l.rows.windows(2)) {
                work += 0.5 * (f[0].torque + f[1].torque) * (s[1].angle - s[0].angle);
                swing = swing.max(work.abs());
            }
            let left = if plan.dims.travel > 0.0 {
                // it ends at another height: the push over the way of the cam has lifted the weight and pressed the spring together
                let (up, [rate, preload]) = (plan.course.jet(TAU)[0], l.spring.unwrap());
                (work * plan.dims.travel / TAU - (30.0 + preload + 0.5 * rate * up) * up) / plan.dims.travel * TAU
            } else if spec.cam == CamKind::Index {
                // the turret has moved the load by one station
                work - 30.0 * 1e-3 * plan.lever() * plan.course.jet(TAU)[0]
            } else {
                work
            };
            assert!(left.abs() < 1e-3 * swing, "{e:?} {left} of {swing}");
            assert_eq!(l.rows.len(), plan.samples.len());
            assert!(l.lifts.is_none() && l.torque[0].0 > 0.0 && l.torque[1].0 < 0.0, "{e:?} {:?}", l.lifts);
            assert_eq!(l.spring.is_some(), plan.needs_spring(), "{e:?}");
            assert_eq!(l.stress.is_none(), spec.follower.tip == Tip::Knife);
        }
    }

    #[test]
    fn a_weak_spring_is_reported() {
        let mut spec = Example::PlateRoller.spec();
        (spec.motion.rpm, spec.load.mass) = (600.0, 3.0);
        (spec.load.spring_rate, spec.load.preload) = (0.5, 1.0);
        let plan = Plan::new(&spec).unwrap();
        // the follower flies on where it should slow down
        let at = plan.loads.lifts.unwrap().to_degrees();
        assert!((60.0..180.0).contains(&at) || at > 180.0, "{at}");
        assert!(plan.msg.warnings.iter().any(|w| w.contains("離開凸輪")), "{:?}", plan.msg);
        // the automatic one holds it, whichever of the two values is given
        for (rate, preload) in [(0.0, 0.0), (0.5, 0.0), (0.0, 80.0)] {
            (spec.load.spring_rate, spec.load.preload) = (rate, preload);
            let plan = Plan::new(&spec).unwrap();
            assert!(plan.loads.lifts.is_none(), "{rate} {preload} {:?}", plan.loads.spring);
        }
    }

    /// Mass times acceleration where a translating roller has no other load.
    #[test]
    fn inertia() {
        let mut spec = Example::Groove.spec();
        (spec.motion.rpm, spec.load.mass) = (300.0, 4.0);
        let plan = Plan::new(&spec).unwrap();
        let most = plan.loads.rows.iter().map(|f| f.along.abs()).fold(0.0, f64::max);
        assert!((most / (4.0 * plan.peaks.acceleration * 1e-3) - 1.0).abs() < 1e-3);
        // softer materials deform more and bear less
        let steel = plan.loads.stress.unwrap().0;
        spec.load.cam_material = Material::Pom;
        let plan = Plan::new(&spec).unwrap();
        assert!(plan.loads.stress.unwrap().0 < 0.3 * steel && plan.loads.allowable == 40.0);
        assert!(plan.mass(1e6) < 1.5);
    }

    #[test]
    fn handy_numbers() {
        assert_eq!([0.0, 0.8512, 6.41, 123.0, 7.0].map(handy), [0.0, 0.86, 6.5, 130.0, 7.0]);
    }
}
