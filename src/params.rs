//! The parameters of a cam: what the window edits, what parameter files contain and what AI agents send.
//! Lengths are in mm and angles in degrees. Dimensions that are 0 are chosen automatically.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

pub mod limits {
    use std::ops::RangeInclusive;

    /// Most segments of a motion.
    pub const SEGMENTS: usize = 24;
    /// Shortest segment [deg].
    pub const MIN_ANGLE: f64 = 1.0;
    /// Most points of a drawn motion.
    pub const POINTS: usize = 80;
    /// Rounding of the corners of a drawn motion [deg].
    pub const ROUNDING: RangeInclusive<f64> = 0.5..=90.0;
    /// Smallest dimension that can be entered [mm].
    pub const MIN_STEP: f64 = 0.1;
    /// Largest dimension that can be entered [mm].
    pub const MAX_LENGTH: f64 = 10_000.0;
    pub const RPM: RangeInclusive<f64> = 0.0..=100_000.0;
    pub const CLEARANCE: RangeInclusive<f64> = 0.0..=5.0;
    pub const BOLTS: RangeInclusive<u32> = 1..=60;
    /// Half of the angle of a cone [deg].
    pub const CONE: RangeInclusive<f64> = 5.0..=70.0;
    pub const STATIONS: RangeInclusive<u32> = 4..=60;
    pub const PRESSURE_ANGLE: RangeInclusive<f64> = 5.0..=70.0;
}

/// Shape of the cam.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum CamKind {
    /// Plate cam: the follower runs on its outer edge and has to be held against it, for example by a spring.
    #[default]
    Plate,
    /// Face cam: a disc with a closed groove in its right face (+Z) that guides a roller on both sides.
    Groove,
    /// Cylinder with a groove around it, which moves a roller along the axis.
    Barrel,
    /// Two plate cams in one piece on the same shaft. The follower has two rollers, one on each cam, that hold the cams between them,
    /// so it needs no spring.
    Conjugate,
    /// Constant breadth (flat faces) or constant diameter (rollers): a plate cam between two faces or rollers of one frame, which it
    /// touches on opposite sides, so it needs no spring. The motion is given for the first half of the turn; the second half brings the
    /// follower back in the same way.
    Constant,
    /// A plate that slides to and fro instead of turning; its upper edge lifts the follower. 360 degrees of the motion are the length
    /// body.travel; the motion starts at 0 and may end at any height.
    Linear,
    /// End cam: a pipe whose uneven end pushes a roller along its axis. Needs a spring.
    End,
    /// Cone with a groove around it, which moves a roller along its side.
    Cone,
    /// Sphere with a groove around it, which swings an arm around an axis through its middle.
    Sphere,
    /// Indexing cam: it turns a turret with body.stations rollers by one station in every turn and holds it in between. The motion starts
    /// at 0, only goes forwards, and its end counts as one station.
    Index,
}

impl CamKind {
    pub const ALL: [CamKind; 10] = [
        CamKind::Plate,
        CamKind::Constant,
        CamKind::Conjugate,
        CamKind::Groove,
        CamKind::Linear,
        CamKind::Barrel,
        CamKind::End,
        CamKind::Cone,
        CamKind::Sphere,
        CamKind::Index,
    ];

    pub fn label_zh(self) -> &'static str {
        match self {
            CamKind::Plate => "盤形凸輪",
            CamKind::Groove => "溝槽凸輪",
            CamKind::Barrel => "圓柱凸輪",
            CamKind::Conjugate => "共軛凸輪",
            CamKind::Constant => "等寬等徑凸輪",
            CamKind::Linear => "移動凸輪",
            CamKind::End => "端面凸輪",
            CamKind::Cone => "圓錐凸輪",
            CamKind::Sphere => "球面凸輪",
            CamKind::Index => "分度凸輪",
        }
    }

    /// Name in files that hold only ASCII.
    pub fn name(self) -> &'static str {
        match self {
            CamKind::Plate => "plate",
            CamKind::Groove => "groove",
            CamKind::Barrel => "barrel",
            CamKind::Conjugate => "conjugate",
            CamKind::Constant => "constant",
            CamKind::Linear => "linear",
            CamKind::End => "end",
            CamKind::Cone => "cone",
            CamKind::Sphere => "sphere",
            CamKind::Index => "index",
        }
    }

    /// Whether the follower runs around the cam and moves along or across its axis.
    pub fn is_spatial(self) -> bool {
        matches!(self, CamKind::Barrel | CamKind::End | CamKind::Cone | CamKind::Sphere | CamKind::Index)
    }

    /// Whether the roller may run in a groove or on both sides of a ridge.
    pub fn is_grooved(self) -> bool {
        matches!(self, CamKind::Groove | CamKind::Barrel | CamKind::Cone | CamKind::Sphere)
    }

    /// What the angles of the motion stand for.
    pub fn cycle(self) -> Cycle {
        match self {
            CamKind::Constant => Cycle::Half,
            CamKind::Linear | CamKind::Index => Cycle::Open,
            _ => Cycle::Turn,
        }
    }
}

/// Shape of an indexing cam.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum IndexForm {
    /// A cylinder; the rollers stand on the face of the turret, whose axis crosses that of the cam at a distance.
    #[default]
    Cylindrical,
    /// Hollow around the turret, which carries the rollers on its rim (roller gear cam). The rollers can be preloaded.
    Globoidal,
}

impl IndexForm {
    pub const ALL: [IndexForm; 2] = [IndexForm::Cylindrical, IndexForm::Globoidal];

    pub fn label_zh(self) -> &'static str {
        match self {
            IndexForm::Cylindrical => "圓柱式",
            IndexForm::Globoidal => "弧面式",
        }
    }
}

/// How the motion of a cam goes on after its last angle.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Cycle {
    /// It begins again after 360 degrees, so it ends where it begins.
    #[default]
    Turn,
    /// It is given for 180 degrees; then the same comes the other way around.
    Half,
    /// It begins at 0 and ends anywhere after 360 degrees.
    Open,
}

impl Cycle {
    /// Degrees that the segments add up to, and that points of a diagram stay below.
    pub fn angle(self) -> f64 {
        if self == Cycle::Half { 180.0 } else { 360.0 }
    }
}

/// What touches the cam.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Tip {
    #[default]
    Roller,
    /// Flat face. That of a translating follower is at a right angle to its way; that of an oscillating one lies along the arm. Only for
    /// plate cams and cams of constant breadth.
    Flat,
    /// Sharp edge. Only for plate cams.
    Knife,
}

impl Tip {
    pub const ALL: [Tip; 3] = [Tip::Roller, Tip::Flat, Tip::Knife];

    pub fn label_zh(self) -> &'static str {
        match self {
            Tip::Roller => "滾子",
            Tip::Flat => "平底",
            Tip::Knife => "尖端",
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Movement {
    /// On a straight line. Positions of the motion are in mm.
    #[default]
    Translating,
    /// On an arm that swings around a pivot. Positions of the motion are in degrees. Linear and cone cams and cams of
    /// constant breadth only have the translating movement, sphere and indexing cams only this one.
    Oscillating,
}

impl Movement {
    pub const ALL: [Movement; 2] = [Movement::Translating, Movement::Oscillating];

    pub fn label_zh(self) -> &'static str {
        match self {
            Movement::Translating => "直動",
            Movement::Oscillating => "擺動",
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum HandSide {
    #[default]
    Left,
    Right,
}

/// The follower. It stands above the cam (+Y); that of a barrel cam moves along the axis (Z).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct Follower {
    pub tip: Tip,
    pub movement: Movement,
    /// Diameter of the roller.
    pub roller_diameter: f64,
    /// Width of the roller; 0 = automatic (as thick as the cam, or as deep as the groove allows).
    pub roller_width: f64,
    /// Distance of the line on which a translating roller or knife edge moves from the axis of the cam, positive to the right (+X).
    /// Oscillating flat face: distance of the face from the pivot, positive towards the cam.
    pub offset: f64,
    /// Oscillating: distance from the pivot to the middle of the roller; flat face: to where it touches the cam in its lowest position.
    /// Indexing cams: radius of the circle of the rollers on the turret, 0 = automatic. Not used by sphere cams, whose arm turns around
    /// the middle of the sphere.
    pub arm_length: f64,
    /// Oscillating: distance from the axis of the cam to the pivot; 0 = automatic.
    pub pivot_distance: f64,
    /// Oscillating: side on which the pivot lies, seen from the front (+Z).
    pub pivot_side: HandSide,
    /// Conjugate cams: distance between the middles of the two rollers [mm], or angle between the two arms of an oscillating follower
    /// [deg]; 0 = automatic, so that both cams have the same base circle. The same for the two rollers of a ridge, where 0 = automatic makes
    /// the ridge about a third as thick as the rollers.
    pub roller_spacing: f64,
    /// Cams with a groove, body.conjugate and the form stepped: diameter of the second, smaller roller at the bottom of the groove; 0 = automatic.
    pub second_roller_diameter: f64,
}

impl Default for Follower {
    fn default() -> Self {
        Follower {
            tip: Tip::Roller,
            movement: Movement::Translating,
            roller_diameter: 16.0,
            roller_width: 0.0,
            offset: 0.0,
            arm_length: 80.0,
            pivot_distance: 0.0,
            pivot_side: HandSide::Left,
            roller_spacing: 0.0,
            second_roller_diameter: 0.0,
        }
    }
}

/// How the follower gets from one position to the next.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Law {
    /// Constant velocity over the middle half, with smooth starts and stops.
    ConstantVelocity,
    /// Constant acceleration, then constant deceleration. The acceleration jumps: low speeds only.
    Parabolic,
    /// Simple harmonic. The acceleration jumps where a dwell begins or ends: moderate speeds only.
    Harmonic,
    /// Cycloidal: smooth, for high speeds.
    #[default]
    Cycloidal,
    /// Modified trapezoid: smooth, with the lowest peak acceleration.
    ModifiedTrapezoid,
    /// Modified sine: smooth, with low velocity and torque, for heavy loads.
    ModifiedSine,
    /// Polynomial of the degrees 3, 4 and 5: smooth.
    #[serde(rename = "poly_345")]
    Poly345,
    /// Polynomial of the degrees 4 to 7: smooth to the jerk, for the highest speeds.
    #[serde(rename = "poly_4567")]
    Poly4567,
}

impl Law {
    pub const ALL: [Law; 8] = [
        Law::Cycloidal,
        Law::ModifiedSine,
        Law::ModifiedTrapezoid,
        Law::Poly345,
        Law::Poly4567,
        Law::Harmonic,
        Law::Parabolic,
        Law::ConstantVelocity,
    ];

    pub fn label_zh(self) -> &'static str {
        match self {
            Law::ConstantVelocity => "修正等速",
            Law::Parabolic => "等加速等減速",
            Law::Harmonic => "簡諧",
            Law::Cycloidal => "擺線",
            Law::ModifiedTrapezoid => "修正梯形",
            Law::ModifiedSine => "修正正弦",
            Law::Poly345 => "3-4-5 多項式",
            Law::Poly4567 => "4-5-6-7 多項式",
        }
    }

    pub fn hint_zh(self) -> &'static str {
        match self {
            Law::ConstantVelocity => "中間一半等速，兩端平滑加減速。適合進給、繞線",
            Law::Parabolic => "加速度最小，但有突跳。只適合低速",
            Law::Harmonic => "接停歇時加速度有突跳。適合中低速",
            Law::Cycloidal => "加速度連續、振動小。適合高速",
            Law::ModifiedTrapezoid => "加速度連續，而且峰值最低。適合高速輕負載",
            Law::ModifiedSine => "加速度連續，速度與扭矩低。適合重負載",
            Law::Poly345 => "加速度連續，特性接近擺線、峰值較低",
            Law::Poly4567 => "連躍度也連續。適合最高速、要求低振動",
        }
    }
}

/// Part of a turn in which the follower goes to a position, or stays where it is.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Segment {
    /// Angle by which the cam turns [deg]. All of them add up to 360.
    pub angle: f64,
    /// Position at the end, measured from the lowest one [mm, or deg for oscillating followers]. The same as at the end of the
    /// segment before: the follower dwells. The last segment ends where the first one begins.
    pub to: f64,
    #[serde(default)]
    pub law: Law,
}

/// Line of a drawn motion from one point to the next one.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum LineKind {
    /// Straight: constant velocity, or a dwell between equal positions.
    #[default]
    Straight,
    /// Smooth curve through the points, which never goes beyond the highest and lowest of them. Neighboring curves pass into each
    /// other, and next to a straight line the curve begins in its direction.
    Curve,
    /// Motion law `law` from rest to rest.
    Law,
}

/// Point of a drawn motion.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct DiagramPoint {
    /// Cam angle [deg], from 0 to less than 360, growing from point to point.
    pub angle: f64,
    /// Position [mm, or deg for oscillating followers]; the lowest position of the finished motion counts as 0.
    pub position: f64,
    /// Line to the next point; that of the last one leads to the first point in the next turn.
    #[serde(default)]
    pub line: LineKind,
    /// Law of a line of the kind `law`.
    #[serde(default)]
    pub law: Law,
    /// Rounding of the corner at this point [deg]; 0 = that of the diagram. It becomes smaller where lines are too short.
    #[serde(default)]
    pub rounding: f64,
}

/// Motion drawn as lines between points, with rounded corners.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct Diagram {
    pub points: Vec<DiagramPoint>,
    /// Cam angle before and after a corner over which a line speeds up or slows down, with a continuous acceleration [deg]. The motion
    /// still passes exactly through all points, and dwells keep their full length.
    pub rounding: f64,
}

impl Default for Diagram {
    fn default() -> Self {
        Diagram { points: Vec::new(), rounding: 15.0 }
    }
}

impl Diagram {
    fn is_unused(&self) -> bool {
        *self == Diagram::default()
    }

    /// The same motion as that of segments.
    pub fn from_segments(segments: &[Segment]) -> Diagram {
        let mut angle = 0.0;
        let mut position = segments.last().map_or(0.0, |s| s.to);
        let point = |s: &Segment| {
            let line = if (s.to - position).abs() < 1e-9 { LineKind::Straight } else { LineKind::Law };
            let p = DiagramPoint { angle, position, line, law: s.law, rounding: 0.0 };
            // without the traces of adding many decimals
            (angle, position) = (((angle + s.angle) * 1e6).round() / 1e6, s.to);
            p
        };
        Diagram { points: segments.iter().map(point).collect(), ..Diagram::default() }
    }
}

/// Where the motion comes from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum MotionSource {
    /// From `segments`.
    #[default]
    Segments,
    /// From `diagram`; `segments` are ignored.
    Diagram,
}

/// Direction in which the cam turns, seen from the front (from +Z).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Turn {
    #[default]
    Ccw,
    Cw,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct Motion {
    /// Whether `segments` or `diagram` describes the motion.
    pub source: MotionSource,
    pub segments: Vec<Segment>,
    /// Position over cam angle as points with straight lines, curves or motion laws between them, with rounded corners.
    #[serde(skip_serializing_if = "Diagram::is_unused")]
    pub diagram: Diagram,
    pub direction: Turn,
    /// Speed of the cam, for velocities and accelerations [1/min].
    pub rpm: f64,
    /// Largest pressure angle wanted [deg]; 0 = automatic: 30 for translating and 45 for oscillating followers.
    pub max_pressure_angle: f64,
}

impl Default for Motion {
    fn default() -> Self {
        let segment = |angle, to| Segment { angle, to, law: Law::Cycloidal };
        Motion {
            source: MotionSource::Segments,
            diagram: Diagram::default(),
            segments: vec![segment(120.0, 15.0), segment(60.0, 15.0), segment(120.0, 0.0), segment(60.0, 0.0)],
            direction: Turn::Ccw,
            rpm: 60.0,
            max_pressure_angle: 0.0,
        }
    }
}

impl Motion {
    fn set_angles(&mut self, angles: [f64; 4]) {
        self.segments.iter_mut().zip(angles).for_each(|(s, a)| s.angle = a);
    }
}

/// Dimensions of the cam itself.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct Body {
    /// Plate and groove cams: diameter of the base circle, on which the follower stands in its lowest position (groove cams: inner
    /// side of the groove); 0 = automatic: as small as pressure angle, curvature and bore allow.
    pub base_diameter: f64,
    /// Plate and groove cams: thickness; conjugate cams: of each of the two cams; end cams: of the disc at the back.
    pub thickness: f64,
    /// Linear cams: length of the plate over which the motion takes place, which counts as 360 degrees; 0 = automatic: as short as
    /// pressure angle and curvature allow.
    pub travel: f64,
    /// Linear cams: height of the plate below its lowest edge; 0 = automatic.
    pub base_height: f64,
    /// Conjugate cams: distance between the two cams; 0 = automatic.
    pub gap: f64,
    /// Groove cams: outer diameter of the disc; barrel and end cams: of the cylinder; cone cams: at the thick end; sphere cams: of the
    /// sphere; globoidal indexing cams: at the thinnest place; 0 = automatic.
    pub outer_diameter: f64,
    /// Barrel, cone, sphere and indexing cams: length along the axis; end cams: from the back to the highest place; 0 = automatic.
    pub length: f64,
    /// Cone cams: angle between the side and the axis in degrees, 5 to 70.
    pub cone_angle: f64,
    /// Indexing cams: number of stations and rollers of the turret, 4 to 60.
    pub stations: u32,
    /// Indexing cams: cylindrical or globoidal.
    pub index_form: IndexForm,
    /// Groove, barrel, cone and sphere cams: depth of the groove or height of the ridge; indexing cams: height of the ridge; end cams:
    /// thickness of the wall of the pipe; 0 = automatic.
    pub groove_depth: f64,
    /// Groove, barrel, cone and sphere cams: two rollers that touch opposite sides, so there is no play and no roller has to change its direction of
    /// rotation; see conjugate_form. (Conjugate plate cams are a kind of cam of their own: cam = conjugate.)
    pub conjugate: bool,
    /// The same cams with conjugate = true: how the two rollers are arranged.
    pub conjugate_form: ConjugateForm,
    /// How much wider the groove is than the roller. Conjugate cams and ridges: play of the rollers, taken from
    /// the second cam or from the side of the ridge that the second roller touches.
    pub clearance: f64,
}

impl Default for Body {
    fn default() -> Self {
        Body { base_diameter: 0.0, thickness: 12.0, travel: 0.0, base_height: 0.0, gap: 0.0, outer_diameter: 0.0, length: 0.0, cone_angle: 30.0, stations: 8, index_form: IndexForm::Cylindrical, groove_depth: 0.0, conjugate: false, conjugate_form: ConjugateForm::Stepped, clearance: 0.05 }
    }
}

/// Arrangement of the two rollers of a conjugate groove or barrel cam.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ConjugateForm {
    /// A groove with a step and two rollers on one stud: the larger one touches only the side that lifts it, the smaller one below it
    /// only the opposite side.
    #[default]
    Stepped,
    /// A ridge instead of a groove, held between two equal rollers at the distance follower.roller_spacing.
    Ridge,
}

impl ConjugateForm {
    pub const ALL: [ConjugateForm; 2] = [ConjugateForm::Stepped, ConjugateForm::Ridge];

    pub fn label_zh(self) -> &'static str {
        match self {
            ConjugateForm::Stepped => "階梯溝槽",
            ConjugateForm::Ridge => "凸脊夾持",
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum BoreShape {
    #[default]
    Round,
    /// Round with a keyway.
    Keyway,
    Square,
    Hex,
}

impl BoreShape {
    pub const ALL: [BoreShape; 4] = [BoreShape::Round, BoreShape::Keyway, BoreShape::Square, BoreShape::Hex];

    pub fn label_zh(self) -> &'static str {
        match self {
            BoreShape::Round => "圓孔",
            BoreShape::Keyway => "鍵槽孔",
            BoreShape::Square => "方孔",
            BoreShape::Hex => "六角孔",
        }
    }
}

/// Bore for the shaft, through the whole cam.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct Bore {
    pub enabled: bool,
    pub shape: BoreShape,
    /// Diameter, or distance between opposite flats.
    pub size: f64,
    /// Width of the keyway; 0 = automatic (DIN 6885 / JIS B 1301).
    pub key_width: f64,
    /// Depth of the keyway beyond the bore (t2); 0 = automatic (DIN 6885 / JIS B 1301).
    pub key_depth: f64,
    /// Direction of the keyway or of the middle of a flat [deg], counter-clockwise from the follower at cam angle 0.
    pub angle: f64,
}

impl Default for Bore {
    fn default() -> Self {
        Bore { enabled: true, shape: BoreShape::Round, size: 12.0, key_width: 0.0, key_depth: 0.0, angle: 0.0 }
    }
}

/// Cylinder around the bore on one side of the cam.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct Hub {
    pub enabled: bool,
    pub diameter: f64,
    pub length: f64,
}

impl Default for Hub {
    fn default() -> Self {
        Hub { enabled: false, diameter: 24.0, length: 10.0 }
    }
}

/// Through holes around the bore of a plate or groove cam.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct Bolts {
    pub enabled: bool,
    pub count: u32,
    /// Diameter of the holes.
    pub diameter: f64,
    /// Diameter of the circle on which they lie; 0 = automatic.
    pub circle_diameter: f64,
    /// Direction of the first hole [deg], counter-clockwise from the follower at cam angle 0.
    pub angle: f64,
}

impl Default for Bolts {
    fn default() -> Self {
        Bolts { enabled: false, count: 4, diameter: 4.5, circle_diameter: 0.0, angle: 45.0 }
    }
}

/// What the cam and the roller are made of.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Material {
    /// Carburized or through-hardened, 58 to 62 HRC.
    HardenedSteel,
    /// Quenched and tempered carbon steel (S45C, C45).
    #[default]
    Steel,
    /// Austenitic (304).
    StainlessSteel,
    DuctileIron,
    CastIron,
    Bronze,
    /// 6061-T6
    Aluminium,
    /// Acetal.
    Pom,
    /// PA6
    Nylon,
    /// Printed solid.
    Pla,
}

/// What the follower weighs and what acts on it, for forces, the contact pressure and the torque. It does not change the shape of the
/// cam. For an oscillating follower everything counts at the middle of the roller: a moment of inertia J is the mass J / arm_length^2.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct Load {
    pub cam_material: Material,
    /// Material of the roller or of the flat face.
    pub follower_material: Material,
    /// Mass of everything that moves with the follower [kg].
    pub mass: f64,
    /// Constant force that presses the follower against the cam [N], for example the work it does while rising, or its weight.
    pub force: f64,
    /// Rate of the spring that presses the follower against the cam [N/mm]; 0 = automatic: strong enough at this speed. Cams that guide
    /// the follower on both sides have no spring if both values are 0.
    pub spring_rate: f64,
    /// Force of the spring in the lowest position [N]; 0 = automatic.
    pub preload: f64,
    /// Contact pressure that is allowed [MPa]; 0 = usual value of the weaker material.
    pub max_stress: f64,
}

impl Default for Load {
    fn default() -> Self {
        Load { cam_material: Material::Steel, follower_material: Material::HardenedSteel, mass: 0.5, force: 0.0, spring_rate: 0.0, preload: 0.0, max_stress: 0.0 }
    }
}

/// How the cam is milled, for files with G-code. It does not change the cam.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct Machining {
    /// Diameter of the end mill [mm]; 0 = a usual size that fits.
    pub cutter_diameter: f64,
    /// [mm/min]
    pub feed: f64,
    /// Feed when it goes down into the material [mm/min].
    pub plunge_feed: f64,
    /// Speed of the spindle [rpm].
    pub spindle: f64,
    /// Depth of a layer [mm].
    pub step_down: f64,
    /// Height above the part at which it moves freely [mm].
    pub safe_height: f64,
}

impl Default for Machining {
    fn default() -> Self {
        Machining { cutter_diameter: 0.0, feed: 400.0, plunge_feed: 120.0, spindle: 6000.0, step_down: 1.0, safe_height: 5.0 }
    }
}

/// All parameters of a cam.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(default, deny_unknown_fields)]
pub struct CamSpec {
    pub cam: CamKind,
    pub follower: Follower,
    pub motion: Motion,
    pub body: Body,
    pub bore: Bore,
    /// On the back (-Z).
    pub hub_left: Hub,
    /// On the front (+Z), where the groove of a face cam is.
    pub hub_right: Hub,
    pub bolts: Bolts,
    pub load: Load,
    pub machining: Machining,
}

impl CamSpec {
    pub fn oscillating(&self) -> bool {
        match self.cam {
            CamKind::Constant | CamKind::Linear | CamKind::Cone => false,
            CamKind::Sphere | CamKind::Index => true,
            _ => self.follower.movement == Movement::Oscillating,
        }
    }

    fn two_rollers(&self, form: ConjugateForm) -> bool {
        self.body.conjugate && self.body.conjugate_form == form && self.cam.is_grooved()
    }

    /// Whether the groove has a step for two rollers.
    pub fn stepped(&self) -> bool {
        self.two_rollers(ConjugateForm::Stepped)
    }

    /// Whether two rollers hold a ridge between each other.
    pub fn ridged(&self) -> bool {
        self.two_rollers(ConjugateForm::Ridge)
    }

    /// Unit of the positions of the motion.
    pub fn unit(&self) -> &'static str {
        if self.oscillating() { "°" } else { "mm" }
    }
}

/// Complete examples to start from.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema, clap::ValueEnum)]
#[serde(rename_all = "snake_case")]
#[value(rename_all = "snake_case")]
pub enum Example {
    /// Plate cam with a translating roller.
    PlateRoller,
    /// Plate cam with a flat-faced follower.
    PlateFlat,
    /// Plate cam with a knife edge.
    PlateKnife,
    /// Plate cam with a roller on a swinging arm.
    PlateArm,
    /// Face groove cam with a translating roller.
    Groove,
    /// Face groove cam with a roller on a swinging arm.
    GrooveArm,
    /// Cylinder cam with a groove.
    Barrel,
    /// Conjugate cams with a translating frame that carries two rollers.
    Conjugate,
    /// Conjugate cams with two rollers on a swinging double arm.
    ConjugateArm,
    /// Face cam with a stepped groove for two rollers on one stud.
    GrooveConjugate,
    /// Cylinder cam with a stepped groove for two rollers on one stud.
    BarrelConjugate,
    /// Face cam with a ridge between two rollers.
    GrooveRidge,
    /// Cylinder cam with a ridge between two rollers.
    BarrelRidge,
    /// Plate cam whose motion is drawn as a diagram of straight lines, a curve and rounded corners.
    Diagram,
    /// Plate cam with a flat face on a swinging arm.
    PlateArmFlat,
    /// Cam of constant breadth between two flat faces.
    ConstantBreadth,
    /// Cam of constant diameter between two rollers.
    ConstantDiameter,
    /// Plate that slides under a roller.
    Linear,
    /// Cylinder cam with a groove for a roller on a swinging arm.
    BarrelArm,
    /// Pipe whose uneven end lifts a roller.
    End,
    /// Cone cam with a groove.
    Cone,
    /// Sphere cam with a groove for an arm that swings around its middle.
    Sphere,
    /// Cylindrical indexing cam with a turret.
    IndexCylindrical,
    /// Globoidal indexing cam with a turret.
    IndexGloboidal,
}

impl Example {
    pub const ALL: [Example; 24] = [
        Example::PlateRoller,
        Example::PlateFlat,
        Example::PlateKnife,
        Example::PlateArm,
        Example::Groove,
        Example::GrooveArm,
        Example::Barrel,
        Example::Conjugate,
        Example::ConjugateArm,
        Example::GrooveConjugate,
        Example::BarrelConjugate,
        Example::GrooveRidge,
        Example::BarrelRidge,
        Example::Diagram,
        Example::PlateArmFlat,
        Example::ConstantBreadth,
        Example::ConstantDiameter,
        Example::Linear,
        Example::BarrelArm,
        Example::End,
        Example::Cone,
        Example::Sphere,
        Example::IndexCylindrical,
        Example::IndexGloboidal,
    ];

    pub fn key(self) -> &'static str {
        match self {
            Example::PlateRoller => "plate_roller",
            Example::PlateFlat => "plate_flat",
            Example::PlateKnife => "plate_knife",
            Example::PlateArm => "plate_arm",
            Example::Groove => "groove",
            Example::GrooveArm => "groove_arm",
            Example::Barrel => "barrel",
            Example::Conjugate => "conjugate",
            Example::ConjugateArm => "conjugate_arm",
            Example::GrooveConjugate => "groove_conjugate",
            Example::BarrelConjugate => "barrel_conjugate",
            Example::GrooveRidge => "groove_ridge",
            Example::BarrelRidge => "barrel_ridge",
            Example::Diagram => "diagram",
            Example::PlateArmFlat => "plate_arm_flat",
            Example::ConstantBreadth => "constant_breadth",
            Example::ConstantDiameter => "constant_diameter",
            Example::Linear => "linear",
            Example::BarrelArm => "barrel_arm",
            Example::End => "end",
            Example::Cone => "cone",
            Example::Sphere => "sphere",
            Example::IndexCylindrical => "index_cylindrical",
            Example::IndexGloboidal => "index_globoidal",
        }
    }

    pub fn spec(self) -> CamSpec {
        let mut s = CamSpec::default();
        match self {
            Example::PlateRoller | Example::Diagram => {}
            Example::PlateFlat => s.follower.tip = Tip::Flat,
            Example::PlateKnife => s.follower.tip = Tip::Knife,
            Example::Groove => (s.cam, s.body.thickness) = (CamKind::Groove, 16.0),
            Example::GrooveConjugate | Example::GrooveRidge => {
                (s.cam, s.body.thickness) = (CamKind::Groove, 24.0);
                (s.body.conjugate, s.body.clearance) = (true, 0.0);
            }
            Example::Barrel | Example::BarrelConjugate | Example::BarrelRidge => {
                s.cam = CamKind::Barrel;
                s.motion.segments.iter_mut().for_each(|m| m.to *= 2.0);
                if self != Example::Barrel {
                    (s.body.conjugate, s.body.clearance) = (true, 0.0);
                }
            }
            Example::Conjugate => {
                (s.cam, s.body.clearance) = (CamKind::Conjugate, 0.0);
                s.motion.set_angles([100.0, 50.0, 120.0, 90.0]);
            }
            Example::PlateArmFlat => {
                (s.follower.movement, s.follower.tip) = (Movement::Oscillating, Tip::Flat);
                s.motion.segments.iter_mut().for_each(|m| (m.to, m.law) = (m.to * 0.8, Law::ModifiedSine));
            }
            Example::ConstantBreadth | Example::ConstantDiameter => {
                s.cam = CamKind::Constant;
                s.body.clearance = 0.0;
                s.follower.tip = if self == Example::ConstantBreadth { Tip::Flat } else { Tip::Roller };
                s.motion.segments = [(30.0, 0.0), (120.0, 15.0), (30.0, 15.0)].map(|(angle, to)| Segment { angle, to, law: Law::default() }).into();
            }
            Example::Linear => {
                s.cam = CamKind::Linear;
                s.bore.enabled = false;
                s.motion.segments = [(30.0, 0.0), (130.0, 30.0), (50.0, 30.0), (110.0, 10.0), (40.0, 10.0)].map(|(angle, to)| Segment { angle, to, law: Law::default() }).into();
            }
            Example::End | Example::Cone => {
                s.cam = if self == Example::End { CamKind::End } else { CamKind::Cone };
                s.motion.segments.iter_mut().for_each(|m| m.to *= 1.4);
            }
            Example::BarrelArm | Example::Sphere => {
                (s.cam, s.follower.movement) = (if self == Example::Sphere { CamKind::Sphere } else { CamKind::Barrel }, Movement::Oscillating);
                s.motion.segments.iter_mut().for_each(|m| (m.to, m.law) = (m.to * 1.6, Law::ModifiedSine));
            }
            Example::IndexCylindrical | Example::IndexGloboidal => {
                s.cam = CamKind::Index;
                (s.follower.arm_length, s.follower.movement) = (0.0, Movement::Oscillating);
                (s.body.stations, s.body.clearance) = if self == Example::IndexGloboidal { (6, 0.0) } else { (8, 0.0) };
                s.body.index_form = if self == Example::IndexGloboidal { IndexForm::Globoidal } else { IndexForm::Cylindrical };
                let stop = 360.0 / s.body.stations as f64;
                s.motion.segments = [(120.0, stop), (240.0, stop)].map(|(angle, to)| Segment { angle, to, law: Law::ModifiedSine }).into();
            }
            Example::PlateArm | Example::GrooveArm | Example::ConjugateArm => {
                s.follower.movement = Movement::Oscillating;
                s.motion.segments.iter_mut().for_each(|m| m.law = Law::ModifiedSine);
                if self == Example::GrooveArm {
                    (s.cam, s.body.thickness) = (CamKind::Groove, 16.0);
                } else if self == Example::ConjugateArm {
                    (s.cam, s.body.clearance) = (CamKind::Conjugate, 0.0);
                    s.motion.set_angles([100.0, 50.0, 120.0, 90.0]);
                }
            }
        }
        if self == Example::Diagram {
            use LineKind::{Curve, Straight};
            let points = [(0.0, 0.0, Straight), (40.0, 0.0, Straight), (110.0, 10.0, Straight), (150.0, 10.0, Curve), (190.0, 16.0, Curve), (235.0, 12.0, Curve), (300.0, 0.0, Straight)];
            s.motion.source = MotionSource::Diagram;
            s.motion.diagram.points = points.map(|(angle, position, line)| DiagramPoint { angle, position, line, law: Law::default(), rounding: 0.0 }).into();
        }
        if matches!(self, Example::GrooveRidge | Example::BarrelRidge) {
            s.body.conjugate_form = ConjugateForm::Ridge;
        }
        s
    }
}
