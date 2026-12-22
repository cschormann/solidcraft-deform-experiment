//! Twist, Taper and Bend Body (jamnut's `body.twist`, `body.taper` and `body.bend`): one dialog
//! for the three, with the bodies and the axis picked in the view and the values of each command
//! as it takes them (prototype, deform fork).
//!
//! Twist and Taper run from `start` along the axis, measured from the axis's own origin, over
//! `length`. Left empty, they cover the picked bodies along the axis: an empty Start begins where
//! the bodies begin, an empty Length runs to where they end. The numbers found go to the command,
//! so the feature keeps them. Taper may also take a direction across the axis (a wedge).
//!
//! Bend has two modes ([`BendMode`]). Interactive: a ring round the bodies (`deform_handles`),
//! square to a centre line (the picked direction, else the bodies' longest side, through their
//! middle), at `position` along it from the middle. The bend axis is the ring's tangent, `distance`
//! from the centre line on the side `turn` says; the neutral plane is square to that radius,
//! `offset` from the centre line towards the axis. The command keeps these values (`ring`), so the
//! bend follows the bodies. Explicit: the axis and the neutral plane are picked. Switching modes
//! carries the bend over as it is.
use crate::dialogs::tool_body::ToolBody;
use crate::{
    SolveApp,
    dialogs::{Kind, shown_expr},
    selection::{AXES, AXIS_PICKS, BODIES, CURVES, EDGES, PLANAR_FACES, PLANES, SelInput},
    tool_form::Field,
};
use cad_geom::det::DetMath;
use cad_values::Vec3;
use solidcraft_engine::geom::prelude::*;
use serde_json::{Map, Value, json};
use solidcraft_engine::kernel::Continuity;
pub(crate) use solidcraft_engine::doc::ring_across;
use solidcraft_engine::{
    Sel,
    doc::{AxisRef, BendNeutral, Feature, FeatureKind, expr::Kind as ValueKind},
};

/// The dialog's `extra` keys for a stored reference the view cannot show as a pick (a line, or an
/// edge or face that is gone): sent to the command as stored until another is picked.
const KEPT_AXIS: &str = "deform_axis";
const KEPT_DIRECTION: &str = "deform_direction";

/// Which of the three commands the dialog runs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Op {
    Twist,
    Taper,
    Bend,
}

impl Op {
    fn of(id: &str) -> Option<Self> {
        match id {
            "body.twist" => Some(Self::Twist),
            "body.taper" => Some(Self::Taper),
            "body.bend" => Some(Self::Bend),
            _ => None,
        }
    }

    pub fn command(self) -> &'static str {
        match self {
            Self::Twist => "body.twist",
            Self::Taper => "body.taper",
            Self::Bend => "body.bend",
        }
    }

    pub fn title(self) -> &'static str {
        match self {
            Self::Twist => "ui.deform_body.twist_title",
            Self::Taper => "ui.deform_body.taper_title",
            Self::Bend => "ui.deform_body.bend_title",
        }
    }
}

/// How the axis (and Bend's neutral plane) is given.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum BendMode {
    /// Set round the bodies: Bend's ring, Twist's and Taper's axis through their middle.
    #[default]
    Interactive,
    /// By picking it.
    Explicit,
}

#[derive(Clone, Debug)]
pub struct DeformBody {
    pub op: Op,
    /// How the axis is given.
    pub mode: BendMode,
    /// Twist and Taper: how far inside the bodies' first end along the axis the range starts.
    pub start: String,
    /// How far inside their last end it ends.
    pub end: String,
    /// Twist: the end's turn.
    pub angle: String,
    /// Taper: the end slice's size as a ratio of the start's.
    pub scale: String,
    pub tolerance: String,
    /// How smoothly the range starts and ends: 0 g0 (even), 1 g1, 2 g2.
    pub ends: [usize; 2],
    /// A profile in `u` instead of `ends`; empty for none.
    pub formula: String,
    /// Twist and Taper, Interactive: the axis's two offsets from the bodies' middle and its two
    /// tilts, by the directions of `place_across`.
    pub place: [String; 4],
    /// The gizmo that moves and tilts the axis is shown, until a click anywhere else.
    pub placing: bool,
    /// Bend: where the bodies stay put, along the centre line from their middle.
    pub position: String,
    /// Bend: the axis's distance from the centre line; empty: the bodies' length along it.
    pub distance: String,
    /// Bend: the neutral plane's distance from the centre line, towards the axis.
    pub offset: String,
    /// Bend: where on the ring the axis touches it, from the centre line's first cross direction.
    pub turn: String,
}

impl DeformBody {
    fn new(op: Op) -> Self {
        Self {
            op,
            mode: BendMode::Interactive,
            start: "0 mm".into(),
            end: "0 mm".into(),
            angle: "90 deg".into(),
            scale: "0.5".into(),
            tolerance: "0.005 mm".into(),
            ends: [0, 0],
            formula: String::new(),
            place: UNPLACED.map(Into::into),
            placing: false,
            position: "0 mm".into(),
            distance: String::new(),
            offset: "0 mm".into(),
            turn: "0 deg".into(),
        }
    }
}

/// An axis straight through the bodies' middle: its offsets and tilts.
const UNPLACED: [&str; 4] = ["0 mm", "0 mm", "0 deg", "0 deg"];

const CONTINUITY: [Continuity; 3] = [Continuity::G0, Continuity::G1, Continuity::G2];

pub(crate) const DIRECTION: &str = "Direction (optional)";
pub(crate) const BEND_AXIS: &str = "Axis";
pub(crate) const NEUTRAL: &str = "Neutral plane";
pub(crate) const DIRECTION_PICKS: crate::selection::Accept = AXIS_PICKS | CURVES;
pub(crate) const NEUTRAL_PICKS: crate::selection::Accept = PLANES | PLANAR_FACES | CURVES;

/// Taper's one way across the axis to scale, always the pick after the axis or direction.
pub(crate) const WEDGE: &str = "Scale only along (optional)";

/// The picks of `op` in `mode`: the bodies, then the direction or the axis, then the operation's own.
fn inputs(op: Op, mode: BendMode) -> Vec<SelInput> {
    let explicit = mode == BendMode::Explicit;
    let mut v = vec![SelInput::new("Bodies", BODIES, true), SelInput::new(if explicit { BEND_AXIS } else { DIRECTION }, DIRECTION_PICKS, false)];
    match op {
        Op::Twist => {}
        Op::Taper => v.push(SelInput::new(WEDGE, AXES | EDGES | CURVES, false)),
        Op::Bend if explicit => v.push(SelInput::new(NEUTRAL, NEUTRAL_PICKS, false)),
        Op::Bend => {}
    }
    v
}

/// The dialog's `extra` key for a centre line direction that is no pick (carried over from a
/// picked axis), used while none is picked.
const RING_DIR: &str = "ring_dir";
/// The neutral plane an Explicit bend keeps as numbers while none is picked.
const KEPT_NEUTRAL: &str = "deform_neutral";

/// The bodies picked (a face or edge pick stands for its body).
pub(crate) fn picked_bodies(inputs: &[SelInput]) -> Vec<String> {
    let mut bodies: Vec<String> = Vec::new();
    for s in crate::selection::items(inputs, 0) {
        let name = match s {
            Sel::Body { name } => name.clone(),
            Sel::Face { body, .. } | Sel::Edge { body, .. } => body.clone(),
            _ => continue,
        };
        if !bodies.contains(&name) {
            bodies.push(name);
        }
    }
    bodies
}

/// The box round the bodies, in the model.
pub(crate) fn bounds(app: &SolveApp, bodies: &[String]) -> Option<(Vec3, Vec3)> {
    let st = app.session.model.state();
    let mut out: Option<(Vec3, Vec3)> = None;
    for name in bodies {
        let b = st.body(name)?.mesh().bounds();
        out = Some(match out {
            None => (b.min, b.max),
            Some((lo, hi)) => (
                Vec3::new(lo.x.min(b.min.x), lo.y.min(b.min.y), lo.z.min(b.min.z)),
                Vec3::new(hi.x.max(b.max.x), hi.y.max(b.max.y), hi.z.max(b.max.z)),
            ),
        });
    }
    out
}

fn corners((lo, hi): (Vec3, Vec3)) -> [Vec3; 8] {
    std::array::from_fn(|i| {
        Vec3::new(if i & 1 == 0 { lo.x } else { hi.x }, if i & 2 == 0 { lo.y } else { hi.y }, if i & 4 == 0 { lo.z } else { hi.z })
    })
}

fn unit(v: Vec3) -> Option<Vec3> {
    let l = v.length();
    (l > 1e-12 && l.is_finite()).then(|| v * (1.0 / l))
}

fn vec3(v: Option<&Value>) -> Option<Vec3> {
    let a = v?.as_array()?;
    Some(Vec3::new(a.first()?.as_f64()?, a.get(1)?.as_f64()?, a.get(2)?.as_f64()?))
}

/// The line a number in `extra` keeps (`{origin, dir}` of numbers), if it is one.
fn kept_line(extra: &Map<String, Value>, key: &str) -> Option<(Vec3, Vec3)> {
    let v = extra.get(key)?;
    Some((vec3(v.get("origin"))?, vec3(v.get("dir"))?))
}

/// Explicit: the axis line (a point and a unit direction), from the pick or the line kept.
pub(crate) fn axis_line(app: &SolveApp, inputs: &[SelInput], extra: &Map<String, Value>) -> Option<(Vec3, Vec3)> {
    let (o, d) = match crate::selection::items(inputs, 1).first() {
        Some(sel) => crate::dialogs::axis_of(app, sel)?,
        None => kept_line(extra, KEPT_AXIS)?,
    };
    Some((o, unit(d)?))
}

/// Twist and Taper as the view shows them: the axis `(origin, dir)`, the range's start and length
/// along it, and how far the bodies reach from the axis (at least a little).
pub(crate) struct Range {
    pub origin: Vec3,
    pub dir: Vec3,
    pub start: f64,
    pub length: f64,
    pub reach: f64,
    /// Where the bodies start and end along the axis.
    pub bodies: (f64, f64),
    /// Taper: the one way it scales, if one is picked.
    pub across: Option<Vec3>,
    /// Interactive: what the axis's placement is measured from.
    pub placed: Option<Placed>,
}

/// Where the gizmo moves and tilts an axis from: the bodies' middle, the two directions square to
/// the axis's own ([`solidcraft_engine::doc::place_across`]), how far the bodies' box reaches along
/// each, and the values now (mm and radians).
#[derive(Clone, Copy)]
pub(crate) struct Placed {
    pub middle: Vec3,
    pub across: [Vec3; 2],
    pub half: [f64; 2],
    pub offset: [f64; 2],
    pub tilt: [f64; 2],
}

/// The axis's offsets (mm) and tilts (radians), an empty one 0.
fn placement(app: &SolveApp, k: &DeformBody) -> Option<([f64; 2], [f64; 2])> {
    let at = |i: usize, kind: ValueKind| {
        let text = k.place.get(i)?;
        if text.trim().is_empty() { Some(0.0) } else { value(app, text, kind).filter(|v| v.is_finite()) }
    };
    Some(([at(0, ValueKind::Length)?, at(1, ValueKind::Length)?], [at(2, ValueKind::Angle)?, at(3, ValueKind::Angle)?]))
}

/// Whether the axis keeps offsets or tilts: any is not plainly 0.
fn is_placed(app: &SolveApp, k: &DeformBody) -> bool {
    k.place.iter().any(|t| !solidcraft_engine::doc::expr::references(t).is_empty()) || placement(app, k).is_none_or(|(o, t)| o != [0.0; 2] || t != [0.0; 2])
}

/// The names of the two directions an axis along `u` is placed by: X, Y or Z, else 1 and 2.
fn place_names(u: Vec3) -> [&'static str; 2] {
    let (a, b) = solidcraft_engine::doc::place_across(u);
    let name = |v: Vec3, other: &'static str| [("X", v.x), ("Y", v.y), ("Z", v.z)].into_iter().find(|(_, c)| *c > 1.0 - 1e-9).map_or(other, |(n, _)| n);
    [name(a, "1"), name(b, "2")]
}

pub(crate) fn range(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> Option<Range> {
    let b = bend_box(app, &picked_bodies(inputs))?;
    let (origin, dir, placed) = match k.mode {
        BendMode::Interactive => {
            let (middle, u) = ((b.0 + b.1) * 0.5, ring_dir(app, inputs, extra, b)?);
            let (offset, tilt) = placement(app, k)?;
            let (p1, p2) = solidcraft_engine::doc::place_across(u);
            let half = [p1, p2].map(|p| solidcraft_engine::doc::box_along(b, middle, p).1);
            let (by, dir) = solidcraft_engine::doc::placed_axis(u, offset, tilt);
            (middle + by, dir, Some(Placed { middle, across: [p1, p2], half, offset, tilt }))
        }
        BendMode::Explicit => {
            let (o, d) = axis_line(app, inputs, extra)?;
            (o, d, None)
        }
    };
    let (lo, hi) = solidcraft_engine::doc::box_along(b, origin, dir);
    let reach = corners(b).into_iter().fold(0.0_f64, |far, c| far.max((c - origin - dir * (c - origin).dot(dir)).length()));
    let inset = |text: &str| if text.trim().is_empty() { Some(0.0) } else { value(app, text, ValueKind::Length) };
    let start = lo + inset(&k.start)?;
    let length = hi - inset(&k.end)? - start;
    let across = match crate::selection::items(inputs, 2).first() {
        _ if k.op != Op::Taper => None,
        Some(sel) => Some(unit(crate::dialogs::axis_of(app, sel)?.1)?),
        None => extra.get(KEPT_DIRECTION).and_then(|v| unit(vec3(v.get("dir"))?)),
    };
    // A tilted axis takes the way a wedge scales with it, as the feature does.
    let across = match across {
        Some(w) if placed.is_some_and(|p| p.tilt != [0.0; 2]) => Some(unit(w - dir * w.dot(dir))?),
        w => w,
    };
    Some(Range { origin, dir, start, length, reach: reach.max(1e-3 * (hi - lo).abs()).max(1e-3), bodies: (lo, hi), across, placed })
}

/// The profile of a twist or taper as its command makes it: the formula's, else the eased ends'.
pub(crate) fn profile(app: &SolveApp, k: &DeformBody) -> Option<impl Fn(f64) -> Option<[f64; 2]> + use<>> {
    use solidcraft_engine::doc::expr::twist_law::{taper_profile, twist_profile};
    let (vals, _) = app.session.doc.param_values();
    let ends = k.ends.map(|i| CONTINUITY.get(i).copied().unwrap_or(Continuity::G0));
    let formula = Some(k.formula.as_str());
    let law = if k.op == Op::Twist { twist_profile(&vals, &ends, formula) } else { taper_profile(&vals, &ends, formula) }.ok()?;
    Some(move |u: f64| law.at(u).map(|v| [v[0], v[1]]))
}

/// Twist's end angle (radians) or Taper's end scale.
pub(crate) fn amount(app: &SolveApp, k: &DeformBody) -> Option<f64> {
    match k.op {
        Op::Twist => value(app, &k.angle, ValueKind::Angle),
        _ => value(app, &k.scale, ValueKind::Unitless).filter(|v| *v > 0.0),
    }
}

/// A Bend as the view shows it: the centre line through the bodies' `middle` along `u` over their
/// `span` (from `base`), and where the bend sits on it (`centre`), with the axis `distance` from it
/// along `e` and the neutral plane `offset` along `e`. The axis runs along `t` (`u` x `e`).
pub(crate) struct Ring {
    pub middle: Vec3,
    pub base: Vec3,
    pub u: Vec3,
    pub e1: Vec3,
    pub e2: Vec3,
    pub span: f64,
    pub reach: f64,
    pub position: f64,
    pub distance: f64,
    pub offset: f64,
    pub turn: f64,
    pub centre: Vec3,
    pub e: Vec3,
    pub t: Vec3,
}

impl Ring {
    /// The point of the bend axis nearest the centre line, where it touches the ring.
    pub fn touch(&self) -> Vec3 {
        self.centre + self.e * self.distance
    }

    /// The bend radius: the axis's distance from the neutral plane.
    pub fn radius(&self) -> f64 {
        self.distance - self.offset
    }

    fn new((min, max): (Vec3, Vec3), u: Vec3, position: f64, distance: f64, offset: f64, turn: f64) -> Self {
        let middle = (min + max) * 0.5;
        let (mut lo, mut hi, mut reach) = (f64::INFINITY, f64::NEG_INFINITY, 0.0_f64);
        for c in corners((min, max)) {
            let t = (c - middle).dot(u);
            lo = lo.min(t);
            hi = hi.max(t);
            reach = reach.max((c - middle - u * t).length());
        }
        let (e1, e2) = ring_across(u);
        let e = e1 * turn.det_cos() + e2 * turn.det_sin();
        Ring {
            middle,
            base: middle + u * lo,
            u,
            e1,
            e2,
            span: (hi - lo).max(1e-3),
            reach: reach.max(1e-3),
            position,
            distance,
            offset,
            turn,
            centre: middle + u * position,
            e,
            t: u.cross(e),
        }
    }

    /// The ring of a bend given by its axis and plane, round the box `b`.
    fn of_frame(b: (Vec3, Vec3), f: &BendFrame) -> Self {
        // Along X, Y or Z the forward way round: the same bend, and a direction the dialog can name.
        let back = [f.along.x, f.along.y, f.along.z].iter().any(|v| *v < -1.0 + 1e-9);
        let u = if back { f.along * -1.0 } else { f.along };
        let from = f.origin - (b.0 + b.1) * 0.5;
        let offset = from.dot(f.towards);
        let (e1, e2) = ring_across(u);
        Ring::new(b, u, from.dot(u), offset + f.radius, offset, f.towards.dot(e2).atan2(f.towards.dot(e1)))
    }
}

/// The bend itself, as the kernel's map takes it: a point of the neutral plane that stays put, the
/// directions along the part, towards the axis and along the axis (right-handed in that order),
/// and the neutral radius.
#[derive(Clone, Copy, Debug)]
pub(crate) struct BendFrame {
    pub origin: Vec3,
    pub along: Vec3,
    pub towards: Vec3,
    pub axis: Vec3,
    pub radius: f64,
}

/// The box round the bodies, as the feature works it out: from the bodies' exact shapes.
fn bend_box(app: &SolveApp, bodies: &[String]) -> Option<(Vec3, Vec3)> {
    if bodies.is_empty() {
        return None;
    }
    let names: Vec<&str> = bodies.iter().map(String::as_str).collect();
    let s = &app.session;
    solidcraft_engine::doc::bend_ring_box(&s.doc, &s.model.state(), s.active_component, &names).ok().or_else(|| bounds(app, bodies))
}

/// The bend the dialog's values or picks make, if they make one.
pub(crate) fn bend_frame(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> Option<BendFrame> {
    if k.mode == BendMode::Explicit {
        return explicit_frame(app, inputs, extra);
    }
    let r = ring(app, k, inputs, extra)?;
    let radius = r.radius();
    (radius > 1e-6 && radius.is_finite()).then(|| BendFrame { origin: r.centre + r.e * r.offset, along: r.u, towards: r.e, axis: r.t, radius })
}

/// An Explicit bend's axis and neutral plane, picked or kept, as the kernel reads them; `None`
/// while one is missing, or where they are not parallel or meet.
fn explicit_frame(app: &SolveApp, inputs: &[SelInput], extra: &Map<String, Value>) -> Option<BendFrame> {
    let (o, d) = axis_line(app, inputs, extra)?;
    let (c, n) = match crate::selection::items(inputs, 2).first() {
        Some(Sel::Plane { name, feature }) => {
            let p = crate::dialogs::plane_of_pick(&app.session, name, *feature)?;
            (p.origin, p.normal())
        }
        Some(Sel::Face { body, index, .. }) => crate::dialogs::planar_face(&app.session, body, *index)?,
        // A sketch's line: the plane through it along the axis.
        Some(sel) => {
            let (o, l) = crate::dialogs::axis_of(app, sel)?;
            (o, d.cross(unit(l)?))
        }
        None => {
            let v = extra.get(KEPT_NEUTRAL)?;
            let n = vec3(v.get("normal")).or_else(|| Some(vec3(v.get("x_dir"))?.cross(vec3(v.get("y_dir"))?)))?;
            (vec3(v.get("origin"))?, n)
        }
    };
    let n = unit(n)?;
    let far = (o - c).dot(n);
    if d.dot(n).abs() > 1e-6 || far.abs() < 1e-6 {
        return None;
    }
    let towards = if far < 0.0 { n * -1.0 } else { n };
    Some(BendFrame { origin: o - towards * far.abs(), along: towards.cross(d), towards, axis: d, radius: far.abs() })
}

/// What the view draws of an Explicit bend.
pub(crate) fn explicit_ring(app: &SolveApp, inputs: &[SelInput], extra: &Map<String, Value>) -> Option<Ring> {
    Some(Ring::of_frame(bend_box(app, &picked_bodies(inputs))?, &explicit_frame(app, inputs, extra)?))
}

/// The centre line's direction: the picked direction, else the one carried over, else
/// the bodies' box's longest side.
fn ring_dir(app: &SolveApp, inputs: &[SelInput], extra: &Map<String, Value>, b: (Vec3, Vec3)) -> Option<Vec3> {
    if let Some(sel) = crate::selection::items(inputs, 1).first() {
        return unit(crate::dialogs::axis_of(app, sel)?.1);
    }
    if let Some(d) = extra.get(RING_DIR) {
        return unit(vec3(Some(d))?);
    }
    Some(match solidcraft_engine::doc::longest_side(b.1 - b.0) {
        "Z" => Vec3::Z,
        "Y" => Vec3::Y,
        _ => Vec3::X,
    })
}

pub(crate) fn ring(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> Option<Ring> {
    let b = bend_box(app, &picked_bodies(inputs))?;
    let u = ring_dir(app, inputs, extra, b)?;
    let length = |text: &str, empty: f64| if text.trim().is_empty() { Some(empty) } else { value(app, text, ValueKind::Length) };
    let turn = value(app, &k.turn, ValueKind::Angle).unwrap_or(0.0);
    let mut r = Ring::new(b, u, length(&k.position, 0.0)?, 0.0, length(&k.offset, 0.0)?, turn);
    r.distance = length(&k.distance, r.span)?;
    Some(r)
}

/// Takes the direction `u` for the centre line: as the origin axis it runs along, else as numbers.
fn take_direction(d: &mut crate::dialogs::Dialog, u: Vec3) {
    let name = [("X", u.x), ("Y", u.y), ("Z", u.z)].into_iter().find(|(_, v)| *v > 1.0 - 1e-9).map(|(n, _)| n);
    d.extra.remove(RING_DIR);
    if name.is_none() {
        d.extra.insert(RING_DIR.into(), json!([u.x, u.y, u.z]));
    }
    if let Some(input) = d.inputs.get_mut(1) {
        input.items = name.map(|n| Sel::Axis { name: n.into(), feature: None }).into_iter().collect();
    }
}

/// Switches a Twist or Taper between its modes: Explicit starts on the line through the bodies'
/// middle as numbers, or on the axis picked before if that is the same line; Interactive places its
/// axis on the picked line. The range is from the bodies' ends in both.
fn switch_axis_mode(app: &SolveApp, d: &mut crate::dialogs::Dialog, to: BendMode) {
    let Kind::DeformBody(k) = &d.kind else { return };
    let line = range(app, k, &d.inputs, &d.extra).map(|g| (g.origin, g.dir));
    let around = bend_box(app, &picked_bodies(&d.inputs));
    d.deform_picks(to == BendMode::Explicit, false);
    let Kind::DeformBody(k) = &mut d.kind else { return };
    k.mode = to;
    let Some((o, u)) = line else { return };
    if to == BendMode::Explicit {
        let same = axis_line(app, &d.inputs, &d.extra).is_some_and(|(p, v)| v.dot(u) > 1.0 - 1e-9 && (p - o).cross(u).length() < 1e-5);
        if !same {
            if let Some(input) = d.inputs.get_mut(1) {
                input.items.clear();
            }
            d.extra.insert(KEPT_AXIS.into(), json!({"origin": [o.x, o.y, o.z], "dir": [u.x, u.y, u.z]}));
        }
        return;
    }
    let same = range(app, k, &d.inputs, &d.extra).is_some_and(|g| g.dir.dot(u) > 1.0 - 1e-9 && (g.origin - o).cross(u).length() < 1e-5);
    if same {
        return;
    }
    let Some(b) = around else { return };
    if ring_dir(app, &d.inputs, &d.extra, b).is_none_or(|v| v.dot(u) < 1.0 - 1e-9) {
        take_direction(d, u);
    }
    let from = o - (b.0 + b.1) * 0.5;
    let (p1, p2) = solidcraft_engine::doc::place_across(u);
    let Kind::DeformBody(k) = &mut d.kind else { return };
    k.place = UNPLACED.map(Into::into);
    for (text, p) in k.place.iter_mut().zip([p1, p2]) {
        *text = format!("{} mm", round(from.dot(p)));
    }
}

/// Switches the dialog between its modes ([`switch_axis_mode`] for Twist and Taper). A Bend is
/// carried over as it is: Explicit starts on the ring's axis
/// and plane as numbers, the ring on the picked ones. The picks of a mode come back with it while
/// the bend is still the one they gave.
pub(crate) fn switch_mode(app: &SolveApp, d: &mut crate::dialogs::Dialog, to: BendMode) {
    let Kind::DeformBody(k) = &d.kind else { return };
    if k.mode == to {
        return;
    }
    if k.op != Op::Bend {
        return switch_axis_mode(app, d, to);
    }
    let frame = bend_frame(app, k, &d.inputs, &d.extra);
    let around = bend_box(app, &picked_bodies(&d.inputs));
    let explicit = to == BendMode::Explicit;
    d.deform_picks(explicit, true);
    let Kind::DeformBody(k) = &mut d.kind else { return };
    k.mode = to;
    let Some(f) = frame else { return };
    let pt = |v: Vec3| json!([v.x, v.y, v.z]);
    if explicit {
        let same = explicit_frame(app, &d.inputs, &d.extra).is_some_and(|g| {
            (g.origin - f.origin).dot(f.towards).abs() < 1e-5
                && (g.origin - f.origin).dot(f.along).abs() < 1e-5
                && (g.radius - f.radius).abs() < 1e-5
                && g.towards.dot(f.towards) > 1.0 - 1e-9
        });
        if !same {
            for input in d.inputs.iter_mut().skip(1) {
                input.items.clear();
            }
            d.extra.insert(KEPT_AXIS.into(), json!({"origin": pt(f.origin + f.towards * f.radius), "dir": pt(f.axis)}));
            d.extra.insert(KEPT_NEUTRAL.into(), json!({"origin": pt(f.origin), "normal": pt(f.towards)}));
        }
        return;
    }
    let Some(b) = around else { return };
    // The direction picked before still serves if the bend runs along it.
    let r = Ring::of_frame(b, &f);
    let kept = ring_dir(app, &d.inputs, &d.extra, b).filter(|u| u.dot(r.u) > 1.0 - 1e-9);
    if kept.is_none() {
        take_direction(d, r.u);
    }
    let Kind::DeformBody(k) = &mut d.kind else { return };
    k.position = format!("{} mm", round(r.position));
    k.distance = format!("{} mm", round(r.distance));
    k.offset = format!("{} mm", round(r.offset));
    k.turn = format!("{} deg", round(r.turn.to_degrees()));
}

/// The open Twist, Taper or Bend dialog's mode; `None` for any other dialog.
pub(crate) fn deform_mode(d: &crate::dialogs::Dialog) -> Option<BendMode> {
    match &d.kind {
        Kind::DeformBody(k) => Some(k.mode),
        _ => None,
    }
}

pub fn start(_: &SolveApp, id: &str) -> Option<(Kind, Vec<SelInput>)> {
    let op = Op::of(id)?;
    Some((Kind::DeformBody(DeformBody::new(op)), inputs(op, BendMode::Interactive)))
}

pub fn rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> bool {
    if k.op == Op::Bend {
        let explicit = k.mode == BendMode::Explicit;
        // An Explicit bend carried over, or made as numbers, runs on them until it is picked.
        let kept = |i: usize, key: &str| crate::selection::items(inputs, i).is_empty() && extra.contains_key(key);
        let hint = match (explicit, kept(1, KEPT_AXIS) || kept(2, KEPT_NEUTRAL)) {
            (false, _) => tr!(app, "ui.deform_body.bend_hint"),
            (true, true) => tr!(app, "ui.deform_body.kept_hint"),
            (true, false) => tr!(app, "ui.deform_body.explicit_hint"),
        };
        let mut enter = host.show([Field::hint("deform_bend_hint", hint)]);
        if !explicit {
            enter |= host.show([
                Field::expr("deform_position", tr!(app, "ui.deform_body.position"), &mut k.position, ""),
                Field::expr("deform_distance", tr!(app, "ui.deform_body.distance"), &mut k.distance, tr!(app, "ui.deform_body.distance_auto")),
                Field::expr("deform_offset", tr!(app, "ui.deform_body.offset"), &mut k.offset, ""),
                Field::expr("deform_turn", tr!(app, "ui.deform_body.turn"), &mut k.turn, ""),
            ]);
        }
        if let Some(f) = bend_frame(app, k, inputs, extra) {
            let radius = crate::canvas::format_len_drag(&app.session.doc, f.radius, 0.01, 2);
            enter |= host.show([Field::hint("deform_radius_note", &tr!(app, "ui.deform_body.radius_note", radius = &radius))]);
        }
        enter |= host.show([Field::expr("deform_tolerance", tr!(app, "ui.deform_body.tolerance"), &mut k.tolerance, "")]);
        return enter;
    }
    let kept = crate::selection::items(inputs, 1).is_empty() && extra.contains_key(KEPT_AXIS);
    let hint = match (k.mode, k.op, kept) {
        (BendMode::Explicit, _, true) => tr!(app, "ui.deform_body.kept_axis_hint"),
        (BendMode::Explicit, _, false) => tr!(app, "ui.deform_body.axis_hint"),
        (_, Op::Twist, _) => tr!(app, "ui.deform_body.twist_hint"),
        _ => tr!(app, "ui.deform_body.taper_hint"),
    };
    let mut enter = host.show([
        Field::hint("deform_range_hint", hint),
        Field::expr("deform_start", tr!(app, "ui.deform_body.start"), &mut k.start, ""),
        Field::expr("deform_end", tr!(app, "ui.deform_body.end"), &mut k.end, ""),
    ]);
    if k.mode == BendMode::Interactive {
        let top = host.next_top();
        enter |= host.show([Field::toggle("deform_placing", tr!(app, "ui.deform_body.placing"), &mut k.placing)]);
        if k.placing || is_placed(app, k) {
            let u = bend_box(app, &picked_bodies(inputs)).and_then(|b| ring_dir(app, inputs, extra, b));
            let [a, b] = u.map_or(["1", "2"], place_names);
            let [o1, o2, t1, t2] = &mut k.place;
            enter |= host.show([
                Field::expr("deform_offset_1", &tr!(app, "ui.deform_body.axis_offset", axis = a), o1, ""),
                Field::expr("deform_offset_2", &tr!(app, "ui.deform_body.axis_offset", axis = b), o2, ""),
                Field::expr("deform_tilt_1", &tr!(app, "ui.deform_body.axis_tilt", axis = a), t1, ""),
                Field::expr("deform_tilt_2", &tr!(app, "ui.deform_body.axis_tilt", axis = b), t2, ""),
            ]);
        }
        if is_placed(app, k) {
            let mut reset = false;
            enter |= host.show([Field::action("deform_axis_reset", tr!(app, "ui.deform_body.axis_reset"), true, &mut reset)]);
            if reset {
                k.place = UNPLACED.map(Into::into);
            }
        }
        // A click on another field is done with the axis (one in the view: `deform_handles::dismiss`).
        if host.clicked_off(top) {
            k.placing = false;
        }
    }
    enter |= match k.op {
        Op::Twist => host.show([Field::expr("deform_angle", tr!(app, "ui.deform_body.angle"), &mut k.angle, "")]),
        _ => host.show([Field::expr("deform_scale", tr!(app, "ui.deform_body.scale"), &mut k.scale, "")]),
    };
    let ends = [tr!(app, "ui.deform_body.g0"), tr!(app, "ui.deform_body.g1"), tr!(app, "ui.deform_body.g2")];
    let [a, b] = &mut k.ends;
    enter |= host.show([
        Field::choice("deform_start_cont", tr!(app, "ui.deform_body.start_cont"), a, &ends),
        Field::choice("deform_end_cont", tr!(app, "ui.deform_body.end_cont"), b, &ends),
    ]);
    enter |= host.show([
        Field::text("deform_formula", tr!(app, "ui.deform_body.formula"), &mut k.formula, tr!(app, "ui.deform_body.formula_hint")),
        Field::expr("deform_tolerance", tr!(app, "ui.deform_body.tolerance"), &mut k.tolerance, ""),
    ]);
    enter
}

/// A value in mm (or a plain number), as the document evaluates it.
fn value(app: &SolveApp, text: &str, kind: ValueKind) -> Option<f64> {
    crate::length_input::eval(&app.session.doc, text, kind).ok()
}

/// The axis as the command takes it: the pick, else the reference Edit Feature kept.
fn axis_arg(app: &SolveApp, picks: &[Sel], extra: &Map<String, Value>, kept: &str) -> Result<Option<Value>, String> {
    match picks.first() {
        Some(sel) => crate::dialogs::axis_param(app, sel).map(Some),
        None => Ok(extra.get(kept).cloned()),
    }
}

/// An axis or direction as a reference that follows the model: an edge, a face or a sketch's
/// line as itself, where [`crate::dialogs::axis_param`] sends a straight one as numbers.
fn followed_axis(app: &SolveApp, sel: &Sel) -> Result<Value, String> {
    match sel {
        Sel::Edge { point, .. } if crate::dialogs::is_straight_edge(&app.session, sel) => Ok(json!({"edge": [point.x, point.y, point.z]})),
        Sel::SketchCurve { id, .. } => match crate::dialogs::picks_sketch(app, std::slice::from_ref(sel), None) {
            Some(sketch) => Ok(json!({"curve": id, "sketch": sketch})),
            None => crate::dialogs::axis_param(app, sel),
        },
        _ => crate::dialogs::axis_param(app, sel),
    }
}

pub fn commands(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> Result<Vec<(String, Value)>, String> {
    let picks = |i: usize| crate::selection::items(inputs, i);
    let bodies = picked_bodies(inputs);
    if bodies.is_empty() {
        return Err(tr!(app, "ui.deform_body.pick_bodies").into());
    }
    if k.op == Op::Bend {
        if k.mode == BendMode::Explicit {
            let axis = match picks(1).first() {
                Some(sel) => followed_axis(app, sel)?,
                None => extra.get(KEPT_AXIS).cloned().ok_or_else(|| tr!(app, "ui.deform_body.pick_axis").to_string())?,
            };
            let neutral = match picks(2).first() {
                Some(sel @ Sel::Face { .. }) => crate::sketch_attachment_ui::face_plane(app, sel),
                Some(sel @ Sel::SketchCurve { .. }) => Some(followed_axis(app, sel)?),
                Some(sel) => crate::dialogs::plane_value(&app.session, Some(sel)),
                None => extra.get(KEPT_NEUTRAL).cloned(),
            }
            .ok_or_else(|| tr!(app, "ui.deform_body.pick_neutral").to_string())?;
            let p = json!({ "bodies": bodies, "axis": axis, "neutral": neutral, "tolerance": k.tolerance });
            return Ok(vec![(k.op.command().into(), p)]);
        }
        let r = ring(app, k, inputs, extra).filter(|r| r.radius() > 1e-6).ok_or_else(|| tr!(app, "ui.deform_body.ring").to_string())?;
        let direction = match (picks(1).first(), extra.get(RING_DIR)) {
            (Some(sel), _) => followed_axis(app, sel)?,
            (None, Some(d)) => json!({"origin": [0, 0, 0], "dir": d}),
            (None, None) => json!(if r.u == Vec3::Z { "Z" } else if r.u == Vec3::Y { "Y" } else { "X" }),
        };
        let or = |text: &str, empty: String| if text.trim().is_empty() { empty } else { text.to_string() };
        let p = json!({
            "bodies": bodies,
            "ring": {
                "direction": direction,
                "position": or(&k.position, "0 mm".into()),
                "distance": or(&k.distance, format!("{} mm", r.distance)),
                "offset": or(&k.offset, "0 mm".into()),
                "turn": or(&k.turn, "0 deg".into()),
            },
            "tolerance": k.tolerance,
        });
        return Ok(vec![(k.op.command().into(), p)]);
    }
    let or = |text: &str| if text.trim().is_empty() { "0 mm".to_string() } else { text.to_string() };
    let mut p = json!({ "bodies": bodies, "tolerance": k.tolerance, "range": {"start": or(&k.start), "end": or(&k.end)} });
    if k.mode == BendMode::Explicit {
        p["axis"] = match picks(1).first() {
            Some(sel) => followed_axis(app, sel)?,
            None => extra.get(KEPT_AXIS).cloned().ok_or_else(|| tr!(app, "ui.deform_body.pick_axis").to_string())?,
        };
    } else {
        p["range"]["direction"] = match (picks(1).first(), extra.get(RING_DIR)) {
            (Some(sel), _) => followed_axis(app, sel)?,
            (None, Some(d)) => json!({"origin": [0, 0, 0], "dir": d}),
            (None, None) => {
                let b = bend_box(app, &bodies).ok_or_else(|| tr!(app, "ui.deform_body.pick_bodies").to_string())?;
                json!(solidcraft_engine::doc::longest_side(b.1 - b.0))
            }
        };
        if is_placed(app, k) {
            let or = |i: usize| k.place.get(i).filter(|t| !t.trim().is_empty()).cloned().unwrap_or_else(|| UNPLACED[i].into());
            p["range"]["placement"] = json!({"offset_1": or(0), "offset_2": or(1), "tilt_1": or(2), "tilt_2": or(3)});
        }
    }
    match k.op {
        Op::Twist => p["angle"] = json!(k.angle),
        _ => {
            p["scale"] = json!(k.scale);
            if let Some(dir) = axis_arg(app, picks(2), extra, KEPT_DIRECTION)? {
                p["direction"] = dir;
            }
        }
    }
    let id = |i: usize| match CONTINUITY.get(i) {
        Some(Continuity::G1) => "g1",
        Some(Continuity::G2) => "g2",
        _ => "g0",
    };
    p["start_continuity"] = json!(id(k.ends[0]));
    p["end_continuity"] = json!(id(k.ends[1]));
    if !k.formula.trim().is_empty() {
        p["formula"] = json!(k.formula.trim());
    }
    Ok(vec![(k.op.command().into(), p)])
}

/// A stored axis as a pick, or the reference kept in `extra` under `key` when it cannot be shown.
fn refill_axis(app: &SolveApp, f: &Feature, axis: &AxisRef, input: Option<&mut SelInput>, extra: &mut Map<String, Value>, key: &str) {
    let s = &app.session;
    match crate::dialogs::axis_reference_pick(s, axis, None) {
        Some(pick) => {
            if let Some(input) = input {
                input.items = vec![pick];
            }
        }
        None => {
            let kept = match axis {
                AxisRef::Line { origin, dir } => Some(crate::dialogs::line_axis_value(s, &crate::dialogs::feature_frame(s, f.component), origin, dir.0)),
                AxisRef::Model { geo } => serde_json::to_value(geo).ok(),
                _ => None,
            };
            if let Some(kept) = kept {
                extra.insert(key.into(), kept);
            }
        }
    }
}

fn ends_of(c: &[Continuity; 2]) -> [usize; 2] {
    c.map(|g| CONTINUITY.iter().position(|x| *x == g).unwrap_or(0))
}

/// The insets of a feature made with a start and a length along its axis: the same range now, from
/// the bodies' ends. A start or length that reads parameters goes on reading them.
fn insets(
    app: &SolveApp,
    bodies: &[String],
    line: Option<(Vec3, Vec3)>,
    start: &solidcraft_engine::doc::Expr,
    length: &solidcraft_engine::doc::Expr,
) -> [String; 2] {
    let (s, l) = (shown_expr(start, ValueKind::Length), shown_expr(length, ValueKind::Length));
    let around = line.zip(bend_box(app, bodies)).map(|((o, d), b)| solidcraft_engine::doc::box_along(b, o, d));
    let (Some((lo, hi)), Some(from), Some(run)) = (around, value(app, &s, ValueKind::Length), value(app, &l, ValueKind::Length)) else {
        return ["0 mm".into(), "0 mm".into()];
    };
    let reads = |text: &str| !solidcraft_engine::doc::expr::references(text).is_empty();
    let first = if reads(&s) { format!("({s}) - ({} mm)", round(lo)) } else { format!("{} mm", round(from - lo)) };
    let last = if reads(&s) || reads(&l) { format!("({} mm) - ({s}) - ({l})", round(hi)) } else { format!("{} mm", round(hi - from - run)) };
    [first, last]
}

pub fn for_feature(app: &SolveApp, f: &Feature) -> Option<(Kind, Vec<SelInput>, Map<String, Value>)> {
    let (op, bodies, axis, set_round) = match &f.kind {
        FeatureKind::TwistBody { bodies, axis, range, .. } => (Op::Twist, bodies, axis, range.as_ref().is_some_and(|r| r.centred)),
        FeatureKind::TaperBody { bodies, axis, range, .. } => (Op::Taper, bodies, axis, range.as_ref().is_some_and(|r| r.centred)),
        FeatureKind::BendBody { bodies, axis, ring, .. } => (Op::Bend, bodies, axis, ring.is_some()),
        _ => return None,
    };
    let mut k = DeformBody::new(op);
    k.mode = if set_round { BendMode::Interactive } else { BendMode::Explicit };
    let mut inputs = inputs(op, k.mode);
    let mut extra = Map::new();
    if let Some(input) = inputs.first_mut() {
        input.items = bodies.iter().map(|b| Sel::Body { name: b.0.clone() }).collect();
    }
    refill_axis(app, f, axis, inputs.get_mut(1), &mut extra, KEPT_AXIS);
    // A direction that is no pick.
    if set_round && let Some(d) = extra.remove(KEPT_AXIS).and_then(|v| v.get("dir").cloned()) {
        extra.insert(RING_DIR.into(), d);
    }
    if let FeatureKind::TwistBody { start, length, range, .. } | FeatureKind::TaperBody { start, length, range, .. } = &f.kind {
        [k.start, k.end] = match range {
            Some(range) => [shown_expr(&range.start, ValueKind::Length), shown_expr(&range.end, ValueKind::Length)],
            None => insets(app, &bodies.iter().map(|b| b.0.clone()).collect::<Vec<_>>(), axis_line(app, &inputs, &extra), start, length),
        };
    }
    if let FeatureKind::TwistBody { range: Some(range), .. } | FeatureKind::TaperBody { range: Some(range), .. } = &f.kind
        && let Some(p) = &range.placement
    {
        let (length, angle) = (|e| shown_expr(e, ValueKind::Length), |e| shown_expr(e, ValueKind::Angle));
        k.place = [length(&p.offset_1), length(&p.offset_2), angle(&p.tilt_1), angle(&p.tilt_2)];
    }
    match &f.kind {
        FeatureKind::TwistBody { angle, tolerance, continuity, formula, .. } => {
            k.angle = shown_expr(angle, ValueKind::Angle);
            k.tolerance = shown_expr(tolerance, ValueKind::Length);
            k.ends = ends_of(continuity);
            k.formula = formula.clone().unwrap_or_default();
        }
        FeatureKind::TaperBody { scale, tolerance, direction, continuity, formula, .. } => {
            k.scale = shown_expr(scale, ValueKind::Unitless);
            k.tolerance = shown_expr(tolerance, ValueKind::Length);
            k.ends = ends_of(continuity);
            k.formula = formula.clone().unwrap_or_default();
            if let Some(direction) = direction {
                refill_axis(app, f, direction, inputs.get_mut(2), &mut extra, KEPT_DIRECTION);
            }
        }
        FeatureKind::BendBody { neutral, tolerance, ring, .. } => {
            k.tolerance = shown_expr(tolerance, ValueKind::Length);
            if let Some(ring) = ring {
                k.position = shown_expr(&ring.position, ValueKind::Length);
                k.distance = shown_expr(&ring.distance, ValueKind::Length);
                k.offset = shown_expr(&ring.offset, ValueKind::Length);
                k.turn = shown_expr(&ring.turn, ValueKind::Angle);
            } else {
                refill_neutral(app, f, neutral.as_ref(), inputs.get_mut(2), &mut extra);
            }
        }
        _ => {}
    }
    Some((Kind::DeformBody(k), inputs, extra))
}

/// A stored neutral plane as a pick, or its numbers kept where it is none.
fn refill_neutral(app: &SolveApp, f: &Feature, neutral: Option<&BendNeutral>, input: Option<&mut SelInput>, extra: &mut Map<String, Value>) {
    use solidcraft_engine::doc::PlaneRef;
    let s = &app.session;
    let pick = match neutral {
        None => return,
        Some(BendNeutral::SketchLine { sketch, curve }) => Some(crate::selection::curve_pick(curve, *sketch, s.active_sketch)),
        Some(BendNeutral::Plane { plane: PlaneRef::Custom { plane } }) => {
            let kept = crate::dialogs::fixed_plane_value(&crate::dialogs::feature_frame(s, f.component), plane);
            extra.insert(KEPT_NEUTRAL.into(), kept);
            None
        }
        Some(BendNeutral::Plane { plane }) => crate::dialogs::plane_sel(s, plane),
    };
    if let Some(input) = input {
        input.items = pick.into_iter().collect();
    }
}

pub(crate) fn round(v: f64) -> f64 {
    (v * 1e6).round() / 1e6
}
