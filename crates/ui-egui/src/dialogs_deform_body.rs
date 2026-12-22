//! Twist, Taper and Bend Body (jamnut's `body.twist`, `body.taper` and `body.bend`): one dialog
//! for the three, with the bodies and the axis picked in the view and the values of each command
//! as it takes them (prototype, deform fork).
//!
//! Twist and Taper run from `start` along the axis, measured from the axis's own origin, over
//! `length`. Left empty, they cover the picked bodies along the axis: an empty Start begins where
//! the bodies begin, an empty Length runs to where they end. The numbers found go to the command,
//! so the feature keeps them. Taper may also take a direction across the axis (a wedge).
//!
//! Bend is set with a ring round the bodies (`deform_handles`): the ring sits square to a centre
//! line (the picked direction, else the bodies' longest side, through their middle), at `height`
//! along it, with `radius`; `turn` says where on the ring the bend axis touches it. The axis is the
//! ring's tangent there, the neutral plane runs through the centre line square to that radius, so
//! the bend radius is the ring's and the bend goes towards the touching point. The command gets
//! the axis and plane as numbers.
use crate::dialogs::tool_body::ToolBody;
use crate::{
    SolveApp,
    dialogs::{Kind, shown_expr},
    selection::{AXES, AXIS_PICKS, BODIES, CURVES, EDGES, SelInput},
    tool_form::Field,
};
use cad_values::Vec3;
use solidcraft_engine::geom::prelude::*;
use serde_json::{Map, Value, json};
use solidcraft_engine::kernel::Continuity;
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

#[derive(Clone, Debug)]
pub struct DeformBody {
    pub op: Op,
    /// Where the range starts along the axis, from its origin; empty: where the bodies start.
    pub start: String,
    /// How far it runs; empty: to where the bodies end.
    pub length: String,
    /// Twist: the end's turn.
    pub angle: String,
    /// Taper: the end slice's size as a ratio of the start's.
    pub scale: String,
    pub tolerance: String,
    /// How smoothly the range starts and ends: 0 g0 (even), 1 g1, 2 g2.
    pub ends: [usize; 2],
    /// A profile in `u` instead of `ends`; empty for none.
    pub formula: String,
    /// Bend: the ring's place along the centre line, from the line's point nearest the model's
    /// origin (so a bend's own reshaping never moves it); empty: the bodies' middle.
    pub height: String,
    /// Bend: the ring's radius, the bend radius; empty: the bodies' length along the centre line.
    pub radius: String,
    /// Bend: where on the ring the axis touches it, from the centre line's first cross direction.
    pub turn: String,
}

impl DeformBody {
    fn new(op: Op) -> Self {
        Self {
            op,
            start: String::new(),
            length: String::new(),
            angle: "90 deg".into(),
            scale: "0.5".into(),
            tolerance: "0.005 mm".into(),
            ends: [0, 0],
            formula: String::new(),
            height: String::new(),
            radius: String::new(),
            turn: "0 deg".into(),
        }
    }
}

const CONTINUITY: [Continuity; 3] = [Continuity::G0, Continuity::G1, Continuity::G2];

fn inputs(op: Op) -> Vec<SelInput> {
    let mut v = vec![SelInput::new("Bodies", BODIES, true), SelInput::new("Axis", AXIS_PICKS | CURVES, false)];
    match op {
        Op::Twist => {}
        Op::Taper => v.push(SelInput::new("Direction (optional)", AXES | EDGES | CURVES, false)),
        Op::Bend => return vec![SelInput::new("Bodies", BODIES, true), SelInput::new("Direction (optional)", AXIS_PICKS | CURVES, false)],
    }
    v
}

/// The dialog's `extra` key for the Bend ring's centre line direction Edit Feature found, used
/// while no direction is picked.
const RING_DIR: &str = "ring_dir";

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

/// Two directions square to `u` and to each other, fixed by `u` alone (so a turn keeps its meaning).
pub(crate) fn across(u: Vec3) -> (Vec3, Vec3) {
    let seed = if u.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let e1 = unit(seed - u * seed.dot(u)).unwrap_or(Vec3::X);
    (e1, u.cross(e1))
}

/// The line a number in `extra` keeps (`{origin, dir}` of numbers), if it is one.
fn kept_line(extra: &Map<String, Value>, key: &str) -> Option<(Vec3, Vec3)> {
    let v = extra.get(key)?;
    let three = |k: &str| -> Option<Vec3> {
        let a = v.get(k)?.as_array()?;
        Some(Vec3::new(a.first()?.as_f64()?, a.get(1)?.as_f64()?, a.get(2)?.as_f64()?))
    };
    Some((three("origin")?, three("dir")?))
}

/// Twist and Taper: the axis line (a point and a unit direction), from the pick or the line kept.
pub(crate) fn axis_line(app: &SolveApp, inputs: &[SelInput], extra: &Map<String, Value>) -> Option<(Vec3, Vec3)> {
    let (o, d) = match crate::selection::items(inputs, 1).first() {
        Some(sel) => crate::dialogs::axis_of(app, sel)?,
        None => kept_line(extra, KEPT_AXIS)?,
    };
    Some((o, unit(d)?))
}

/// Twist and Taper as the view shows them: the axis `(origin, dir)`, the range's start and length
/// along it (an empty field as the command would get it), and how far the bodies reach from the
/// axis (at least a little).
pub(crate) struct Range {
    pub origin: Vec3,
    pub dir: Vec3,
    pub start: f64,
    pub length: f64,
    pub reach: f64,
    /// Where the bodies start and end along the axis.
    pub bodies: (f64, f64),
}

pub(crate) fn range(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> Option<Range> {
    let (origin, dir) = axis_line(app, inputs, extra)?;
    let bodies = picked_bodies(inputs);
    let b = bounds(app, &bodies)?;
    let (mut lo, mut hi, mut reach) = (f64::INFINITY, f64::NEG_INFINITY, 0.0_f64);
    for c in corners(b) {
        let t = (c - origin).dot(dir);
        lo = lo.min(t);
        hi = hi.max(t);
        reach = reach.max((c - origin - dir * t).length());
    }
    let start = if k.start.trim().is_empty() { lo } else { value(app, &k.start, ValueKind::Length)? };
    let length = if k.length.trim().is_empty() { hi - start } else { value(app, &k.length, ValueKind::Length)? };
    Some(Range { origin, dir, start, length, reach: reach.max(1e-3 * (hi - lo).abs()).max(1e-3), bodies: (lo, hi) })
}

/// The Bend ring: its centre line from `base` along `u` over the bodies' `span`, where the ring sits
/// on it (`centre`, `height` from `base`), its `radius` and `turn`, the direction `e` from the centre
/// to the point the axis touches, and the axis direction `t` (`u` × `e`).
pub(crate) struct Ring {
    /// The centre line's point nearest the model origin, where `height` is 0.
    pub zero: Vec3,
    pub base: Vec3,
    pub u: Vec3,
    pub e1: Vec3,
    pub e2: Vec3,
    pub span: f64,
    pub reach: f64,
    #[allow(dead_code)]
    pub height: f64,
    pub radius: f64,
    pub turn: f64,
    pub centre: Vec3,
    pub e: Vec3,
    pub t: Vec3,
}

impl Ring {
    /// The point where the axis touches the ring.
    pub fn touch(&self) -> Vec3 {
        self.centre + self.e * self.radius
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

/// The bend the dialog's values make, if they make one.
pub(crate) fn bend_frame(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> Option<BendFrame> {
    let r = ring(app, k, inputs, extra)?;
    (r.radius > 1e-6 && r.radius.is_finite()).then(|| BendFrame { origin: r.centre, along: r.u, towards: r.e, axis: r.t, radius: r.radius })
}

/// The Bend ring's centre line direction: the picked direction, else the one Edit Feature kept,
/// else the bodies' box's longest side.
fn ring_dir(app: &SolveApp, inputs: &[SelInput], extra: &Map<String, Value>, b: (Vec3, Vec3)) -> Option<Vec3> {
    if let Some(sel) = crate::selection::items(inputs, 1).first() {
        return unit(crate::dialogs::axis_of(app, sel)?.1);
    }
    if let Some(a) = extra.get(RING_DIR).and_then(Value::as_array) {
        return unit(Vec3::new(a.first()?.as_f64()?, a.get(1)?.as_f64()?, a.get(2)?.as_f64()?));
    }
    let size = b.1 - b.0;
    Some(if size.z >= size.x && size.z >= size.y {
        Vec3::Z
    } else if size.y >= size.x {
        Vec3::Y
    } else {
        Vec3::X
    })
}

pub(crate) fn ring(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> Option<Ring> {
    let b = bounds(app, &picked_bodies(inputs))?;
    let u = ring_dir(app, inputs, extra, b)?;
    let mid = (b.0 + b.1) * 0.5;
    let (mut lo, mut hi, mut reach) = (f64::INFINITY, f64::NEG_INFINITY, 0.0_f64);
    for c in corners(b) {
        let t = (c - mid).dot(u);
        lo = lo.min(t);
        hi = hi.max(t);
        reach = reach.max((c - mid - u * t).length());
    }
    let base = mid + u * lo;
    let zero = mid - u * mid.dot(u);
    let span = (hi - lo).max(1e-3);
    let height = if k.height.trim().is_empty() { mid.dot(u) } else { value(app, &k.height, ValueKind::Length)? };
    let radius = if k.radius.trim().is_empty() { span } else { value(app, &k.radius, ValueKind::Length)? };
    let turn = value(app, &k.turn, ValueKind::Angle).unwrap_or(0.0);
    let (e1, e2) = across(u);
    let e = e1 * turn.cos() + e2 * turn.sin();
    Some(Ring { zero, base, u, e1, e2, span, reach: reach.max(1e-3), height, radius, turn, centre: zero + u * height, e, t: u.cross(e) })
}

pub fn start(_: &SolveApp, id: &str) -> Option<(Kind, Vec<SelInput>)> {
    let op = Op::of(id)?;
    Some((Kind::DeformBody(DeformBody::new(op)), inputs(op)))
}

pub fn rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut DeformBody) -> bool {
    if k.op == Op::Bend {
        let mut enter = host.show([Field::hint("deform_bend_hint", tr!(app, "ui.deform_body.bend_hint"))]);
        enter |= host.show([
            Field::expr("deform_height", tr!(app, "ui.deform_body.height"), &mut k.height, tr!(app, "ui.deform_body.height_auto")),
            Field::expr("deform_radius", tr!(app, "ui.deform_body.radius"), &mut k.radius, tr!(app, "ui.deform_body.radius_auto")),
            Field::expr("deform_turn", tr!(app, "ui.deform_body.turn"), &mut k.turn, ""),
        ]);
        enter |= host.show([Field::expr("deform_tolerance", tr!(app, "ui.deform_body.tolerance"), &mut k.tolerance, "")]);
        return enter;
    }
    let mut enter = host.show([
        Field::expr("deform_start", tr!(app, "ui.deform_body.start"), &mut k.start, tr!(app, "ui.deform_body.start_auto")),
        Field::expr("deform_length", tr!(app, "ui.deform_body.length"), &mut k.length, tr!(app, "ui.deform_body.length_auto")),
    ]);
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

/// Where the picked bodies start and end along the axis line `(origin, dir)`, from the corners of
/// their boxes (exact along X, Y and Z; a little wide along a slanted axis).
fn extent_along(app: &SolveApp, bodies: &[String], (o, dir): (Vec3, Vec3)) -> Option<(f64, f64)> {
    let st = app.session.model.state();
    let len = dir.length();
    if len <= 0.0 {
        return None;
    }
    let d = dir * (1.0 / len);
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for name in bodies {
        let b = st.body(name)?.mesh().bounds();
        for i in 0..8 {
            let p = Vec3::new(
                if i & 1 == 0 { b.min.x } else { b.max.x },
                if i & 2 == 0 { b.min.y } else { b.max.y },
                if i & 4 == 0 { b.min.z } else { b.max.z },
            );
            let t = (p - o).dot(d);
            lo = lo.min(t);
            hi = hi.max(t);
        }
    }
    (lo < hi).then_some((lo, hi))
}

pub fn commands(app: &SolveApp, k: &DeformBody, inputs: &[SelInput], extra: &Map<String, Value>) -> Result<Vec<(String, Value)>, String> {
    let picks = |i: usize| crate::selection::items(inputs, i);
    let bodies = picked_bodies(inputs);
    if bodies.is_empty() {
        return Err(tr!(app, "ui.deform_body.pick_bodies").into());
    }
    if k.op == Op::Bend {
        let r = ring(app, k, inputs, extra).ok_or_else(|| tr!(app, "ui.deform_body.ring").to_string())?;
        if !(r.radius > 0.0) {
            return Err(tr!(app, "ui.deform_body.ring").into());
        }
        let (a, c) = (r.touch(), r.centre);
        let p = json!({
            "bodies": bodies,
            "axis": { "origin": [a.x, a.y, a.z], "dir": [r.t.x, r.t.y, r.t.z] },
            "neutral": { "origin": [c.x, c.y, c.z], "normal": [r.e.x, r.e.y, r.e.z] },
            "tolerance": k.tolerance,
        });
        return Ok(vec![(k.op.command().into(), p)]);
    }
    let axis = axis_arg(app, picks(1), extra, KEPT_AXIS)?.ok_or_else(|| tr!(app, "ui.deform_body.pick_axis").to_string())?;
    let mut p = json!({ "bodies": bodies, "axis": axis, "tolerance": k.tolerance });
    // An empty Start or Length covers the bodies along the axis.
    let (mut start, mut length) = (k.start.trim().to_string(), k.length.trim().to_string());
    if start.is_empty() || length.is_empty() {
        let line = picks(1).first().and_then(|sel| crate::dialogs::axis_of(app, sel));
        let (lo, hi) = line.and_then(|l| extent_along(app, &bodies, l)).ok_or_else(|| tr!(app, "ui.deform_body.give_range").to_string())?;
        if start.is_empty() {
            start = format!("{lo} mm");
        }
        if length.is_empty() {
            let s = value(app, &start, ValueKind::Length).ok_or_else(|| tr!(app, "ui.deform_body.start").to_string())?;
            length = format!("{} mm", hi - s);
        }
    }
    p["start"] = json!(start);
    p["length"] = json!(length);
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

pub fn for_feature(app: &SolveApp, f: &Feature) -> Option<(Kind, Vec<SelInput>, Map<String, Value>)> {
    let (op, bodies, axis) = match &f.kind {
        FeatureKind::TwistBody { bodies, axis, .. } => (Op::Twist, bodies, axis),
        FeatureKind::TaperBody { bodies, axis, .. } => (Op::Taper, bodies, axis),
        FeatureKind::BendBody { bodies, axis, .. } => (Op::Bend, bodies, axis),
        _ => return None,
    };
    let mut k = DeformBody::new(op);
    let mut inputs = inputs(op);
    let mut extra = Map::new();
    if let Some(input) = inputs.first_mut() {
        input.items = bodies.iter().map(|b| Sel::Body { name: b.0.clone() }).collect();
    }
    if op != Op::Bend {
        refill_axis(app, f, axis, inputs.get_mut(1), &mut extra, KEPT_AXIS);
    }
    match &f.kind {
        FeatureKind::TwistBody { start, length, angle, tolerance, continuity, formula, .. } => {
            k.start = shown_expr(start, ValueKind::Length);
            k.length = shown_expr(length, ValueKind::Length);
            k.angle = shown_expr(angle, ValueKind::Angle);
            k.tolerance = shown_expr(tolerance, ValueKind::Length);
            k.ends = ends_of(continuity);
            k.formula = formula.clone().unwrap_or_default();
        }
        FeatureKind::TaperBody { start, length, scale, tolerance, direction, continuity, formula, .. } => {
            k.start = shown_expr(start, ValueKind::Length);
            k.length = shown_expr(length, ValueKind::Length);
            k.scale = shown_expr(scale, ValueKind::Unitless);
            k.tolerance = shown_expr(tolerance, ValueKind::Length);
            k.ends = ends_of(continuity);
            k.formula = formula.clone().unwrap_or_default();
            if let Some(direction) = direction {
                refill_axis(app, f, direction, inputs.get_mut(2), &mut extra, KEPT_DIRECTION);
            }
        }
        FeatureKind::BendBody { neutral, tolerance, .. } => {
            k.tolerance = shown_expr(tolerance, ValueKind::Length);
            refill_ring(app, &mut k, &inputs, &mut extra, axis, neutral.as_ref());
        }
        _ => {}
    }
    Some((Kind::DeformBody(k), inputs, extra))
}

/// Bend's ring from a stored axis line and neutral plane (as the ring sends them): the centre line
/// is square to both, the ring's radius is the axis's distance from the plane, its height where the
/// axis crosses the centre line, its turn the side the axis is on. A bend made otherwise (a picked
/// axis or plane) opens on the ring's defaults.
fn refill_ring(app: &SolveApp, k: &mut DeformBody, inputs: &[SelInput], extra: &mut Map<String, Value>, axis: &AxisRef, neutral: Option<&BendNeutral>) {
    let eval = |e: &solidcraft_engine::doc::Expr| value(app, &shown_expr(e, ValueKind::Length), ValueKind::Length);
    let AxisRef::Line { origin, dir } = axis else { return };
    let Some(Ok(plane)) = neutral.map(|n| match n {
        BendNeutral::Plane { plane: solidcraft_engine::doc::PlaneRef::Custom { plane } } => Ok(plane.clone()),
        _ => Err(()),
    }) else {
        return;
    };
    let (Some(x), Some(y), Some(z)) = (eval(&origin[0]), eval(&origin[1]), eval(&origin[2])) else { return };
    let a = Vec3::new(x, y, z);
    let Some(t) = unit(Vec3::from(dir.0)) else { return };
    let Some(n) = unit(plane.x.cross(plane.y)) else { return };
    let d = (a - plane.origin).dot(n);
    let e = if d < 0.0 { n * -1.0 } else { n };
    let Some(u) = unit(e.cross(t)) else { return };
    extra.insert(RING_DIR.into(), json!([u.x, u.y, u.z]));
    let Some(r) = ring(app, &DeformBody::new(Op::Bend), inputs, extra) else { return };
    let (e1, e2) = across(u);
    k.height = format!("{} mm", round((a - r.zero).dot(u)));
    k.radius = format!("{} mm", round(d.abs()));
    k.turn = format!("{} deg", round(e.dot(e2).atan2(e.dot(e1)).to_degrees()));
}

fn round(v: f64) -> f64 {
    (v * 1e6).round() / 1e6
}
