//! Twist, Taper and Bend Body (jamnut's `body.twist`, `body.taper` and `body.bend`): one dialog
//! for the three, with the bodies and the axis picked in the view and the values of each command
//! as it takes them (prototype, deform fork).
//!
//! Twist and Taper run from `start` along the axis, measured from the axis's own origin, over
//! `length`. Left empty, they cover the picked bodies along the axis: an empty Start begins where
//! the bodies begin, an empty Length runs to where they end. The numbers found go to the command,
//! so the feature keeps them. Taper may also take a direction across the axis (a wedge). Bend takes
//! a neutral plane parallel to the axis; its radius is the axis's distance from that plane.
use crate::dialogs::tool_body::ToolBody;
use crate::{
    SolveApp,
    dialogs::{Kind, shown_expr},
    selection::{AXES, AXIS_PICKS, BODIES, CURVES, EDGES, PLANAR_FACES, PLANES, SelInput},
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
        }
    }
}

const CONTINUITY: [Continuity; 3] = [Continuity::G0, Continuity::G1, Continuity::G2];

fn inputs(op: Op) -> Vec<SelInput> {
    let mut v = vec![SelInput::new("Bodies", BODIES, true), SelInput::new("Axis", AXIS_PICKS | CURVES, false)];
    match op {
        Op::Twist => {}
        Op::Taper => v.push(SelInput::new("Direction (optional)", AXES | EDGES | CURVES, false)),
        Op::Bend => v.push(SelInput::new("Neutral plane", PLANES | PLANAR_FACES | CURVES, false)),
    }
    v
}

pub fn start(_: &SolveApp, id: &str) -> Option<(Kind, Vec<SelInput>)> {
    let op = Op::of(id)?;
    Some((Kind::DeformBody(DeformBody::new(op)), inputs(op)))
}

pub fn rows(app: &SolveApp, host: &mut impl ToolBody, k: &mut DeformBody) -> bool {
    if k.op == Op::Bend {
        let mut enter = host.show([Field::hint("deform_bend_hint", tr!(app, "ui.deform_body.bend_hint"))]);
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
    let mut bodies: Vec<String> = Vec::new();
    for s in picks(0) {
        let name = match s {
            Sel::Body { name } => name.clone(),
            Sel::Face { body, .. } | Sel::Edge { body, .. } => body.clone(),
            _ => continue,
        };
        if !bodies.contains(&name) {
            bodies.push(name);
        }
    }
    if bodies.is_empty() {
        return Err(tr!(app, "ui.deform_body.pick_bodies").into());
    }
    let axis = axis_arg(app, picks(1), extra, KEPT_AXIS)?.ok_or_else(|| tr!(app, "ui.deform_body.pick_axis").to_string())?;
    let mut p = json!({ "bodies": bodies, "axis": axis, "tolerance": k.tolerance });
    if k.op == Op::Bend {
        let neutral = match picks(2).first() {
            Some(Sel::SketchCurve { id, sketch: Some(sketch) }) => json!({ "sketch": sketch, "curve": id }),
            Some(Sel::Face { point, .. }) => json!({ "face": [point.x, point.y, point.z] }),
            Some(sel) => crate::dialogs::plane_value(&app.session, Some(sel)).ok_or_else(|| tr!(app, "ui.deform_body.pick_neutral").to_string())?,
            None => return Err(tr!(app, "ui.deform_body.pick_neutral").into()),
        };
        p["neutral"] = neutral;
        return Ok(vec![(k.op.command().into(), p)]);
    }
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
    let s = &app.session;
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
    refill_axis(app, f, axis, inputs.get_mut(1), &mut extra, KEPT_AXIS);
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
            let pick = match neutral {
                Some(BendNeutral::Plane { plane }) => crate::dialogs::plane_sel(s, plane),
                Some(BendNeutral::SketchLine { sketch, curve }) => Some(crate::selection::curve_pick(curve, *sketch, s.active_sketch)),
                None => None,
            };
            if let (Some(pick), Some(input)) = (pick, inputs.get_mut(2)) {
                input.items = vec![pick];
            }
        }
        _ => {}
    }
    Some((Kind::DeformBody(k), inputs, extra))
}
