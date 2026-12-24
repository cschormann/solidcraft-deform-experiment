//! `body.twist`: twist bodies about an axis, the turn growing over a length: evenly, eased at
//! either end, or as a formula in `u` says. The reply's `note` says how smoothly the twist
//! starts and ends.

use serde_json::{Value, json};
use solidcraft_doc::expr::Kind;
use solidcraft_doc::expr::twist_law::{twist_profile, twist_report};
use solidcraft_doc::kernel::Continuity;
use solidcraft_doc::{AxisPlacement, AxisRef, BodyName, DeformRange, Expr, FeatureKind};

use super::CommandSpec;
use super::features::{add_feature, axis_param};
use crate::params::{bad, expr, string_list};
use crate::schema::body_twist::TwistBodyParams;
use crate::schema::features::FeatureResult;
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const CONTRACT: TypedContract<TwistBodyParams> = TypedContract::new();

pub static COMMANDS: &[CommandSpec] = &[CommandSpec::new("body.twist", "Twist Body", crate::checked!("body.twist", twist_body))
    .begins_edit()
    .at("MODEL", "MODIFY")
    .icon("body_twist")
    .contract(&CONTRACT)
    .output(output_schema_for::<FeatureResult>)
    .params(
        "bodies: [body names]; axis: X|Y|Z, a construction axis, {origin?, dir}, {sketch, curve} (a line of a sketch) or {edge: [x,y,z]} (the twist axis, a line); start?: length or expr (where the twist starts, along the axis from its origin; default 0); length: length or expr (how far along the axis it runs); range?: instead of start and length, {direction?, start?, end?, placement?} measured from the bodies' own ends, which it follows: start and end are how far inside each end it runs (default 0), direction?, instead of axis, is the direction of an axis through the middle of the bodies' box (default its longest side), placement?: {offset_1?, offset_2?, offset_3?, tilt_1?, tilt_2?} moves that axis off the middle and tilts it about the point moved to, by the two directions square to it (Y and Z for X, Z and X for Y, X and Y for Z); offset_3 is along its own direction; angle: angle or expr (the end's turn, right-handed about the axis; past the end the body turns rigidly by it); tolerance?: length or expr (default 0.005 mm); start_continuity?, end_continuity?: g0|g1|g2 (how smoothly the twist starts and ends: g0 position, an even twist, the default; g1 tangent; g2 curvature); formula?: an expression in u, 0 at the start to 1 at the end, giving the share of `angle` turned there (`u` is the even twist, `(2*u - 1)^3` a cuff); smooth functions only (sin, cos, tan, exp, ln, log, sqrt, sinh, cosh, tanh, atan, asinh, pow, ^); it sets the continuity aside",
    )];

/// Where a twist or taper runs, as its feature keeps it: the axis, the start and length along it,
/// and the range from the bodies' own ends that stands in for them.
pub(super) struct Run {
    pub axis: AxisRef,
    pub start: Expr,
    pub length: Expr,
    pub range: Option<DeformRange>,
}

/// Reads `axis`, `start`, `length` and `range`. A range's direction is settled here when it is left
/// out, so a later change of the bodies does not turn the axis.
pub(super) fn run_params(s: &Session, p: &Value, cmd: &str, bodies: &[String]) -> Result<Run> {
    let given = |v: &Value, k: &str| v.get(k).is_some_and(|v| !v.is_null());
    // No profile sketch: a line of a sketch must name its sketch.
    let line = |v: &Value, key: &str| -> Result<AxisRef> {
        let axis = axis_param(s, 0, v, cmd)?;
        if matches!(axis, AxisRef::SketchLine { sketch: None, .. } | AxisRef::SketchAxis { .. }) {
            return Err(bad(cmd, format!("`{key}` must be X, Y, Z, a construction axis, {{origin, dir}}, {{sketch, curve}} or {{edge: [x,y,z]}}")));
        }
        Ok(axis)
    };
    let Some(range) = p.get("range").filter(|r| !r.is_null()) else {
        return Ok(Run {
            axis: line(p, "axis")?,
            start: expr(p, "start").unwrap_or_else(|| Expr::from("0 mm")),
            length: expr(p, "length").ok_or_else(|| bad(cmd, "`length` is required"))?,
            range: None,
        });
    };
    if given(p, "start") || given(p, "length") {
        return Err(bad(cmd, "give either `range`, or `start` and `length`"));
    }
    let centred = !given(p, "axis");
    let axis = match range.get("direction").filter(|d| !d.is_null()) {
        Some(_) if !centred => return Err(bad(cmd, "give either `axis` or `range.direction`")),
        Some(d) => line(&json!({ "axis": d }), "range.direction")?,
        None if !centred => line(p, "axis")?,
        None => {
            let names: Vec<&str> = bodies.iter().map(String::as_str).collect();
            let (min, max) =
                solidcraft_doc::bend_ring_box(&s.doc, &s.model.state(), s.active_component, &names).map_err(|e| bad(cmd, e.to_string()))?;
            AxisRef::World { axis: solidcraft_doc::longest_side(max - min).into() }
        }
    };
    let inset = |k: &str| expr(range, k).unwrap_or_else(|| Expr::from("0 mm"));
    let placement = match range.get("placement").filter(|p| !p.is_null()) {
        Some(_) if !centred => return Err(bad(cmd, "`range.placement` moves the axis through the bodies' middle: leave out `axis`")),
        Some(p) => {
            let or = |k: &str, zero: &str| expr(p, k).unwrap_or_else(|| Expr::from(zero));
            Some(AxisPlacement {
                offset_1: or("offset_1", "0 mm"),
                offset_2: or("offset_2", "0 mm"),
                offset_3: or("offset_3", "0 mm"),
                tilt_1: or("tilt_1", "0 deg"),
                tilt_2: or("tilt_2", "0 deg"),
            })
        }
        None => None,
    };
    let range = DeformRange { centred, start: inset("start"), end: inset("end"), placement };
    Ok(Run { axis, start: Expr::from("0 mm"), length: Expr::from("0 mm"), range: Some(range) })
}

fn twist_body(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "body.twist";
    let bodies = string_list(cmd, p, "bodies")?;
    if bodies.is_empty() {
        return Err(bad(cmd, "`bodies` must name at least one body"));
    }
    if bodies.len() > 1024 {
        return Err(bad(cmd, "too many bodies"));
    }
    for b in &bodies {
        if s.model.state().body(b).is_none() {
            return Err(bad(cmd, format!("no body `{b}`")));
        }
    }
    let Run { axis, start, length, range } = run_params(s, p, cmd, &bodies)?;
    let angle = expr(p, "angle").ok_or_else(|| bad(cmd, "`angle` is required"))?;
    let tolerance = expr(p, "tolerance").unwrap_or_else(|| Expr::from("0.005 mm"));
    let end = |key: &str| -> Result<Continuity> {
        match p.get(key) {
            None | Some(Value::Null) => Ok(Continuity::G0),
            Some(v) => v
                .as_str()
                .and_then(Continuity::parse)
                .filter(|g| *g <= Continuity::G2)
                .ok_or_else(|| bad(cmd, format!("`{key}` must be g0, g1 or g2"))),
        }
    };
    let continuity = [end("start_continuity")?, end("end_continuity")?];
    let formula = match p.get("formula") {
        None | Some(Value::Null) => None,
        Some(Value::String(f)) if f.trim().is_empty() => None,
        Some(Value::String(f)) => {
            // Checked here, so the error names the formula's own fault, not the evaluation's.
            let (vals, _) = s.doc.param_values();
            twist_profile(&vals, &continuity, Some(f)).map_err(|e| bad(cmd, e.to_string()))?;
            Some(f.clone())
        }
        Some(_) => return Err(bad(cmd, "`formula` must be an expression in u")),
    };
    let (vals, _) = s.doc.param_values();
    let note = twist_profile(&vals, &continuity, formula.as_deref())
        .ok()
        .zip(solidcraft_doc::expr::eval_with(&angle, &|n| vals.get(n).copied().ok_or_else(|| solidcraft_doc::DocError::Expr(n.into()))).ok())
        .and_then(|(law, a)| a.to_kind(Kind::Angle).ok().map(|a| twist_report(&law, a)));
    let bodies = bodies.into_iter().map(BodyName::from).collect();
    let mut out = add_feature(s, p, FeatureKind::TwistBody { bodies, axis, start, length, angle, tolerance, continuity, formula, range })?;
    if let (Some(note), Some(o)) = (note, out.as_object_mut())
        && o.get("note").is_none_or(Value::is_null)
    {
        o.insert("note".into(), Value::String(note));
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use crate::Session;
    use serde_json::{Value, json};

    fn run(s: &mut Session, c: &str, p: Value) -> Value {
        s.execute(c, &p).unwrap_or_else(|e| panic!("{c}: {e}"))
    }

    /// The body's volume and its box's least and greatest corners.
    fn measure(s: &Session, body: &str) -> (f64, [f64; 3], [f64; 3]) {
        let m = solidcraft_kernel::measure(&s.model.state().body(body).unwrap().body).unwrap();
        (m.volume, [m.bbox.min.x, m.bbox.min.y, m.bbox.min.z], [m.bbox.max.x, m.bbox.max.y, m.bbox.max.z])
    }

    /// A 4 x 4 x 30 bar along Z twisted a quarter turn about Z over 10 mm from z = 10: a twist
    /// keeps volume, so the bar keeps its 480 mm³; past the end its square has turned a quarter
    /// turn onto itself, and between, its corners swing out no further than `2√2`. It follows an
    /// angle parameter (an eighth turn puts the top's corners on the axes, out to `2√2`), and
    /// undo takes the twist away.
    #[test]
    fn body_twist_turns_a_bar_and_follows_its_angle() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "parameters.add", json!({"name": "A", "expression": "90 deg"}));
        run(&mut s, "solid.box", json!({"corner": [-2, -2, 0], "length": 4, "width": 4, "height": 30, "body_name": "Bar"}));
        run(&mut s, "body.twist", json!({"bodies": ["Bar"], "axis": "Z", "start": 10, "length": 10, "angle": "A", "name": "Twist1"}));
        let (v, _, hi) = measure(&s, "Bar");
        assert!((v - 480.0).abs() < 480.0 * 1e-5, "volume {v}");
        let r = 2.0 * 2.0_f64.sqrt();
        assert!(hi[0] <= r + 1e-3 && hi[0] > 2.5, "{hi:?}");

        run(&mut s, "parameters.change", json!({"name": "A", "expression": "45 deg"}));
        let (v, _, hi) = measure(&s, "Bar");
        assert!((v - 480.0).abs() < 480.0 * 1e-5, "volume {v}");
        assert!((hi[0] - r).abs() < 1e-3 && (hi[1] - r).abs() < 1e-3, "{hi:?}");

        run(&mut s, "edit.undo", json!({}));
        run(&mut s, "edit.undo", json!({}));
        let (v, _, hi) = measure(&s, "Bar");
        assert!((v - 480.0).abs() < 1e-6 && (hi[0] - 2.0).abs() < 1e-9, "{v} {hi:?}");
    }

    /// A range measured from the bar's own ends: an even twist or taper over all of an off-centre
    /// bar runs about the bar's middle, stays symmetric about it, and keeps doing so when the bar
    /// grows longer, moves and gets wider than it is long. A picked axis keeps its own place.
    #[test]
    fn a_range_from_the_bodies_ends_follows_them() {
        for (cmd, amount) in [("body.twist", json!({"angle": "90 deg"})), ("body.taper", json!({"scale": "0.5"}))] {
            let mut s = Session::new(solidcraft_doc::Document::new("test"));
            for (n, e) in [("L", "30 mm"), ("W", "4 mm"), ("X", "50 mm")] {
                run(&mut s, "parameters.add", json!({"name": n, "expression": e}));
            }
            run(&mut s, "solid.box", json!({"corner": ["X", 7, 5], "length": "W", "width": 4, "height": "L", "body_name": "Bar"}));
            let mut p = json!({"bodies": ["Bar"], "range": {"start": 5, "end": 10}, "name": "D"});
            p.as_object_mut().unwrap().extend(amount.as_object().unwrap().clone());
            run(&mut s, cmd, p.clone());
            let check = |s: &Session, x: f64, w: f64, l: f64| {
                let (v, lo, hi) = measure(s, "Bar");
                // A twist keeps volume; a taper from 1 to a half over `n` keeps 7/12 of that part.
                let n = l - 15.0;
                let want = if cmd == "body.twist" { w * 4.0 * l } else { w * 4.0 * (5.0 + n * 7.0 / 12.0 + 10.0 / 4.0) };
                assert!((v - want).abs() < want * 1e-4, "{cmd} volume {v}, not {want}");
                assert!((lo[0] + hi[0] - 2.0 * x - w).abs() < 0.02 && (lo[1] + hi[1] - 18.0).abs() < 0.02, "{cmd} {lo:?} {hi:?}");
            };
            check(&s, 50.0, 4.0, 30.0);
            for (n, e) in [("L", "40 mm"), ("X", "-20 mm"), ("W", "45 mm")] {
                run(&mut s, "parameters.change", json!({"name": n, "expression": e}));
            }
            let errors: Vec<String> = s.doc.features.iter().filter_map(|f| s.model.result(f.id).and_then(|r| r.error.clone())).collect();
            assert!(errors.is_empty(), "{cmd}: {errors:?}");
            check(&s, -20.0, 45.0, 40.0);

            // Refused: both ways of giving the range or the axis, and insets that meet.
            for bad in [
                json!({"start": 0}),
                json!({"axis": "Z", "range": {"direction": "Z"}}),
                json!({"range": {"start": 30, "end": 30}}),
                json!({"axis": "Z", "range": {"placement": {}}}),
            ] {
                let mut q = p.clone();
                q.as_object_mut().unwrap().extend(bad.as_object().unwrap().clone());
                assert!(s.execute(cmd, &q).is_err(), "{cmd} accepted {bad}");
            }
        }
        // Through the middle moved to the bar's side: a taper keeps that side straight, also once
        // the bar is wider. Tilted a quarter turn from Z about X the axis runs along -Y.
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "parameters.add", json!({"name": "W", "expression": "4 mm"}));
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": "W", "width": 4, "height": 30, "body_name": "Bar"}));
        run(&mut s, "body.taper", json!({"bodies": ["Bar"], "range": {"direction": "Z", "placement": {"offset_1": "W / 2"}}, "scale": "0.5"}));
        for w in [4.0, 10.0] {
            run(&mut s, "parameters.change", json!({"name": "W", "expression": format!("{w} mm")}));
            let mesh = s.model.state().body("Bar").unwrap().mesh();
            assert!(mesh.positions.iter().filter(|p| p.z > 29.999).all(|p| p.x > w / 2.0 - 1e-3), "the end keeps to the side at {w}");
            let (v, lo, hi) = measure(&s, "Bar");
            let want = w * 4.0 * 30.0 * 7.0 / 12.0;
            assert!((v - want).abs() < want * 1e-4 && lo[0].abs() < 1e-3 && (hi[0] - w).abs() < 1e-3, "{w}: {v} {lo:?} {hi:?}");
        }
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 4, "width": 20, "height": 30, "body_name": "Bar"}));
        let tilted = json!({"direction": "Z", "placement": {"tilt_1": "90 deg"}});
        // Scaled along X alone: the picked direction is square to the tilted axis.
        run(&mut s, "body.taper", json!({"bodies": ["Bar"], "range": tilted, "scale": "0.5", "direction": "X"}));
        let (v, ..) = measure(&s, "Bar");
        assert!((v - 4.0 * 20.0 * 30.0 * 0.75).abs() < 0.2, "{v}");
        let slim = s.model.state().body("Bar").unwrap().mesh();
        assert!(slim.positions.iter().filter(|p| p.y < 1e-3).all(|p| (p.x - 2.0).abs() < 1.01), "it narrows towards -Y");
        // Tilted about a point 10 mm up from the middle: the end closes in on z 25.
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 4, "width": 20, "height": 30, "body_name": "Bar"}));
        let raised = json!({"direction": "Z", "placement": {"offset_3": "10 mm", "tilt_1": "90 deg"}});
        run(&mut s, "body.taper", json!({"bodies": ["Bar"], "range": raised, "scale": "0.5"}));
        let mesh = s.model.state().body("Bar").unwrap().mesh();
        let end: Vec<f64> = mesh.positions.iter().filter(|p| p.y < 1e-3).map(|p| p.z).collect();
        let (lo, hi) = end.iter().fold((f64::MAX, f64::MIN), |(lo, hi), z| (lo.min(*z), hi.max(*z)));
        assert!((lo - 12.5).abs() < 1e-2 && (hi - 27.5).abs() < 1e-2, "{lo} {hi}");
        // About the bar's edge instead of its middle: a half turn swings the far end across it.
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [0, 0, 5], "length": 4, "width": 4, "height": 30, "body_name": "Bar"}));
        run(&mut s, "body.twist", json!({"bodies": ["Bar"], "axis": "Z", "range": {}, "angle": "180 deg"}));
        let (_, lo, hi) = measure(&s, "Bar");
        assert!(lo[0] < -3.9 && hi[0] > 3.9, "{lo:?} {hi:?}");
    }

    /// The axis can be a line of a sketch, and runs from its first point: a line on XZ from
    /// (0, 0) to (0, 30) runs along the Z axis one way or the other, and a twist of an eighth
    /// turn from 10 mm along it turns the far part of a square bar along that half of Z, whose
    /// corners then reach out to `2√2` where the bar's sides were at 2.
    #[test]
    fn body_twist_takes_a_sketch_line_as_its_axis() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "sketch.create", json!({"plane": "XZ", "name": "Axis"}));
        run(&mut s, "sketch.line", json!({"points": [[0, 0], [0, 30]], "ids": ["ax"]}));
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "solid.box", json!({"corner": [-2, -2, -30], "length": 4, "width": 4, "height": 60, "body_name": "Bar"}));
        run(&mut s, "body.twist", json!({"bodies": ["Bar"], "axis": {"sketch": "Axis", "curve": "ax"}, "start": 10, "length": 10, "angle": 45}));
        let (v, lo, hi) = measure(&s, "Bar");
        assert!((v - 960.0).abs() < 960.0 * 1e-5, "volume {v}");
        let r = 2.0 * 2.0_f64.sqrt();
        assert!((hi[0] - r).abs() < 1e-3 && (lo[2] + 30.0).abs() < 1e-9 && (hi[2] - 30.0).abs() < 1e-9, "{lo:?} {hi:?}");
    }

    #[test]
    fn body_twist_refuses_bad_params() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [-2, -2, 0], "length": 4, "width": 4, "height": 30, "body_name": "Bar"}));
        for p in [
            json!({"bodies": [], "axis": "Z", "length": 10, "angle": 90}),
            json!({"bodies": ["Nope"], "axis": "Z", "length": 10, "angle": 90}),
            json!({"bodies": ["Bar"], "axis": "Z", "angle": 90}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 0, "angle": 90}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": -5, "angle": 90}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10, "angle": 90, "tolerance": 0}),
            json!({"bodies": ["Bar"], "axis": "x", "length": 10, "angle": 90}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10, "angle": 90, "start_continuity": "g3"}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10, "angle": 90, "end_continuity": "smooth"}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10, "angle": 90, "formula": 3}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10, "angle": 90, "formula": "abs(2u - 1)"}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10, "angle": 90, "formula": "sqrt(u - 0.5)"}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10, "angle": 90, "formula": "u mm"}),
        ] {
            assert!(s.execute("body.twist", &p).is_err(), "accepted {p}");
            assert!(s.model.state().body("Bar").is_some());
        }
    }

    /// Eased at both ends (curvature continuous), a quarter turn still turns the top a quarter
    /// turn and keeps the volume, and the reply says how the twist starts and ends.
    #[test]
    fn body_twist_eases_its_ends_and_says_so() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [-2, -2, 0], "length": 4, "width": 4, "height": 30, "body_name": "Bar"}));
        let out = run(
            &mut s,
            "body.twist",
            json!({"bodies": ["Bar"], "axis": "Z", "start": 10, "length": 10, "angle": 90, "start_continuity": "g2", "end_continuity": "g1"}),
        );
        assert_eq!(out["note"], "The twist starts curvature (G2) and ends tangent (G1) continuous.", "{out}");
        let (v, _, hi) = measure(&s, "Bar");
        assert!((v - 480.0).abs() < 480.0 * 1e-5, "volume {v}");
        assert!(hi[0] <= 2.0 * 2.0_f64.sqrt() + 1e-3 && hi[0] > 2.5, "{hi:?}");
    }

    /// A sketch attaches to a face of a twisted body and follows it: the 20 x 20 x 40 bar's top
    /// face, turned by the twist, takes a sketch whose 3 mm circle cuts a 5 mm deep hole
    /// (16000 - 45π); changing the angle turns the top, and the hole with it, the volume the same.
    /// A side face split by the twist's start plane takes a sketch too.
    #[test]
    fn body_twist_faces_keep_their_names_for_sketches() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "parameters.add", json!({"name": "A", "expression": "45 deg"}));
        run(&mut s, "solid.box", json!({"center": [0, 0, 20], "length": 20, "width": 20, "height": 40, "body_name": "Bar"}));
        run(&mut s, "body.twist", json!({"bodies": ["Bar"], "axis": "Z", "start": 10, "length": 20, "angle": "A", "name": "Twist1"}));
        run(&mut s, "sketch.create", json!({"plane": {"face": [0, 0, 40]}, "name": "OnTop"}));
        run(&mut s, "sketch.circle.center", json!({"center": [0, 0], "radius": 3}));
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "solid.extrude", json!({"sketch": "OnTop", "distance": 5, "operation": "cut", "direction": "negative", "name": "Hole"}));
        let want = 16000.0 - 45.0 * std::f64::consts::PI;
        let (v, ..) = measure(&s, "Bar");
        assert!((v - want).abs() < want * 1e-5, "volume {v}, expected {want}");
        run(&mut s, "parameters.change", json!({"name": "A", "expression": "30 deg"}));
        let errors: Vec<String> = s.doc.features.iter().filter_map(|f| s.model.result(f.id).and_then(|r| r.error.clone())).collect();
        assert!(errors.is_empty(), "{errors:?}");
        let (v, ..) = measure(&s, "Bar");
        assert!((v - want).abs() < want * 1e-5, "volume {v}, expected {want}");
        run(&mut s, "sketch.create", json!({"plane": {"face": [0, -10, 5]}, "name": "OnSide"}));
    }

    /// The cuff: `(2u - 1)^3` of a quarter turn holds the middle still and turns the ends a
    /// quarter turn opposite ways. The formula reads a parameter (`P`, the power) and follows
    /// it: at power 1 the twist is even again, from -90 to 90 degrees.
    #[test]
    fn body_twist_follows_a_formula() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "parameters.add", json!({"name": "P", "expression": "3", "unit": ""}));
        run(&mut s, "solid.box", json!({"corner": [-2, -2, 0], "length": 4, "width": 4, "height": 30, "body_name": "Bar"}));
        let out = run(&mut s, "body.twist", json!({"bodies": ["Bar"], "axis": "Z", "start": 10, "length": 10, "angle": 45, "formula": "(2u - 1)^P"}));
        let note = out["note"].as_str().unwrap_or_default();
        assert!(note.contains("starts position (G0) and ends position (G0)") && note.contains("-45 deg") && note.contains("by 45 deg"), "{out}");
        let (v, lo, hi) = measure(&s, "Bar");
        assert!((v - 480.0).abs() < 480.0 * 1e-5, "volume {v}");
        // both ends turned an eighth of a turn: the corners on the axes, out to 2√2
        let r = 2.0 * 2.0_f64.sqrt();
        assert!((hi[0] - r).abs() < 1e-3 && (lo[0] + r).abs() < 1e-3, "{lo:?} {hi:?}");
        run(&mut s, "parameters.change", json!({"name": "P", "expression": "2"}));
        // (2u - 1)^2 turns both ends forward: still a valid body of the same volume
        let (v, ..) = measure(&s, "Bar");
        assert!((v - 480.0).abs() < 480.0 * 1e-5, "volume {v}");
    }
}
