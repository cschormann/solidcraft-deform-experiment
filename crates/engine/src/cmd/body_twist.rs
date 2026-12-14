//! `body.twist`: twist bodies about an axis, the turn growing evenly over a length.

use serde_json::Value;
use solidcraft_doc::{AxisRef, BodyName, Expr, FeatureKind};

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
    .contract(&CONTRACT)
    .output(output_schema_for::<FeatureResult>)
    .params(
        "bodies: [body names]; axis: X|Y|Z, a construction axis, {origin?, dir}, {sketch, curve} (a line of a sketch) or {edge: [x,y,z]} (the twist axis, a line); start?: length or expr (where the twist starts, along the axis from its origin; default 0); length: length or expr (how far along the axis it runs); angle: angle or expr (the end's turn, right-handed about the axis; past the end the body turns rigidly by it); tolerance?: length or expr (default 0.005 mm)",
    )];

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
    // No profile sketch: a line of a sketch must name its sketch.
    let axis = axis_param(s, 0, p, cmd)?;
    if matches!(axis, AxisRef::SketchLine { sketch: None, .. } | AxisRef::SketchAxis { .. }) {
        return Err(bad(cmd, "`axis` must be X, Y, Z, a construction axis, {origin, dir}, {sketch, curve} or {edge: [x,y,z]}"));
    }
    let start = expr(p, "start").unwrap_or_else(|| Expr::from("0 mm"));
    let length = expr(p, "length").ok_or_else(|| bad(cmd, "`length` is required"))?;
    let angle = expr(p, "angle").ok_or_else(|| bad(cmd, "`angle` is required"))?;
    let tolerance = expr(p, "tolerance").unwrap_or_else(|| Expr::from("0.005 mm"));
    add_feature(s, p, FeatureKind::TwistBody { bodies: bodies.into_iter().map(BodyName::from).collect(), axis, start, length, angle, tolerance })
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
        ] {
            assert!(s.execute("body.twist", &p).is_err(), "accepted {p}");
            assert!(s.model.state().body("Bar").is_some());
        }
    }
}
