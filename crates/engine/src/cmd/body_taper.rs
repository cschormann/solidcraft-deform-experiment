//! `body.taper`: taper bodies along an axis, each slice square to it scaled about it by a factor
//! changing over a length: evenly, eased at either end, or as a formula in `u` says; both ways
//! across the axis, or one way for a wedge. The reply's `note` says how smoothly the taper
//! starts and ends.

use serde_json::{Value, json};
use solidcraft_doc::expr::Kind;
use solidcraft_doc::expr::twist_law::{taper_profile, taper_report};
use solidcraft_doc::kernel::Continuity;
use solidcraft_doc::{AxisRef, BodyName, Expr, FeatureKind};

use super::CommandSpec;
use super::body_twist::{Run, run_params};
use super::features::{add_feature, axis_param};
use crate::params::{bad, expr, string_list};
use crate::schema::body_taper::TaperBodyParams;
use crate::schema::features::FeatureResult;
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const CONTRACT: TypedContract<TaperBodyParams> = TypedContract::new();

pub static COMMANDS: &[CommandSpec] = &[CommandSpec::new("body.taper", "Taper Body", crate::checked!("body.taper", taper_body))
    .icon("body_taper")
    .begins_edit()
    .at("MODEL", "MODIFY")
    .contract(&CONTRACT)
    .output(output_schema_for::<FeatureResult>)
    .params(
        "bodies: [body names]; axis: X|Y|Z, a construction axis, {origin?, dir}, {sketch, curve} (a line of a sketch) or {edge: [x,y,z]} (the taper axis, a line); start?: length or expr (where the taper starts, along the axis from its origin; default 0); length: length or expr (how far along the axis it runs); range?: instead of start and length, {direction?, start?, end?, placement?} measured from the bodies' own ends, which it follows: start and end are how far inside each end it runs (default 0), direction?, instead of axis, is the direction of an axis through the middle of the bodies' box (default its longest side), placement?: {offset_1?, offset_2?, offset_3?, tilt_1?, tilt_2?} moves that axis off the middle and tilts it about the point moved to, by the two directions square to it (Y and Z for X, Z and X for Y, X and Y for Z); offset_3 is along its own direction; first_limit?, second_limit?: with range, places picked for the start and the end instead of the bodies' own ends (each instead of the range's start or end inset): a flat face {face: [x,y,z]} or a plane {plane: XY|name|{origin, normal}}, a line in such a plane ({edge: [x,y,z]}, {sketch, curve} or {axis: name}), or a point ({vertex|point: [x,y,z]}, {sketch, point} or {construct_point: name}); a start past the end tapers the other way along the axis; scale: number or expr (the end slice's size as a ratio of the start's, above zero; past the end the body stays scaled by it); fit?: instead of scale, geometry the end is scaled to the size of, just covering it across the axis: a flat face {face: [x,y,z]}, an edge {edge: [x,y,z]} or a sketch curve {sketch, curve}, one that bounds a closed profile standing for the whole of it; scale_across?, fit_across?: the scale, or the geometry, for the other way across the axis, scale or fit being then for direction alone (default Y for X, Z for Y, X for Z); direction?: an axis as `axis` takes, square to it (a wedge: only that way across the axis is scaled; default both ways); tolerance?: length or expr (default 0.005 mm); start_continuity?, end_continuity?: g0|g1|g2 (how smoothly the taper starts and ends: g0 position, an even taper, the default; g1 tangent; g2 curvature); formula?: an expression in u, 0 at the start to 1 at the end, giving the share of the change from 1 to `scale` made there (`u` is the even taper); smooth functions only (sin, cos, tan, exp, ln, log, sqrt, sinh, cosh, tanh, atan, asinh, pow, ^); it sets the continuity aside; rigid?: [body name | {body, anchor?}] (bodies carried along without being deformed: moved and turned as the deformation moves and turns space at the anchor, a frame as solid.align's from_frame takes one, default the body's centre of mass; never also in bodies)",
    )];

/// The axis forms a deform feature takes: not a sketch line without its sketch, nor a sketch axis.
fn line_axis(axis: AxisRef, cmd: &str, key: &str) -> Result<AxisRef> {
    if matches!(axis, AxisRef::SketchLine { sketch: None, .. } | AxisRef::SketchAxis { .. }) {
        return Err(bad(cmd, format!("`{key}` must be X, Y, Z, a construction axis, {{origin, dir}}, {{sketch, curve}} or {{edge: [x,y,z]}}")));
    }
    Ok(axis)
}

fn taper_body(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "body.taper";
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
    let pick = |key: &str, inset: &str| match p.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(_) if range.is_none() => Err(bad(cmd, format!("`{key}` goes with `range`, not with `start` and `length`"))),
        Some(_) if p["range"].get(inset).is_some_and(|v| !v.is_null()) => Err(bad(cmd, format!("give either `{key}` or `range.{inset}`"))),
        Some(v) => super::construct::geo(s, Some(v), cmd, key).map(Some),
    };
    let (first_limit, second_limit) = (pick("first_limit", "start")?, pick("second_limit", "end")?);
    let direction = match p.get("direction") {
        None | Some(Value::Null) => None,
        Some(d) => Some(line_axis(axis_param(s, 0, &json!({ "axis": d }), cmd)?, cmd, "direction")?),
    };
    let sized = |scale: &str, fit: &str| match (expr(p, scale), p.get(fit).filter(|v| !v.is_null())) {
        (Some(_), Some(_)) => Err(bad(cmd, format!("give either `{scale}` or `{fit}`"))),
        (scale, Some(v)) => Ok((scale, Some(super::construct::geo(s, Some(v), cmd, fit)?))),
        (scale, None) => Ok((scale, None)),
    };
    let (scale, fit) = sized("scale", "fit")?;
    let (scale_across, fit_across) = sized("scale_across", "fit_across")?;
    let scale = match scale {
        None if fit.is_none() => return Err(bad(cmd, "`scale` or `fit` is required")),
        // Not used with a fit.
        scale => scale.unwrap_or_else(|| Expr::from("1")),
    };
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
            taper_profile(&vals, &continuity, Some(f)).map_err(|e| bad(cmd, e.to_string()))?;
            Some(f.clone())
        }
        Some(_) => return Err(bad(cmd, "`formula` must be an expression in u")),
    };
    let (vals, _) = s.doc.param_values();
    let note = if fit.is_some() {
        None
    } else {
        taper_profile(&vals, &continuity, formula.as_deref())
            .ok()
            .zip(solidcraft_doc::expr::eval_with(&scale, &|n| vals.get(n).copied().ok_or_else(|| solidcraft_doc::DocError::Expr(n.into()))).ok())
            .and_then(|(law, k)| k.to_kind(Kind::Unitless).ok().map(|k| taper_report(&law, k)))
    };
    let rigid = super::features_more::rigid_param(s, p, cmd, &bodies)?;
    let bodies = bodies.into_iter().map(BodyName::from).collect();
    let mut out = add_feature(
        s,
        p,
        FeatureKind::TaperBody {
            bodies,
            axis,
            start,
            length,
            scale,
            tolerance,
            direction,
            continuity,
            formula,
            range,
            fit,
            scale_across,
            fit_across,
            first_limit,
            second_limit,
            rigid,
        },
    )?;
    if let (Some(note), Some(o)) = (note, out.as_object_mut())
        && o.get("note").is_none_or(Value::is_null)
    {
        o.insert("note".into(), Value::String(note));
    }
    Ok(out)
}

/// The scale a taper's `fit` comes to now ([`solidcraft_doc::taper_fit`]): `to` as the command takes it,
/// or as a feature stores it.
///
/// # Errors
///
/// A reference that is not found, or one that gives no scale.
pub fn taper_fit(s: &Session, to: &Value, bodies: &[String], across: [solidcraft_values::Vec3; 2], way: Option<usize>) -> Result<f64> {
    let to = super::construct::geo(s, Some(to), "body.taper", "fit")?;
    let names: Vec<&str> = bodies.iter().map(String::as_str).collect();
    let (vals, _) = s.doc.param_values();
    Ok(solidcraft_doc::taper_fit(&s.doc, &vals, &s.model.state(), s.active_component, &names, &to, across, way)?)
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

    /// Rigid: a round boss on a plate rides a taper of the plate to half size without being
    /// scaled. The plate (z from -1 to 1) tapers along x from 0 over 40 mm; at x = 30 it is at
    /// 1 + (0.5 - 1) 30/40 = 0.625 of its size, so the boss's foot, anchored at its circle on the
    /// top, (30, 0, 1), lands at (30, 0, 0.625) on the tapered top, and the boss keeps its
    /// volume and its 3 mm height (the top leans only by the taper's slope there).
    #[test]
    fn body_taper_carries_a_rigid_boss_without_scaling_it() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [0, -5, -1], "length": 40, "width": 10, "height": 2, "body_name": "Plate"}));
        run(&mut s, "solid.cylinder", json!({"base": [30, 0, 1], "radius": 2, "height": 3, "body_name": "Boss"}));
        let v0 = measure(&s, "Boss").0;
        let taper = json!({"bodies": ["Plate"], "axis": {"origin": [0, 0, 0], "dir": [1, 0, 0]}, "length": 40, "scale": 0.5,
            "rigid": [{"body": "Boss", "anchor": {"circle": [32, 0, 1]}}]});
        run(&mut s, "body.taper", taper);
        let (v, lo, hi) = measure(&s, "Boss");
        assert!((v - v0).abs() < v0 * 1e-9, "the boss keeps its volume: {v} vs {v0}");
        assert!(hi[2] - lo[2] > 2.97 && hi[2] - lo[2] < 3.05, "the boss keeps its height: {lo:?} {hi:?}");
        let foot = [30.0, 0.0, 0.625];
        for (body, tol) in [("Boss", 1e-6), ("Plate", 1e-3)] {
            let r = run(&mut s, "inspect.distance_to_body", json!({"body": body, "points": [foot]}));
            let d = r["results"][0]["distance_mm"].as_f64().unwrap();
            assert!(d.abs() < tol, "the foot is on {body}: {d}");
        }
    }
    /// A wedge (a taper only along z) carries a boss anchored off its axis, on the plate's top
    /// at (30, 0, 1): the top there is at z = 0.625 and slopes down by 0.5/40 along x, so the
    /// boss lands with its foot at (30, 0, 0.625) and its axis along the tapered top's normal,
    /// (0.0125, 0, 1) made a unit: its middle is 1.5 out along it. It keeps its volume.
    #[test]
    fn body_taper_wedge_turns_a_rigid_boss_to_its_slope() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [0, -5, -1], "length": 40, "width": 10, "height": 2, "body_name": "Plate"}));
        run(&mut s, "solid.cylinder", json!({"base": [30, 0, 1], "radius": 2, "height": 3, "body_name": "Boss"}));
        let v0 = measure(&s, "Boss").0;
        let taper = json!({"bodies": ["Plate"], "axis": {"origin": [0, 0, 0], "dir": [1, 0, 0]}, "direction": "Z", "length": 40, "scale": 0.5,
            "rigid": [{"body": "Boss", "anchor": {"circle": [32, 0, 1]}}]});
        run(&mut s, "body.taper", taper);
        assert!((measure(&s, "Boss").0 - v0).abs() < v0 * 1e-9, "the boss keeps its volume");
        let k = 1.0 / (1.0 + 0.0125_f64 * 0.0125).sqrt();
        let want = [30.0 + 1.5 * 0.0125 * k, 0.0, 0.625 + 1.5 * k];
        let c = solidcraft_kernel::measure_mass(&s.model.state().body("Boss").unwrap().body).unwrap().centroid;
        assert!((c.x - want[0]).abs() < 1e-6 && c.y.abs() < 1e-6 && (c.z - want[2]).abs() < 1e-6, "{c:?} vs {want:?}");
    }

    /// Taper refuses the rigid bodies Twist refuses.
    #[test]
    fn body_taper_refuses_bad_rigid_bodies() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [0, -5, -1], "length": 40, "width": 10, "height": 2, "body_name": "Plate"}));
        run(&mut s, "solid.cylinder", json!({"base": [30, 0, 1], "radius": 2, "height": 3, "body_name": "Boss"}));
        for rigid in [
            json!(["Plate"]),
            json!(["Nope"]),
            json!(["Boss", "Boss"]),
            json!([{"anchor": {"circle": [32, 0, 1]}}]),
            json!([{"body": "Boss", "anchor": 3}]),
            json!([{"body": "Boss", "at": [0, 0, 0]}]),
            json!("Boss"),
        ] {
            let p = json!({"bodies": ["Plate"], "axis": "X", "length": 40, "scale": 0.5, "rigid": rigid});
            assert!(s.execute("body.taper", &p).is_err(), "accepted {rigid}");
        }
        assert_eq!(s.doc.features.len(), 2, "nothing was added");
    }

    /// A 4 x 4 x 30 bar along Z tapered to half size over 10 mm from z = 10: 160 mm³ below the
    /// start, a frustum of 160 (1 + 1/2 + 1/4) / 3 and 40 past the end, whose square is half as
    /// wide. It follows a scale parameter (at 1 the bar is as it was), and undo takes the taper
    /// away.
    #[test]
    fn body_taper_narrows_a_bar_and_follows_its_scale() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "parameters.add", json!({"name": "K", "expression": "0.5", "unit": ""}));
        run(&mut s, "solid.box", json!({"corner": [-2, -2, 0], "length": 4, "width": 4, "height": 30, "body_name": "Bar"}));
        let out = run(&mut s, "body.taper", json!({"bodies": ["Bar"], "axis": "Z", "start": 10, "length": 10, "scale": "K", "name": "Taper1"}));
        assert_eq!(out["note"], "The taper starts position (G0) and ends position (G0) continuous.", "{out}");
        let want = 160.0 + 160.0 * 1.75 / 3.0 + 40.0;
        let (v, lo, hi) = measure(&s, "Bar");
        assert!((v - want).abs() < want * 1e-5, "volume {v} want {want}");
        assert!((hi[0] - 2.0).abs() < 1e-9 && (lo[1] + 2.0).abs() < 1e-9 && (hi[2] - 30.0).abs() < 1e-9, "{lo:?} {hi:?}");

        run(&mut s, "parameters.change", json!({"name": "K", "expression": "1.5"}));
        let want = 160.0 + 160.0 * (1.0 + 1.5 + 2.25) / 3.0 + 16.0 * 2.25 * 10.0;
        let (v, _, hi) = measure(&s, "Bar");
        assert!((v - want).abs() < want * 1e-5, "volume {v} want {want}");
        assert!((hi[0] - 3.0).abs() < 1e-6, "{hi:?}");

        run(&mut s, "edit.undo", json!({}));
        run(&mut s, "edit.undo", json!({}));
        let (v, _, hi) = measure(&s, "Bar");
        assert!((v - 480.0).abs() < 1e-6 && (hi[0] - 2.0).abs() < 1e-9, "{v} {hi:?}");
    }

    /// A wedge along X: the bar narrows to half in x only, so past the end it is 2 x 4.
    #[test]
    fn body_taper_makes_a_wedge_along_a_direction() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [-2, -2, 0], "length": 4, "width": 4, "height": 30, "body_name": "Bar"}));
        run(&mut s, "body.taper", json!({"bodies": ["Bar"], "axis": "Z", "start": 10, "length": 10, "scale": 0.5, "direction": "X"}));
        let want = 160.0 + 120.0 + 80.0;
        let (v, lo, hi) = measure(&s, "Bar");
        assert!((v - want).abs() < want * 1e-5, "volume {v} want {want}");
        assert!((hi[1] - 2.0).abs() < 1e-9 && (lo[1] + 2.0).abs() < 1e-9, "{lo:?} {hi:?}");
    }

    /// Eased at both ends, the reply says so, and the end is still half size.
    #[test]
    fn body_taper_eases_its_ends_and_says_so() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [-2, -2, 0], "length": 4, "width": 4, "height": 30, "body_name": "Bar"}));
        let out = run(
            &mut s,
            "body.taper",
            json!({"bodies": ["Bar"], "axis": "Z", "start": 10, "length": 10, "scale": 0.5, "start_continuity": "g2", "end_continuity": "g1"}),
        );
        assert_eq!(out["note"], "The taper starts curvature (G2) and ends tangent (G1) continuous.", "{out}");
        let (v, _, _) = measure(&s, "Bar");
        // between the even taper's volume and the untapered bar's, past the end 40 as before
        assert!(v > 160.0 + 70.0 + 40.0 && v < 160.0 + 160.0 + 40.0, "volume {v}");
    }

    /// A taper's ends change by Edit Feature under the command's names, and Redefine rebuilds it
    /// in place: an even half-scale taper of the 4 x 4 bar over 10..20 keeps 160 + 280/3 + 40.
    #[test]
    fn body_taper_ends_change_by_edit_and_redefine() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [-2, -2, 0], "length": 4, "width": 4, "height": 30, "body_name": "Bar"}));
        run(&mut s, "body.taper", json!({"bodies": ["Bar"], "axis": "Z", "start": 10, "length": 10, "scale": 0.5, "name": "Taper1"}));
        run(&mut s, "timeline.edit", json!({"feature": "Taper1", "set": {"start_continuity": "g2"}}));
        let def = run(&mut s, "timeline.inspect", json!({"feature": "Taper1"}))["definition"].clone();
        assert_eq!(def["continuity"], json!(["g2", "g0"]), "{def}");
        run(
            &mut s,
            "timeline.redefine",
            json!({"feature": "Taper1", "command": "body.taper", "params": {"bodies": ["Bar"], "axis": "Z", "start": 10, "length": 10, "scale": 0.5}}),
        );
        let def = run(&mut s, "timeline.inspect", json!({"feature": "Taper1"}))["definition"].clone();
        assert_eq!(def["continuity"], Value::Null, "{def}");
        let (v, ..) = measure(&s, "Bar");
        let even = 160.0 + 16.0 * 10.0 * (1.0 + 0.5 + 0.25) / 3.0 + 40.0;
        assert!((v - even).abs() < even * 1e-5, "volume {v}, expected {even}");
    }

    /// A sketch attaches to the top of a tapered bar (its 2 x 2 top, the 4 x 4 bar halved over
    /// 10..20) and a 0.5 mm circle on it cuts a 1 mm hole that follows a change of the scale.
    #[test]
    fn body_taper_faces_keep_their_names_for_sketches() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "parameters.add", json!({"name": "K", "expression": "0.5", "unit": ""}));
        run(&mut s, "solid.box", json!({"corner": [-2, -2, 0], "length": 4, "width": 4, "height": 30, "body_name": "Bar"}));
        run(&mut s, "body.taper", json!({"bodies": ["Bar"], "axis": "Z", "start": 10, "length": 10, "scale": "K", "name": "Taper1"}));
        run(&mut s, "sketch.create", json!({"plane": {"face": [0, 0, 30]}, "name": "OnTop"}));
        run(&mut s, "sketch.circle.center", json!({"center": [0, 0], "radius": 0.5}));
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "solid.extrude", json!({"sketch": "OnTop", "distance": 1, "operation": "cut", "direction": "negative", "name": "Hole"}));
        let hole = 0.25 * std::f64::consts::PI;
        for k in [0.5, 0.75] {
            run(&mut s, "parameters.change", json!({"name": "K", "expression": format!("{k}")}));
            let errors: Vec<String> = s.doc.features.iter().filter_map(|f| s.model.result(f.id).and_then(|r| r.error.clone())).collect();
            assert!(errors.is_empty(), "{errors:?}");
            let want = 160.0 + 16.0 * 10.0 * (1.0 + k + k * k) / 3.0 + 16.0 * k * k * 10.0 - hole;
            let (v, ..) = measure(&s, "Bar");
            assert!((v - want).abs() < want * 1e-5, "scale {k}: volume {v}, expected {want}");
        }
    }

    /// Picked places stand in for the bar's ends, one or both; a start past the end tapers the
    /// other way, and an inset still counts from the end left as it is.
    #[test]
    fn body_taper_runs_between_picked_places() {
        // Straight below `lo`, halved from `lo` to `hi`, a 2 x 2 bar above.
        let up = |lo: f64, hi: f64| 16.0 * lo + 16.0 * (hi - lo) * 1.75 / 3.0 + 4.0 * (30.0 - hi);
        let plane = |z: f64| json!({"plane": {"origin": [0, 0, z], "normal": [0, 0, 1]}});
        for (picks, want) in [
            (json!({"range": {}, "first_limit": plane(10.0), "second_limit": plane(20.0)}), up(10.0, 20.0)),
            (json!({"range": {}, "first_limit": plane(20.0), "second_limit": plane(10.0)}), up(10.0, 20.0)),
            (json!({"range": {}, "first_limit": plane(25.0), "second_limit": plane(10.0)}), up(5.0, 20.0)),
            (json!({"range": {"start": 5}, "second_limit": plane(20.0)}), up(5.0, 20.0)),
            (json!({"range": {"end": 5}, "first_limit": {"point": [2, 2, 10]}}), up(10.0, 25.0)),
        ] {
            let mut s = Session::new(solidcraft_doc::Document::new("test"));
            run(&mut s, "solid.box", json!({"corner": [-2, -2, 0], "length": 4, "width": 4, "height": 30, "body_name": "Bar"}));
            let mut p = json!({"bodies": ["Bar"], "axis": "Z", "scale": 0.5});
            p.as_object_mut().unwrap().extend(picks.as_object().unwrap().clone());
            run(&mut s, "body.taper", p);
            let (v, ..) = measure(&s, "Bar");
            assert!((v - want).abs() < want * 1e-5, "{picks}: volume {v}, expected {want}");
        }
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [-2, -2, 0], "length": 4, "width": 4, "height": 30, "body_name": "Bar"}));
        for picks in [
            json!({"length": 10, "first_limit": plane(10.0)}),
            json!({"range": {"start": 5}, "first_limit": plane(10.0)}),
            json!({"range": {}, "first_limit": plane(10.0), "second_limit": plane(10.0)}),
            json!({"range": {}, "first_limit": {"plane": {"origin": [0, 0, 10], "normal": [0, 1, 1]}}}),
        ] {
            let mut p = json!({"bodies": ["Bar"], "axis": "Z", "scale": 0.5});
            p.as_object_mut().unwrap().extend(picks.as_object().unwrap().clone());
            assert!(s.execute("body.taper", &p).is_err(), "accepted {picks}");
        }
    }

    /// A scale of its own each way, by number or by the size of picked geometry: the bar's top comes
    /// to 2 x 6 every time. A slice at `u` has the area 16 (1 - u/2) (1 + u/2) over 10 mm.
    #[test]
    fn body_taper_scales_each_way_and_to_picked_sizes() {
        let made = |p: Value| {
            let mut s = Session::new(solidcraft_doc::Document::new("test"));
            run(&mut s, "parameters.add", json!({"name": "W", "expression": "2 mm"}));
            run(&mut s, "solid.box", json!({"corner": [-2, -2, 0], "length": 4, "width": 4, "height": 30, "body_name": "Bar"}));
            run(&mut s, "solid.box", json!({"corner": [20, 0, 0], "length": "W", "width": 6, "height": 5, "body_name": "Pad"}));
            run(&mut s, "solid.cylinder", json!({"base": [40, 0, 0], "radius": 3, "height": 5, "body_name": "Pin"}));
            let mut all = json!({"bodies": ["Bar"], "axis": "Z", "start": 10, "length": 10});
            all.as_object_mut().unwrap().extend(p.as_object().unwrap().clone());
            s.execute("body.taper", &all).map(|_| s)
        };
        let (pad, pin) = (json!({"face": [21, 3, 5]}), json!({"edge": [43, 0, 5]}));
        for p in [
            json!({"scale": 0.5, "scale_across": 1.5}),
            json!({"scale": 1.5, "scale_across": 0.5, "direction": "Y"}),
            json!({"fit": pad, "fit_across": pad}),
            json!({"scale": 0.5, "fit_across": pin}),
        ] {
            let s = made(p.clone()).unwrap_or_else(|e| panic!("{p}: {e}"));
            let (v, _, hi) = measure(&s, "Bar");
            let want = 160.0 + 160.0 * 11.0 / 12.0 + 120.0;
            assert!((v - want).abs() < want * 1e-4, "{p}: volume {v}, expected {want}");
            assert!((hi[0] - 2.0).abs() < 1e-3 && (hi[1] - 3.0).abs() < 1e-3, "{p}: {hi:?}");
        }
        // Both ways alike, the bar just covers what is picked: the pad's 6 mm, an edge's 2 mm, and
        // the size follows the pad.
        for (fit, k) in [(pad, 1.5), (json!({"edge": [21, 0, 5]}), 0.5)] {
            let mut s = made(json!({"fit": fit})).unwrap();
            for (w, k) in [("2 mm", k), ("7 mm", 1.75)] {
                run(&mut s, "parameters.change", json!({"name": "W", "expression": w}));
                let want = 160.0 + 160.0 * (1.0 + k + k * k) / 3.0 + 160.0 * k * k;
                let (v, ..) = measure(&s, "Bar");
                assert!((v - want).abs() < want * 1e-4, "{fit} {w}: volume {v}, expected {want}");
            }
        }
        for p in [
            json!({}),
            json!({"scale": 0.5, "fit": {"face": [21, 3, 5]}}),
            json!({"scale": 0.5, "scale_across": 0}),
            // An edge along the axis, and one along the other way.
            json!({"fit": {"edge": [20, 0, 2]}}),
            json!({"scale": 0.5, "fit_across": {"edge": [21, 0, 5]}}),
            json!({"fit": {"face": [43, 0, 2]}}),
        ] {
            assert!(made(p.clone()).is_err(), "accepted {p}");
        }
    }

    /// A sketch's rectangle sizes the end both ways from any one of its sides; a line alone, one way.
    #[test]
    fn body_taper_fits_a_sketch() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [-2, -2, 0], "length": 4, "width": 4, "height": 30, "body_name": "Bar"}));
        run(&mut s, "sketch.create", json!({"plane": "XY", "name": "Size"}));
        run(&mut s, "sketch.rectangle.two_point", json!({"p0": [10, 10], "p1": [12, 16]}));
        run(&mut s, "sketch.line", json!({"points": [[20, 0], [23, 0]]}));
        run(&mut s, "sketch.finish", json!({}));
        let state = s.model.state();
        let sketch = state.sketches.iter().find(|k| k.name == "Size").unwrap();
        let side = sketch.profiles[0].outer_curves[0].clone();
        let line = sketch.sketch.curves.iter().map(|c| c.id.clone()).rfind(|id| !sketch.profiles[0].outer_curves.contains(id)).unwrap();
        let (side, line) = (json!({"sketch": "Size", "curve": side}), json!({"sketch": "Size", "curve": line}));
        for (p, top) in [
            (json!({"fit": side, "fit_across": side}), [1.0, 3.0]),
            (json!({"fit": side}), [3.0, 3.0]),
            (json!({"fit": line, "scale_across": 1}), [1.5, 2.0]),
        ] {
            let mut all = json!({"bodies": ["Bar"], "axis": "Z", "length": 30});
            all.as_object_mut().unwrap().extend(p.as_object().unwrap().clone());
            run(&mut s, "body.taper", all);
            for (at, way) in [([1.0, 0.0], 0), ([0.0, 1.0], 1)] {
                // The point of the top's edge that way.
                let at = [at[0] * top[way], at[1] * top[way], 30.0];
                let r = run(&mut s, "inspect.distance_to_body", json!({"body": "Bar", "points": [at]}));
                let d = r["results"][0]["distance_mm"].as_f64().unwrap();
                assert!(d.abs() < 1e-3, "{p}: {d} from the top's edge");
            }
            run(&mut s, "edit.undo", json!({}));
        }
    }

    #[test]
    fn body_taper_refuses_bad_params() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [-2, -2, 0], "length": 4, "width": 4, "height": 30, "body_name": "Bar"}));
        for p in [
            json!({"bodies": [], "axis": "Z", "length": 10, "scale": 0.5}),
            json!({"bodies": ["Nope"], "axis": "Z", "length": 10, "scale": 0.5}),
            json!({"bodies": ["Bar"], "axis": "Z", "scale": 0.5}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 0, "scale": 0.5}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10, "scale": 0}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10, "scale": -2}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10, "scale": 0.5, "tolerance": 0}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10, "scale": 0.5, "direction": "Z"}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10, "scale": 0.5, "start_continuity": "g3"}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10, "scale": 0.5, "formula": "sqrt(u - 0.5)"}),
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10, "scale": 0.5, "formula": "u mm"}),
            // shrinks the middle slice to nothing: 1 - 2 sin(180 u) at u = 1/2
            json!({"bodies": ["Bar"], "axis": "Z", "length": 10, "scale": 0.5, "formula": "2 * sin(180 * u)"}),
        ] {
            assert!(s.execute("body.taper", &p).is_err(), "accepted {p}");
            assert!(s.model.state().body("Bar").is_some());
            let (v, ..) = measure(&s, "Bar");
            assert!((v - 480.0).abs() < 1e-6, "{p} changed the bar: {v}");
        }
    }
}
