//! `body.bend`: bend bodies round an axis, keeping lengths on a neutral plane.

use serde_json::Value;
use solidcraft_doc::{AxisRef, BodyName, Expr, FeatureKind};

use super::CommandSpec;
use super::features::{add_feature, axis_param, mirror_plane};
use crate::params::{bad, bool_, expr, string_list};
use crate::schema::body_bend::BendBodyParams;
use crate::schema::features::FeatureResult;
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const CONTRACT: TypedContract<BendBodyParams> = TypedContract::new();

pub static COMMANDS: &[CommandSpec] = &[CommandSpec::new("body.bend", "Bend Body", crate::checked!("body.bend", bend_body))
    .begins_edit()
    .contract(&CONTRACT)
    .output(output_schema_for::<FeatureResult>)
    .params(
        "bodies: [body names]; plane: XY|XZ|YZ, a construction plane, {origin, normal} or {face: [x,y,z]} (the neutral plane: its lengths are kept, and it bends towards its normal); flip?: bool (bend towards the other side); axis: X|Y|Z, a construction axis, {origin?, dir} or {edge: [x,y,z]} (the bend axis direction, along the plane); radius: length or expr (the neutral plane's radius); tolerance?: length or expr (default 0.005 mm)",
    )];

fn bend_body(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "body.bend";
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
    let plane = mirror_plane(s, p, cmd)?;
    if p.get("plane").is_some_and(|v| v.get("face").is_some()) {
        super::sketch::face::capture_positions(s, &plane)?;
    }
    // No sketch: a name is a construction axis or nothing (never a sketch line).
    let axis = axis_param(s, 0, p, cmd)?;
    if matches!(axis, AxisRef::SketchLine { .. } | AxisRef::SketchAxis { .. }) {
        return Err(bad(cmd, "`axis` must be X, Y, Z, a construction axis, {origin, dir} or {edge: [x,y,z]}"));
    }
    let radius = expr(p, "radius").ok_or_else(|| bad(cmd, "`radius` is required"))?;
    let tolerance = expr(p, "tolerance").unwrap_or_else(|| Expr::from("0.005 mm"));
    let flip = bool_(p, "flip").unwrap_or(false);
    add_feature(s, p, FeatureKind::BendBody { bodies: bodies.into_iter().map(BodyName::from).collect(), plane, flip, axis, radius, tolerance })
}

#[cfg(test)]
mod tests {
    #![allow(clippy::disallowed_methods)]
    use crate::Session;
    use serde_json::{Value, json};

    fn run(s: &mut Session, c: &str, p: Value) -> Value {
        s.execute(c, &p).unwrap_or_else(|e| panic!("{c}: {e}"))
    }

    /// A 20 x 1.2 x 8 plate on the neutral plane y = 0, bent towards +y round Z at radius `R`:
    /// each slice keeps its length on the neutral plane and lies between radii `R` and `R + 1.2`,
    /// so the volume is `20 * 8 * 1.2 * (1 + 1.2 / 2R)` (Pappus: the mean radius over the neutral
    /// one). It follows a radius parameter, and undo takes the bend away.
    #[test]
    fn body_bend_wraps_a_plate_and_follows_its_radius() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        let vol = |r: f64| 20.0 * 8.0 * 1.2 * (1.0 + 1.2 / (2.0 * r));
        run(&mut s, "parameters.add", json!({"name": "R", "expression": "30 mm"}));
        run(&mut s, "solid.box", json!({"corner": [0, -1.2, -4], "length": 20, "width": 1.2, "height": 8, "body_name": "Plate"}));
        run(
            &mut s,
            "body.bend",
            json!({"bodies": ["Plate"], "plane": {"origin": [0, 0, 0], "normal": [0, 1, 0]}, "axis": "Z", "radius": "R", "tolerance": 0.001, "name": "Bend1"}),
        );
        let m = solidcraft_kernel::measure(&s.model.state().body("Plate").unwrap().body).unwrap();
        // Each fit is within a quarter of the tolerance over about 360 mm² of faces.
        assert!((m.volume - vol(30.0)).abs() < 0.1, "volume {} vs {}", m.volume, vol(30.0));
        // The far end (20 mm along the neutral plane) turns phi = 2/3 rad: the inside face rises to
        // R (1 - cos phi), the outside reaches out to (R + 1.2) sin phi.
        let phi = 20.0_f64 / 30.0;
        assert!((m.bbox.max.y - 30.0 * (1.0 - phi.cos())).abs() < 0.01, "{:?}", m.bbox);
        assert!(m.bbox.min.x.abs() < 1e-6 && (m.bbox.max.x - 31.2 * phi.sin()).abs() < 0.01, "{:?}", m.bbox);

        run(&mut s, "parameters.change", json!({"name": "R", "expression": "45 mm"}));
        let m = solidcraft_kernel::measure(&s.model.state().body("Plate").unwrap().body).unwrap();
        assert!((m.volume - vol(45.0)).abs() < 0.1, "volume {} vs {}", m.volume, vol(45.0));

        run(&mut s, "edit.undo", json!({}));
        run(&mut s, "edit.undo", json!({}));
        let m = solidcraft_kernel::measure(&s.model.state().body("Plate").unwrap().body).unwrap();
        assert!((m.volume - 192.0).abs() < 1e-6 && m.bbox.max.y.abs() < 1e-9, "{:?}", m.bbox);
    }

    /// A washer from a sketch (circles of diameter 20 and 5 on XZ, extruded 5 mm to +y), bent
    /// from its sketch-plane face towards -y round Z at radius 30. The sketch's plane faces are
    /// trimmed by circles that reach the edges of their trims' box, and their trims could not be
    /// certified when only that box was refitted; at 1e-4 the outer side's certificate ran out of
    /// cells, then its trim's ran out of depth at the seam. Every slice lies `y` outside the
    /// neutral plane, so the volume is the flat one times the mean `(30 + y) / 30`, `1 + 2.5 / 30`;
    /// the outside face (radius 35) reaches out to `35 sin(10 / 30)`. A bend given no tolerance
    /// keeps the default, 0.005 mm, in its feature.
    #[test]
    fn body_bend_bends_a_sketched_washer_by_its_face() {
        let exact = std::f64::consts::PI * (100.0 - 6.25) * 5.0 * (1.0 + 2.5 / 30.0);
        for tolerance in [None, Some(0.001), Some(0.0001)] {
            let mut s = Session::new(solidcraft_doc::Document::new("test"));
            run(&mut s, "sketch.create", json!({"plane": "XZ"}));
            run(&mut s, "sketch.circle.center", json!({"center": [0, 0], "diameter": 20}));
            run(&mut s, "sketch.circle.center", json!({"center": [0, 0], "diameter": 5}));
            run(&mut s, "sketch.finish", json!({}));
            run(&mut s, "solid.extrude", json!({"distance": 5, "body_name": "Washer"}));
            let mut bend = json!({"bodies": ["Washer"], "plane": {"face": [0, 0, 6]}, "axis": "Z", "radius": 30, "name": "Bend1"});
            if let Some(t) = tolerance {
                bend["tolerance"] = json!(t);
            }
            run(&mut s, "body.bend", bend);
            if tolerance.is_none() {
                let feature = run(&mut s, "timeline.inspect", json!({"feature": "Bend1"}));
                assert_eq!(feature["definition"]["tolerance"], json!("0.005 mm"), "{feature}");
            }
            let tolerance = tolerance.unwrap_or(0.005);
            let m = solidcraft_kernel::measure(&s.model.state().body("Washer").unwrap().body).unwrap();
            assert!((m.volume - exact).abs() < 0.01, "at {tolerance}: volume {} vs {exact}", m.volume);
            let reach = 35.0 * (10.0_f64 / 30.0).sin();
            assert!((m.bbox.max.x - reach).abs() < 0.01 && (m.bbox.min.x + reach).abs() < 0.01, "at {tolerance}: {:?}", m.bbox);
        }
    }

    /// A closed spline profile sketched on YZ and extruded 20 mm along x, the direction the bend
    /// wraps: every slice square to x turns rigidly, so the extrusion's side bends exactly to the
    /// profile swept round the axis and its ends turn as planes. A bend's volume is the flat one
    /// times `(R - d) / R` at the centroid's depth `d` (here its `y`), so with every face exact
    /// the volume matches to rounding even at a loose 0.05 mm tolerance, where a fitted side
    /// would be off by far more.
    #[test]
    fn body_bend_bends_a_profile_extruded_along_the_bend_exactly() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "sketch.create", json!({"plane": "YZ"}));
        run(
            &mut s,
            "sketch.spline.fit_point",
            json!({"points": [[-1.5, -0.4], [0.5, -1.2], [1.6, 0.3], [0.2, 1.1], [-1.1, 0.8]], "periodic": true}),
        );
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "solid.extrude", json!({"distance": 20, "body_name": "Bar"}));
        let flat = run(&mut s, "inspect.measure", json!({}));
        let body = &flat["bodies"][0];
        let (volume, centroid_y) = (body["volume_mm3"].as_f64().unwrap(), body["center_of_mass"][1].as_f64().unwrap());
        run(
            &mut s,
            "body.bend",
            json!({"bodies": ["Bar"], "plane": {"origin": [0, 0, 0], "normal": [0, 1, 0]}, "axis": "Z", "radius": 30, "tolerance": 0.05, "name": "Bend1"}),
        );
        let exact = volume * (30.0 - centroid_y) / 30.0;
        let m = solidcraft_kernel::measure(&s.model.state().body("Bar").unwrap().body).unwrap();
        assert!((m.volume - exact).abs() < 1e-6 * exact, "volume {} vs {exact} (flat {volume}, centroid y {centroid_y})", m.volume);
    }

    #[test]
    fn body_bend_refuses_bad_params() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [0, -1, -4], "length": 20, "width": 1, "height": 8, "body_name": "Plate"}));
        let plane = json!({"origin": [0, 0, 0], "normal": [0, 1, 0]});
        for p in [
            json!({"bodies": [], "plane": plane, "axis": "Z", "radius": 30}),
            json!({"bodies": ["Nope"], "plane": plane, "axis": "Z", "radius": 30}),
            json!({"bodies": ["Plate"], "plane": plane, "axis": "Z"}),
            // the axis square to the plane
            json!({"bodies": ["Plate"], "plane": plane, "axis": "Y", "radius": 30}),
            // tighter than the part (it lies 1 mm on the far side, so flipped it is 1 mm towards the axis)
            json!({"bodies": ["Plate"], "plane": plane, "flip": true, "axis": "Z", "radius": 0.5}),
            // a full turn: 20 mm at radius 3 is more than 2 pi 3
            json!({"bodies": ["Plate"], "plane": plane, "axis": "Z", "radius": 3}),
            json!({"bodies": ["Plate"], "plane": plane, "axis": "Z", "radius": -5}),
        ] {
            assert!(s.execute("body.bend", &p).is_err(), "accepted {p}");
            assert!(s.model.state().body("Plate").is_some());
        }
    }
}
