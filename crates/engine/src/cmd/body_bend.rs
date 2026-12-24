//! `body.bend`: bend bodies round an axis line, keeping lengths on a neutral plane parallel to
//! it. The radius is the axis's distance from the plane; the reply's `note` gives it.

use serde_json::{Value, json};
use solidcraft_doc::{AxisRef, BendAmount, BendNeutral, BendPlane, BendRange, BodyName, Expr, FeatureKind};

use super::CommandSpec;
use super::features::{add_feature, axis_param, mirror_plane, sketch_id};
use crate::params::{bad, expr, str_, string_list};
use crate::schema::body_bend::BendBodyParams;
use crate::schema::features::FeatureResult;
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const CONTRACT: TypedContract<BendBodyParams> = TypedContract::new();

pub static COMMANDS: &[CommandSpec] = &[CommandSpec::new("body.bend", "Bend Body", crate::checked!("body.bend", bend_body))
    .begins_edit()
    .at("MODEL", "MODIFY")
    .icon("body_bend")
    .contract(&CONTRACT)
    .output(output_schema_for::<FeatureResult>)
    .params(
        "bodies: [body names]; axis: the bend axis line: X|Y|Z, a construction axis, {origin, dir}, {edge: [x,y,z]} (a straight or round edge), {face: [x,y,z]} (a cylinder, cone or torus) or {curve, sketch} (a circle, arc or line of a sketch; a circle's radius is not used); neutral: the neutral plane, parallel to the axis: XY|XZ|YZ, a construction plane, {origin, normal}, {face: [x,y,z]} or {curve, sketch} (a sketch line: the plane through it along the axis); plane: instead of axis and neutral, a neutral plane set on the bodies' own box, which it follows: {direction?: the way it runs, as axis (default the box's longest side), facing?: first|second, the direction across it the plane faces and the bend goes (default the thinnest), angle or radius: the turn from end to end (0 is flat, below zero the other way) or the plane's radius, offset_1..3?: its point that stays put, from the middle along the first, second and own direction (default 0), tilt_1..3?: its turns about them, 3 first (default 0)}; range?: {start?, end?}: how far inside the bodies' ends along the plane the bend starts and ends (default 0), past which they run on straight; tolerance?: length or expr (default 0.005 mm). The radius is the axis's distance from the neutral plane, and the bend goes towards the axis",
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
    let tolerance = expr(p, "tolerance").unwrap_or_else(|| Expr::from("0.005 mm"));
    let range = match p.get("range").filter(|r| !r.is_null()) {
        Some(r) => {
            let inset = |k: &str| match r.get(k).filter(|v| !v.is_null()) {
                Some(_) => crate::params::req_expr(cmd, r, k),
                None => Ok(Expr::from("0 mm")),
            };
            Some(BendRange { start: inset("start")?, end: inset("end")? })
        }
        None => None,
    };
    if let Some(plane) = p.get("plane").filter(|r| !r.is_null()) {
        if ["axis", "neutral"].iter().any(|k| p.get(*k).is_some_and(|v| !v.is_null())) {
            return Err(bad(cmd, "give either `plane`, or `axis` and `neutral`"));
        }
        return bend_by_plane(s, p, plane, bodies, tolerance, range);
    }
    // No sketch of its own: a bare name is a construction axis or nothing; a sketch's curve is
    // named with its sketch.
    let axis = axis_param(s, 0, p, cmd)?;
    if matches!(axis, AxisRef::SketchLine { sketch: None, .. } | AxisRef::SketchAxis { .. }) {
        return Err(bad(cmd, "`axis` must be X, Y, Z, a construction axis, {origin, dir}, {edge|face: [x,y,z]} or {curve, sketch}"));
    }
    let neutral = match p.get("neutral") {
        None | Some(Value::Null) => return Err(bad(cmd, "`neutral` is required: the plane whose lengths the bend keeps")),
        Some(v) if v.get("curve").is_some() => {
            let curve = str_(v, "curve").ok_or_else(|| bad(cmd, "`neutral.curve` must be a sketch line id"))?;
            let sketch = sketch_id(s, v.get("sketch"), cmd, "neutral.sketch")?;
            BendNeutral::SketchLine { sketch, curve: curve.into() }
        }
        Some(v) => {
            let wrapped = json!({ "plane": v });
            let plane = mirror_plane(s, &wrapped, cmd)?;
            if v.get("face").is_some() {
                super::sketch::face::capture_positions(s, &plane)?;
            }
            BendNeutral::Plane { plane }
        }
    };
    // Checked here, so a plane that is not parallel to the axis is refused in its own words, and
    // the radius it gives is reported.
    let radius = solidcraft_doc::bend_radius(&s.doc, &s.model.state(), s.active_component, &axis, &neutral).map_err(|e| bad(cmd, e.to_string()))?;
    let bodies = bodies.into_iter().map(BodyName::from).collect();
    let mut out = add_feature(s, p, FeatureKind::BendBody { bodies, axis, neutral: Some(neutral), tolerance, ring: None, placed: None, range })?;
    note_radius(&mut out, radius);
    Ok(out)
}

/// The bend set by a plane: the way it runs and faces is settled here where it is left out, so a
/// later change of the bodies does not turn the bend.
fn bend_by_plane(s: &mut Session, p: &Value, plane: &Value, bodies: Vec<String>, tolerance: Expr, range: Option<BendRange>) -> Result<Value> {
    let cmd = "body.bend";
    let given = |k: &str| plane.get(k).filter(|v| !v.is_null());
    let names: Vec<&str> = bodies.iter().map(String::as_str).collect();
    let around = solidcraft_doc::bend_ring_box(&s.doc, &s.model.state(), s.active_component, &names).map_err(|e| bad(cmd, e.to_string()))?;
    let size = around.1 - around.0;
    let axis = match given("direction") {
        Some(dir) => axis_param(s, 0, &json!({ "axis": dir }), cmd)?,
        None => AxisRef::World { axis: solidcraft_doc::longest_side(size).into() },
    };
    if matches!(axis, AxisRef::SketchLine { sketch: None, .. } | AxisRef::SketchAxis { .. }) {
        return Err(bad(cmd, "`plane.direction` must be X, Y, Z, a construction axis, {origin, dir}, {edge|face: [x,y,z]} or {curve, sketch}"));
    }
    let dir = solidcraft_doc::bend_direction(&s.doc, &s.model.state(), s.active_component, &axis).map_err(|e| bad(cmd, e.to_string()))?;
    let faces_second = match given("facing").map(Value::as_str) {
        None => solidcraft_doc::thinnest_is_second(size, dir),
        Some(Some("first")) => false,
        Some(Some("second")) => true,
        Some(_) => return Err(bad(cmd, "`plane.facing` must be first or second")),
    };
    let value = |k: &str, default: &str| match given(k) {
        Some(_) => crate::params::req_expr(cmd, plane, k),
        None => Ok(Expr::from(default)),
    };
    let amount = match (given("angle"), given("radius")) {
        (Some(_), None) => BendAmount::Angle { angle: value("angle", "")? },
        (None, Some(_)) => BendAmount::Radius { radius: value("radius", "")? },
        _ => return Err(bad(cmd, "`plane` needs either `angle` or `radius`")),
    };
    let plane = BendPlane {
        amount,
        faces_second,
        offset_1: value("offset_1", "0 mm")?,
        offset_2: value("offset_2", "0 mm")?,
        offset_3: value("offset_3", "0 mm")?,
        tilt_1: value("tilt_1", "0 deg")?,
        tilt_2: value("tilt_2", "0 deg")?,
        tilt_3: value("tilt_3", "0 deg")?,
    };
    // Worked out once here, so the radius is reported and a value that makes no bend is refused in
    // its own words.
    use solidcraft_doc::expr::Kind;
    let at = |e: &Expr, kind: Kind| s.doc.eval(e.as_ref(), kind).map_err(|e| bad(cmd, e.to_string()));
    let bend = solidcraft_doc::bend_plane(
        around,
        dir,
        faces_second,
        [at(&plane.offset_1, Kind::Length)?, at(&plane.offset_2, Kind::Length)?, at(&plane.offset_3, Kind::Length)?],
        [at(&plane.tilt_1, Kind::Angle)?, at(&plane.tilt_2, Kind::Angle)?, at(&plane.tilt_3, Kind::Angle)?],
        match &plane.amount {
            BendAmount::Angle { angle } => (Kind::Angle, at(angle, Kind::Angle)?),
            BendAmount::Radius { radius } => (Kind::Length, at(radius, Kind::Length)?),
        },
        match &range {
            Some(r) => [at(&r.start, Kind::Length)?, at(&r.end, Kind::Length)?],
            None => [0.0; 2],
        },
    )
    .map_err(|e| bad(cmd, e.to_string()))?;
    let bodies = bodies.into_iter().map(BodyName::from).collect();
    let mut out = add_feature(s, p, FeatureKind::BendBody { bodies, axis, neutral: None, tolerance, ring: None, placed: Some(plane), range })?;
    if let Some((_, radius)) = bend.axis_at() {
        note_radius(&mut out, radius);
    }
    Ok(out)
}

fn note_radius(out: &mut Value, radius: f64) {
    if let Some(o) = out.as_object_mut()
        && o.get("note").is_none_or(Value::is_null)
    {
        o.insert("note".into(), Value::String(format!("The neutral radius is {} mm.", solidcraft_doc::expr::round_reported(radius))));
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::disallowed_methods)]
    use crate::Session;
    use serde_json::{Value, json};
    use solidcraft_geom::prelude::*;

    fn run(s: &mut Session, c: &str, p: Value) -> Value {
        s.execute(c, &p).unwrap_or_else(|e| panic!("{c}: {e}"))
    }

    /// A 20 x 1.2 x 8 plate on the neutral plane y = 0, bent round the Z-parallel axis through
    /// (0, R): each slice keeps its length on the neutral plane and lies between radii `R` and
    /// `R + 1.2`, so the volume is `20 * 8 * 1.2 * (1 + 1.2 / 2R)` (Pappus: the mean radius over
    /// the neutral one). The radius is the axis's distance from the plane, so the bend follows a
    /// parameter that moves the axis, the reply gives the radius, and undo takes the bend away.
    #[test]
    fn body_bend_wraps_a_plate_and_follows_its_radius() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        let vol = |r: f64| 20.0 * 8.0 * 1.2 * (1.0 + 1.2 / (2.0 * r));
        run(&mut s, "parameters.add", json!({"name": "R", "expression": "30 mm"}));
        run(&mut s, "solid.box", json!({"corner": [0, -1.2, -4], "length": 20, "width": 1.2, "height": 8, "body_name": "Plate"}));
        let out = run(
            &mut s,
            "body.bend",
            json!({"bodies": ["Plate"], "axis": {"origin": [0, "R", 0], "dir": [0, 0, 1]}, "neutral": {"origin": [0, 0, 0], "normal": [0, 1, 0]}, "tolerance": 0.001, "name": "Bend1"}),
        );
        assert_eq!(out["note"], "The neutral radius is 30 mm.", "{out}");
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

    fn sizes(s: &Session, body: &str) -> solidcraft_kernel::BodyMeasure {
        solidcraft_kernel::measure(&s.model.state().body(body).unwrap().body).unwrap()
    }

    /// A bend set by a plane follows its body: it runs along the bar's longest side (z) through its
    /// middle and faces the thinnest (x), so after the bar grows from 40 to 60 mm it still bends
    /// evenly about the bar's own middle, towards +x, by the same angle. With the plane `o` off the
    /// middle each slice scales by its mean radius over the neutral one, `(R + o) / R`. A
    /// negative angle bends towards -x, and an angle of 0 leaves the bar as it is.
    #[test]
    fn body_bend_by_a_plane_follows_the_body() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "parameters.add", json!({"name": "L", "expression": "40 mm"}));
        run(&mut s, "parameters.add", json!({"name": "A", "expression": "40 deg"}));
        run(&mut s, "parameters.add", json!({"name": "W", "expression": "10 mm"}));
        run(&mut s, "solid.box", json!({"corner": [0, -10, 0], "length": "W", "width": 20, "height": "L", "body_name": "Bar"}));
        run(&mut s, "body.bend", json!({"bodies": ["Bar"], "plane": {"angle": "A", "offset_1": 3}, "name": "Bend1"}));
        let check = |s: &Session, w: f64, l: f64, deg: f64| {
            let errors: Vec<String> = s.doc.features.iter().filter_map(|f| s.model.result(f.id).and_then(|res| res.error.clone())).collect();
            assert!(errors.is_empty(), "{errors:?}");
            let m = sizes(s, "Bar");
            let volume = w * 20.0 * l * (1.0 + 3.0 * deg.to_radians() / l);
            assert!((m.volume - volume).abs() < 1e-3 * volume, "volume {} vs {volume}", m.volume);
            assert!((m.bbox.min.z + m.bbox.max.z - l).abs() < 0.02, "{:?}", m.bbox);
            assert_eq!((m.bbox.max.x > w + 1.0, m.bbox.min.x < -1.0), (deg > 0.0, deg < 0.0), "{:?}", m.bbox);
        };
        check(&s, 10.0, 40.0, 40.0);
        run(&mut s, "parameters.change", json!({"name": "L", "expression": "60 mm"}));
        check(&s, 10.0, 60.0, 40.0);
        run(&mut s, "parameters.change", json!({"name": "A", "expression": "-40 deg"}));
        check(&s, 10.0, 60.0, -40.0);
        // Wider than it is long and thinnest the other way: both were settled when the bend was made.
        run(&mut s, "parameters.change", json!({"name": "W", "expression": "70 mm"}));
        check(&s, 70.0, 60.0, -40.0);
        run(&mut s, "parameters.change", json!({"name": "A", "expression": "0 deg"}));
        check(&s, 70.0, 60.0, 0.0);
        for plane in [
            json!({}),
            json!({"angle": 10, "radius": 50}),
            json!({"radius": 0}),
            json!({"angle": 10, "direction": "Nope"}),
            json!({"angle": 10, "facing": "up"}),
        ] {
            assert!(s.execute("body.bend", &json!({"bodies": ["Bar"], "plane": plane})).is_err(), "accepted {plane}");
        }
        assert!(s.execute("body.bend", &json!({"bodies": ["Bar"], "axis": "Z", "plane": {"angle": 10}})).is_err(), "axis and plane together");
    }

    /// A 100 x 20 x 2 strip along x, bent 90 degrees between insets of 20 and 50 mm: 30 mm of it turn,
    /// round a radius of 30 / (pi / 2), and the rest runs on straight. The plane's point is on the far
    /// straight part, near the bend or not, which stays where it was while the near end comes up, or on
    /// the near one, and the far end does. The range follows
    /// the strip's length, and the axis and neutral plane of the same bend take the same range, but
    /// only with the axis over it.
    #[test]
    fn body_bend_between_insets_runs_on_straight() {
        let r = 30.0 / std::f64::consts::FRAC_PI_2;
        let strip = |l: f64| {
            let mut s = Session::new(solidcraft_doc::Document::new("test"));
            run(&mut s, "parameters.add", json!({"name": "L", "expression": format!("{l} mm")}));
            run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": "L", "width": 20, "height": 2, "body_name": "Strip"}));
            s
        };
        let ok = |s: &Session| {
            let errors: Vec<String> = s.doc.features.iter().filter_map(|f| s.model.result(f.id).and_then(|res| res.error.clone())).collect();
            assert!(errors.is_empty(), "{errors:?}");
        };
        let near = |a: f64, b: f64| (a - b).abs() < 0.02;
        for (offset, still) in [("10 mm", 50.0), ("40 mm", 50.0), ("-45 mm", 20.0)] {
            let mut s = strip(100.0);
            run(
                &mut s,
                "body.bend",
                json!({"bodies": ["Strip"], "plane": {"angle": 90, "offset_3": offset}, "range": {"start": 20, "end": 50}, "name": "B"}),
            );
            let m = sizes(&s, "Strip");
            // The neutral plane runs through the middle, so the strip keeps its volume.
            assert!(near(m.volume, 4000.0), "{offset}: {}", m.volume);
            // The straight parts are 20 and 50 long. Turned up they are square to the one that stays put.
            let (up, still_at) = if still > 40.0 { (20.0, (m.bbox.max.x, 100.0)) } else { (50.0, (m.bbox.min.x, 0.0)) };
            assert!(near(still_at.0, still_at.1), "{offset}: {:?}", m.bbox);
            assert!(near(m.bbox.max.z, 1.0 + r + up) && near(m.bbox.min.z, 0.0), "{offset}: {:?}", m.bbox);
            let reach = if still > 40.0 { 50.0 + r + 1.0 } else { 20.0 + r + 1.0 };
            assert!(near(m.bbox.max.x - m.bbox.min.x, reach), "{offset}: {:?}", m.bbox);
            // 10 mm longer: the bend turns as far over 40 mm.
            run(&mut s, "parameters.change", json!({"name": "L", "expression": "110 mm"}));
            ok(&s);
            assert!(near(sizes(&s, "Strip").bbox.max.z, 1.0 + 40.0 / std::f64::consts::FRAC_PI_2 + up), "{offset}: {:?}", sizes(&s, "Strip").bbox);
        }
        // By the axis over the strip's 30 mm mark: 10 mm turn to its left and 20 to its right.
        let explicit = |x: f64| json!({"bodies": ["Strip"], "axis": {"origin": [x, 0, 1.0 + r], "dir": [0, -1, 0]}, "neutral": {"origin": [0, 0, 1], "normal": [0, 0, 1]}, "range": {"start": 20, "end": 50}});
        let mut s = strip(100.0);
        // Which end is the start depends on the axis's direction: here the way the bend runs is +x.
        run(&mut s, "body.bend", explicit(30.0));
        ok(&s);
        assert!(near(sizes(&s, "Strip").volume, 4000.0));
        let e = strip(100.0).execute("body.bend", &explicit(80.0)).unwrap_err().to_string();
        assert!(e.contains("axis must lie between them"), "{e}");
        for range in [json!({"start": 60, "end": 60}), json!({"start": "Nope"})] {
            let p = json!({"bodies": ["Strip"], "plane": {"angle": 10}, "range": range});
            assert!(strip(100.0).execute("body.bend", &p).is_err(), "accepted {range}");
        }
    }

    /// A 100 x 20 x 2 strip along x bent by its whole range of angles: the turn reaches 355
    /// degrees, a nearly closed hoop whose radius is the strip's length over the turn, and a full
    /// turn is refused. By `radius` the same bend comes out, whichever the length.
    #[test]
    fn body_bend_by_angle_and_radius_agree() {
        for deg in [1.0_f64, 90.0, 180.0, 270.0, 355.0] {
            let radius = 100.0 / deg.to_radians();
            let boxes: Vec<_> = [json!({"angle": deg}), json!({"radius": radius})]
                .into_iter()
                .map(|plane| {
                    let mut s = Session::new(solidcraft_doc::Document::new("test"));
                    run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 100, "width": 20, "height": 2, "body_name": "Strip"}));
                    run(&mut s, "body.bend", json!({"bodies": ["Strip"], "plane": plane}));
                    let m = sizes(&s, "Strip");
                    assert!((m.volume - 4000.0).abs() < 4.0, "{deg}: {}", m.volume);
                    m.bbox
                })
                .collect();
            let [a, b] = &boxes[..] else { panic!("two") };
            assert!((a.min - b.min).length() < 1e-3 && (a.max - b.max).length() < 1e-3, "{deg}: {a:?} {b:?}");
            // Its middle stays, its underside there at z = 0, and it bends up, thinnest along z.
            assert!(a.min.z.abs() < 0.02, "{deg}: {a:?}");
            if deg >= 180.0 {
                let half = 0.5 * deg.to_radians();
                // At a half turn the ends stand upright: inside and outside end as high.
                let top = 1.0 + radius - (radius + 1.0) * half.cos();
                assert!((a.max.z - top).abs() < 0.05, "{deg}: {a:?} against {top}");
            }
        }
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 100, "width": 20, "height": 2, "body_name": "Strip"}));
        assert!(s.execute("body.bend", &json!({"bodies": ["Strip"], "plane": {"angle": 360}})).is_err());
    }

    /// A quarter turn about the strip's length makes it bend sideways, and one about the plane's own
    /// normal makes it bend across its width: each the bend its facing or direction gives.
    #[test]
    fn body_bend_turned_a_quarter_is_the_bend_the_other_way() {
        let bent = |plane: Value| {
            let mut s = Session::new(solidcraft_doc::Document::new("test"));
            run(&mut s, "solid.box", json!({"corner": [-50, -10, -1], "length": 100, "width": 20, "height": 2, "body_name": "Strip"}));
            run(&mut s, "body.bend", json!({"bodies": ["Strip"], "plane": plane}));
            sizes(&s, "Strip").bbox
        };
        let same = |a: Value, b: Value| {
            let (p, q) = (bent(a.clone()), bent(b.clone()));
            assert!((p.min - q.min).length() < 0.02 && (p.max - q.max).length() < 0.02, "{a} {p:?}, {b} {q:?}");
        };
        // From facing Z about X back to -Y, and on to +Y.
        same(json!({"angle": 40, "tilt_3": 90}), json!({"angle": -40, "facing": "first"}));
        same(json!({"angle": 40, "tilt_3": -90}), json!({"angle": 40, "facing": "first"}));
        same(json!({"radius": 30, "tilt_2": 90}), json!({"radius": 30, "direction": "Y", "facing": "first"}));
    }

    /// A design saved with a ring keeps its bend.
    #[test]
    fn a_bend_saved_with_a_ring_still_bends() {
        let old = json!({"type": "bend_body", "bodies": ["Bar"], "axis": {"type": "world", "axis": "Z"}, "tolerance": "0.005 mm",
            "ring": {"position": "5 mm", "distance": "60 mm", "offset": "4 mm", "turn": "90 deg"}});
        let old: solidcraft_doc::FeatureKind = serde_json::from_value(old).unwrap();
        let bent = |by: &dyn Fn(&mut Session)| {
            let mut s = Session::new(solidcraft_doc::Document::new("test"));
            run(&mut s, "solid.box", json!({"corner": [-10, -10, 0], "length": 20, "width": 20, "height": 40, "body_name": "Bar"}));
            by(&mut s);
            sizes(&s, "Bar").bbox
        };
        let ring = bent(&|s| {
            crate::cmd::features::add_feature(s, &json!({}), old.clone()).unwrap();
        });
        // Along Z the ring's first and second directions are X and Y: a quarter turn faces Y.
        let plane = bent(&|s| {
            run(s, "body.bend", json!({"bodies": ["Bar"], "plane": {"radius": 56, "facing": "second", "offset_2": 4, "offset_3": 5}}));
        });
        assert!((ring.min - plane.min).length() < 0.01 && (ring.max - plane.max).length() < 0.01, "{ring:?} {plane:?}");
    }

    /// A sketch attaches to the far end of the bent plate (turned by phi = 20/R about the axis)
    /// and follows it: a 0.5 mm circle at the end's middle cuts a 2 mm hole out of the plate's
    /// bent volume, and after R becomes 45 the sketch lies on the end's new plane, the one through
    /// the axis at phi = 20/45. (Within that plane a sketch attached by a face's history keeps the
    /// plane's own frame, as on a Revolve's end face whose angle changes, so only the plane is
    /// checked there.)
    #[test]
    fn body_bend_faces_keep_their_names_for_sketches() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        let hole = std::f64::consts::PI * 0.25 * 2.0;
        let vol = |r: f64| 20.0 * 8.0 * 1.2 * (1.0 + 1.2 / (2.0 * r)) - hole;
        run(&mut s, "parameters.add", json!({"name": "R", "expression": "30 mm"}));
        run(&mut s, "solid.box", json!({"corner": [0, -1.2, -4], "length": 20, "width": 1.2, "height": 8, "body_name": "Plate"}));
        run(
            &mut s,
            "body.bend",
            json!({"bodies": ["Plate"], "axis": {"origin": [0, "R", 0], "dir": [0, 0, 1]}, "neutral": {"origin": [0, 0, 0], "normal": [0, 1, 0]}, "tolerance": 0.001, "name": "Bend1"}),
        );
        // the end face's middle, at radius R + 0.6 from the axis, turned phi from the start
        let phi = 20.0_f64 / 30.0;
        let end = [30.6 * phi.sin(), 30.0 - 30.6 * phi.cos(), 0.0];
        run(&mut s, "sketch.create", json!({"plane": {"face": end}, "name": "OnEnd"}));
        // the end's middle in the sketch's own coordinates
        let r = run(&mut s, "sketch.inspect", json!({}));
        let v = |key: &str| -> [f64; 3] {
            let a = r["plane"][key].as_array().unwrap_or_else(|| panic!("plane.{key}: {r}"));
            [0, 1, 2].map(|i| a[i].as_f64().unwrap())
        };
        let (o, x, y) = (v("origin"), v("x_dir"), v("y_dir"));
        let d = [end[0] - o[0], end[1] - o[1], end[2] - o[2]];
        let dot = |a: [f64; 3]| a[0] * d[0] + a[1] * d[1] + a[2] * d[2];
        run(&mut s, "sketch.circle.center", json!({"center": [dot(x), dot(y)], "radius": 0.5}));
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "solid.extrude", json!({"sketch": "OnEnd", "distance": 2, "operation": "cut", "direction": "negative", "name": "Hole"}));
        let m = solidcraft_kernel::measure(&s.model.state().body("Plate").unwrap().body).unwrap();
        assert!((m.volume - vol(30.0)).abs() < 0.1, "volume {} vs {}", m.volume, vol(30.0));
        run(&mut s, "parameters.change", json!({"name": "R", "expression": "45 mm"}));
        let errors: Vec<String> = s.doc.features.iter().filter_map(|f| s.model.result(f.id).and_then(|res| res.error.clone())).collect();
        assert!(errors.is_empty(), "{errors:?}");
        // the end's plane holds the axis (0, 45) and the direction (sin phi, -cos phi)
        let phi = 20.0_f64 / 45.0;
        let n = [phi.cos(), phi.sin(), 0.0];
        let r = run(&mut s, "sketch.inspect", json!({"sketch": "OnEnd"}));
        let v = |key: &str| -> [f64; 3] { [0, 1, 2].map(|i| r["plane"][key][i].as_f64().unwrap_or(f64::NAN)) };
        let (o, x, y) = (v("origin"), v("x_dir"), v("y_dir"));
        let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        assert!(dot([o[0], o[1] - 45.0, o[2]], n).abs() < 1e-6, "{r}");
        assert!(dot(x, n).abs() < 1e-9 && dot(y, n).abs() < 1e-9, "{r}");
    }

    /// The same plate bent by a sketch: a circle of diameter 10 centred at (0, 30) on XY gives
    /// the axis (its own radius is not used) and a line along y = 0 gives the neutral plane, so
    /// the bend is the one of radius 30. Moving the circle moves the axis and so the radius.
    #[test]
    fn body_bend_takes_its_axis_from_a_circle_and_its_plane_from_a_line() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        let vol = |r: f64| 20.0 * 8.0 * 1.2 * (1.0 + 1.2 / (2.0 * r));
        run(&mut s, "solid.box", json!({"corner": [0, -1.2, -4], "length": 20, "width": 1.2, "height": 8, "body_name": "Plate"}));
        run(&mut s, "sketch.create", json!({"plane": "XY", "name": "Wrap"}));
        let circle = run(&mut s, "sketch.circle.center", json!({"center": [0, 30], "diameter": 10}));
        let circle = circle["created"]["curves"][0].as_str().unwrap().to_string();
        let line = run(&mut s, "sketch.line", json!({"points": [[-5, 0], [25, 0]]}));
        let line = line["created"]["curves"][0].as_str().unwrap().to_string();
        run(&mut s, "sketch.finish", json!({}));
        let out = run(
            &mut s,
            "body.bend",
            json!({"bodies": ["Plate"], "axis": {"curve": circle, "sketch": "Wrap"}, "neutral": {"curve": line, "sketch": "Wrap"}, "tolerance": 0.001, "name": "Bend1"}),
        );
        assert_eq!(out["note"], "The neutral radius is 30 mm.", "{out}");
        let m = solidcraft_kernel::measure(&s.model.state().body("Plate").unwrap().body).unwrap();
        assert!((m.volume - vol(30.0)).abs() < 0.1, "volume {} vs {}", m.volume, vol(30.0));
        let feature = run(&mut s, "timeline.inspect", json!({"feature": "Bend1"}));
        assert_eq!(feature["definition"]["neutral"]["type"], "sketch_line", "{feature}");
    }

    /// A washer from a sketch (circles of diameter 20 and 5 on XZ, extruded 5 mm to +y), bent
    /// round the Z-parallel axis through (0, -30), with its sketch-plane face (y = 0) as the
    /// neutral plane. The sketch's plane faces are trimmed by circles that reach the edges of
    /// their trims' box, and their trims could not be certified when only that box was refitted;
    /// at 1e-4 the outer side's certificate ran out of cells, then its trim's ran out of depth at
    /// the seam. Every slice lies `y` outside the neutral plane, so the volume is the flat one
    /// times the mean `(30 + y) / 30`, `1 + 2.5 / 30`; the outside face (radius 35) reaches out to
    /// `35 sin(10 / 30)`. A bend given no tolerance keeps the default, 0.005 mm, in its feature.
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
            let mut bend =
                json!({"bodies": ["Washer"], "axis": {"origin": [0, -30, 0], "dir": [0, 0, 1]}, "neutral": {"face": [0, 0, 6]}, "name": "Bend1"});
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
        run(&mut s, "sketch.spline.fit_point", json!({"points": [[-1.5, -0.4], [0.5, -1.2], [1.6, 0.3], [0.2, 1.1], [-1.1, 0.8]], "periodic": true}));
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "solid.extrude", json!({"distance": 20, "body_name": "Bar"}));
        let flat = run(&mut s, "inspect.measure", json!({}));
        let body = &flat["bodies"][0];
        let (volume, centroid_y) = (body["volume_mm3"].as_f64().unwrap(), body["center_of_mass"][1].as_f64().unwrap());
        run(
            &mut s,
            "body.bend",
            json!({"bodies": ["Bar"], "axis": {"origin": [0, 30, 0], "dir": [0, 0, 1]}, "neutral": "XZ", "tolerance": 0.05, "name": "Bend1"}),
        );
        let exact = volume * (30.0 - centroid_y) / 30.0;
        let m = solidcraft_kernel::measure(&s.model.state().body("Bar").unwrap().body).unwrap();
        assert!((m.volume - exact).abs() < 1e-6 * exact, "volume {} vs {exact} (flat {volume}, centroid y {centroid_y})", m.volume);
    }

    #[test]
    fn body_bend_refuses_bad_params() {
        let mut s = Session::new(solidcraft_doc::Document::new("test"));
        run(&mut s, "solid.box", json!({"corner": [0, -1, -4], "length": 20, "width": 1, "height": 8, "body_name": "Plate"}));
        run(&mut s, "sketch.create", json!({"plane": "XY", "name": "Wrap"}));
        let line = run(&mut s, "sketch.line", json!({"points": [[0, 0], [0, 10]]}));
        let line = line["created"]["curves"][0].as_str().unwrap().to_string();
        run(&mut s, "sketch.finish", json!({}));
        let plane = json!({"origin": [0, 0, 0], "normal": [0, 1, 0]});
        let axis = |r: f64| json!({"origin": [0, r, 0], "dir": [0, 0, 1]});
        for p in [
            json!({"bodies": [], "neutral": plane, "axis": axis(30.0)}),
            json!({"bodies": ["Nope"], "neutral": plane, "axis": axis(30.0)}),
            // no neutral plane, or the old form with a radius
            json!({"bodies": ["Plate"], "axis": axis(30.0)}),
            json!({"bodies": ["Plate"], "plane": plane, "axis": "Z", "radius": 30}),
            // a plane tilted from the axis by a millionth of a degree, or square to it
            json!({"bodies": ["Plate"], "neutral": {"origin": [0, 0, 0], "normal": [0, 1, 1.7e-8]}, "axis": axis(30.0)}),
            json!({"bodies": ["Plate"], "neutral": plane, "axis": "Y"}),
            // the axis in the neutral plane
            json!({"bodies": ["Plate"], "neutral": plane, "axis": "Z"}),
            // a neutral line along the axis (the sketch line runs along y, as the axis does)
            json!({"bodies": ["Plate"], "neutral": {"curve": line, "sketch": "Wrap"}, "axis": {"origin": [5, 0, 0], "dir": [0, 1, 0]}}),
            // a sketch line with no sketch, as an axis or a neutral line
            json!({"bodies": ["Plate"], "neutral": {"curve": line}, "axis": axis(30.0)}),
            json!({"bodies": ["Plate"], "neutral": plane, "axis": line}),
            // tighter than the part: it reaches 1 mm towards an axis 0.5 mm away
            json!({"bodies": ["Plate"], "neutral": plane, "axis": axis(-0.5)}),
            // a full turn: 20 mm at radius 3 is more than 2 pi 3
            json!({"bodies": ["Plate"], "neutral": plane, "axis": axis(3.0)}),
        ] {
            assert!(s.execute("body.bend", &p).is_err(), "accepted {p}");
            assert!(s.model.state().body("Plate").is_some());
        }
    }

    /// A bend saved before the axis line set the radius (its neutral plane under `plane`, with
    /// `flip` and `radius`) reads with no neutral plane, and is refused until picked again.
    #[test]
    fn a_bend_saved_with_a_radius_asks_for_its_plane_again() {
        let old = json!({"type": "bend_body", "bodies": ["Plate"], "plane": {"type": "origin", "name": "XZ"}, "axis": {"type": "world", "axis": "Z"}, "radius": "30 mm", "tolerance": "0.005 mm"});
        let kind: solidcraft_doc::FeatureKind = serde_json::from_value(old).unwrap();
        assert!(matches!(kind, solidcraft_doc::FeatureKind::BendBody { neutral: None, .. }), "{kind:?}");
    }
}
