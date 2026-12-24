//! Twist, Taper and Bend Body dialogs (deform fork prototype): the picks and values become
//! jamnut's commands, set round the bodies unless an axis is picked, the features they make reopen with their values and picks, and the three sit under MODEL › MODIFY › Deform.

use crate::dialogs::{self, Dialog, Kind};
use crate::scenario::Harness;
use serde_json::{Value, json};
use solidcraft_engine::Sel;
use solidcraft_engine::doc::FeatureKind;
use solidcraft_engine::geom::prelude::*;

/// A 20 × 20 × 40 box from z 0 to 40, named `Bar`, centred on the Z axis.
fn bar() -> Harness {
    let mut h = Harness::new();
    h.app.run("solid.box", json!({"corner": [-10, -10, 0], "length": 20, "width": 20, "height": 40, "body_name": "Bar"})).unwrap();
    h
}

fn dialog(h: &Harness, command: &str, picks: Vec<Vec<Sel>>) -> Dialog {
    let mut d = Dialog::for_command(&h.app, command).expect("a dialog");
    for (input, items) in d.inputs.iter_mut().zip(picks) {
        input.items = items;
    }
    d
}

fn body(name: &str) -> Sel {
    Sel::Body { name: name.into() }
}

fn axis(name: &str) -> Sel {
    Sel::Axis { name: name.into(), feature: None }
}

fn params(h: &Harness, d: &Dialog) -> Value {
    let cmds = dialogs::apply_commands(&h.app, d).expect("commands");
    assert_eq!(cmds.len(), 1, "{cmds:?}");
    let (command, p) = &cmds[0];
    // An edit sends the command's values through timeline.redefine.
    if command == "timeline.redefine" { p["params"].clone() } else { p.clone() }
}

/// With only the body picked, Twist and Taper run along its longest side (Z), through its middle
/// and from end to end.
#[test]
fn twist_and_taper_run_round_the_body_without_an_axis() {
    let h = bar();
    for (command, amount, value) in [("body.twist", "angle", "90 deg"), ("body.taper", "scale", "0.5")] {
        let p = params(&h, &dialog(&h, command, vec![vec![body("Bar")]]));
        assert_eq!(p["bodies"], json!(["Bar"]));
        assert_eq!(p["range"], json!({"direction": "Z", "start": "0 mm", "end": "0 mm"}));
        assert!(p.get("axis").is_none(), "{p}");
        assert_eq!(p[amount], json!(value));
    }
}

/// Each mode has its own values and picks while the dialog is open: Explicit starts from the
/// defaults with no axis, and either comes back as it was left. Only the one shown is sent.
#[test]
fn each_mode_keeps_its_own_values() {
    use crate::dialogs_deform_body::{BendMode, switch_mode};
    let mut h = bar();
    h.app.run("construct.axis.two_points", json!({"a": {"point": [10, 10, 0]}, "b": {"point": [10, 0, 0]}, "name": "Pin"})).unwrap();
    let mut d = dialog(&h, "body.taper", vec![vec![body("Bar")]]);
    let k = bend(&mut d);
    (k.start, k.end, k.scale, k.tolerance) = ("5 mm".into(), "8 mm".into(), "0.7".into(), "0.02 mm".into());
    k.place = ["4 mm", "0 mm", "3 mm", "10 deg", "0 deg"].map(Into::into);
    d.inputs[1].items = vec![axis("Z")];
    d.inputs[2].items = vec![axis("X")];
    let interactive = params(&h, &d);

    switch_mode(&mut d, BendMode::Explicit);
    assert_eq!(d.inputs.iter().map(|i| i.label).collect::<Vec<_>>(), ["Bodies", "Axis", "Scale only along (optional)"]);
    assert!(d.inputs[1].items.is_empty() && d.inputs[2].items.is_empty());
    assert!(dialogs::apply_commands(&h.app, &d).is_err(), "no axis picked, nothing to do");
    d.inputs[1].items = vec![axis("Pin")];
    let p = params(&h, &d);
    assert_eq!((&p["axis"], &p["range"], &p["scale"]), (&json!("Pin"), &json!({"start": "0 mm", "end": "0 mm"}), &json!("0.5")));
    assert!(p.get("direction").is_none_or(Value::is_null), "{p}");
    assert_eq!((&p["bodies"], &p["tolerance"]), (&json!(["Bar"]), &json!("0.02 mm")), "both modes share these");
    bend(&mut d).scale = "0.6".into();
    let explicit = params(&h, &d);

    for _ in 0..2 {
        switch_mode(&mut d, BendMode::Interactive);
        assert_eq!(params(&h, &d), interactive);
        switch_mode(&mut d, BendMode::Explicit);
        assert_eq!(params(&h, &d), explicit);
    }
}

/// A placed axis: moved and tilted from the bar's middle, sent as its placement and kept when the
/// dialog reopens.
#[test]
fn a_placed_axis_reopens_and_keeps_its_place() {
    use crate::dialogs_deform_body::range;
    let mut h = bar();
    h.app.run("parameters.add", json!({"name": "S", "expression": "6 mm"})).unwrap();
    let mut d = dialog(&h, "body.twist", vec![vec![body("Bar")]]);
    assert!(params(&h, &d)["range"].get("placement").is_none());
    let k = bend(&mut d);
    k.angle = "20 deg".into();
    k.place = ["S".into(), "2 mm".into(), "5 mm".into(), "10 deg".into(), String::new()];
    let sent = json!({"offset_1": "S", "offset_2": "2 mm", "offset_3": "5 mm", "tilt_1": "10 deg", "tilt_2": "0 deg"});
    assert_eq!(params(&h, &d)["range"]["placement"], sent);
    let line = |h: &Harness, d: &Dialog| {
        let Kind::DeformBody(k) = &d.kind else { panic!("deform dialog") };
        let g = range(&h.app, k, &d.inputs, &d.extra).expect("a range");
        (g.origin, g.dir)
    };
    let (o, u) = line(&h, &d);
    let (sin, cos) = cad_geom::det::sin_cos(10.0_f64.to_radians());
    assert!(
        (o - cad_values::Vec3::new(6.0, 2.0, 25.0)).length() < 1e-9 && (u - cad_values::Vec3::new(0.0, -sin, cos)).length() < 1e-9,
        "{o:?} {u:?}"
    );
    dialogs::run_dialog(&mut h.app, &d).expect("the twist runs");
    let id = h.app.session.doc.features.last().unwrap().id;
    let d = dialogs::for_feature(&h.app, id, None).expect("twist reopens");
    assert_eq!(params(&h, &d)["range"]["placement"], sent);
}

/// A twist made by the command with a start and a length opens as the same range measured from
/// the bar's ends; a start that reads a parameter goes on reading it.
#[test]
fn a_twist_with_a_start_and_length_opens_as_insets() {
    let mut h = bar();
    h.app.run("parameters.add", json!({"name": "S", "expression": "6 mm"})).unwrap();
    for (start, first, last) in [("10 mm", "10 mm", "18 mm"), ("S", "(S) - (0 mm)", "(40 mm) - (S) - (12 mm)")] {
        h.app.run("body.twist", json!({"bodies": ["Bar"], "axis": "Z", "start": start, "length": "12 mm", "angle": "20 deg"})).unwrap();
        let id = h.app.session.doc.features.last().unwrap().id;
        let d = dialogs::for_feature(&h.app, id, None).expect("twist reopens");
        let Kind::DeformBody(k) = &d.kind else { panic!("deform dialog") };
        assert_eq!((k.start.as_str(), k.end.as_str(), k.mode), (first, last, crate::dialogs_deform_body::BendMode::Explicit));
        assert_eq!(params(&h, &d)["axis"], json!("Z"));
        h.app.run("edit.undo", json!({})).unwrap();
    }
}

#[test]
fn each_dialog_asks_for_what_its_command_needs() {
    let h = bar();
    let no_bodies = dialog(&h, "body.taper", vec![vec![], vec![axis("Z")]]);
    assert!(dialogs::apply_commands(&h.app, &no_bodies).is_err());
    let mut no_axis = dialog(&h, "body.twist", vec![vec![body("Bar")]]);
    no_axis.deform_picks(true, false);
    bend(&mut no_axis).mode = crate::dialogs_deform_body::BendMode::Explicit;
    assert!(dialogs::apply_commands(&h.app, &no_axis).is_err());
    let no_bodies = dialog(&h, "body.bend", vec![vec![]]);
    assert!(dialogs::apply_commands(&h.app, &no_bodies).is_err());
}

#[test]
fn the_three_make_their_features_and_reopen_with_their_values() {
    let mut h = bar();
    // Twist over the middle, eased in.
    let mut d = dialog(&h, "body.twist", vec![vec![body("Bar")], vec![axis("Z")]]);
    let Kind::DeformBody(k) = &mut d.kind else { panic!("deform dialog") };
    (k.start, k.end, k.angle, k.ends) = ("10 mm".into(), "12 mm".into(), "45 deg".into(), [1, 0]);
    dialogs::run_dialog(&mut h.app, &d).expect("twist runs");
    // Taper to 0.8 along the whole bar.
    let d = dialog(&h, "body.taper", vec![vec![body("Bar")], vec![axis("Z")]]);
    let Kind::DeformBody(_) = &d.kind else { panic!("deform dialog") };
    let mut d = d;
    if let Kind::DeformBody(k) = &mut d.kind {
        k.scale = "0.8".into();
    }
    dialogs::run_dialog(&mut h.app, &d).expect("taper runs");
    let ids: Vec<(u64, &'static str)> = h
        .app
        .session
        .doc
        .features
        .iter()
        .filter_map(|f| match &f.kind {
            FeatureKind::TwistBody { .. } => Some((f.id, "body.twist")),
            FeatureKind::TaperBody { .. } => Some((f.id, "body.taper")),
            _ => None,
        })
        .collect();
    assert_eq!(ids.iter().map(|(_, c)| *c).collect::<Vec<_>>(), ["body.twist", "body.taper"]);
    let twist = dialogs::for_feature(&h.app, ids[0].0, None).expect("twist reopens");
    let Kind::DeformBody(k) = &twist.kind else { panic!("deform dialog") };
    assert_eq!((k.start.as_str(), k.end.as_str(), k.angle.as_str(), k.ends), ("10 mm", "12 mm", "45 deg", [1, 0]));
    assert_eq!(twist.inputs[0].items, vec![body("Bar")]);
    assert_eq!(twist.inputs[1].items, vec![axis("Z")]);
    let taper = dialogs::for_feature(&h.app, ids[1].0, None).expect("taper reopens");
    let Kind::DeformBody(k) = &taper.kind else { panic!("deform dialog") };
    assert_eq!(k.scale, "0.8");
}

fn bend(d: &mut Dialog) -> &mut crate::dialogs_deform_body::DeformBody {
    let Kind::DeformBody(k) = &mut d.kind else { panic!("deform dialog") };
    k
}

fn frame_of(h: &Harness, d: &Dialog) -> crate::dialogs_deform_body::BendFrame {
    let Kind::DeformBody(k) = &d.kind else { panic!("deform dialog") };
    crate::dialogs_deform_body::bend_frame(&h.app, k, &d.inputs, &d.extra).expect("a bend")
}

/// The same bend: the same axis line, neutral plane and side.
fn same_bend(a: &crate::dialogs_deform_body::BendFrame, b: &crate::dialogs_deform_body::BendFrame) -> bool {
    let near = |v: cad_values::Vec3| v.length() < 1e-5;
    near(a.towards - b.towards) && near(a.axis.cross(b.axis)) && (a.radius - b.radius).abs() < 1e-5 && near((a.origin - b.origin).cross(a.axis))
}

/// Interactive Bend: the bar's longest side (Z) is the centre line through its middle, the axis
/// its length (40) from it. The command keeps the ring's values, Edit Feature opens on them, and
/// the ring follows the bar when it grows.
#[test]
fn bend_runs_from_the_ring_and_follows_the_body() {
    let mut h = bar();
    let mut d = dialog(&h, "body.bend", vec![vec![body("Bar")]]);
    let p = params(&h, &d);
    assert_eq!(p["ring"], json!({"direction": "Z", "position": "0 mm", "distance": "40 mm", "offset": "0 mm", "turn": "0 deg"}));
    assert!(p.get("axis").is_none() && p.get("neutral").is_none(), "{p}");
    let k = bend(&mut d);
    (k.position, k.distance, k.offset, k.turn) = ("5 mm".into(), "60 mm".into(), "4 mm".into(), "90 deg".into());
    // Turned a quarter from X the axis is at +Y; the plane is 4 mm towards it.
    let f = frame_of(&h, &d);
    assert!((f.origin - cad_values::Vec3::new(0.0, 4.0, 25.0)).length() < 1e-9 && (f.radius - 56.0).abs() < 1e-9, "{f:?}");
    dialogs::run_dialog(&mut h.app, &d).expect("bend runs");
    let id = h.app.session.doc.features.iter().find(|f| matches!(f.kind, FeatureKind::BendBody { .. })).unwrap().id;
    // The bar grows to 60: the bend stays 5 mm above its middle, now z 35, where nothing moves.
    let old = h.app.session.doc.features[0].id;
    h.app
        .run(
            "timeline.redefine",
            json!({"feature": old, "command": "solid.box", "params": {"corner": [-10, -10, 0], "length": 20, "width": 20, "height": 60, "body_name": "Bar"}}),
        )
        .unwrap();
    // Edit Feature shows the model before the bend: roll back as it does.
    h.app.run("timeline.rollback", json!({"feature": id})).ok();
    let again = dialogs::for_feature(&h.app, id, None).expect("bend reopens");
    let Kind::DeformBody(k) = &again.kind else { panic!("deform dialog") };
    assert_eq!((k.position.as_str(), k.distance.as_str(), k.offset.as_str(), k.turn.as_str()), ("5 mm", "60 mm", "4 mm", "90 deg"));
    assert_eq!(again.inputs[1].items, vec![axis("Z")]);
}

/// Explicit Bend takes the axis and neutral plane picked, as references, and reopens on them.
#[test]
fn an_explicit_bend_takes_its_picks_and_reopens_on_them() {
    use crate::dialogs_deform_body::{BendMode, deform_mode, switch_mode};
    let mut h = bar();
    h.app.run("construct.axis.two_points", json!({"a": {"point": [50, 0, 20]}, "b": {"point": [50, 10, 20]}, "name": "Pin"})).unwrap();
    let mut d = dialog(&h, "body.bend", vec![vec![body("Bar")]]);
    switch_mode(&mut d, BendMode::Explicit);
    assert_eq!(d.inputs.iter().map(|i| i.label).collect::<Vec<_>>(), ["Bodies", "Axis", "Neutral plane"]);
    d.inputs[1].items = vec![axis("Pin")];
    d.inputs[2].items = vec![Sel::Plane { name: "YZ".into(), feature: None }];
    let f = frame_of(&h, &d);
    assert!((f.radius - 50.0).abs() < 1e-9 && (f.origin - cad_values::Vec3::new(0.0, 0.0, 20.0)).length() < 1e-9, "{f:?}");
    let p = params(&h, &d);
    assert_eq!((&p["axis"], &p["neutral"]), (&json!("Pin"), &json!("YZ")));
    dialogs::run_dialog(&mut h.app, &d).expect("bend runs");
    let id = h.app.session.doc.features.iter().find(|f| matches!(f.kind, FeatureKind::BendBody { .. })).unwrap().id;
    h.app.run("timeline.rollback", json!({"feature": id})).ok();
    let again = dialogs::for_feature(&h.app, id, None).expect("bend reopens");
    assert_eq!(deform_mode(&again), Some(BendMode::Explicit));
    assert!(
        matches!(&again.inputs[1].items[..], [Sel::Axis { .. }]) && matches!(&again.inputs[2].items[..], [Sel::Plane { .. }]),
        "{:?}",
        again.inputs
    );
    assert!(same_bend(&f, &frame_of(&h, &again)));
}

/// Bend's ring and its picked axis and plane are each kept while the other mode is shown.
#[test]
fn a_bend_keeps_its_ring_and_its_picks_apart() {
    use crate::dialogs_deform_body::{BendMode, switch_mode};
    let mut h = bar();
    h.app.run("construct.axis.two_points", json!({"a": {"point": [-45, 0, 12]}, "b": {"point": [-45, 10, 12]}, "name": "Pin"})).unwrap();
    let mut d = dialog(&h, "body.bend", vec![vec![body("Bar")]]);
    let k = bend(&mut d);
    (k.position, k.distance, k.offset, k.turn) = ("5 mm".into(), "60 mm".into(), "4 mm".into(), "30 deg".into());
    let ring = params(&h, &d);
    switch_mode(&mut d, BendMode::Explicit);
    assert!(dialogs::apply_commands(&h.app, &d).is_err(), "nothing picked");
    d.inputs[1].items = vec![axis("Pin")];
    d.inputs[2].items = vec![Sel::Plane { name: "YZ".into(), feature: None }];
    let picked = params(&h, &d);
    switch_mode(&mut d, BendMode::Interactive);
    assert_eq!(params(&h, &d), ring);
    switch_mode(&mut d, BendMode::Explicit);
    assert_eq!(params(&h, &d), picked);
}

#[test]
fn the_three_sit_under_modify_deform() {
    for id in ["body.twist", "body.taper", "body.bend"] {
        let c = solidcraft_engine_app::find_command(id).expect(id);
        assert_eq!(c.icon, id.replace('.', "_"));
    }
}

/// A deformed body keeps its faces' names: a sketch attaches to the twisted bar's top face (it
/// was refused, "this face can't keep an attachment"), and moves with it when the twist changes.
#[test]
fn a_sketch_attaches_to_a_face_of_the_deformed_body() {
    let mut h = bar();
    for (cmd, extra) in [("body.twist", json!({"angle": "30 deg"})), ("body.taper", json!({"scale": "0.8"}))] {
        let mut p = json!({"bodies": ["Bar"], "axis": "Z", "start": "0 mm", "length": "40 mm"});
        p.as_object_mut().unwrap().extend(extra.as_object().unwrap().clone());
        h.app.run(cmd, p).unwrap_or_else(|e| panic!("{cmd}: {e}"));
    }
    h.app.run("sketch.create", json!({"plane": {"face": [0, 0, 40]}, "name": "OnTop"})).expect("a sketch on the deformed top face");
    let side = h.app.run("sketch.create", json!({"plane": {"face": [0, -8, 20]}, "name": "OnSide"}));
    assert!(side.is_err(), "the side is no longer flat: {side:?}");
}

/// A twist over part of the body splits its sides at the range's ends: the pieces are named
/// after the faces they were split from, so the top face and a sketch on it keep their names,
/// also when the range changes afterwards.
#[test]
fn a_sketch_on_a_face_survives_a_twist_over_part_of_the_body() {
    let mut h = bar();
    h.app.run("body.twist", json!({"bodies": ["Bar"], "axis": "Z", "start": "0 mm", "length": "40 mm", "angle": "45 deg"})).unwrap();
    h.app.run("sketch.create", json!({"plane": {"face": [0, 0, 40]}, "name": "OnTop"})).expect("a sketch on the twisted top");
    let twist = h.app.session.doc.features.iter().find(|f| matches!(f.kind, FeatureKind::TwistBody { .. })).unwrap().id;
    for (start, length) in [("0 mm", "30 mm"), ("10 mm", "20 mm")] {
        h.app
            .run(
                "timeline.redefine",
                json!({"feature": twist, "command": "body.twist",
                       "params": {"bodies": ["Bar"], "axis": "Z", "start": start, "length": length, "angle": "45 deg"}}),
            )
            .unwrap();
        let errors: Vec<String> = h.app.session.model.results.iter().filter_map(|r| r.error.clone()).collect();
        assert!(errors.is_empty(), "twist over {start} + {length}: {errors:?}");
        let sketch = h.app.session.doc.features.iter().find(|f| f.name == "OnTop").unwrap().id;
        let status = h.app.session.doc.sketch_face_attachment(sketch, &h.app.session.model);
        assert!(!matches!(status, solidcraft_engine::doc::FaceAttachmentStatus::Lost { .. }), "twist over {start} + {length}: {status:?}");
    }
}

/// Runs the dialog and checks that `map` puts the bar's display mesh where the kernel puts the solid:
/// the same box, within the share `flats` of the same volume, and every normal facing out.
fn fast_matches_kernel(h: &mut Harness, d: &Dialog, map: &impl crate::deform_preview::SliceMap, flats: f64) {
    use cad_values::Vec3;
    let mesh = h.app.session.model.state().body("Bar").unwrap().mesh();
    let (mut lo, mut hi, mut volume, mut turned) = (Vec3::new(1e9, 1e9, 1e9), Vec3::new(-1e9, -1e9, -1e9), 0.0, 0);
    crate::deform_preview::deform_mesh(
        map,
        &mesh,
        |t| {
            let [a, b, c] = t.map(|(p, _)| p);
            volume += a.dot(b.cross(c)) / 6.0;
            let flat = (b - a).cross(c - a);
            if flat.length() > 1e-9 && t.iter().any(|(_, n)| n.dot(flat) <= 0.0) {
                turned += 1;
            }
            for p in [a, b, c] {
                lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
                hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
            }
        },
        |_, _| {},
    );
    dialogs::run_dialog(&mut h.app, d).expect("the deform runs");
    let state = h.app.session.model.state();
    let m = solidcraft_engine::kernel::measure(&state.body("Bar").unwrap().body).unwrap();
    assert_eq!(turned, 0, "every normal faces out");
    assert!((volume - m.volume).abs() < flats * m.volume, "{volume} against {}", m.volume);
    let near = |a: Vec3, b: Vec3| (a - b).length() < 0.05;
    assert!(near(lo, m.bbox.min) && near(hi, m.bbox.max), "{lo:?} {hi:?} against {:?}", m.bbox);
}

#[test]
fn the_fast_bend_preview_matches_the_kernel() {
    let mut h = bar();
    let mut d = dialog(&h, "body.bend", vec![vec![body("Bar")]]);
    let k = bend(&mut d);
    (k.position, k.distance, k.offset, k.turn) = ("-10 mm".into(), "64 mm".into(), "4 mm".into(), "30 deg".into());
    let frame = frame_of(&h, &d);
    fast_matches_kernel(&mut h, &d, &frame, 2e-3);
}

/// Over part of the bar, eased or by a formula, both ways across and as a wedge, and about an axis
/// moved to the bar's side and tilted.
#[test]
fn the_fast_twist_and_taper_previews_match_the_kernel() {
    let straight = ["0 mm", "0 mm", "0 mm", "0 deg", "0 deg"];
    let cases: [(&str, &str, [usize; 2], &str, Option<&str>, [&str; 5]); 8] = [
        ("body.twist", "70 deg", [0, 0], "", None, straight),
        ("body.twist", "-50 deg", [1, 2], "", None, straight),
        ("body.taper", "0.5", [0, 0], "", None, straight),
        ("body.taper", "1.6", [1, 1], "", Some("Y"), straight),
        ("body.taper", "0.6", [0, 0], "u^2", None, straight),
        ("body.twist", "40 deg", [0, 0], "", None, ["10 mm", "0 mm", "4 mm", "10 deg", "-15 deg"]),
        ("body.taper", "0.7", [0, 0], "", None, ["10 mm", "-3 mm", "-20 mm", "20 deg", "0 deg"]),
        ("body.taper", "0.7", [0, 0], "", Some("Y"), ["0 mm", "0 mm", "0 mm", "20 deg", "5 deg"]),
    ];
    for (command, amount, ends, formula, wedge, place) in cases {
        let mut h = bar();
        let mut d = dialog(&h, command, vec![vec![body("Bar")], vec![], wedge.map(axis).into_iter().collect()]);
        let k = bend(&mut d);
        (k.start, k.end, k.angle, k.scale, k.ends, k.formula) = ("6 mm".into(), "9 mm".into(), amount.into(), amount.into(), ends, formula.into());
        k.place = place.map(Into::into);
        let Kind::DeformBody(k) = &d.kind else { panic!("deform dialog") };
        let map = crate::deform_preview::axis_map(&h.app, k, &d.inputs, &d.extra).unwrap_or_else(|| panic!("{command} {amount}"));
        // The flats between a twist's slices lie outside the hollow sides: 0.3 % here at 70°,
        // half that with slices half as thick.
        fast_matches_kernel(
            &mut h,
            &d,
            &map,
            match (command, place == straight) {
                ("body.twist", true) => 4e-3,
                // Slices at a slant to the sides: 0.52 %, and half that with half as thick.
                ("body.twist", false) => 6e-3,
                _ => 2e-3,
            },
        );
    }
}

/// A changed bend shows in the same frame, before the kernel has answered; the kernel's solid
/// follows once the values stand still. One it refuses keeps the fast preview, with the reason.
#[test]
fn a_bend_shows_at_once_and_a_refused_one_stays_shown() {
    let mut h = bar();
    let set = |h: &mut Harness, radius: &str| {
        let d = h.app.dialog.as_mut().expect("the dialog");
        let Kind::DeformBody(k) = &mut d.kind else { panic!("deform dialog") };
        k.distance = radius.into();
    };
    let settle = |h: &mut Harness| {
        for _ in 0..40 {
            std::thread::sleep(std::time::Duration::from_millis(20));
            h.frame();
            h.app.preview.wait_for_worker();
            if h.app.preview.answer().is_some() {
                return;
            }
        }
        panic!("the kernel never answered");
    };
    h.app.dialog = Some(dialog(&h, "body.bend", vec![vec![body("Bar")]]));
    for radius in ["60 mm", "50 mm"] {
        set(&mut h, radius);
        h.frame();
        assert!(h.app.preview.active && h.app.preview.answer().is_none(), "{radius}: fast at once");
        assert_eq!(h.app.preview.replaced, ["Bar"]);
        settle(&mut h);
        assert_eq!(h.app.preview.answer(), Some(Ok(())), "{radius}");
    }
    // The bar reaches 10 mm towards an axis 8 mm away.
    set(&mut h, "8 mm");
    h.frame();
    assert!(h.app.preview.active);
    settle(&mut h);
    assert!(matches!(h.app.preview.answer(), Some(Err(_))), "{:?}", h.app.preview.answer());
    assert!(h.app.preview.active, "the fast preview stays");
}

/// The gizmo that moves the axis goes away at a click anywhere else, in the view or in the dialog,
/// and a click in the view does nothing more: the body stays picked and the dialog open. A click
/// on the axis's own fields leaves it, and Reset axis takes the offsets and tilts back to 0.
#[test]
fn the_axis_gizmo_goes_at_a_click_elsewhere_and_the_axis_resets() {
    let mut h = bar();
    h.app.dialog = Some(dialog(&h, "body.twist", vec![vec![body("Bar")]]));
    h.app.cam.fit(&solidcraft_engine::render::view_bounds(&solidcraft_engine::product_scene::extract(&h.app.session).unwrap().bounds));
    h.app.cam.distance *= 2.0;
    h.frames(4);
    let run = |h: &mut Harness, s: Value| {
        h.step(&s).unwrap_or_else(|e| panic!("{s}: {e}"));
        h.frames(2);
    };
    let state = |h: &mut Harness| {
        let d = h.app.dialog.as_mut().expect("the dialog stays open");
        assert_eq!(d.inputs[0].items, vec![body("Bar")], "the body stays picked");
        let k = bend(d);
        (k.placing, k.place.clone())
    };
    let unplaced = ["0 mm", "0 mm", "0 mm", "0 deg", "0 deg"].map(String::from);
    let on_axis = json!({"click": {"world": [0, 0, 8]}});
    // Beside the gizmo, whose upright arrow lies over the near edge.
    let on_body = json!({"click": {"world": [10, 8, 36]}});
    // Below the bar, clear of the toolbar and the dialog.
    let empty = json!({"click": {"world": [0, 0, -20]}});
    for away in [&on_body, &empty, &json!({"widget": "Angle"})] {
        run(&mut h, on_axis.clone());
        assert!(state(&mut h).0, "a click on the axis shows the gizmo");
        run(&mut h, away.clone());
        assert_eq!(state(&mut h), (false, unplaced.clone()), "{away}");
    }
    // Another handle puts it away as well, clicked or dragged, and a click there picks nothing.
    run(&mut h, on_axis.clone());
    run(&mut h, json!({"click": {"handle": "deform:end"}}));
    assert_eq!(state(&mut h), (false, unplaced.clone()));
    run(&mut h, json!({"click": {"handle": "deform:end"}}));
    assert_eq!(state(&mut h), (false, unplaced.clone()), "without the gizmo too");
    assert_eq!(bend(h.app.dialog.as_mut().unwrap()).end, "0 mm", "a click leaves the value as it was");
    run(&mut h, on_axis.clone());
    let [x, y] = h.at(&json!({"handle": "deform:angle"})).unwrap();
    run(&mut h, json!({"drag": [[x, y], [x + 20.0, y + 30.0]]}));
    assert!(!state(&mut h).0);
    assert_ne!(bend(h.app.dialog.as_mut().unwrap()).angle, "90 deg", "the drag turns the end");
    // The Axis foldout holds the values, says when they are set, and brings the gizmo with it.
    run(&mut h, on_axis);
    assert!(h.widget("Axis offset X").is_none(), "closed to begin with, and the axis does not open it");
    run(&mut h, empty);
    run(&mut h, json!({"widget": "Axis"}));
    assert!(state(&mut h).0);
    bend(h.app.dialog.as_mut().unwrap()).place = ["4 mm", "0 mm", "3 mm", "10 deg", "0 deg"].map(Into::into);
    h.frames(2);
    run(&mut h, json!({"widget": "Axis offset X"}));
    assert!(state(&mut h).0, "the axis's own fields keep it");
    run(&mut h, json!({"widget": "Axis (moved)"}));
    assert!(!state(&mut h).0 && h.widget("Axis offset X").is_none(), "closed");
    run(&mut h, json!({"widget": "Axis (moved)"}));
    // With its point at the bar's bottom the gizmo's centre is the one dragged, not the start's dot
    // under it.
    bend(h.app.dialog.as_mut().unwrap()).place = unplaced.clone();
    bend(h.app.dialog.as_mut().unwrap()).place[2] = "-20 mm".into();
    h.frames(2);
    let [x, y] = h.at(&json!({"handle": "move_ball"})).unwrap();
    run(&mut h, json!({"drag": [[x, y], [x + 30.0, y]]}));
    assert!(state(&mut h).0 && state(&mut h).1[0] != "0 mm", "{:?}", state(&mut h));
    assert_eq!(bend(h.app.dialog.as_mut().unwrap()).start, "0 mm");
    run(&mut h, json!({"widget": "Reset axis"}));
    assert_eq!(state(&mut h), (true, unplaced));
    assert!(h.widget("Reset axis").is_none(), "nothing left to reset");
}

/// A twist whose axis is stored as numbers opens with Custom Axis in its box, not Select; cleared,
/// the box is empty and the tool has no axis to run on.
#[test]
fn an_axis_stored_as_numbers_shows_in_its_box_and_can_be_cleared() {
    let mut h = bar();
    h.app
        .run(
            "body.twist",
            json!({"bodies": ["Bar"], "axis": {"origin": [3, 2, 0], "dir": [0, 0, 1]}, "start": "0 mm", "length": "40 mm", "angle": "20 deg"}),
        )
        .unwrap();
    let id = h.app.session.doc.features.last().unwrap().id;
    let d = dialogs::for_feature(&h.app, id, None).expect("twist reopens");
    assert!(d.inputs[1].items.is_empty() && dialogs::apply_commands(&h.app, &d).is_ok());
    h.app.dialog = Some(d);
    h.frames(4);
    assert!(h.widget("Custom Axis").is_some());
    let mut d = h.app.dialog.take().unwrap();
    dialogs::clear_input(&mut d, 1);
    assert!(dialogs::apply_commands(&h.app, &d).is_err(), "no axis, nothing to do");
    h.app.dialog = Some(d);
    h.frames(4);
    assert!(h.widget("Custom Axis").is_none());
}

/// Looking straight along X, Y or Z there is a view in which no handle lies on another, and none
/// but the dots on one line with the view hide each other in the rest.
#[test]
fn the_handles_keep_clear_of_each_other_in_the_standard_views() {
    use solidcraft_viewport::StandardView;
    // What may meet: dots along the axis seen from its end, and the ring's turn dot seen edge-on.
    let meet = |view: StandardView, a: &str, b: &str| match view {
        StandardView::Top => [a, b].iter().all(|n| ["deform:start", "deform:end"].contains(n)),
        StandardView::Right => [a, b].iter().all(|n| ["deform:turn", "deform:position"].contains(n)),
        _ => false,
    };
    for (command, names) in [
        ("body.bend", vec!["deform:position", "deform:distance", "deform:turn", "deform:offset"]),
        ("body.twist", vec!["deform:start", "deform:end", "deform:angle"]),
        ("body.taper", vec!["deform:start", "deform:end", "deform:scale"]),
    ] {
        for wedge in [false, true] {
            if wedge && command != "body.taper" {
                continue;
            }
            for view in [StandardView::Top, StandardView::Front, StandardView::Right] {
                let mut h = bar();
                h.app.dialog = Some(dialog(&h, command, vec![vec![body("Bar")], vec![], if wedge { vec![axis("X")] } else { vec![] }]));
                h.app.cam.set_view(view);
                h.app.cam.fit(&solidcraft_engine::render::view_bounds(&solidcraft_engine::product_scene::extract(&h.app.session).unwrap().bounds));
                h.app.cam.distance *= 2.0;
                h.frames(4);
                let at: Vec<_> = names.iter().map(|n| (*n, h.at(&json!({"handle": n})).unwrap())).collect();
                for (i, (a, p)) in at.iter().enumerate() {
                    for (b, q) in &at[i + 1..] {
                        let apart = cad_geom::det::hypot(p[0] - q[0], p[1] - q[1]);
                        assert!(meet(view, a, b) || apart > 12.0, "{command} {view:?} wedge {wedge}: {a} {b} {apart:.1} px");
                    }
                }
            }
        }
    }
}

/// Bend's distance and Taper's one-way size follow a drag of their slanted dots.
#[test]
fn the_slanted_dots_follow_their_drag() {
    for (command, name, wedge) in
        [("body.bend", "deform:distance", None), ("body.taper", "deform:scale", None), ("body.taper", "deform:scale", Some("X"))]
    {
        let mut h = bar();
        h.app.dialog = Some(dialog(&h, command, vec![vec![body("Bar")], vec![], wedge.map(axis).into_iter().collect()]));
        h.app.cam.set_view(solidcraft_viewport::StandardView::Top);
        h.app.cam.fit(&solidcraft_engine::render::view_bounds(&solidcraft_engine::product_scene::extract(&h.app.session).unwrap().bounds));
        h.app.cam.distance *= 4.0;
        h.frames(4);
        let at = |h: &mut Harness| h.at(&json!({"handle": name})).unwrap();
        let from = at(&mut h);
        // Straight right on the screen, a way each of them moves by.
        let to = [from[0] + 40.0, from[1]];
        h.step(&json!({"drag": [from, to]})).unwrap();
        h.frames(3);
        let now = at(&mut h);
        assert!(now[0] > from[0] + 10.0, "{command} {wedge:?}: {from:?} {now:?}");
    }
}

/// Resting on a handle names its field, and the name goes by itself.
#[test]
fn a_handles_name_shows_for_a_moment() {
    let mut h = bar();
    h.ctx.global_style_mut(|style| style.interaction.tooltip_delay = 0.0);
    h.app.dialog = Some(dialog(&h, "body.twist", vec![vec![body("Bar")]]));
    h.frames(4);
    // The dialog's own label is one; the name is the second.
    let shown = |h: &Harness| {
        let mut n = 0;
        for clipped in &h.shapes {
            crate::test_support::each_shape(&clipped.shape, &mut |shape| {
                if let egui::Shape::Text(text) = shape {
                    n += usize::from(text.galley.job.text == "Angle");
                }
            });
        }
        n
    };
    assert_eq!(shown(&h), 1);
    h.step(&json!({"move": {"handle": "deform:angle"}})).unwrap();
    h.frames(6);
    assert_eq!(shown(&h), 2, "the name is up");
    h.frames(240);
    assert_eq!(shown(&h), 1, "and gone");
}

/// Cmd held while a dot is dragged frees it of its steps and leaves the preview up, as on
/// SolidCraft's own handles (at rest it hides the preview to pick again), and Undo takes the drag back.
#[test]
fn cmd_frees_a_dots_drag_and_keeps_the_preview() {
    let mut h = bar();
    h.app.dialog = Some(dialog(&h, "body.twist", vec![vec![body("Bar")]]));
    h.frames(4);
    let [x, y] = h.at(&json!({"handle": "deform:angle"})).unwrap();
    let at = |d: f32| egui::pos2(x as f32 + d, y as f32 + d);
    let cmd = egui::Modifiers { command: true, mac_cmd: true, ..Default::default() };
    let button = |pos, pressed, modifiers| egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed, modifiers };
    h.frame_with(vec![egui::Event::PointerMoved(at(0.0))]);
    h.frame_with(vec![button(at(0.0), true, egui::Modifiers::NONE)]);
    for i in 1..=6 {
        h.frame_with(vec![egui::Event::PointerMoved(at(i as f32 * 4.0))]);
    }
    let stepped = bend(h.app.dialog.as_mut().unwrap()).angle.clone();
    let degrees = |t: &str| t.trim_end_matches(" deg").parse::<f64>().unwrap();
    assert!(stepped != "90 deg" && degrees(&stepped) % 5.0 == 0.0, "{stepped}");
    for i in 7..=12 {
        h.frame_with_modifiers(vec![egui::Event::PointerMoved(at(i as f32 * 4.0 + 1.0))], cmd);
        assert!(i == 7 || !h.app.preview.rolled_back, "the preview stays up");
    }
    let free = bend(h.app.dialog.as_mut().unwrap()).angle.clone();
    assert!(degrees(&free) % 5.0 != 0.0, "{free}");
    h.frame_with(vec![button(at(49.0), false, egui::Modifiers::NONE)]);
    h.frames(3);
    h.step(&json!({"key": "Z", "cmd": true})).unwrap();
    h.frames(3);
    assert_eq!(bend(h.app.dialog.as_mut().expect("the dialog stays open")).angle, "90 deg");
}
