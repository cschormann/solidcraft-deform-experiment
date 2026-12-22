//! Twist, Taper and Bend Body dialogs (deform fork prototype): the picks and values become
//! jamnut's commands, an empty Start or Length covers the bodies along the axis, the features
//! they make reopen with their values and picks, and the three sit under MODEL › MODIFY › Deform.

use crate::dialogs::{self, Dialog, Kind};
use crate::scenario::Harness;
use serde_json::{Value, json};
use solidcraft_engine::Sel;
use solidcraft_engine::doc::FeatureKind;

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
    cmds[0].1.clone()
}

fn mm(v: &Value) -> f64 {
    let s = v.as_str().unwrap_or_default();
    s.trim_end_matches("mm").trim().parse().unwrap_or(f64::NAN)
}

#[test]
fn twist_covers_the_bodies_when_start_and_length_are_empty() {
    let h = bar();
    let d = dialog(&h, "body.twist", vec![vec![body("Bar")], vec![axis("Z")]]);
    let p = params(&h, &d);
    assert_eq!(p["bodies"], json!(["Bar"]));
    assert_eq!(p["axis"], json!("Z"));
    assert!(mm(&p["start"]).abs() < 1e-9, "{p}");
    assert!((mm(&p["length"]) - 40.0).abs() < 1e-9, "{p}");
    assert_eq!(p["angle"], json!("90 deg"));
}

#[test]
fn a_typed_start_keeps_the_end_where_the_bodies_end() {
    let h = bar();
    let mut d = dialog(&h, "body.twist", vec![vec![body("Bar")], vec![axis("Z")]]);
    let Kind::DeformBody(k) = &mut d.kind else { panic!("deform dialog") };
    k.start = "10 mm".into();
    let p = params(&h, &d);
    assert_eq!(p["start"], json!("10 mm"));
    assert!((mm(&p["length"]) - 30.0).abs() < 1e-9, "{p}");
}

#[test]
fn each_dialog_asks_for_what_its_command_needs() {
    let h = bar();
    let no_bodies = dialog(&h, "body.taper", vec![vec![], vec![axis("Z")]]);
    assert!(dialogs::apply_commands(&h.app, &no_bodies).is_err());
    let no_axis = dialog(&h, "body.twist", vec![vec![body("Bar")]]);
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
    (k.start, k.length, k.angle, k.ends) = ("10 mm".into(), "20 mm".into(), "45 deg".into(), [1, 0]);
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
    assert_eq!((k.start.as_str(), k.length.as_str(), k.angle.as_str(), k.ends), ("10 mm", "20 mm", "45 deg", [1, 0]));
    assert_eq!(twist.inputs[0].items, vec![body("Bar")]);
    assert_eq!(twist.inputs[1].items, vec![axis("Z")]);
    let taper = dialogs::for_feature(&h.app, ids[1].0, None).expect("taper reopens");
    let Kind::DeformBody(k) = &taper.kind else { panic!("deform dialog") };
    assert_eq!(k.scale, "0.8");
}

/// Bend from the ring alone: the bar's longest side (Z) is the centre line, the ring sits half way
/// up (z 20) with the bar's length (40) as its radius, touching at +X; the axis is its tangent
/// there (along Y through (40, 0, 20)), the neutral plane the YZ plane through the centre line.
/// Edit Feature opens on the same ring, and a picked direction turns the centre line.
#[test]
fn bend_runs_from_the_ring_and_reopens_on_it() {
    let mut h = bar();
    let mut d = dialog(&h, "body.bend", vec![vec![body("Bar")]]);
    let p = params(&h, &d);
    let close = |v: &Value, want: [f64; 3]| {
        let a: Vec<f64> = v.as_array().unwrap().iter().map(|x| x.as_f64().unwrap()).collect();
        a.iter().zip(want).all(|(x, w)| (x - w).abs() < 1e-9)
    };
    assert!(close(&p["axis"]["origin"], [40.0, 0.0, 20.0]) && close(&p["axis"]["dir"], [0.0, 1.0, 0.0]), "{p}");
    assert!(close(&p["neutral"]["origin"], [0.0, 0.0, 20.0]) && close(&p["neutral"]["normal"], [1.0, 0.0, 0.0]), "{p}");
    let Kind::DeformBody(k) = &mut d.kind else { panic!("deform dialog") };
    (k.height, k.radius, k.turn) = ("10 mm".into(), "60 mm".into(), "90 deg".into());
    dialogs::run_dialog(&mut h.app, &d).expect("bend runs");
    let id = h.app.session.doc.features.iter().find(|f| matches!(f.kind, FeatureKind::BendBody { .. })).unwrap().id;
    // Edit Feature shows the model before the bend: roll back as it does.
    h.app.run("timeline.rollback", json!({"feature": id})).ok();
    let again = dialogs::for_feature(&h.app, id, None).expect("bend reopens");
    let Kind::DeformBody(k) = &again.kind else { panic!("deform dialog") };
    assert_eq!((k.height.as_str(), k.radius.as_str(), k.turn.as_str()), ("10 mm", "60 mm", "90 deg"));
    // A picked direction: the centre line along X, the ring half way along the bar's 20 mm.
    let h = bar();
    let d = dialog(&h, "body.bend", vec![vec![body("Bar")], vec![axis("X")]]);
    let p = params(&h, &d);
    assert!(close(&p["neutral"]["origin"], [0.0, 0.0, 20.0]), "{p}");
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

/// The fast preview puts the display mesh where the kernel puts the solid: the same box and, to
/// the flats between its slices, the same volume.
#[test]
fn the_fast_bend_preview_matches_the_kernel() {
    use cad_values::Vec3;
    use solidcraft_engine::geom::prelude::*;
    let mut h = bar();
    let mut d = dialog(&h, "body.bend", vec![vec![body("Bar")]]);
    if let Kind::DeformBody(k) = &mut d.kind {
        (k.height, k.radius, k.turn) = ("10 mm".into(), "60 mm".into(), "30 deg".into());
    }
    let Kind::DeformBody(k) = &d.kind else { panic!("deform dialog") };
    let frame = crate::dialogs_deform_body::bend_frame(&h.app, k, &d.inputs, &d.extra).expect("a bend");
    let mesh = h.app.session.model.state().body("Bar").unwrap().mesh();
    let (mut lo, mut hi, mut volume, mut turned) = (Vec3::new(1e9, 1e9, 1e9), Vec3::new(-1e9, -1e9, -1e9), 0.0, 0);
    crate::deform_preview::bend_mesh(
        &frame,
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
    dialogs::run_dialog(&mut h.app, &d).expect("bend runs");
    let state = h.app.session.model.state();
    let m = solidcraft_engine::kernel::measure(&state.body("Bar").unwrap().body).unwrap();
    assert_eq!(turned, 0, "every normal faces out");
    assert!((volume - m.volume).abs() < 2e-3 * m.volume, "{volume} against {}", m.volume);
    let near = |a: Vec3, b: Vec3| (a - b).length() < 0.05;
    assert!(near(lo, m.bbox.min) && near(hi, m.bbox.max), "{lo:?} {hi:?} against {:?}", m.bbox);
}

/// A changed bend shows in the same frame, before the kernel has answered; the kernel's solid
/// follows once the values stand still. One it refuses keeps the fast preview, with the reason.
#[test]
fn a_bend_shows_at_once_and_a_refused_one_stays_shown() {
    let mut h = bar();
    let set = |h: &mut Harness, radius: &str| {
        let d = h.app.dialog.as_mut().expect("the dialog");
        let Kind::DeformBody(k) = &mut d.kind else { panic!("deform dialog") };
        k.radius = radius.into();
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
