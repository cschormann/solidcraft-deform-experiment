//! Inflate (`solid.inflate`; deform fork): its window, its preview, its edit.

use serde_json::json;
use solidcraft_engine::doc::FeatureKind;

use crate::dialogs::{self, Kind};
use crate::scenario::Harness;

fn sketched() -> Harness {
    let mut h = Harness::new();
    h.app.run("sketch.create", json!({"plane": "XY", "name": "Outline"})).unwrap();
    h.app.run("sketch.rectangle.two_point", json!({"p0": [0, 0], "p1": [40, 30]})).unwrap();
    h.app.run("sketch.finish", json!({})).unwrap();
    h
}

/// What the window's OK runs.
fn ok(h: &mut Harness) {
    let d = h.app.dialog.take().unwrap();
    for (command, params) in dialogs::apply_commands(&h.app, &d).unwrap() {
        h.app.run(&command, params).unwrap_or_else(|e| panic!("{command}: {e}"));
    }
}

fn height_of(h: &Harness) -> f64 {
    let st = h.app.session.model.state();
    let b = st.bodies[0].body.exact_bounds().unwrap();
    b.max.z - b.min.z
}

#[test]
fn inflate_takes_the_profile_previews_and_makes_the_pillow() {
    let mut h = sketched();
    h.step(&json!({"start": "solid.inflate"})).unwrap();
    let d = h.app.dialog.as_ref().unwrap();
    assert_eq!(d.inputs[0].items.len(), 1, "the only profile is taken");
    let cmds = dialogs::preview_commands(&h.app, d).unwrap();
    assert_eq!(cmds[0].1["tolerance"], json!("0.1 mm"), "the preview is coarser");
    ok(&mut h);
    let f = h.app.session.doc.features.last().unwrap().clone();
    let FeatureKind::Inflate { both_sides: true, tolerance, .. } = &f.kind else { panic!("{:?}", f.kind) };
    assert!(tolerance.starts_with("0.02"), "{tolerance}");
    assert!((height_of(&h) - 12.0).abs() < 0.05, "{}", height_of(&h));

    // Edited: the values come back, and a changed one takes effect.
    h.app.dialog = dialogs::for_feature(&h.app, f.id, None);
    let Kind::Inflate { height, both_sides, middle, rounding, .. } = &mut h.app.dialog.as_mut().unwrap().kind else { panic!("inflate") };
    assert!(height.starts_with('6'), "{height}");
    *height = "-4 mm".into();
    *both_sides = Some(false);
    *middle = "2 mm".into();
    *rounding = "1".into();
    ok(&mut h);
    assert!((height_of(&h) - 6.0).abs() < 0.05, "{}", height_of(&h));
    let b = h.app.session.model.state().bodies[0].body.exact_bounds().unwrap();
    assert!(b.min.z < -4.9 && b.max.z < 1.05, "the pillow is under the plane: {b:?}");
}

/// A pillow on a box's face joins the box, and later features go on working.
#[test]
fn inflate_on_a_face_joins_its_body() {
    let mut h = Harness::new();
    h.app.run("solid.box", json!({"length": 40, "width": 30, "height": 10, "body_name": "Base"})).unwrap();
    let st = h.app.session.model.state();
    let b = st.bodies[0].body.exact_bounds().unwrap();
    let top = b.center() + cad_values::Vec3::new(0.0, 0.0, 5.0);
    let r = h.app.run(
        "solid.inflate",
        json!({"face": [top.x, top.y, top.z], "height": 5, "both_sides": false, "roundness": 0.7, "operation": "join"}),
    );
    r.unwrap();
    let st = h.app.session.model.state();
    assert_eq!(st.bodies.len(), 1);
    assert!((height_of(&h) - 15.0).abs() < 0.05, "{}", height_of(&h));
    let volume = |h: &Harness| solidcraft_engine::kernel::measure(&h.app.session.model.state().bodies[0].body).unwrap().volume;
    let before = volume(&h);
    assert!(before > 12000.0, "{before}");
    h.app.run("solid.cylinder", json!({"base": [top.x, top.y, -1], "radius": 3, "height": 40, "operation": "cut"})).unwrap();
    let lost = before - volume(&h);
    assert!(lost > std::f64::consts::PI * 9.0 * 14.0 && lost < std::f64::consts::PI * 9.0 * 15.0, "{lost}");
}

/// On a body's face the back starts flat; a sketch's profile starts with both sides.
#[test]
fn a_face_starts_with_a_flat_back() {
    let mut h = Harness::new();
    h.app.run("solid.box", json!({"corner": [0, 0, 0], "length": 40, "width": 30, "height": 10, "body_name": "Base"})).unwrap();
    h.step(&json!({"start": "solid.inflate"})).unwrap();
    assert!(dialogs::inflates_both(h.app.dialog.as_ref().unwrap()));
    let point = cad_values::Vec3::new(20.0, 15.0, 10.0);
    let body = h.app.session.model.state().bodies[0].name.to_string();
    let d = h.app.dialog.as_mut().unwrap();
    d.inputs[0].items = vec![solidcraft_engine::Sel::Face { body, index: 0, point }];
    let d = h.app.dialog.as_ref().unwrap();
    assert_eq!(dialogs::apply_commands(&h.app, d).unwrap()[0].1["both_sides"], json!(false));
}
