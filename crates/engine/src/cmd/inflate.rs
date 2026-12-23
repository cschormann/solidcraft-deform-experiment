//! `solid.inflate` (deform fork): sketch profiles, or planar faces, blown up into pillows, an
//! organic extrude.

use serde_json::{Value, json};
use solidcraft_doc::{BodyName, Expr, FeatureKind, Operation, ProfileSel, SketchId, expr::Kind};

use super::CommandSpec;
use super::features::{add_feature, cut_scope, face_join_targets, feature_sketch, fixed_param, operation, profiles_or_default};
use crate::params::{bad, bool_, str_, string_list, vec3};
use crate::schema::features::{FeatureResult, InflateParams};
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const CONTRACT: TypedContract<InflateParams> = TypedContract::new();

pub static COMMANDS: &[CommandSpec] = &[CommandSpec::new("solid.inflate", "Inflate", crate::checked!("solid.inflate", inflate))
    .begins_edit()
    .at("MODEL", "CREATE")
    .icon("inflate")
    .contract(&CONTRACT)
    .output(output_schema_for::<FeatureResult>)
    .params("height: length or expr (the largest pillow's height over the sketch plane or middle layer, below 0 on the plane's other side); roundness?: number (default 0.5: upright at the edge and round as an ellipse; 1 soft as a membrane; less than 0.5 flatter on top; 0.1 to 2); both_sides?: bool (default true, on a body's face false; false leaves the back flat); middle?: length or expr (default 0: a layer of this thickness between the sides, half on each side of the plane); rounding?: 0 to 1 (default 0: the share of that layer's edge that is rounded, 1 all of it); round_back?: bool (default true: a flat back's edge is rounded too); sketch?, profiles? (as solid.extrude's), or face: [x,y,z] with face_body?; operation?: new|join|cut|intersect; targets?, target_features?, participants?, body_name?, name?; tolerance?: length or expr (default 0.02 mm)")];

fn inflate(s: &mut Session, p: &Value) -> Result<Value> {
    super::extrude_component::construct(s, p, "solid.inflate", body)
}

fn body(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "solid.inflate";
    // A planar body face is taken as a profile, its edges projected into a sketch on it.
    let (sketch, face_profile, face_body) = match p.get("face").and_then(vec3) {
        Some(at) => {
            let (id, inside, body) = super::face::sketch_of_face(s, at, cmd, str_(p, "face_body"), fixed_param(p, cmd)?)?;
            s.active_sketch = None;
            s.sketching_view = None;
            (id, Some(ProfileSel::Points { points: vec![inside] }), Some(body))
        }
        None => (feature_sketch(s, p, cmd)?, None, None),
    };
    let profiles = match face_profile {
        Some(f) => f,
        None => profiles_or_default(s, p, sketch, cmd)?,
    };
    let value = |s: &Session, key: &str, default: Option<&str>, kind: Kind| -> Result<Expr> {
        let e = super::features::optional_expr(p, key, cmd)?
            .or_else(|| default.map(Expr::from))
            .ok_or_else(|| bad(cmd, format!("`{key}` is needed")))?;
        super::features::check_expr(s, &e, kind, cmd, key)?;
        Ok(e)
    };
    let height = value(s, "height", None, Kind::Length)?;
    let roundness = value(s, "roundness", Some("0.5"), Kind::Unitless)?;
    let middle = value(s, "middle", Some("0 mm"), Kind::Length)?;
    let rounding = value(s, "rounding", Some("0"), Kind::Unitless)?;
    let tolerance = value(s, "tolerance", Some("0.02 mm"), Kind::Length)?;
    let operation = operation(p, cmd)?;
    let mut targets = face_join_targets(s, p, operation, &[sketch], cmd)?;
    let target_features = super::features::feature_body_refs(s, p, "target_features", cmd)?;
    if targets.is_empty() && target_features.is_empty() && operation == Operation::Join && string_list(cmd, p, "participants")?.is_empty() {
        targets.extend(face_body.clone().map(BodyName));
    }
    // On a body's face the back half would lie inside the body, along its walls.
    let on_face = face_body.is_some();
    let mut p = std::borrow::Cow::Borrowed(p);
    if target_features.is_empty()
        && let Some(parts) = cut_scope(s, &p, operation, sketch, face_body, cmd)?
    {
        p.to_mut()["participants"] = json!(parts);
    }
    let kind = FeatureKind::Inflate {
        sketch: SketchId(sketch),
        profiles,
        height,
        roundness,
        both_sides: bool_(&p, "both_sides").unwrap_or(!on_face),
        middle,
        rounding,
        round_back: bool_(&p, "round_back").unwrap_or(true),
        tolerance,
        operation,
        targets,
        target_features,
    };
    add_feature(s, &p, kind)
}
