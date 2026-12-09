//! Contract for `body.bend` in `cmd/body_bend.rs`. It returns `add_feature`'s reply, a
//! [`super::features::FeatureResult`].

use schemars::JsonSchema;
use serde::Deserialize;

use super::types::{LengthExpr, PlaneOrFace, RevolveAxis, StringList};

/// Bend bodies round an axis, keeping lengths on a neutral plane.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct BendBodyParams {
    /// The solid or sheet bodies to bend, by name.
    pub bodies: StringList,
    /// The neutral plane, whose lengths are kept: an origin plane, a construction plane, an
    /// explicit plane, or a picked planar face (`{face: [x, y, z]}`). The bend goes towards its
    /// normal; the line through its origin along the axis stays put.
    pub plane: PlaneOrFace,
    /// Bend towards the other side of the plane.
    #[serde(default)]
    pub flip: Option<bool>,
    /// The bend axis direction, along the plane: X, Y or Z, a construction axis by name,
    /// `{origin?, dir}`, or a straight edge of the model (`{edge: [x, y, z]}`).
    pub axis: RevolveAxis,
    /// The radius the neutral plane is wrapped to.
    pub radius: LengthExpr,
    /// Refitting tolerance (length, default `0.001 mm`).
    #[serde(default)]
    pub tolerance: Option<LengthExpr>,
    /// The feature's name in the timeline.
    #[serde(default)]
    pub name: Option<String>,
    /// Bodies taking part, recorded on the feature.
    #[serde(default)]
    pub participants: Option<StringList>,
}
