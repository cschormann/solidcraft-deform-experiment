//! Contract for `body.bend` in `cmd/body_bend.rs`. It returns `add_feature`'s reply, a
//! [`super::features::FeatureResult`].

use schemars::JsonSchema;
use serde::Deserialize;

use super::types::{BendNeutral, LengthExpr, RevolveAxis, StringList};

/// Bend bodies round an axis line, keeping lengths on a neutral plane parallel to it. The radius
/// is the axis's distance from the neutral plane, and the bend goes towards the axis.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct BendBodyParams {
    /// The solid or sheet bodies to bend, by name.
    pub bodies: StringList,
    /// The bend axis line: X, Y or Z, a construction axis by name, `{origin, dir}`, an edge
    /// (`{edge: [x, y, z]}`, straight or round), a cylinder, cone or torus face
    /// (`{face: [x, y, z]}`), or a curve of a sketch (`{curve, sketch}`: a circle or arc gives
    /// its axis, its radius unused; a line gives itself).
    pub axis: RevolveAxis,
    /// The neutral plane, whose lengths are kept; it must be parallel to the axis: an origin
    /// plane, a construction plane, an explicit plane, a picked planar face (`{face: [x, y, z]}`),
    /// or a line of a sketch (`{curve, sketch}`: the plane through it along the axis).
    pub neutral: BendNeutral,
    /// Refitting tolerance (length, default `0.005 mm`).
    #[serde(default)]
    pub tolerance: Option<LengthExpr>,
    /// The feature's name in the timeline.
    #[serde(default)]
    pub name: Option<String>,
    /// Bodies taking part, recorded on the feature.
    #[serde(default)]
    pub participants: Option<StringList>,
}
