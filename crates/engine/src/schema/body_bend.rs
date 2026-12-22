//! Contract for `body.bend` in `cmd/body_bend.rs`. It returns `add_feature`'s reply, a
//! [`super::features::FeatureResult`].

use schemars::JsonSchema;
use serde::Deserialize;

use super::types::{AngleExpr, BendNeutral, LengthExpr, RevolveAxis, StringList};

/// A bend set round the bodies themselves: a centre line runs along `direction` through the middle
/// of their box, worked out again whenever they change.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct BendRingParams {
    /// The centre line's direction, as `axis` takes one (only its direction counts). Left out: the
    /// longest side of the bodies' box as it is now, kept as X, Y or Z.
    #[serde(default)]
    pub direction: Option<RevolveAxis>,
    /// Where the body stays put, along the centre line from the bodies' middle (length, default 0).
    #[serde(default)]
    pub position: Option<LengthExpr>,
    /// The bend axis's distance from the centre line. Left out: the bodies' length along it now.
    #[serde(default)]
    pub distance: Option<LengthExpr>,
    /// The neutral plane's distance from the centre line, towards the axis (length, default 0).
    /// The bend radius is `distance` less this.
    #[serde(default)]
    pub offset: Option<LengthExpr>,
    /// Which side of the centre line the axis is on (angle round it, default 0).
    #[serde(default)]
    pub turn: Option<AngleExpr>,
}

/// Bend bodies round an axis line, keeping lengths on a neutral plane parallel to it. The radius
/// is the axis's distance from the neutral plane, and the bend goes towards the axis. Give either
/// `axis` and `neutral`, or `ring`.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct BendBodyParams {
    /// The solid or sheet bodies to bend, by name.
    pub bodies: StringList,
    /// The bend axis line: X, Y or Z, a construction axis by name, `{origin, dir}`, an edge
    /// (`{edge: [x, y, z]}`, straight or round), a cylinder, cone or torus face
    /// (`{face: [x, y, z]}`), or a curve of a sketch (`{curve, sketch}`: a circle or arc gives
    /// its axis, its radius unused; a line gives itself).
    #[serde(default)]
    pub axis: Option<RevolveAxis>,
    /// The neutral plane, whose lengths are kept; it must be parallel to the axis: an origin
    /// plane, a construction plane, an explicit plane, a picked planar face (`{face: [x, y, z]}`),
    /// or a line of a sketch (`{curve, sketch}`: the plane through it along the axis).
    #[serde(default)]
    pub neutral: Option<BendNeutral>,
    /// The bend set round the bodies instead of by an axis and a plane.
    #[serde(default)]
    pub ring: Option<BendRingParams>,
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
