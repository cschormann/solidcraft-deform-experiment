//! Contract for `body.twist` in `cmd/body_twist.rs`. It returns `add_feature`'s reply, a
//! [`super::features::FeatureResult`].

use schemars::JsonSchema;
use serde::Deserialize;

use super::types::{AngleExpr, LengthExpr, RevolveAxis, StringList};

/// Twist bodies about an axis, the turn growing evenly over a length.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct TwistBodyParams {
    /// The solid or sheet bodies to twist, by name.
    pub bodies: StringList,
    /// The twist axis, a line: X, Y or Z (through the origin), a construction axis by name,
    /// `{origin?, dir}`, a line of a sketch (`{sketch, curve}`), or a straight edge of the model
    /// (`{edge: [x, y, z]}`). The twist runs along its direction.
    pub axis: RevolveAxis,
    /// Where the twist starts: the distance along the axis from its origin (a sketch line's
    /// first point; default `0 mm`).
    #[serde(default)]
    pub start: Option<LengthExpr>,
    /// How far along the axis the twist runs.
    pub length: LengthExpr,
    /// The angle the end turns by, right-handed about the axis; past the end the body turns
    /// rigidly by it.
    pub angle: AngleExpr,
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
