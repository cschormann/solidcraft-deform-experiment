//! Contract for `body.twist` in `cmd/body_twist.rs`. It returns `add_feature`'s reply, a
//! [`super::features::FeatureResult`].

use schemars::JsonSchema;
use serde::Deserialize;

use super::types::{AngleExpr, LengthExpr, RevolveAxis, StringList};

/// Twist bodies about an axis, the turn growing over a length: evenly, eased at either end, or
/// as a formula in `u` says.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct TwistBodyParams {
    /// The solid or sheet bodies to twist, by name.
    pub bodies: StringList,
    /// The twist axis, a line: X, Y or Z (through the origin), a construction axis by name,
    /// `{origin?, dir}`, a line of a sketch (`{sketch, curve}`), or a straight edge of the model
    /// (`{edge: [x, y, z]}`). The twist runs along its direction.
    ///
    /// Required unless `range` is given.
    #[serde(default)]
    pub axis: Option<RevolveAxis>,
    /// Where the twist starts: the distance along the axis from its origin (a sketch line's
    /// first point; default `0 mm`).
    #[serde(default)]
    pub start: Option<LengthExpr>,
    /// How far along the axis the twist runs. Required unless `range` is given.
    #[serde(default)]
    pub length: Option<LengthExpr>,
    /// The range measured from the bodies' own ends, instead of `start` and `length`: the twist
    /// then follows the bodies when they change.
    #[serde(default)]
    pub range: Option<DeformRangeParams>,
    /// The angle the end turns by, right-handed about the axis; past the end the body turns
    /// rigidly by it.
    pub angle: AngleExpr,
    /// Refitting tolerance (length, default `0.005 mm`).
    #[serde(default)]
    pub tolerance: Option<LengthExpr>,
    /// How smoothly the twist starts: `g0` (position: an even twist, with a crease; the
    /// default), `g1` (tangent: it grows from nothing) or `g2` (curvature). Set aside by `formula`.
    #[serde(default)]
    pub start_continuity: Option<TwistEnd>,
    /// How smoothly the twist ends, as `start_continuity`.
    #[serde(default)]
    pub end_continuity: Option<TwistEnd>,
    /// How the angle grows instead, as an expression in `u` (0 where the twist starts, 1 where it
    /// ends) giving the share of `angle` turned there: `u` is the even twist, `(2*u - 1)^3` a
    /// cuff whose middle holds still and whose ends turn opposite ways. It may read parameters;
    /// only smooth functions may take `u` (sin, cos, tan, exp, ln, log, sqrt, sinh, cosh, tanh,
    /// atan, asinh, pow and `^`), and a bare number in sin, cos or tan is in degrees.
    #[serde(default)]
    pub formula: Option<String>,
    /// The feature's name in the timeline.
    #[serde(default)]
    pub name: Option<String>,
    /// Bodies taking part, recorded on the feature.
    #[serde(default)]
    pub participants: Option<StringList>,
}

/// The part of the bodies a twist or taper runs over, from their own ends along the axis.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct DeformRangeParams {
    /// Instead of `axis`: the direction of an axis through the middle of the bodies' box, in any of
    /// the forms `axis` takes. With neither, the longest side of the box when the feature is made.
    #[serde(default)]
    pub direction: Option<RevolveAxis>,
    /// How far inside the bodies' first end it starts (default `0 mm`); below zero, before it.
    #[serde(default)]
    pub start: Option<LengthExpr>,
    /// How far inside the bodies' last end it ends (default `0 mm`); below zero, past it.
    #[serde(default)]
    pub end: Option<LengthExpr>,
    /// Moves and tilts the axis through the middle, which it then keeps to when the bodies change.
    /// Not with `axis`.
    #[serde(default)]
    pub placement: Option<AxisPlacementParams>,
}

/// An axis moved off the middle of the bodies' box and tilted, by the two directions square to it:
/// for an axis along X they are Y and Z, along Y they are Z and X, along Z they are X and Y.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct AxisPlacementParams {
    /// How far the axis lies from the middle along the first direction (default `0 mm`).
    #[serde(default)]
    pub offset_1: Option<LengthExpr>,
    /// How far along the second (default `0 mm`).
    #[serde(default)]
    pub offset_2: Option<LengthExpr>,
    /// How far along the axis's own direction (default `0 mm`): the point the axis tilts about.
    #[serde(default)]
    pub offset_3: Option<LengthExpr>,
    /// Its turn about the first direction, right-handed (default 0).
    #[serde(default)]
    pub tilt_1: Option<AngleExpr>,
    /// Its turn about the second, made before the first (default 0).
    #[serde(default)]
    pub tilt_2: Option<AngleExpr>,
}

/// How smoothly a twist starts or ends.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(rename_all = "lowercase")]
pub enum TwistEnd {
    /// Position: the twist starts at its full rate, with a crease.
    G0,
    /// Tangent: the twist grows from nothing.
    G1,
    /// Curvature: the twist grows from nothing at no rate either.
    G2,
}
