//! Contract for `body.taper` in `cmd/body_taper.rs`. It returns `add_feature`'s reply, a
//! [`super::features::FeatureResult`].

use schemars::JsonSchema;
use serde::Deserialize;

use super::body_twist::{DeformRangeParams, TwistEnd};
use super::types::{GeoRefParam, LengthExpr, NumberExpr, RevolveAxis, StringList};

/// Taper bodies along an axis, each slice square to it scaled about it by a factor changing
/// from 1 to `scale` over a length: evenly, eased at either end, or as a formula in `u` says.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct TaperBodyParams {
    /// The solid or sheet bodies to taper, by name.
    pub bodies: StringList,
    /// The taper axis, a line: X, Y or Z (through the origin), a construction axis by name,
    /// `{origin?, dir}`, a line of a sketch (`{sketch, curve}`), or a straight edge of the model
    /// (`{edge: [x, y, z]}`). The taper runs along its direction.
    ///
    /// Required unless `range` is given.
    #[serde(default)]
    pub axis: Option<RevolveAxis>,
    /// Where the taper starts: the distance along the axis from its origin (a sketch line's
    /// first point; default `0 mm`).
    #[serde(default)]
    pub start: Option<LengthExpr>,
    /// How far along the axis the taper runs. Required unless `range` is given.
    #[serde(default)]
    pub length: Option<LengthExpr>,
    /// The range measured from the bodies' own ends, instead of `start` and `length`: the taper
    /// then follows the bodies when they change.
    #[serde(default)]
    pub range: Option<DeformRangeParams>,
    /// Where the taper starts instead of the bodies' first end, with `range` and without its
    /// `start`: a flat face or plane square to the axis, a line in such a plane, or a point it
    /// goes through. A start past the end tapers the other way along the axis.
    #[serde(default)]
    pub first_limit: Option<GeoRefParam>,
    /// Where it ends instead of the bodies' last end, as `first_limit`, without `range.end`.
    #[serde(default)]
    pub second_limit: Option<GeoRefParam>,
    /// The end slice's size as a ratio of the start slice's, above zero: `0.5` is half size,
    /// `1.5` half again. Past the end the body stays scaled by it. Required unless `fit` is given.
    #[serde(default)]
    pub scale: Option<NumberExpr>,
    /// Instead of `scale`, geometry the end is scaled to the size of: a flat face, an edge or a
    /// sketch curve (one that bounds a closed profile stands for the whole profile). The bodies
    /// come to just cover it across the axis, wherever along the axis it is.
    #[serde(default)]
    pub fit: Option<GeoRefParam>,
    /// The end's scale the other way across the axis; `scale` or `fit` is then for `direction`
    /// alone (left out: Y for an axis along X, Z for Y, X for Z).
    #[serde(default)]
    pub scale_across: Option<NumberExpr>,
    /// Instead of `scale_across`, geometry the end is scaled to the size of that way, as `fit`.
    #[serde(default)]
    pub fit_across: Option<GeoRefParam>,
    /// For a wedge, the one way across the axis to scale: an axis in any of the forms `axis`
    /// takes, whose direction is square to `axis`. Left out, both ways are scaled. With
    /// `scale_across` or `fit_across`, the way `scale` or `fit` is for.
    #[serde(default)]
    pub direction: Option<RevolveAxis>,
    /// Refitting tolerance (length, default `0.005 mm`).
    #[serde(default)]
    pub tolerance: Option<LengthExpr>,
    /// How smoothly the taper starts: `g0` (position: an even taper, with a crease; the
    /// default), `g1` (tangent) or `g2` (curvature). Set aside by `formula`.
    #[serde(default)]
    pub start_continuity: Option<TwistEnd>,
    /// How smoothly the taper ends, as `start_continuity`.
    #[serde(default)]
    pub end_continuity: Option<TwistEnd>,
    /// How the scale changes instead, as an expression in `u` (0 where the taper starts, 1
    /// where it ends) giving the share of the change from 1 to `scale` made there: `u` is the
    /// even taper. It may read parameters; only smooth functions may take `u` (sin, cos, tan,
    /// exp, ln, log, sqrt, sinh, cosh, tanh, atan, asinh, pow and `^`), and a bare number in
    /// sin, cos or tan is in degrees.
    #[serde(default)]
    pub formula: Option<String>,
    /// Bodies carried along without being deformed (Rigid): each a body's name, or `{body,
    /// anchor?}`. Each is moved and turned as the deformation moves and turns space at its anchor
    /// (a frame as Align's `from_frame` takes one; default its centre of mass), keeping its shape
    /// and size. A body is either in `bodies` or here, never both.
    #[serde(default)]
    pub rigid: Option<Vec<super::align::RigidBodyParam>>,
    /// The feature's name in the timeline.
    #[serde(default)]
    pub name: Option<String>,
    /// Bodies taking part, recorded on the feature.
    #[serde(default)]
    pub participants: Option<StringList>,
}
