//! Contract for `body.lattice` in `cmd/body_lattice.rs`. It returns `add_feature`'s reply, a
//! [`super::features::FeatureResult`].

use schemars::JsonSchema;
use serde::Deserialize;

use super::types::{LengthExpr, StringList};

/// Deform bodies by moving points of a lattice fitted round them; the bodies follow smoothly.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct LatticeBodyParams {
    /// The solid or sheet bodies to deform, by name: one lattice round all of them.
    pub bodies: StringList,
    /// The lattice's points along X, Y and Z, 4 to 16 each. It is fitted round the bodies' box and
    /// follows it.
    pub counts: [u32; 3],
    /// The points moved from where they rest.
    #[serde(default)]
    pub moves: Vec<LatticeMoveParams>,
    /// Groups of points kept under a name, to pick again later. They do not change the shape.
    #[serde(default)]
    pub selections: Vec<LatticeSelectionParams>,
    /// Refitting tolerance (length, default `0.01 mm`).
    #[serde(default)]
    pub tolerance: Option<LengthExpr>,
    /// The feature's name in the timeline.
    #[serde(default)]
    pub name: Option<String>,
    /// Bodies taking part, recorded on the feature.
    #[serde(default)]
    pub participants: Option<StringList>,
}

/// A named group of the lattice's points.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct LatticeSelectionParams {
    /// Its name, unlike the others'.
    pub name: String,
    /// The points' places along X, Y and Z, counted from 0.
    pub points: Vec<[u32; 3]>,
}

/// One moved point of the lattice.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct LatticeMoveParams {
    /// Its place along X, Y and Z, counted from 0.
    pub at: [u32; 3],
    /// By how much it is moved, in millimetres.
    pub by: [f64; 3],
}
