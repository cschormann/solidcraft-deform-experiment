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

/// One moved point of the lattice.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct LatticeMoveParams {
    /// Its place along X, Y and Z, counted from 0.
    pub at: [u32; 3],
    /// By how much it is moved, in millimetres.
    pub by: [f64; 3],
}
