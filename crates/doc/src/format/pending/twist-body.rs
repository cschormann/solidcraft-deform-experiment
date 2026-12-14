//! `FeatureKind::TwistBody` (`body.twist`): twists bodies about an axis, the turn growing evenly
//! from a start point along the axis over a length. It saves the bodies, the axis, the start
//! (a distance along the axis from its origin), the length, the end's angle and the refitting
//! tolerance.
//!
//! Older designs do not contain `TwistBody` features and open unchanged. The last release opens a
//! design carrying `TwistBody` with a newer-format warning, reads what it knows, and preserves the
//! unknown feature record on save (`crates/doc/src/newer_file.rs`).
