//! `FeatureKind::TwistBody` (`body.twist`): twists bodies about an axis, the turn growing from a
//! start point along the axis over a length. It saves the bodies, the axis, the start (a
//! distance along the axis from its origin), the length, the end's angle and the refitting
//! tolerance; `continuity`, how smoothly the twist starts and ends (`["g0", "g0"]`, an even
//! twist, is left out); and `formula`, an expression in `u` for how the angle grows instead
//! (left out when there is none).
//!
//! With `range` (`centred`, `start`, `end`) the feature runs from `start` inside the bodies' first
//! end along the axis to `end` inside their last, worked out from the bodies on every evaluation,
//! and its own start and length are zero and unused; when `centred`, `axis` is only the direction
//! of a line through the middle of the bodies' box. `placement` (`offset_1`,
//! `offset_2`, `offset_3`, `tilt_1`, `tilt_2`; left out when there is none) moves that line off the
//! middle, the third offset along itself, and tilts it about the point moved to. A feature without `range` reads as before.
//!
//! Older designs do not contain `TwistBody` features and open unchanged. The last release opens a
//! design carrying `TwistBody` with a newer-format warning, reads what it knows, and preserves the
//! unknown feature record on save (`crates/doc/src/newer_file.rs`).
