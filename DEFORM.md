# SolidCraft deform fork: prototype notes

A local SolidCraft fork for prototyping deform features with real UI: programmed deformations
(twist, taper, bend, shear over a range) and lattice/curve-guide deformations, on our modified
kernel, with our maps and jamnut's side by side.

Experimental only, never to be released: see the notice at the top of README.md. The source is
public for collaborators at cschormann/solidcraft-deform-experiment (a GitHub fork of tangency-labs/solidcraft);
`upstream`, `jamnut` and `kernel` stay fetch-only (each push URL is `DISABLED`). Builds are for
development, testing and learning; a modified build must not be distributed under the SolidCraft
name without the maintainers' permission (LICENSE-BRAND §3c), so no builds or releases are
published.

[DEFORM-sketch-attachment.md](DEFORM-sketch-attachment.md) compares jamnut's fix for sketches on
deformed faces with ours (his is the one in this branch).

The kernel is the copy in `solidcore/` (SolidCraft's own subtree), not a link to
cschormann/solidcore: its deform files are the same as `kernel/lattice-deform` at `4075c544da`
(see the table below).

## What branch `deform` holds

| Layer | From |
|---|---|
| SolidCraft | `upstream/main` (tangency-labs/solidcraft) at `aedad533f4`, 2026-12-20 |
| jamnut's features and maps | `jamnut/taper` at `0580e89628` (contains `bend-twist`): Twist Body, Bend Body, Taper Body (`body.twist`, `body.bend`, `body.taper`), his twist, bend and taper maps, `Law`, and the SpaceMap hooks (pieces, exact images) in `solidcore-deform` |
| Our kernel changes | `kernel/lattice-deform` (cschormann/solidcore) at `4075c544da`: `deform.rs`, `deform/brep.rs`, `deform/surface_map.rs` copied (upstream has not touched them apart from jamnut's code, which they already contain); `solidcore-kernel/.../brep/mirror.rs` merged three ways |
| jamnut's bend limits | The kernel files of `b9929847a3`, `11e24f4a83` and `1fe42e93b2` from `jamnut/deform` (`deform/bend_map.rs`, `solidcore-ops/src/bend.rs` and its tests), without the naming of failed faces that branch has |
| Our maps | `solidcore/crates/solidcore-lattice` (library name `lattice_deform`): the lattice (cage) map from brep-deform-prototype's `lattice-deform` crate at `8bec9bd` (its programmed map, `ProcMap` and `ExactThenLattice` in `exact.rs`, was never used here and stays in that repository), with `basis`, `displacement` and `resampled` added for Curve/Lattice Deform |

Remotes: `upstream` (tangency-labs/solidcraft), `jamnut` (jamnut/solidcraft), `kernel`
(cschormann/solidcore, our kernel fork). To take newer work: `git fetch upstream jamnut`, then
merge `upstream/main` or `jamnut/<branch>` into `deform`.

In SolidCraft the kernel is developed in `solidcore/`; tangency-labs/solidcore is a mirror of it.
Our kernel fork branched from that mirror, so kernel commits move between the two with paths
prefixed by `solidcore/` (`git cherry-pick -Xsubtree=solidcore`, or by file as above).

## Build and run

The workspace pins Rust 1.99.1 (`rust-toolchain.toml`); with Homebrew's rustup:
`export PATH=/opt/homebrew/opt/rustup/bin:$PATH`.

- Kernel side: `cd solidcore && cargo test --release -p solidcore-lattice -p solidcore-deform`
- App, while iterating: `cargo build --profile profiling -p solidcraft`, then
  `target/profiling/solidcraft` (release speed without thin LTO, incremental: an edit rebuilds in
  seconds to a couple of minutes instead of 15+). The first build in a profile is a full one.
- Before every commit: `scripts/check-fork.sh`, formatting and Clippy with CI's own settings in both
  workspaces at once (`quick`: only the crates we have changed). Any finding stops a PR in CI. Index
  through `.get()`, iterators or slice patterns; where a numeric loop is clearer with `[i]`, allow
  `clippy::indexing_slicing` on that function alone, with why the index is in range, as the
  kernel's own code does. `sin`, `powi` and the like come from `cad_geom::det`.
- Tests, while iterating: the default dev profile, filtered to what changed, e.g.
  `cargo test -p solidcraft-ui-egui --lib deform_body`. Not `--release`, and not the whole
  ~11,700-test `ui-egui` suite per change: this fork is experimental and never released, so it is
  tuned for quick UI iteration.

Checked on 2026-12-20: the kernel tests pass (`solidcore-deform` 41, `solidcore-lattice` 18), the
app and CLI build (release, 17 minutes from clean), and jamnut's three features run on this
kernel from a CLI script (`target/release/solidcraft-cli eval script.json`, a script being
`{"commands":[{"command":"body.twist","params":{...}}]}`) on a 20×20×40 box: twist over z
10…30 by 90° gives 16000.055 mm³ (the testbed's figure for his twist), taper to 0.5 over 40 mm
9333.333 (exactly 400·40·(1 + 0.5 + 0.25)/3), bend at R 25.5 with the box on the axis side
9725.49 (16000·(1 − 10/25.5)).

## A feature to copy: T-spline Surface

Commit `424797673d` (upstream, 2026-12-15) adds T-spline Surface through every layer in one
change, and its canvas editor is close to what the lattice feature needs:

- Dialog: `crates/ui-egui/src/dialogs_tspline.rs` (84 lines): the form's values as strings (so
  expressions work), `open(id)` giving the dialog's `Kind` and its picks, and the form turned
  into `(command, params)`. Around it: a `Kind` variant in `dialogs.rs`, the `Kind` → command line
  in `dialogs_dense.rs`, `tool_definitions.rs`, the timeline icon in `timeline.rs`, an Edit entry
  in `context_menu.rs`, `command_help.rs`.
- Toolbar: the engine command's `CommandSpec::new(..).begins_edit().at("SURFACE", "CREATE").icon(..)`,
  the ribbon sections in `crates/ui-egui/src/workspace.rs` (documented in `docs/ribbon-layout.md`),
  the icon in `crates/look/icons/design/svg/model/` with its line in `aliases.toml`, strings in
  `assets/locales/pending/`.
- Canvas editing: `crates/ui-egui/src/tspline_edit.rs`: the cage drawn over the sheet, hover,
  click, Shift/Ctrl-click and box picks, the triad on the picks, one undoable command per drag
  (`surface.tspline.move_points`), Enter finishes, Escape cancels.
- Document, evaluation, file format, engine schema and tests, and UI scenarios
  (`tests/scenarios/surface_tspline_*.json`).

jamnut's Twist Body has the engine and document halves already; giving it the `ui-egui` half
(dialog, toolbar button, handles after `loft_handles.rs`) is a small first step that proves the
route.

## Where a deform feature goes

The layers one feature crosses, following jamnut's Twist Body (CONTRIBUTING.md: kernel operations
in `solidcore/`; features reach the kernel only through the router):

| Layer | Twist Body's piece | Ours to add |
|---|---|---|
| Kernel maps | `solidcore-deform/src/deform/twist_map.rs` | `solidcore-lattice` (there) |
| Kernel operation | `solidcore-ops` `twist::twist_body(record, options, contract)` | `solidcore-ops` entry points for the programmed map and the lattice: split at the range planes, `exact_deform` / `lattice_deform`, certified |
| Adapter | `crates/kernel-solidcore/src/surfaces.rs`, `services.rs` | the same, for ours |
| Router | `crates/kernel/src/surface_ops.rs` `twist_body` (cancellable, `held_kernel::reran`) | the same |
| Document | `FeatureKind::TwistBody` in `crates/doc/src/document.rs`; evaluation in `eval_surface.rs`; file format in `format/pending/twist-body.rs`; params in `params.rs`; profile law in `expr/twist_law.rs` | `FeatureKind`s for the two features; their stored values (ops, range, profile; lattice box, counts, displacements, guides) |
| Engine command | `crates/engine/src/cmd/body_twist.rs`, schema `schema/body_twist.rs`, registered in `cmd/mod.rs` | two commands |
| Locales | `assets/locales/pending/twist-body.json` | the same |
| App dialog and handles | none: jamnut's three features have no dialog, toolbar entry or handles in the app yet (only the command console and MCP) | `crates/ui-egui`: a dialog per feature and its canvas handles |

Patterns in `crates/ui-egui/src` to follow for the handles:

- `loft_handles.rs`: handles that the engine places (`Session::loft_handles`), dragged on screen,
  written back into the dialog's values, reverted with a reason when the preview refuses. The
  model for the range's start and end, the axis and the "stays put" position.
- `gizmo.rs`: the move/rotate triad (arrows, plane squares, rings, ball; snapping; change since
  the drag began). The model for moving lattice points and their selection.
- `drag_extrude.rs`, `joint_handles.rs`, `insert_handles.rs`: smaller single-value drags.
- `dialogs.rs` with `dialog_descriptor.rs`: the dialogs themselves; `dialog_drag_undo.rs`: undo of
  handle drags.

## The dialogs of Twist, Taper and Bend Body

- **Fast preview** (`deform_preview.rs`): while the values change, the bodies' display mesh is
  deformed with the kernel's formula in the same frame. The exact solid is built once they have stood
  still for 200 ms, and takes its place. A bend the kernel refuses keeps the fast preview, with
  the reason in the dialog. It is only drawn in a component at the identity placement; elsewhere
  the exact preview comes alone.
- **Interactive** (the default): Bend is set by its neutral plane, through the bodies' middle along
  the picked direction, else their longest side, facing the way they are thinnest (both settled when
  the bend is made). The amount is an *angle* from one end of the bodies' box along the plane to the
  other: 0 is flat (the feature then leaves the bodies as they are) and below zero is the other way. A
  new bend starts at 10°, so that the dot shows what it does. *Set bend by* makes it the *radius*
  instead, which is what is stored then: the angle keeps the ends' directions when the bodies grow,
  the radius keeps the curve.
- The dot on the end of the plane's bent middle line follows the arc that end takes. The line from the
  plane's point to that end always lies at half the end's turn, so the pointer's direction from there
  gives the turn, past 180° too (`turn_at`). It stops at 355° (the kernel refuses a full turn) and
  2 % short of where the axis would meet the material (`most_turn`).
- *Start inset* and *End inset* (`BendBody::range`) bend only a part of the bodies, by jamnut's kernel
  limits (`BendMap::limited`): past them the bodies run on straight. Both are measured from the ends of
  the bodies' box along the plane, as Twist's and Taper's are, in both modes; jamnut's `body.bend`
  takes picked references instead (`first_limit`, `second_limit`), which this fork does not have. The
  kernel wants the axis between the limits. In Interactive, where the plane's point may lie outside
  them, `bend_plane` puts the bend's foot on the nearer limit, so the straight part with the point
  stays put; in Explicit the axis is the one picked, and the kernel's refusal shows.
- A small cross on the bent line, square to it, shows where the bend really starts and one where it
  ends; the dot is on the arm across the bodies, the two to opposite sides, the end's away from the
  angle's dot in the view as it stands (`limit_cross`, `BendView::dots_for`). An outline
  of the bodies' box there was tried: on any shape but a bar it does not follow the body, and only
  makes the view busy. A drag tries the places along the line and takes the one whose dot comes
  nearest the pointer (`limit_at`), since the line itself moves with the insets. The angle's dot
  stands a little past the end of the line, so that the end's dot does not cover it when seen along
  the bend axis.
- The plane is drawn round its own point, with a small cross there, not over the bodies' box, so a
  moved origin shows without the gizmo.
- By radius, and in Explicit, the view shows the circle the plane is bent round: the axis in its
  centre, touching the plane at its point. That is jamnut's picture of a bend.
- A click on the plane shows the move gizmo, now with three rings: the arrows stay along the bodies, the
  rings turn with the plane. The three tilts are kept as turns about the bodies' directions
  (`plane_turned`), worked out again from each ring drag (`turned_by`), so one ring can change more
  than one. While the Direction box takes the picks, a click goes through the plane.
- The feature keeps these values (`BendBody::placed`), not the axis and plane they give, and works
  them out from the incoming bodies' exact box at every rebuild (`bend_plane` in `eval_surface.rs`),
  so the bend follows a body that changes. Bends of earlier test builds kept a *ring* round the
  bodies (`BendBody::ring`); they still work, and Edit Feature opens them as a plane by radius. That
  reading can go before any of this is proposed upstream.
- **Explicit**: the axis and the neutral plane are picked, and followed as references.
- **Direction** (all three): the empty box names what is used, *Default (longest: Z)*. A direction picked
  while the axis or plane is tilted takes the tilt away and keeps the point (`follow_direction`).
- **Switching modes** (all three): each mode has its own values and picks while the dialog is open.
  Explicit starts from the defaults with nothing picked, and does nothing until it is; either mode
  comes back as it was left. The bodies and the tolerance are for both. OK stores the mode shown and
  nothing of the other (`dialogs_deform_body::switch_mode`). An axis or plane that is stored as
  numbers shows as *Custom Axis* or *A fixed plane* in its box, which can be cleared.

Twist and Taper work the same way:

- **Interactive**: the axis runs through the bodies' middle along the picked direction, else their
  longest side. **Explicit**: the axis is picked, and followed as a reference.
- Interactive, a click on the axis (or opening *Axis*) shows SolidCraft's move gizmo: three arrows move
  the point the axis runs through, and two rings tilt it about that point. The centre ball moves the
  point freely in the plane of the screen, as in Move. On a straight axis the offset along it changes
  only where a tilt will turn. The feature keeps three offsets and two tilts from the bodies' middle and the axis's own direction (`AxisPlacement`, `range.placement`), so a placed
  axis still follows the bodies. A drag stops at the middle and at the bodies' sides and ends; at a side, a
  taper keeps that side straight. Taper's *Scale only along* tilts with the axis.
  The gizmo goes away at a click anywhere else, in the view or on another field of the dialog, and
  when another handle is used; a click in the view that puts it away does nothing more, so the body
  stays picked (`deform_handles::dismiss`). The offsets, tilts and *Reset axis* are in a foldout,
  *Axis*, closed to begin with and called *Axis (moved)* while any is set. Only a click on it opens
  or closes it, and that shows or hides the gizmo too. *Formula* and *Tolerance* are in *Advanced*.
- The dots off the axis sit at a slant, so that in the standard views none hides another: Twist's angle
  is measured from 25° off the first direction, and Taper's size dot sits 25° round its ring. Dots on
  the axis itself still meet when looking along it.
- A handle under a resting pointer shows the name of its field for two seconds, by SolidCraft's own
  tooltip (`brief_tip`), as Loft's points and the placement handles have one.
- Angles are dragged in 5° steps and Taper's size in steps of 0.05, free while the key that frees
  SolidCraft's manipulators is held (Option or Cmd on a Mac; at rest, Cmd hides the preview to pick again): the convention of Revolve, Loft and the Move
  rings, so it stays although a twist far from its axis visibly jumps.
- The dialogs have no help text, as SolidCraft's others have none. Help in the app, such as an (i)
  button with a card, should be agreed with the maintainer first so that all tools do it alike.
  Known limit: the Voronoi part, tilted 10° and twisted 60°, is refused at 0.005 mm and runs at
  0.05 mm, the tolerance limit Bend has too.
- **Kernel fix: a range that cuts faces at a slant.** The faces are split at the range's ends and
  each takes the map of its own part of the twist or taper (`SpaceMap::pieces`). Which part was
  decided on boxes along the body's x, y and z, and the box of a face with a slanted end reaches
  past the cut, where no part agrees with the map: the face was fitted across the crease and
  refused ("surface deformation fit exceeded sample budget", after 35 s on a plain bar). Where the
  axis is at a slant, `surface_piece` in `solidcore-deform` now also has the face's tight box in the
  map's own frame (`framed_copy`, `SpaceMap::piece_frame`), which ends at the cut. The bar takes
  0.3 s. Nothing changes for an axis along x, y or z.
- In both modes the range is given by a *Start inset* and an *End inset*, how far inside the
  bodies' own ends along the axis it starts and ends (`DeformRange`, `body.twist` and
  `body.taper`'s `range`), so it follows the bodies. A feature made with jamnut's `start` and
  `length` still works, and opens in the dialog as the same range in insets.
- The fast preview cuts the mesh at slices square to the axis, and at both ends of the range.

## Curve/Lattice Deform

`body.lattice` (`FeatureKind::LatticeBody`): one cubic lattice round the picked bodies, whose points
are moved in the view. Sketch curves can bend the lattice first.

- **Kernel**: `LatticeMap` in `solidcore-lattice`, used by `solidcore-ops::lattice`. The lattice
  reaches 2 % past the bodies' box, as in the testbed. `LatticeMap::basis` gives the preview its
  weights, `resampled` moves a shape to another number of points.
- **What is saved**: the number of points per direction, the points that are moved (their place and
  by how much in mm) and the tolerance. The box is fitted round the bodies on every rebuild, so the
  lattice follows them; the moves stay in mm.
- **Limits**: a body turned against the component's axes is refused. In a component that is placed
  away from the origin the dialog shows no lattice.
- **Dialog** (`dialogs_lattice.rs`): the sections follow the order things are applied in, first the guide
  curves, then the lattice. The longest side starts with 11 points, the others fewer in
  proportion, at least 4; 16 at most. Undo and Redo are buttons and cover every change, typed ones
  included.
- **View** (`lattice_handles.rs`): the clicks and SolidCraft's own box and lasso pick points; one
  gizmo moves, turns and scales. Ctrl or Cmd toggles points here, so it does not hide the preview.
- **Guide curves** (`guides.rs` in `solidcore-lattice`; dialog and view in `lattice_curves.rs`): open
  sketch curves, straight or curved, saved as references to their sketches with a parent and pivots.
  They carry the lattice's points first, and the points' own moves come on top.
  - The curve is cut into 512 pieces, each with a frame (along, sideways in the sketch plane, up from
    it). A pivot turns the frames past it towards its direction; turns add up in the turned frames,
    like joints, so pivots with different directions combine. Sections stay rigid, and the curve
    keeps its length.
  - A pivot can also twist and taper its part (an experiment). The twist joins the bend's turn in each
    piece's frame. The taper scales the sections before they are turned, along the frame's own axes at
    rest: length, width, height. Scales of several pivots multiply, and an attached curve is scaled
    with its parent's section. Only sliders, no handles.
  - Copy and paste (`lattice_clip.rs`) from the lists or the view; the copy lasts as long as the
    dialog. A direction is measured from the sketch's normal and to the left of the curve, a twist
    round the part's own way out. So the mirror image has the direction and the twist negated;
    Inverse negates the mirror image's turns (bend and twist). Where the other curve is drawn the
    other way round (its far ends are the near ones), or on the same curve, the position is counted
    from the other end and the part moves the other way.
  - Names (`LatticeCurve::name`) are ours: SolidCraft's sketch curves only have ids that start over in
    each sketch. A new curve is called by the next free number and keeps it.
  - Save and Load Curve Deform (`lattice_pose.rs`): a JSON file (`.solidcraft-curves.json`) with the
    pivots per name, hinge widths as shares of the curve. Loaded by name, not by place or parent.
  - A point follows the nearest place on each curve, seen along the sketch's normal. Where several
    are about as near, the lead passes over gradually, within 3 % of the box's diagonal.
  - An attached curve starts at the end nearer to its parent and rides rigidly on the parent's
    section there; its own bend comes first.
  - Pivot values are plain numbers, not expressions. A curl's turn is spread to the end of the curve;
    a hinge's width is cut to what is left of it.
  - Limits: one sketch curve per guide (no chains), no closed curves, no body edges. A tightly curved
    guide folds what lies beyond its centre of curvature, and a hinge narrower than the lattice's
    spacing comes out rounder, since only the lattice's points are carried.
- **Soft selection** (`lattice_soft.rs`), as in the testbed: the points round the picked ones take a
  share of the move, the angle and the scale. The influence is measured in lattice steps or mm at
  rest, and can be kept to the same side or layer. It only matters while dragging: the moves
  themselves are saved. Its settings are not saved and not part of Undo.
- **Saved selections** are kept in the feature (`selections`) and carried to another number of
  points: a side stays a side.
- **Preview** (`lattice_preview.rs`): the display mesh, cut to at most 1/48 of the bodies' diagonal
  and moved by the same cubic map, on every frame. Red is where the lattice turns the material inside
  out; the kernel refuses that. The kernel's shape can take many seconds and is made only on OK or
  with *Update exact shape*.

## Inflate

`solid.inflate` (`FeatureKind::Inflate`) is a feature of its own in MODEL › CREATE, modelled on Revolve.
It follows a Rhino script, PillowInflate, that raised a mesh over the solution of −Δh = 1 (h = 0 on the
outline) as `height * (h / hmax)^roundness`; `hmax` is over all the regions picked.

- **The maths** is `solidcore-inflate`. `outline.rs` has the region's sides and a weight that is 0 on them.
  `Field::solve` finds the membrane as weight times a B-spline (Galerkin, banded Cholesky).
  `Field::fit` fits one cubic B-spline per side. A pillow with roundness 0.5 is upright at its edge, which
  no polynomial in x and y can follow, so the points slide towards the outline (`slide`) and the surface
  is smooth in its own parameters. Two things decide how good it looks: near a corner the slide goes by
  the *ratio* of the distances to the two sides, so it works right into the corner, and the fit follows
  the slopes as well as the points. Outside the outline the surface is smoothed firmly, because the
  display mesh is as fine as the surface's tightest part, used or not.
- **Speed**: the membrane depends on the outline alone, so solved outlines are kept and dragging the
  height only fits again. A hundred cells take about 0.7 s in the preview and 7 s when finished.
- **Sharp tips.** Past an upright edge the surface curls back outside the outline, where it is trimmed away.
  Near a sharp tip its control points doubled back on themselves there, which SMLib refuses ("Bad
  NonMonotonic CPts"), so the preview worked and the solid did not. After each fit those points are found
  (`Patch::folds`) and held straight (`Normal::straighten`), firmer until none is left.
- **The solid** is `kernel-solidcore/src/inflate.rs`: the region is extruded by the middle layer, and
  the caps' planes are replaced by the fitted surfaces in the caps' own (u, v), so the edges, their
  pcurves and the walls stay. Without a wall both sides share one set of edges. Edges carry the
  measured gap as their tolerance.
- **Edge rounding** differs from the script's superellipse: it is the share of the wall that is round,
  and the rest stays an exact wall.
- The script's mesh size and draft mode became a tolerance and a coarser preview (0.1 mm).

## Fillets and other features after a deform

A deform refits the faces it cannot keep exact. The refit used to keep the source's quarter circles,
whose joints are only smooth to the first derivative, and closed faces met only approximately at their
seam. Fillets and chamfers failed at those places. Now (`deform/smooth.rs` and `deform/brep.rs` in
`solidcore-deform`):

- Round faces and edges get an evenly running, smooth spline (within 1e-8 mm) before the deform.
  Those the deform keeps exact are left alone, and so are deforms asked for closer than 1e-5 mm.
- Closed faces and edges are refitted as closed, so the seam is smooth.
- Fits go down to 5e-7 mm while that takes at most 96 samples per direction; beyond that the asked
  tolerance rules, as before.

`SC_DEFORM_SMOOTH=0` turns the first point off, for comparing. The test is
`solidcore-ops/tests/fillet_after_deform.rs`; its ignored test `matrix` prints nine bodies against eight
deforms (`ONLY=<body>` for some of them).

Still refused at times:

- **Bosses that hang over the plate's side**, whose foot is an open arc: often refused. The kernel
  refuses many of these after its own uneven scale too, so part of the cause is outside the deform.
- **A boss centred on the plate's side face after a 20 degree twist**: small fillets and the chamfer
  worked before this change and are refused now. A shell of a partly rounded square boss after a twist
  about X is the other such case found.
- **Shells**: after a bend (`LoopGapUncertified`), of overhanging bosses, and of the app's Sample Plate
  after most deforms (only the 20 degree twist and the lattice worked).
- **Large fillets that run into something else**: on the Sample Plate a fillet at the boss's foot that
  reaches the holes (12 to 14 mm) works on the plain part, but mostly not after a deform. Up to 10 mm
  worked after each of the deforms tried.

## Known issues, for later

Recorded, not being worked on.

Found by hand in the app (build `eab60f7c63`):

- **Cmd is unreliable for freeing a drag; Option works.** Cmd also hides the preview at rest ("Hide
  preview for reselect"), so if it is still held when the drag ends, the deformed shape goes away. It
  has to be let go before the mouse button.
- **Cmd-Z with the dialog open undoes the last step of the History**, not the last change in the
  dialog. The test `cmd_frees_a_dots_drag_and_keeps_the_preview` passes all the same, so it does not
  reproduce what happens in the app. Cause not looked into.

Behaviour that may need cleaning up:

- **Direction left empty** is stored on OK as the longest side at that moment. It was meant to adapt
  when another side becomes the longest.
- **Undo in the dialog**: by the code, typing a value clears the list of drags and picks it can take
  back.
- **Labels** that may confuse a new user: "Even (G0)" (means no easing), "Formula in u" (`u` is not
  explained).
- **Inflate, inward corners**: at a reflex corner (an L, a square hole) the surface is pinched a little
  and lies up to about 0.1 mm off at the default tolerance. Seen when zoomed in.
- **Inflate, rounding a wall's side edge**: a fillet along an edge that runs up into a pillow's corner
  fails in about a third of the cases tried, whatever the radius. Softening the slide at the corner
  makes nearly all of them work, but shows specks at every corner; the look was chosen. Rounding the
  corner in the sketch avoids it.
- **Inflate, both sides on a whole face**: the back half touches the body's walls all along its edge, and
  the booleans mostly fail there; twice of the twelve tried they gave a wrong solid without an error.
  The window and the command start with a flat back on a face, which joins at every tolerance tried.
- **Inflate, icon**: the button shows the placeholder; `inflate` is in the list of requested icons.

- **Twisting or bending an inflated body with an inward corner** (an L) takes over a minute.

Before a pull request, SolidCraft's repository checks (`cargo xtask ...`, run in its CI beside Clippy)
still want, as of 0.71.0:

- `app-geometry`: 44 places where our code outside the kernel computes geometry (mostly
  `eval_surface.rs`, `deform_handles.rs`, `deform_preview.rs`, `inflate.rs`); it belongs in solidcore.
- `assets`: attribution rows for the icons `body_bend`, `body_taper` and `body_twist`.
- `icons`: artwork for the two buttons that still show a placeholder.
- The French and other translations of our texts (two tests in `ui-egui` say which).

## Requested, for later

Recorded, not started: feedback on what is there comes first.

- **Easing sliders**: per end a slider from -100 % to +100 % in place of the G1 choice, with
  "Continuity G2" for the curvature one.
- **Non-circular bend**.
- **Snapping the axis's location to the body**: its edges, corners, planes and so on.
- **Set insets to body size**.
- **Arrows in place of the dots**, showing which way each handle is dragged, as Extrude and Fillet
  have.

- **Open a new Bend, Twist or Taper as it was last used** (jamnut's request). Not decided: which
  variant is being clarified with the collaborators. What SolidCraft does today: *Preferences > Tools >
  Command dialogs > Remember command dialog values* (off by default) brings back the last applied values
  and options of most features until the app closes, picks left out; our deforms are not in its list
  (`rememberable` in `dialogs.rs`; Inflate is). Without it, Fillet keeps its last radius until the app
  closes, and Extrude and Hole have settings of their own that last across restarts. The variants:
  1. Suggested: the modes always come back until the app closes (Interactive or Explicit, Angle or
     Radius); the numbers (angle, radius, scale, continuity, formula, tolerance) only with that
     preference on.
  2. The numbers always come back too, as Fillet's radius does. A large angle or a tight radius from
     the last part then opens on the next one.
  3. Only what that preference does: nothing comes back while it is off.

  In all of them, what belongs to one body stays out: picks, offsets, tilts and the insets.

## The two features (first cut)

1. **Programmed deformations** (Deform Body): a list of twist, taper, bend and shear steps
   applied in order over a range along an axis, with a shared profile (ease at the start and
   end, the section that stays put), held past the range's ends. A prototype switch picks the
   map: ours (`ProcMap`, one chain, faces split at the range planes) or jamnut's (his operations
   one after the other). Handles: the axis line, the range's start and end, the stays-put
   position, and per step its amount (angle, scale, bend angle).
2. **Lattice and curve guides** (Lattice Deform): a lattice box fitted to the bodies, points per
   axis and knots, the moved control points (displacements), soft selection, and guide curves
   (bones, curve guides) that drive the lattice. Handles: the lattice points with the gizmo,
   box select, the guides' pivots.

Open questions: whether jamnut's three features stay as they are beside these two, or the
programmed feature takes them over; how a lattice's displacements are stored so that they
survive a change of the bodies' box; whether the lattice feature may follow a programmed one in
one feature (`ExactThenLattice` does both in one map).
