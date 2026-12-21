# Sketches on deformed faces: your fix and ours, compared

**The problem.** Twist, Taper and Bend Body returned a body with no history, so every face looked new. Placing a sketch on a deformed face failed with "this face can't keep an attachment", and names made after a deform didn't survive a change to it.

We fixed this independently, on the same base (`jamnut/taper` at `0580e89628`):

- **Yours:** [`1a4fbac52c`](https://github.com/jamnut/solidcraft/commit/1a4fbac52c3bc34a6f8bea6b526494626ce88f8b) on `jamnut/deform`.
- **Ours:** [`1200d82090`](https://github.com/cschormann/solidcraft-deform-experiment/commit/1200d82090ebd7ba07e61b7cc90cc4aabe73d107) on `cschormann/solidcraft-deform-experiment` (branch `deform`).

## Short version

Both fixes give the same results on every case we tried. Yours puts the history in the right place and makes no assumptions; ours was a quick fix in the app layer and rests on one. Our fork now uses yours.

## How each works

| | Yours | Ours |
|---|---|---|
| Where the history comes from | Read from the kernel's own face and edge tags (`history::recorded_into`) through the split and the deform: each face is recorded as modified from its operand face, or split from it. | Assumed: if the result has as many faces and edges as the input, each one is the input's face or edge at the same index (`History::identity`). If the counts differ, no history is attached, as before. |
| Splitting at the range ends | Inside `solidcore-ops`, the shared `deformed` routine splits at the map's own cut planes (`TwistMap::cut_planes`) before deforming, and the split goes into the history. | In the app layer (`eval_surface.rs`, `split_at_range`): SolidCraft's `split_faces_where_crossed` cuts at the start and end planes, wherever the body's box reaches past them, before the kernel call. The kernel's own split then finds nothing left to cut, so the face counts match. |
| Lineage in the document | `mb.remade(Traced::step(result, &[&mb.traced()]))` | The same, plus one `Traced::step` per split. |
| Layers touched | `solidcore-ops` (new `deformed.rs` and `*_body_with_history`), the adapter, `doc` | Adapter (`reshaped`) and `doc` only |
| Who else benefits | Every consumer of `solidcore-ops`, with the same pattern as dome and prism | SolidCraft only |

## Test results

We ran the same six tests on both branches: your three, plus three we added to try the edges of each fix.

| Test | Yours | Ours |
|---|---|---|
| `body_twist_faces_keep_their_names_for_sketches` (hole on the twisted top follows a change of angle; sketch on a split side) | pass | pass |
| `body_taper_faces_keep_their_names_for_sketches` (hole on the tapered top follows a change of scale) | pass | pass |
| `body_bend_faces_keep_their_names_for_sketches` (hole on the bent end; the sketch lies on the end's new plane after the radius changes) | pass | pass |
| Twist range moves along the bar (start 0 → 10 → 20 → 5 mm), so the side faces split at other heights and the face count changes; hole on the top | pass | pass |
| Round rod off the twist axis (curved, periodic side face), twisted 180° then 90°; hole on its swung top | pass | pass |
| Round rod bent, hole on the far end, then the radius changes from 30 to 45 mm | pass | pass |

Both pass all six. On the bodies these features produce today, they behave the same.

## Where they differ: ours rests on an assumption

Ours is only right while the deform keeps every face and edge at its input index and never splits anything itself. That holds for `deform_brep` and `bend_brep` today, which is why the tests pass. It can stop holding without warning:

- **A face split inside the deform:** for example, a refit that has to cut a face to meet the tolerance. The counts then differ, so the body silently goes back to having no history, and sketches stop attaching.
- **A reordering with the same counts:** this would be worse. The history would map a face to the wrong face, and a sketch would jump to another face with no error.
- **A failed range split:** if `split_faces_where_crossed` fails, ours carries on without splitting, and the names are lost silently.

Yours avoids all three: it reads what happened instead of assuming it.

Two smaller differences:

- **Where the split planes come from:** ours decides where to split from the body's axis-aligned box, while yours asks the map. They agree here, because a split only cuts the faces a plane crosses, but yours has one source of truth for where the range ends.
- **Duplication:** ours repeats, in the app layer, a split the kernel op already does.

## What we'll do

- **Adopt your fix in our fork:** done in `a13ca58c42`. We took `1a4fbac52c` and dropped our `reshaped` (adapter) and `split_at_range` (doc). Our dialog tests for sketches on deformed faces, including the moving range, now run on your fix.
- **Offer our three extra tests:** moving range, off-axis cylinder, bent rod. Happy to send them as a patch to your branch if they're useful as regression cases. The moving-range case is the one that broke our first attempt.
- **Reuse your `deformed` for our lattice map:** when we wire our lattice and programmed maps into a SolidCraft feature, they'll go through your `deformed` routine too. It takes any map, so they get face history without extra work.

The rest of your branch, the Redefine/Edit work (`9a148cd14a`) and the icons and command lists, parallels what we did in the fork's dialog work. We'll compare and merge those separately.
