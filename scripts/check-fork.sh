#!/bin/sh
# Formatting and Clippy as SolidCraft's CI runs them, in both workspaces at once: run it before
# every commit. Any warning fails. `check-fork.sh quick` leaves out the crates we have not changed.
cd "$(dirname "$0")/.." || exit 1
out=$(mktemp -d) || exit 1
trap 'rm -rf "$out"' EXIT
app="--workspace" kernel="--workspace"
if [ "$1" = quick ]; then
    app="-p solidcraft-kernel-solidcore -p solidcraft-doc -p solidcraft-engine -p solidcraft-ui-egui"
    kernel="-p solidcore-kernel -p solidcore-deform -p solidcore-lattice -p solidcore-inflate -p solidcore-ops"
fi
# The kernel's workspace keeps its own build folder, so neither waits for the other.
target=$(cd target && pwd -P) || exit 1
# shellcheck disable=SC2086
cargo clippy --keep-going $app --all-targets --profile ci --locked -- -D warnings >"$out/app" 2>&1 &
a=$!
# shellcheck disable=SC2086
(cd solidcore && CARGO_TARGET_DIR="$target/clippy-core" cargo clippy --keep-going $kernel --all-targets --locked -- -D warnings) >"$out/kernel" 2>&1 &
k=$!
bad=0
cargo fmt --all --check >"$out/fmt" 2>&1 || { echo "formatting (app): cargo fmt --all"; bad=1; }
(cd solidcore && cargo fmt --all --check) >"$out/fmt" 2>&1 || { echo "formatting (solidcore): cargo fmt --all"; bad=1; }
wait $a || { echo "== app"; grep -E -A2 '^(error|warning)' "$out/app"; bad=1; }
wait $k || { echo "== solidcore"; grep -E -A2 '^(error|warning)' "$out/kernel"; bad=1; }
[ $bad = 0 ] && echo "formatting and Clippy: clean"
exit $bad
