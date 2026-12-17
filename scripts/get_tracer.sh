#!/usr/bin/env bash
# Extract the exact tracer version used for a paper result from the git history of the
# cbf_safety repository (nothing is edited). Commits are listed in config/versions.yaml.
#   scripts/get_tracer.sh V35 [OUT_DIR]     # hardware result (Sec. VIII-C)
#   scripts/get_tracer.sh V58 [OUT_DIR]     # simulation result (Sec. VIII-D)
#   scripts/get_tracer.sh V59 [OUT_DIR]     # V58 + outline fixes (after the paper)
# The cbf_safety clone is taken from CBF_SAFETY_DIR (default ~/turtlebot3_ws/src/cbf_safety).
# Default OUT_DIR: ~/icc2027_nodes. The file name (v35_smart_tracer.py, ...) is what
# bench_monitor matches.
set -euo pipefail
VER=${1:?usage: get_tracer.sh V35|V58|V59 [OUT_DIR]}
OUT=${2:-$HOME/icc2027_nodes}
REPO=${CBF_SAFETY_DIR:-$HOME/turtlebot3_ws/src/cbf_safety}
if ! git -C "$REPO" rev-parse --git-dir >/dev/null 2>&1; then
  echo "no cbf_safety clone at $REPO (set CBF_SAFETY_DIR)"; exit 1
fi
case "$VER" in
  V35) COMMIT=460edeefba1afcdba5b0ba3920fdce84dba563f0; BRANCH=archive/early-cbf-nodes ;;
  V58) COMMIT=f3485925042ffb4b0ddd692e7621ecc78d6023c2; BRANCH=main ;;
  V59) COMMIT=140ec06968d09ab5bd32128ca5b70f46fa4f97b4; BRANCH=main ;;
  *) echo "unknown version $VER (V35, V58 or V59)"; exit 1 ;;
esac
if ! git -C "$REPO" cat-file -e "${COMMIT}^{commit}" 2>/dev/null; then
  git -C "$REPO" fetch origin "$BRANCH"
  if ! git -C "$REPO" cat-file -e "${COMMIT}^{commit}" 2>/dev/null; then
    # a shallow clone may still miss it
    git -C "$REPO" fetch --unshallow origin "$BRANCH" 2>/dev/null || git -C "$REPO" fetch --depth=1000 origin "$BRANCH"
  fi
fi
mkdir -p "$OUT"
DEST="$OUT/$(echo "$VER" | tr 'A-Z' 'a-z')_smart_tracer.py"
git -C "$REPO" show "${COMMIT}:cbf_safety/lidar_cbf_smart_tracer.py" > "$DEST"
echo "$VER (cbf_safety commit ${COMMIT:0:7}) -> $DEST  sha256 $(sha256sum "$DEST" | cut -c1-16)"
grep -m1 -o 'SMART TRACER[^"]*' "$DEST" || true
