#!/usr/bin/env bash
# Extract the exact tracer version used for a paper result from git history (nothing edited).
#   icc2027/scripts/get_tracer.sh V35 [OUT_DIR]     # hardware result (Sec. VIII-C)
#   icc2027/scripts/get_tracer.sh V58 [OUT_DIR]     # simulation result (Sec. VIII-D)
#   icc2027/scripts/get_tracer.sh V59 [OUT_DIR]     # V58 + outline fixes (after the paper)
# Run inside your cbf_safety clone. Default OUT_DIR: ~/icc2027_nodes. Commits: config/versions.yaml.
# The file name (v35_smart_tracer.py / v58_smart_tracer.py) is what bench_monitor matches.
set -euo pipefail
VER=${1:?usage: get_tracer.sh V35|V58 [OUT_DIR]}
OUT=${2:-$HOME/icc2027_nodes}
REPO=$(git rev-parse --show-toplevel)
case "$VER" in
  V35) COMMIT=460edeefba1afcdba5b0ba3920fdce84dba563f0; BRANCH=archive/early-cbf-nodes ;;
  V58) COMMIT=f3485925042ffb4b0ddd692e7621ecc78d6023c2; BRANCH=main ;;
  V59) git -C "$REPO" fetch -q origin main; COMMIT=$(git -C "$REPO" rev-parse origin/main); BRANCH=main ;;
  *) echo "unknown version $VER (V35, V58 or V59)"; exit 1 ;;
esac
if ! git -C "$REPO" cat-file -e "${COMMIT}^{commit}" 2>/dev/null; then
  git -C "$REPO" fetch origin "$BRANCH"
fi
mkdir -p "$OUT"
DEST="$OUT/$(echo "$VER" | tr 'A-Z' 'a-z')_smart_tracer.py"
git -C "$REPO" show "${COMMIT}:cbf_safety/lidar_cbf_smart_tracer.py" > "$DEST"
echo "$VER (commit ${COMMIT:0:7}) -> $DEST  sha256 $(sha256sum "$DEST" | cut -c1-16)"
grep -m1 -o 'SMART TRACER[^"]*' "$DEST" || true
