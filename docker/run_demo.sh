#!/bin/bash
# Demo: correctness checks, short timing comparison and instruction counts (10 000 inputs, no network).
set -uo pipefail
export RBD=${RBD:-/opt/rbd}
OUT=${OUT_DIR:-$(mktemp -d)}
bad=0
check() { if "${@:2}"; then echo "[demo] $1: PASS"; else echo "[demo] $1: FAIL"; bad=1; fi; }

upstream_check() {
  # RobCoGen's forward dynamics of Atlas exceeds upstream's absolute limit (0.01): the generated model
  # differs slightly from the URDF, as the paper says. Accepted only if below 1 % of the largest value.
  local n=0 known=0 total=0 f
  for f in "$RBD"/bin_check/*; do
    total=$((total + 1)); "$f" > "$OUT/check.txt" 2>&1
    if grep -q "All the results were good" "$OUT/check.txt"; then n=$((n + 1)); continue; fi
    awk -v name="$(basename "$f")" '$2 == "==" {d=$1-$3; if (d<0) d=-d; t=$3<0?-$3:$3; if (d>e) e=d; if (t>m) m=t}
      END {printf "  not good: %s, largest error %g, largest value %g\n", name, e, m; exit !(m > 0 && e < 0.01*m)}' \
      "$OUT/check.txt" && [ "$(basename "$f")" = robcogen.atlas.aba ] && known=1
  done
  echo "upstream checks with good results: $n of $total, known exception: $known"
  [ $((n + known)) = 36 ] && [ "$total" = 36 ]
}
accumulate() {
  local rob
  for rob in iiwa hyq atlas; do
    "$RBD/bin_acc10000/pinocchio" $rob | grep ACC | cut -d' ' -f2- > "$OUT/acc"
    "$RBD/bin_dump/pinocchio" $rob "$RBD/description/urdf/$rob.urdf" "$RBD/csv/pinocchio/${rob}_inputs.csv" 10000 \
      | grep SUM | cut -d' ' -f2- > "$OUT/sum"
    echo "  $rob timed loop: $(cat "$OUT/acc") | dump: $(cat "$OUT/sum")"
    paste -d' ' "$OUT/acc" "$OUT/sum" | awk '{a=$1-$3; b=$2-$4; if (a<0) a=-a; if (b<0) b=-b; s=($2<0?-$2:$2)+1;
      exit !(a < 1e-6 && b/s < 1e-6)}' || return 1
  done
}
timing() { python3 "$RBD/docker/bench.py" --bindir bin_small --passes 5 --out "$OUT/times.csv" && python3 "$RBD/docker/summary.py" "$OUT/times.csv"; }

echo "== 1. upstream's own checks (RBD.jl check repaired, see build_benches.sh)"; check "upstream checks" upstream_check
echo "== 2. own RNEA and CRBA, tau = M qdd + C"; check "independent dynamics" python3 "$RBD/docker/own_dynamics.py" 50
echo "== 3. all inputs are used by the timed loops"; check "accumulated results" accumulate
echo "== 4. time per call, 10 000 inputs, 5 passes, clang 6 and gcc 7"; check "FD and ID ordering of RobCoGen" timing
echo "== 5. instructions per call (callgrind)"; check "instruction counts" python3 "$RBD/docker/count_instructions.py"
if [ $bad = 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $bad
