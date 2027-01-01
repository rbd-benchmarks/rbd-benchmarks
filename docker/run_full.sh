#!/bin/bash
# The run times of Fig. 2 and the comparison with GCC: 100 000 inputs per robot and 10 passes
# (about 2 GB of CSV files inside the container).
# Usage: docker run --rm --cpuset-cpus=2 -v $PWD/out:/out rbd-benchmarks:demo bash docker/run_full.sh /out
set -euo pipefail
OUT=${1:-$(mktemp -d)}
RBD=${RBD:-/opt/rbd}
cd "$RBD/input_data_gen"
"$JULIA" --project=. --startup-file=no -e 'using BenchmarkInputDataGen; write_csv_files(num_samples=100_000)'
cd "$RBD"
wc -l csv/*/*_inputs.csv
python3 docker/bench.py --passes "${PASSES:-10}" --out "$OUT/times.csv"
python3 docker/summary.py "$OUT/times.csv" --paper | tee "$OUT/summary.txt"
