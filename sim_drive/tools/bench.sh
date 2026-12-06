#!/usr/bin/env bash
# Run N fake-sim runs of a course and append one summary line per run to a results file.
# usage: tools/bench.sh <course.json> <N> <label> <results file> [extra sim_drive args...]
# env: FAKE_LAG_MS / FAKE_JITTER_MS (lag), BENCH_TIMEOUT (s, default 150), CEV_ZENOH_ENDPOINT (default tcp/127.0.0.1:7457)
set -u
course=$1; n=$2; label=$3; out=$4; shift 4
export CEV_ZENOH_ENDPOINT=${CEV_ZENOH_ENDPOINT:-tcp/127.0.0.1:7457}
export FAKE_LAG_MS=${FAKE_LAG_MS:-150} FAKE_JITTER_MS=${FAKE_JITTER_MS:-200}
tmo=${BENCH_TIMEOUT:-150}
bin=${BIN:-target/release}
logdir=${BENCH_LOGS:-/tmp/sst_bench}; mkdir -p "$logdir"
cname=$(basename "$course" .json); cname=${cname//_/-}
for i in $(seq 1 "$n"); do
  R="b-${label}-${cname}-$i"
  "$bin/examples/fake_sim" "$R" "$logdir/$R.csv" "$course" > "$logdir/${R}_sim.log" 2>&1 &
  FS=$!
  sleep 2
  timeout "$tmo" "$bin/sim_drive" --run "$R" --no-viz "$@" > "$logdir/${R}_drive.log" 2>&1
  sleep 1
  kill $FS 2>/dev/null; wait $FS 2>/dev/null
  python3 tools/bench_line.py "$logdir/${R}_drive.log" "$logdir/$R.csv" "$logdir/${R}_sim.log" "$label" "$cname" "$i" >> "$out"
done
