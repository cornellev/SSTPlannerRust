#!/usr/bin/env bash
# Run N end-to-end car_drive tests against examples/fake_car (the car's topics over Zenoh) and append one line per run.
# usage: tools/car_bench.sh <course.json> <N> <label> <results file> [extra car_drive args...]
# env: FAKE_LAG_MS, FAKE_DROP_PCT, FAKE_TIMEOUT_S (default 150), BIN (default target/release), BENCH_LOGS
set -u
course=$1; n=$2; label=$3; out=$4; shift 4
export CEV_ZENOH_ENDPOINT=${CEV_ZENOH_ENDPOINT:-tcp/127.0.0.1:7460}
export FAKE_TIMEOUT_S=${FAKE_TIMEOUT_S:-150}
bin=${BIN:-target/release}
logdir=${BENCH_LOGS:-/tmp/sst_bench}; mkdir -p "$logdir"
cname=$(basename "$course" .json); cname=${cname//_/-}
for i in $(seq 1 "$n"); do
  R="c-${label}-${cname}-$i"
  "$bin/examples/fake_car" "$course" > "$logdir/${R}_fake.log" 2>&1 &
  FC=$!
  sleep 1
  "$bin/car_drive" "$@" > "$logdir/${R}_drive.log" 2>&1 &
  CD=$!
  wait $FC
  kill -INT $CD 2>/dev/null; sleep 1; kill $CD 2>/dev/null; wait $CD 2>/dev/null
  res=$(grep "RESULT" "$logdir/${R}_fake.log" | sed 's/.*RESULT //')
  ret=$(grep -c "^retreat: stuck" "$logdir/${R}_drive.log")
  esc=$(grep -c "^escape:" "$logdir/${R}_drive.log")
  rec=$(grep -c "^commitment: committed path now blocked" "$logdir/${R}_drive.log")
  printf "%s\t%s\t%s\t%s\tretreats=%s\tescapes=%s\trecommits=%s\n" "$label" "$cname" "$i" "${res:-NO RESULT}" "$ret" "$esc" "$rec" >> "$out"
done
