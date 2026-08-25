#!/bin/bash
set -x
SRC="/mnt/c/Users/Manas/Downloads/Total Job Application process flow/projects/sprayer-section-control-hil"
mkdir -p /tmp/sprayer_build /tmp/sprayer_data
cd /tmp/sprayer_build || exit 1
cmake -S "$SRC" -B . -DCMAKE_BUILD_TYPE=Release > /tmp/cfg.log 2>&1
make -j4 > /tmp/build.log 2>&1
tail -10 /tmp/build.log

# --- isolation regression check: single pass, zero jitter, zero delay, must be ~0 overlap / ~0 skip now ---
python3 "$SRC/tools/gen_trace.py" --n-passes 1 --jitter-sigma-in 0 --seed 1 --out /tmp/sprayer_data/single_pass.csv > /tmp/single_gen.log
cat /tmp/single_gen.log
./sprayer_bench /tmp/sprayer_data/single_pass.csv --n-passes 1 --delay-ms 0 --dt-s 0.018939 --oracle-cell-in 2.0 --control-cell-in 2.0 | grep -E "overlap_pct|skip_pct"

# --- main 40-pass benchmark ---
python3 "$SRC/tools/gen_trace.py" --n-passes 40 --jitter-sigma-in 1.5 --seed 7 --out /tmp/sprayer_data/trace.csv > /tmp/main_gen.log
cat /tmp/main_gen.log
echo "--- no delay ---"
./sprayer_bench /tmp/sprayer_data/trace.csv --delay-ms 0 --dt-s 0.018939 --oracle-cell-in 2.0 --control-cell-in 2.0 > /tmp/bench_nodelay.log
grep -E "overlap_pct|skip_pct|total_cells|covered_cells|multi_cells|zero_cells" /tmp/bench_nodelay.log
echo "--- 120ms delay ---"
./sprayer_bench /tmp/sprayer_data/trace.csv --delay-ms 120 --dt-s 0.018939 --oracle-cell-in 2.0 --control-cell-in 2.0 > /tmp/bench_delay120.log
grep -E "overlap_pct|skip_pct|delay_ticks" /tmp/bench_delay120.log

python3 "$SRC/tools/gen_trace.py" --n-passes 40 --jitter-sigma-in 15 --seed 7 --out /tmp/sprayer_data/trace_j15.csv > /tmp/j15_gen.log
cat /tmp/j15_gen.log
echo "=== jitter=15in no-delay ==="
./sprayer_bench /tmp/sprayer_data/trace_j15.csv --delay-ms 0 --dt-s 0.018939 --oracle-cell-in 2.0 --control-cell-in 2.0 | grep -E "overlap_pct|skip_pct"
echo "=== jitter=15in 120ms-delay ==="
./sprayer_bench /tmp/sprayer_data/trace_j15.csv --delay-ms 120 --dt-s 0.018939 --oracle-cell-in 2.0 --control-cell-in 2.0 | grep -E "overlap_pct|skip_pct"
echo "=== jitter=15in threshold=0.1 no-delay ==="
./sprayer_bench /tmp/sprayer_data/trace_j15.csv --delay-ms 0 --dt-s 0.018939 --oracle-cell-in 2.0 --control-cell-in 2.0 --threshold 0.1 | grep -E "overlap_pct|skip_pct"
echo "=== jitter=15in threshold=0.1 120ms-delay ==="
./sprayer_bench /tmp/sprayer_data/trace_j15.csv --delay-ms 120 --dt-s 0.018939 --oracle-cell-in 2.0 --control-cell-in 2.0 --threshold 0.1 | grep -E "overlap_pct|skip_pct"
