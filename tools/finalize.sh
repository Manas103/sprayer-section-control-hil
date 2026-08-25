#!/bin/bash
set -x
SRC="/mnt/c/Users/Manas/Downloads/Total Job Application process flow/projects/sprayer-section-control-hil"
mkdir -p "$SRC/docs" /tmp/sprayer_data /tmp/sprayer_build /tmp/sprayer_build_san

cd /tmp/sprayer_build
cmake -S "$SRC" -B . -DCMAKE_BUILD_TYPE=Release > /tmp/cfg.log 2>&1
make -j4 > /tmp/build.log 2>&1
tail -5 /tmp/build.log

cd /tmp/sprayer_build_san
cmake -S "$SRC" -B . -DCMAKE_BUILD_TYPE=Debug -DENABLE_SANITIZERS=ON > /tmp/san_cfg.log 2>&1
make -j4 sprayer_tests_asan > /tmp/san_build.log 2>&1
tail -5 /tmp/san_build.log
setarch -R ./sprayer_tests_asan > /tmp/san_run.log 2>&1
cat /tmp/san_run.log

cd /tmp/sprayer_build

# Reproduce the original bug for the record (unaligned y-step vs oracle cell).
python3 "$SRC/tools/gen_trace.py" --n-passes 1 --jitter-sigma-in 0 --y-step-cells 2.112 --oracle-cell-in 2.0 --seed 1 --out /tmp/sprayer_data/single_pass_buggy.csv
./sprayer_bench /tmp/sprayer_data/single_pass_buggy.csv --n-passes 1 --delay-ms 0 --dt-s 0.02 --oracle-cell-in 2.0 --control-cell-in 6.0 > "$SRC/docs/isolation_before_fix.txt"

# Isolation test after the fix.
python3 "$SRC/tools/gen_trace.py" --n-passes 1 --jitter-sigma-in 0 --seed 1 --out /tmp/sprayer_data/single_pass.csv
./sprayer_bench /tmp/sprayer_data/single_pass.csv --n-passes 1 --delay-ms 0 --dt-s 0.018939 --oracle-cell-in 2.0 --control-cell-in 2.0 > "$SRC/docs/isolation_after_fix.txt"

# Final 40-pass benchmark, both delay states.
python3 "$SRC/tools/gen_trace.py" --n-passes 40 --jitter-sigma-in 15 --seed 7 --out /tmp/sprayer_data/trace_final.csv
cp /tmp/sprayer_data/trace_final.csv "$SRC/docs/trace_final_sample.csv"
./sprayer_bench /tmp/sprayer_data/trace_final.csv --delay-ms 0 --dt-s 0.018939 --oracle-cell-in 2.0 --control-cell-in 2.0 --threshold 0.1 > "$SRC/docs/benchmark_output_no_delay.txt"
./sprayer_bench /tmp/sprayer_data/trace_final.csv --delay-ms 120 --dt-s 0.018939 --oracle-cell-in 2.0 --control-cell-in 2.0 --threshold 0.1 > "$SRC/docs/benchmark_output_120ms_delay.txt"
cat "$SRC/docs/benchmark_output_no_delay.txt"
cat "$SRC/docs/benchmark_output_120ms_delay.txt"

# Plain test suite + ASan/UBSan clean run.
./sprayer_tests > "$SRC/docs/test_output.txt"
cp /tmp/san_run.log "$SRC/docs/asan_ubsan_clean_run.txt"
cat "$SRC/docs/test_output.txt"
