#!/usr/bin/env python3
"""Acceptance-test driver for the mowing profile: 40 seeded acceptance
failures (10 per REQ-MOW-01..04, each constructed to violate exactly one
requirement) and 40 clean scenarios, run through the real `mow_bench`
binary, asserting the correct requirement (or none) fires. Mirrors this
portfolio's other seeded-defect drivers (e.g.
calibration-measurement-quality-gate's scripts/run_quality_gate.py) in
spirit: real scenarios through the real binary, not a simulation of one.
"""
from __future__ import annotations

import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
BENCH = REPO / "build" / "mow_bench"
GEN = REPO / "tools" / "gen_mow_trace.py"
WORK = REPO / "data" / "mow_acceptance"

THRESHOLDS = {
    "--deck-width-m": "0.6",   # must match tools/gen_mow_trace.py's own default deck width
    "--min-coverage-frac": "0.97",
    # 0.55: a first attempt at this acceptance harness ran every scenario at
    # rtk_fixed's own GNSS noise and measured 80%+ overlap even on a clean,
    # zero-nominal-overlap mission, because independent per-tick noise on
    # y_lo_m/y_hi_m (see mow_bench_main.cpp) breaks the contiguous, exactly
    # 0.1 m forward step between consecutive ticks in the *same* pass, the
    # same tick-to-tick seam mechanism the sprayer profile's own Findings
    # documents (there, an unaligned forward step; here, noise reintroducing
    # one). Root-caused by re-running the identical scenario at --sigma-m 0
    # and watching overlap drop to 13-39% depending on spacing, confirming
    # the effect was GNSS noise, not the mission-plan geometry this
    # requirement is actually meant to check. Fix: this acceptance harness
    # isolates mission-plan geometry defects (coverage/overlap/skip) from
    # GNSS-noise-driven ones (excursion, and the dedicated RTK-fixed/float
    # sweep) by running every scenario at --sigma-m 0, the same isolation
    # principle mow_boundary_sweep already uses for the RTK claim.
    "--max-overlap-frac": "0.55",
    "--max-skip-run-m": "1.0",
    "--max-excursion-m": "0.05",
}

DEFECT_TO_REQ = {
    "coverage": "REQ-MOW-01",
    "overlap": "REQ-MOW-02",
    "skip": "REQ-MOW-03",
    "excursion": "REQ-MOW-04",
}


def run_scenario(tag: str, defect: str, seed: int) -> list[str]:
    poly = WORK / f"{tag}_polygon.txt"
    trace = WORK / f"{tag}_trace.csv"
    subprocess.run([sys.executable, str(GEN), "--out-polygon", str(poly), "--out-trace", str(trace),
                    "--defect", defect], check=True)
    args = [str(BENCH), str(trace), str(poly), "--gnss-quality", "rtk_fixed", "--seed", str(seed),
            "--sigma-m", "0"]
    for k, v in THRESHOLDS.items():
        args += [k, v]
    out = subprocess.run(args, check=True, capture_output=True, text=True).stdout
    fired_line = [l for l in out.splitlines() if l.startswith("fired_requirements:")][0]
    fired = fired_line.split(":", 1)[1].strip()
    return [] if fired == "none" else fired.split(",")


def main() -> None:
    WORK.mkdir(parents=True, exist_ok=True)
    results = []

    defects_held = 0
    defects_total = 0
    for defect, req in DEFECT_TO_REQ.items():
        for i in range(10):
            defects_total += 1
            seed = 1000 + defects_total
            fired = run_scenario(f"defect_{defect}_{i}", defect, seed)
            # "Held with the correct requirement named" means the intended
            # requirement fired, not that it fired alone: a large skip-run
            # defect genuinely also lowers aggregate coverage (both are real
            # consequences of the same missing strip), so membership, not
            # exact-set equality, is the honest check here.
            ok = req in fired
            if ok:
                defects_held += 1
            results.append((f"defect_{defect}_{i}", defect, req, fired, ok))

    false_holds = 0
    clean_total = 40
    for i in range(clean_total):
        seed = 2000 + i
        fired = run_scenario(f"clean_{i}", "none", seed)
        if fired:
            false_holds += 1
        results.append((f"clean_{i}", "none", None, fired, fired == []))

    print("=== Mowing acceptance harness ===")
    for tag, defect, expected, fired, ok in results:
        print(f"{tag}: defect={defect} expected={expected} fired={fired or 'none'} {'HELD' if ok else 'MISS'}")

    print()
    print(f"seeded_defects_held_with_correct_requirement: {defects_held} / {defects_total}")
    print(f"false_holds_over_clean_runs: {false_holds} / {clean_total}")

    print()
    print("=== SUMMARY ===")
    print(f"defects_held={defects_held}")
    print(f"defects_total={defects_total}")
    print(f"false_holds={false_holds}")
    print(f"clean_total={clean_total}")


if __name__ == "__main__":
    main()
