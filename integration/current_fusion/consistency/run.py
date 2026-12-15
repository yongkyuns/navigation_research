"""Run the fixed road-interval consistency suite into a new output directory."""

import argparse
import hashlib
import json
from pathlib import Path
import platform
import subprocess
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from consistency.lab import run_suite
from consistency.native import check_native_trace


def report(result):
    lines = ["# Controlled road-interval consistency", "",
             f"Independent accepted trials per scenario: {result['trials_per_scenario']}; seed: {result['seed']}.", "",
             "Truth is sampled from the stated Gaussian joint prior conditioned on the unique fixed corridor events. "
             "This is final-event posterior qualification, not an IMU driving simulation or real-map accuracy result. "
             "The conditional posterior can be non-Gaussian; nominal Gaussian ellipse coverage is reported, not forced to 95%.", "",
             "The augmented arm also projects each interval posterior to Gaussian moments; it is not an exact sequential posterior. "
             "Its map marginal changes, while Schmidt retains the prior map marginal. They need not agree.", "",
             "| Scenario | Arm | Applied / duplicates | Nominal 95% ellipse coverage (Wilson interval) | Mean normalized squared error |",
             "| --- | --- | --- | --- | --- |"]
    for case in result["scenarios"]:
        for name, arm in case["arms"].items():
            coverage = arm["nominal_95_ellipse"]
            lo, hi = coverage["binomial_wilson_95"]
            events = arm["events"]
            lines.append(f"| {case['scenario']['name']} | {name} | {events.get('Applied', 0)} / {events.get('DuplicateCell', 0)} "
                         f"| {coverage['fraction']:.4f} ({lo:.4f}–{hi:.4f}) "
                         f"| {arm['mean_normalized_squared_position_error']:.4f} |")
    native = result["native_verification"]
    lines += ["", "## Native equation check", "", "```json", json.dumps(native, indent=2), "```", "",
              "The two wrong-model arms are intentional negative controls. Their failures do not diagnose the deployed filter. "
              "`summary.json` retains each fixed geometry, prior, sampling attempt count, sample checksum, "
              "conditional truth moments, estimated moments and execution/source details.", ""]
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--trials", type=int, default=4096)
    parser.add_argument("--seed", type=int, default=20261214)
    parser.add_argument("--native-probe", type=Path, help="Compiled public-API native probe executable")
    args = parser.parse_args()
    if args.trials < 2:
        parser.error("--trials must be at least 2")
    args.output.mkdir(parents=True, exist_ok=False)
    start = time.perf_counter()
    root = Path(__file__).resolve().parent
    result = {"complete": False}
    try:
        result = run_suite(args.trials, args.seed)
        result["native_verification"] = {"passed": None, "reason": "Native probe not supplied"}
        if args.native_probe:
            executable = args.native_probe.resolve()
            completed = subprocess.run([str(executable)], capture_output=True, text=True, timeout=60)
            (args.output / "native_probe.csv").write_text(completed.stdout)
            (args.output / "native_probe.log").write_text(completed.stderr)
            completed.check_returncode()
            result["native_verification"] = check_native_trace(completed.stdout)
            result["native_verification"]["executable_sha256"] = hashlib.sha256(executable.read_bytes()).hexdigest()
            result["native_verification"]["trace_sha256"] = hashlib.sha256(completed.stdout.encode()).hexdigest()
        result["complete"] = True
    except Exception as error:
        result.update(complete=False, error=f"{type(error).__name__}: {error}")
        raise
    finally:
        result["execution"] = {"python": platform.python_version(),
                               "python_implementation": platform.python_implementation(),
                               "seconds": time.perf_counter() - start,
                               "source_sha256": {path.name: hashlib.sha256(path.read_bytes()).hexdigest()
                                                 for path in sorted(root.iterdir()) if path.suffix in (".py", ".rs")}}
        (args.output / "summary.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
        if result.get("complete"):
            (args.output / "report.md").write_text(report(result))
    print(json.dumps({"complete": result["complete"], "scenarios": len(result["scenarios"]),
                      "trials_per_scenario": args.trials, "native_verification": result["native_verification"]}, indent=2))


if __name__ == "__main__":
    main()
