"""Qualify the research patch through the existing IMU/GNSS evaluator.

No filter or map matcher is implemented here. This runner verifies frozen input
files, invokes the built-in evaluator for three ablations, and compares their
full-resolution exports. Reference positions are used only for reporting.
"""

from __future__ import annotations

import argparse
import csv
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import shutil
import struct
import subprocess
import tempfile
import time

import prepare_map

ROOT = Path(__file__).resolve().parent


def sha256(path: Path) -> str:
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def write_json(path: Path, value: object) -> None:
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")


def command(args: list[str | Path], log: Path, cwd: Path | None = None) -> float:
    start = time.perf_counter()
    with log.open("xb") as out:
        env = os.environ.copy()
        if cwd is not None:
            env["CARGO_TARGET_DIR"] = str(cwd / "target")
        subprocess.run([str(x) for x in args], cwd=cwd, env=env, stdout=out,
                       stderr=subprocess.STDOUT, check=True)
    return time.perf_counter() - start


def verify_build_source(checkout: Path, pin: dict, *, baseline: bool) -> str:
    """Compare current index/worktree against a freshly reconstructed pinned tree."""
    def git(*args, env=None):
        return subprocess.check_output(["git", *map(str, args)], cwd=checkout,
                                       env=env, text=True).strip()
    if git("rev-parse", "HEAD") != pin["revision"]:
        raise ValueError(f"Checkout is no longer at the pinned revision: {checkout}")
    upstream_tree = git("rev-parse", f"{pin['revision']}^{{tree}}")
    expected = upstream_tree
    if not baseline:
        with tempfile.TemporaryDirectory(prefix="road-poc-index-") as directory:
            env = {**os.environ, "GIT_INDEX_FILE": str(Path(directory) / "index")}
            git("read-tree", pin["revision"], env=env)
            git("apply", "--cached", ROOT / pin["patch"], env=env)
            expected = git("write-tree", "--missing-ok", env=env)
    if git("write-tree", "--missing-ok") != expected:
        raise ValueError(f"Checkout index differs from the pinned experiment: {checkout}")
    subprocess.run(["git", "diff", "--quiet"], cwd=checkout, check=True)
    allowed = {"research-build.json", "tools/examples/baseline_probe.rs"}
    unexpected = set(git("ls-files", "--others", "--exclude-standard").splitlines()) - allowed
    if unexpected:
        raise ValueError(f"Unexpected untracked source files in {checkout}: {sorted(unexpected)}")
    record = json.loads((checkout / "research-build.json").read_text())
    actual = {
        "upstream_repository": pin["repository"],
        "upstream_revision": pin["revision"],
        "upstream_tree": upstream_tree,
        "rust_toolchain": pin["rust_toolchain"],
        "research_patch_sha256": None if baseline else sha256(ROOT / pin["patch"]),
        "cargo_lock_sha256": sha256(checkout / "Cargo.lock"),
        "prepared_tree": expected,
        "baseline": baseline,
    }
    stale = [key for key, value in actual.items() if record.get(key) != value]
    if stale:
        raise ValueError(f"Preparation record differs from verified sources in {checkout}: {stale}")
    return expected


def verify_graph() -> Path:
    """Require the frozen graph to reproduce from the retained OSM snapshot."""
    graph_path = ROOT / "maps/road-graph.json"
    graph = prepare_map.read_graph(ROOT / "maps/osm-roads.json.gz", ROOT / "maps/provenance.json")
    expected = (json.dumps(graph, sort_keys=True, separators=(",", ":"),
                           ensure_ascii=False, allow_nan=False) + "\n").encode()
    if graph_path.read_bytes() != expected:
        raise ValueError("Frozen road graph differs from the retained source and current compiler")
    return graph_path


def materialize_dataset(source: Path, output: Path, trusted_manifest: Path | None = None) -> dict:
    if trusted_manifest is not None and (source / "manifest.json").read_bytes() != trusted_manifest.read_bytes():
        raise ValueError(f"Dataset manifest differs from pinned upstream control: {source}")
    manifest = json.loads((source / "manifest.json").read_text())
    output.mkdir()
    files = {}
    for name, info in sorted(manifest["files"].items()):
        filename = info["path"]
        if Path(filename).name != filename or not filename.endswith((".csv", ".csv.gz")):
            raise ValueError(f"Unsupported dataset member: {filename}")
        src = source / filename
        digest = sha256(src)
        if digest != info["sha256"] or src.stat().st_size != info["bytes"]:
            raise ValueError(f"Dataset does not match its upstream manifest: {src}")
        payload = gzip.decompress(src.read_bytes()) if filename.endswith(".gz") else src.read_bytes()
        dest = output / filename.removesuffix(".gz")
        with dest.open("xb") as stream:
            stream.write(payload)
        files[name] = {"source_sha256": digest, "csv_sha256": sha256(dest), "rows": info["rows"]}
    shutil.copyfile(source / "manifest.json", output / "manifest.json")
    return {"manifest_sha256": sha256(source / "manifest.json"), "files": files}


def stats(values: list[float]) -> dict | None:
    if not values:
        return None
    values = sorted(values)
    def percentile(q: float) -> float:
        index = (len(values) - 1) * q
        lo = math.floor(index)
        hi = math.ceil(index)
        return values[lo] + (values[hi] - values[lo]) * (index - lo)
    return {"count": len(values), "rmse_m": math.sqrt(sum(v*v for v in values) / len(values)),
            "p50_m": percentile(.5), "p95_m": percentile(.95), "max_m": values[-1]}


def paired_window(epochs: list[dict], start: float, end: float) -> dict:
    selected = [e for e in epochs if start <= e["epoch_s"] <= end]
    baseline = [e for e in selected if e.get("baseline_reference_error_m") is not None]
    pairs = [e for e in baseline if e.get("assisted_reference_error_m") is not None]
    return {"start_s": start, "end_s": end, "navigation_epochs": len(selected),
            "baseline_reference_epochs": len(baseline),
            "paired_reference_epochs": len(pairs),
            "missing_assisted_reference_epochs": len(baseline) - len(pairs),
            "baseline_all_reference_epochs": stats([e["baseline_reference_error_m"] for e in baseline]),
            "baseline": stats([e["baseline_reference_error_m"] for e in pairs]),
            "assisted": stats([e["assisted_reference_error_m"] for e in pairs])}


def validate_csv_export(path: Path, result: dict) -> None:
    """CSV update statuses are events at exact epochs, never held display values."""
    updates = {sample["epoch_s"]: sample["update"]["status"]
               for sample in result["associations"] if sample.get("update") is not None}
    error = f"CSV export consistency error in {path}"
    with path.open(newline="") as stream:
        rows = csv.DictReader(stream)
        if not {"epoch_s", "corridor_status"}.issubset(rows.fieldnames or []):
            raise ValueError(f"{error}: missing timestamp/status columns")
        for index, epoch in enumerate(result["epochs"], 1):
            row = next(rows, None)
            if row is None:
                raise ValueError(f"{error}: fewer rows than JSON epochs")
            try:
                timestamp = float(row["epoch_s"])
            except (TypeError, ValueError) as cause:
                raise ValueError(f"{error}: invalid timestamp at row {index}") from cause
            if not math.isfinite(timestamp) or timestamp != epoch["epoch_s"]:
                raise ValueError(f"{error}: timestamp differs at row {index}")
            if row["corridor_status"] != updates.get(epoch["epoch_s"], ""):
                raise ValueError(f"{error}: status differs from exact-epoch update at row {index}")
        if next(rows, None) is not None:
            raise ValueError(f"{error}: more rows than JSON epochs")


def validate_arms(arms: dict[str, dict]) -> dict:
    baseline = arms["none"]["epochs"]
    if not baseline:
        raise ValueError("No initialized navigation epochs; comparison would be empty")
    def epoch_bits(epoch: float, state: list[float]) -> bytes:
        return struct.pack(">" + "d" * (1 + len(state)), epoch, *state)
    def bits(epochs: list[dict]) -> list[bytes]:
        return [epoch_bits(e["epoch_s"], e["baseline_state"]) for e in epochs]
    raw = bits(baseline)
    for mode, result in arms.items():
        if result["schema"] != "road-replay-v1" or result["mode"] != mode:
            raise ValueError(f"Unexpected evaluator export for {mode}")
        if result.get("display_reduced") is not False or result["metrics"]["navigation_epochs"] != len(result["epochs"]):
            raise ValueError(f"Expected full-resolution evaluator export for {mode}")
        if bits(result["epochs"]) != raw:
            raise ValueError(f"Independent baseline changed in {mode}")
    observed = arms["observe"]["epochs"]
    if any(epoch_bits(e["epoch_s"], e["assisted_state"]) != raw[i]
           for i, e in enumerate(observed) if e.get("assisted_state") is not None):
        raise ValueError("Association-only mode changed the navigation state")
    assisted = sum(e.get("assisted_state") is not None for e in arms["assist"]["epochs"])
    failures = {mode: {name: result[name] for name in ("association_failure", "assisted_failure")
                       if result.get(name) is not None}
                for mode, result in arms.items()}
    return {"independent_baseline_identical": True, "association_only_state_unchanged": True,
            "assisted_availability_complete": assisted == len(raw),
            "assisted_epochs": assisted,
            "association_failure": arms["assist"].get("association_failure"),
            "assisted_failure": arms["assist"].get("assisted_failure"),
            "arm_failures": {mode: errors for mode, errors in failures.items() if errors},
            "compared_epochs": len(raw), "nominal_components_per_epoch": len(baseline[0]["baseline_state"])}


def qualify_case(build: Path, control: Path, output: Path, graph: Path, case: dict,
                 navigation_profile: Path | None = None) -> dict:
    """Retain replay rejections; source, input and numerical parity errors stay fatal."""
    dataset = case["dataset"]
    print(f"Qualifying {dataset}", flush=True)
    work = output / dataset
    work.mkdir()
    inputs = materialize_dataset(build / "web/datasets" / dataset, work / "input",
                                 control / "web/datasets" / dataset / "manifest.json")
    record = {**case, "input": inputs, "qualification_passed": False,
              "checks": {"upstream_output_bits_identical": None}, "commands": [],
              "upstream_probe_sha256": None, "metrics": None, "reference_windows": None}

    def attempt(args: list[str | Path], stage: str) -> float | None:
        log = work / f"{stage}.log"
        outcome = {"stage": stage, "log": str(log.relative_to(output)), "returncode": 0}
        start = time.perf_counter()
        try:
            elapsed = command(args, log)
        except subprocess.CalledProcessError as error:
            outcome.update(returncode=error.returncode,
                           wall_seconds=time.perf_counter() - start,
                           log_tail=log.read_text(errors="replace")[-4096:])
            record["commands"].append(outcome)
            return None
        outcome["wall_seconds"] = elapsed
        record["commands"].append(outcome)
        return elapsed

    probe_hashes = {}
    for label, checkout in (("control", control), ("research", build)):
        dest = work / f"{label}-baseline.bits"
        args = [checkout / "target/release/examples/baseline_probe", work / "input", dest]
        if navigation_profile is not None:
            args.append(navigation_profile)
        elapsed = attempt(args, f"{label}-baseline")
        if elapsed is not None:
            probe_hashes[label] = sha256(dest)
    if len(probe_hashes) != 2:
        # Equal rejection messages do not establish full-replay numerical parity.
        return record
    if probe_hashes["control"] != probe_hashes["research"]:
        raise ValueError(f"Map-disabled outputs differ from original upstream: {dataset}")
    record["upstream_probe_sha256"] = probe_hashes["control"]
    record["checks"]["upstream_output_bits_identical"] = True
    arms, durations = {}, {}
    for mode in ("none", "observe", "assist"):
        args = [build / "target/release/visualizer", "--generic-replay-dir", work / "input",
                "--profile-only", "--export-run", work / mode]
        if mode != "none":
            args += ["--road-map", graph, "--road-mode", mode]
        if navigation_profile is not None:
            args += ["--navigation-profile", navigation_profile]
        elapsed = attempt(args, mode)
        if elapsed is not None:
            durations[mode] = elapsed
            arms[mode] = json.loads((work / f"{mode}.json").read_text())
            validate_csv_export(work / f"{mode}.csv", arms[mode])
    record["wall_seconds"] = durations
    record["metrics"] = {mode: value["metrics"] for mode, value in arms.items()}
    if len(arms) != 3:
        return record
    checks = validate_arms(arms)
    record.update(checks={**checks, "upstream_output_bits_identical": True},
                  settings=arms["assist"]["settings"], map=arms["assist"].get("map"),
                  reference_windows=[paired_window(arms["assist"]["epochs"], a, b)
                                     for a, b in case["reference_windows_s"]],
                  qualification_passed=checks["assisted_availability_complete"] and not checks["arm_failures"])
    return record


def qualify(build: Path, control: Path, output: Path, selected: list[str],
            navigation_profile: Path | None = None) -> dict:
    build, control, output = build.resolve(), control.resolve(), output.resolve()
    if output.exists():
        raise ValueError(f"Refusing to overwrite an existing run: {output}")
    pin = json.loads((ROOT / "upstream.json").read_text())
    prepared = json.loads((build / "research-build.json").read_text())
    original = json.loads((control / "research-build.json").read_text())
    prepared_tree = verify_build_source(build, pin, baseline=False)
    control_tree = verify_build_source(control, pin, baseline=True)
    graph = verify_graph()
    cases = json.loads((ROOT / "cases.json").read_text())["cases"]
    if selected:
        known = {case["dataset"] for case in cases}
        if set(selected) - known:
            raise ValueError(f"Unknown cases: {sorted(set(selected) - known)}")
        cases = [case for case in cases if case["dataset"] in selected]
    output.mkdir(parents=True)
    profile_record = None
    if navigation_profile is not None:
        payload = navigation_profile.read_bytes()
        requested_profile = json.loads(payload)
        if not isinstance(requested_profile, dict) or "roadMode" in requested_profile:
            raise ValueError("Use a common physical navigation profile without a roadMode field")
        retained_profile = output / "navigation-profile.json"
        with retained_profile.open("xb") as stream:
            stream.write(payload)
        profile_record = {"source_file": navigation_profile.name, "file": retained_profile.name,
                          "sha256": sha256(retained_profile), "requested_config": requested_profile}
        navigation_profile = retained_profile
    binary = build / "target/release/visualizer"
    command(["cargo", f"+{pin['rust_toolchain']}", "build", "--release", "--locked",
             "-p", "fusion_tools", "--bin", "visualizer"], output / "build-evaluator.log", build)
    summary = {"schema": "current-fusion-qualification-v1", "complete": False,
               "qualification_passed": False,
               "upstream": prepared, "control": original,
               "verified_source_trees": {"research": prepared_tree, "control": control_tree},
               "platform": platform.platform(),
               "rustc": subprocess.check_output(["rustc", f"+{pin['rust_toolchain']}", "-Vv"], text=True).strip(),
               "evaluator_sha256": sha256(binary), "graph_sha256": sha256(graph),
               "case_manifest_sha256": sha256(ROOT / "cases.json"),
               "qualification_source_sha256": {name: sha256(ROOT / name) for name in
                   ("prepare.py", "evaluate.py", "baseline_probe.rs", "prepare_map.py", "upstream.json")},
               "reference_interpretation": "Agreement with recorded reference, not surveyed absolute accuracy",
               "navigation_profile_override": profile_record,
               "road_identity_labels": None, "cases": []}
    write_json(output / "summary.json", summary)
    # The identical small adapter exercises the existing replay path in both
    # builds. Its bit-pattern stream includes covariance and alignment traces.
    for label, checkout in (("control", control), ("research", build)):
        dest = checkout / "tools/examples/baseline_probe.rs"
        dest.parent.mkdir(exist_ok=True)
        if dest.exists() and dest.read_bytes() != (ROOT / "baseline_probe.rs").read_bytes():
            raise ValueError(f"Refusing to replace a different qualification probe: {dest}")
        shutil.copyfile(ROOT / "baseline_probe.rs", dest)
        command(["cargo", f"+{pin['rust_toolchain']}", "build", "--release", "--locked", "-p", "fusion_tools", "--example", "baseline_probe"],
                output / f"build-probe-{label}.log", checkout)
    for case in cases:
        summary["cases"].append(qualify_case(build, control, output, graph, case, navigation_profile))
        write_json(output / "summary.json", summary)
    summary["complete"] = True
    summary["qualification_passed"] = all(case["qualification_passed"] for case in summary["cases"])
    write_json(output / "summary.json", summary)
    write_json(output / "SHA256SUMS.json", {
        str(path.relative_to(output)): sha256(path) for path in sorted(output.rglob("*"))
        if path.is_file() and path.name != "SHA256SUMS.json"
    })
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, required=True)
    parser.add_argument("--control-build", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--case", action="append", default=[])
    parser.add_argument("--navigation-profile", type=Path,
                        help="Explicit physical profile shared by both baseline probes and every replay arm")
    args = parser.parse_args()
    result = qualify(args.build, args.control_build, args.output, args.case, args.navigation_profile)
    print(f"Complete: {len(result['cases'])} cases; see {args.output / 'summary.json'}")
    if not result["qualification_passed"]:
        raise SystemExit("Qualification failed; available outputs and failure diagnostics are retained")


if __name__ == "__main__":
    main()
