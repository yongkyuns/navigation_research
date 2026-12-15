"""Prepare the opt-in benchmark layer without changing the preserved POC."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parent
PARENT = ROOT.parent
sys.path.insert(0, str(PARENT))
import prepare as poc_prepare

PATCH = PARENT / "patches/road-benchmark.patch"
PROBES = {
    "tools/examples/road_matcher_probe.rs": ROOT / "native_matcher.rs",
    "tools/examples/road_consistency_probe.rs": PARENT / "consistency/native_probe.rs",
    "tools/examples/baseline_probe.rs": PARENT / "baseline_probe.rs",
}


def git(checkout, *args, env=None):
    return subprocess.check_output(["git", *map(str, args)], cwd=checkout,
                                   env=env, text=True).strip()


def source_record():
    return {"benchmark_patch_sha256": poc_prepare.sha256(PATCH),
            "probe_sha256": {name: poc_prepare.sha256(path) for name, path in PROBES.items()}}


def prepare_benchmark(upstream: Path, output: Path):
    if not PATCH.is_file() or any(not p.is_file() for p in PROBES.values()):
        raise ValueError("Benchmark patch and probe sources must exist")
    record = poc_prepare.prepare(upstream, output)
    output = output.resolve()
    git(output, "apply", "--check", "--index", PATCH)
    git(output, "apply", "--index", PATCH)
    for name, source in PROBES.items():
        destination = output / name
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source, destination)
    record.update(source_record(), benchmark_tree=git(output, "write-tree", "--missing-ok"))
    (output / "benchmark-build.json").write_text(json.dumps(record, indent=2) + "\n")
    return record


def verify_benchmark(checkout: Path):
    """Reconstruct both patches, check tracked edits and every allowed adapter."""
    checkout = checkout.resolve()
    pin = json.loads((PARENT / "upstream.json").read_text())
    if git(checkout, "rev-parse", "HEAD") != pin["revision"]:
        raise ValueError("Benchmark checkout moved from the pinned upstream revision")
    with tempfile.TemporaryDirectory(prefix="road-benchmark-index-") as temporary:
        env = {**os.environ, "GIT_INDEX_FILE": str(Path(temporary) / "index")}
        git(checkout, "read-tree", pin["revision"], env=env)
        for patch in (PARENT / pin["patch"], PATCH):
            git(checkout, "apply", "--cached", patch, env=env)
        expected = git(checkout, "write-tree", "--missing-ok", env=env)
    if git(checkout, "write-tree", "--missing-ok") != expected:
        raise ValueError("Benchmark index differs from the pinned patch layers")
    git(checkout, "diff", "--exit-code")
    allowed = set(PROBES) | {"research-build.json", "benchmark-build.json"}
    unexpected = set(git(checkout, "ls-files", "--others", "--exclude-standard").splitlines()) - allowed
    if unexpected:
        raise ValueError(f"Unexpected benchmark source files: {sorted(unexpected)}")
    record = json.loads((checkout / "benchmark-build.json").read_text())
    checks = {**source_record(), "benchmark_tree": expected,
              "upstream_repository": pin["repository"], "upstream_revision": pin["revision"],
              "rust_toolchain": pin["rust_toolchain"],
              "research_patch_sha256": poc_prepare.sha256(PARENT / pin["patch"]),
              "cargo_lock_sha256": poc_prepare.sha256(checkout / "Cargo.lock")}
    if any(record.get(key) != value for key, value in checks.items()):
        raise ValueError("Benchmark build record differs from inspected sources")
    for name, source in PROBES.items():
        if (checkout / name).read_bytes() != source.read_bytes():
            raise ValueError(f"Benchmark adapter changed: {name}")
    return record


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--upstream", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(prepare_benchmark(args.upstream, args.output), indent=2))


if __name__ == "__main__":
    main()
