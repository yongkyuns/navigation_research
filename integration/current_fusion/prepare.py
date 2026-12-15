"""Prepare the pinned upstream evaluator with this repository's research patch.

The source checkout is never edited. The new checkout retains upstream history,
and the patch is applied with git's context checks, without source-string edits.
Use --baseline to prepare an unmodified current-filter control.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
from typing import Sequence


ROOT = Path(__file__).resolve().parent


def run(command: Sequence[str | Path], *, cwd: Path | None = None) -> str:
    return subprocess.run(
        [str(value) for value in command], cwd=cwd, check=True,
        stdout=subprocess.PIPE, text=True,
    ).stdout.strip()


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def prepare(upstream: Path, output: Path, *, baseline: bool = False) -> dict:
    pin = json.loads((ROOT / "upstream.json").read_text())
    upstream, output = upstream.resolve(), output.resolve()
    if output.exists():
        raise ValueError(f"Output already exists; choose a new directory: {output}")
    revision = run(["git", "rev-parse", f"{pin['revision']}^{{commit}}"], cwd=upstream)
    if revision != pin["revision"]:
        raise ValueError("Source checkout does not contain the exact pinned commit")
    patch = ROOT / pin["patch"]
    if not baseline and not patch.is_file():
        raise ValueError(f"Research patch is missing: {patch}")
    output.parent.mkdir(parents=True, exist_ok=True)
    # Clone committed objects, never a possibly modified source working tree.
    run(["git", "clone", "--no-hardlinks", "--no-checkout", upstream, output])
    # Local clones do not inherit a partial clone's promisor configuration.
    # Restore it before checkout so missing public blobs can be fetched.
    run(["git", "remote", "set-url", "origin", pin["repository"]], cwd=output)
    run(["git", "config", "remote.origin.promisor", "true"], cwd=output)
    run(["git", "config", "remote.origin.partialclonefilter", "blob:none"], cwd=output)
    run(["git", "sparse-checkout", "init", "--cone"], cwd=output)
    run([
        "git", "sparse-checkout", "set", ".cargo", "sensor_fusion", "tools",
        "road_events", "web", "scripts", ".github",
    ], cwd=output)
    run(["git", "checkout", "--detach", revision], cwd=output)
    # Git can report missing promised files without failing the checkout.
    # Do not certify an incomplete or modified control as a valid baseline.
    run(["git", "diff", "--quiet", "HEAD"], cwd=output)
    run(["git", "diff", "--cached", "--quiet", "HEAD"], cwd=output)
    if not baseline:
        run(["git", "apply", "--check", "--index", patch], cwd=output)
        run(["git", "apply", "--index", patch], cwd=output)
    record = {
        "upstream_repository": pin["repository"],
        "upstream_revision": revision,
        "upstream_tree": run(["git", "rev-parse", f"{revision}^{{tree}}"], cwd=output),
        "rust_toolchain": pin["rust_toolchain"],
        "research_patch_sha256": None if baseline else sha256(patch),
        "cargo_lock_sha256": sha256(output / "Cargo.lock"),
        "prepared_tree": run(["git", "write-tree", "--missing-ok"], cwd=output),
        "baseline": baseline,
    }
    (output / "research-build.json").write_text(json.dumps(record, indent=2) + "\n")
    return record


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--upstream", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--baseline", action="store_true")
    args = parser.parse_args()
    print(json.dumps(prepare(args.upstream, args.output, baseline=args.baseline), indent=2))


if __name__ == "__main__":
    main()
