"""Compare actual Barefoot 0.1.5 with the retained eight-fixture benchmark."""
from __future__ import annotations

import argparse
import gzip
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
BENCHMARK = HERE.parent
sys.path.insert(0, str(BENCHMARK))
from fixtures import association_score, worlds

SOURCE_COMMIT = "97f1c03e5df96ef2571f8af443fc6dc39e8b217d"
SETTINGS = {"default": {"sigma_m": 10, "radius_m": 200},
            "leuven_window": {"sigma_m": 5, "radius_m": 40}}
COMPARATORS = ("current_native", "leuven_causal", "leuven_offline")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def score_rows(selected, observations, offline):
    if len(selected) != len(observations):
        raise ValueError("Barefoot did not return every epoch")
    rows = []
    for selection, observation in zip(selected, observations):
        available = observation["available_s"]
        rows.append({**selection, "epoch_s": observation["epoch_s"],
                     "available_s": available,
                     "published_s": observations[-1]["available_s"] if offline else available})
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("jar", type=Path, help="Pinned Barefoot matcher jar with dependencies")
    parser.add_argument("output", type=Path, help="New output JSON.gz file")
    args = parser.parse_args()
    jar = args.jar.resolve(strict=True)
    archive = BENCHMARK / "evidence/association.json.gz"
    with gzip.open(archive, "rt") as stream:
        retained = json.load(stream)
    previous = json.loads((BENCHMARK / "evidence/summary.json").read_text())
    previous_scores = {case["case"]: case["scores"] for case in previous["association_cases"]}
    inputs, cases = {}, {}
    for name in worlds():
        fixture = retained[f"{name}/fixture.json"]
        observations = fixture["observations"]
        changed = [dict(row) for row in observations]
        for row in changed[len(changed)//2:]:
            row["position_en_m"] = [5000.0, -5000.0]
        for config, settings in SETTINGS.items():
            inputs[f"{name}/{config}"] = {**settings, "graph": fixture["graph"],
                                         "observations": observations, "changed": changed}
        scores = {engine: association_score(retained[f"{name}/{engine}.json"]["rows"], fixture["labels"])
                  for engine in COMPARATORS}
        for engine, score in scores.items():
            for field, value in score.items():
                old = previous_scores[name][engine][field]
                equal = math.isclose(value, old, abs_tol=1e-12) if isinstance(value, float) else value == old
                if not equal:
                    raise ValueError(f"Retained comparator scoring differs: {name}/{engine}/{field}")
        cases[name] = {"scores": scores, "barefoot": {}}
    with tempfile.TemporaryDirectory(prefix="barefoot-probe-") as directory:
        work = Path(directory)
        source = HERE / "BarefootProbe.java"
        (work / "inputs.json").write_text(json.dumps(inputs, allow_nan=False))
        subprocess.run(["javac", "-cp", str(jar), "-d", str(work), str(source)], check=True)
        # Suppress upstream informational logging; exceptions still fail the command.
        (work / "logback.xml").write_text('<configuration><root level="ERROR"/></configuration>')
        subprocess.run(["java", f"-Dlogback.configurationFile={work / 'logback.xml'}",
                        "-cp", f"{work}:{jar}", "BarefootProbe", str(work / "inputs.json"),
                        str(work / "output.json")], check=True)
        results = json.loads((work / "output.json").read_text())
    if set(results) != set(inputs):
        raise ValueError("Barefoot returned an unexpected case set")
    for key, result in results.items():
        name, config = key.split("/")
        fixture = retained[f"{name}/fixture.json"]
        observations, labels = fixture["observations"], fixture["labels"]
        valid_roads = {edge["id"] for edge in fixture["graph"]["edges"]}
        cut = len(observations)//2
        if not (result["online"][:cut] == result["prefix"] == result["changed"][:cut]):
            raise ValueError(f"Barefoot online prefix was altered: {key}")
        if any(row["road_edge_id"] is not None for row in result["changed"][cut:]):
            raise ValueError(f"Barefoot returned a current match far outside its search radius: {key}")
        cases[name]["barefoot"][config] = {"prefix_invariance": True,
                                          "changed_suffix_invariance": True}
        for mode in ("online", "offline"):
            rows = score_rows(result[mode], observations, offline=mode == "offline")
            if any(row["road_edge_id"] not in valid_roads | {None} for row in rows):
                raise ValueError(f"Unexpected source edge in {key}/{mode}")
            cases[name]["scores"][f"barefoot_{config}_{mode}"] = association_score(rows, labels)
            cases[name]["barefoot"][config][mode] = rows
    evidence = {"source_commit": SOURCE_COMMIT, "jar_sha256": digest(jar),
                "baseline_archive_sha256": digest(archive), "baseline_summary_sha256": digest(BENCHMARK / "evidence/summary.json"),
                "java": subprocess.check_output(["java", "-version"], stderr=subprocess.STDOUT, text=True).strip(),
                "adapter_sha256": digest(HERE / "BarefootProbe.java"), "runner_sha256": digest(Path(__file__)),
                "settings": SETTINGS, "cases": cases}
    with args.output.open("xb") as raw:
        with gzip.GzipFile(filename="", fileobj=raw, mode="wb", mtime=0) as stream:
            stream.write(json.dumps(evidence, sort_keys=True, allow_nan=False, indent=2).encode())
    for name, case in cases.items():
        for engine, score in case["scores"].items():
            print(name, engine, *(score[field] for field in
                  ("correct", "wrong", "withheld", "unsupported_selected", "unsupported_withheld")))


if __name__ == "__main__":
    main()
