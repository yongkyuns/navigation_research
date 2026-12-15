"""Plot retained study artifacts. Figures are descriptive, not confidence bounds."""
from __future__ import annotations

import argparse
from collections import defaultdict
import gzip
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
LABELS = {"urban-short-turn-loop-nominal-001": "Short loop 1",
          "urban-short-turn-loop-nominal-002": "Short loop 2",
          "urban-stop-go-tight-turns-nominal-001": "Stop/go",
          "covered-parking-urban-drive-gnss-outage-001": "Parking drive"}
COLORS = ("#9aa8bf", "#57c4bd", "#f2b46b")


def load_verified_evidence(root):
    """Parse only the immutable artifact bytes named and verified by the manifest."""
    manifest = json.loads((root/"manifest.json").read_text())
    verified = {}
    for name, record in manifest["files"].items():
        data = (root/name).read_bytes()
        if len(data) != record["bytes"] or hashlib.sha256(data).hexdigest() != record["sha256"]:
            raise ValueError(f"Changed retained artifact: {name}")
        verified[name] = data
    summaries = [verified[name] if name.endswith(".json") else gzip.decompress(verified[name])
                 for name in ("summary.json", "summary.json.gz") if name in verified]
    if not summaries:
        raise ValueError("Manifest must name a summary representation")
    if any(data != summaries[0] for data in summaries[1:]):
        raise ValueError("Declared summary representations disagree")
    summary = json.loads(summaries[0])
    if not summary["complete"] or not summary["qualification_passed"]:
        raise ValueError("Refuse to plot an incomplete study as qualified")
    cell_name = "cell-visits-nearest-agreement.jsonl.gz"
    if cell_name not in verified:
        raise ValueError("Manifest must name the cell evidence")
    cells = [json.loads(line) for line in gzip.decompress(verified[cell_name]).splitlines()]
    if len(cells) != summary["pooled"]["nearest_agreement"]["cells"]["cell_visit_weighted"]["count"]:
        raise ValueError("Cell evidence count does not match the summary")
    return manifest, summary, cells


def save(fig, root, stem):
    fig.savefig(root/(stem+".png"), dpi=180, facecolor=fig.get_facecolor())
    fig.savefig(root/(stem+".svg"), facecolor=fig.get_facecolor(), metadata={"Date": None})
    plt.close(fig)


def study_figure(root, summary, cells):
    fig, axes = plt.subplots(2, 2, figsize=(14, 10), layout="constrained")
    fig.suptitle("Reference-to-road residuals: physical-nearest / heading agreement subset", fontsize=16)
    datasets = [case["dataset"] for case in summary["cases"]]
    values = [[r["residual_m"] for r in cells if r["dataset"] == name] for name in datasets]
    box = axes[0, 0].boxplot(values, tick_labels=[LABELS[n] for n in datasets], patch_artist=True,
                             flierprops={"markersize": 2, "markeredgecolor": COLORS[1], "alpha": .35})
    for patch in box["boxes"]:
        patch.set_facecolor("#24585e")
    axes[0, 0].axhline(0, color="#d7dfed", lw=.7)
    axes[0, 0].set(title="One residual per physical cell / traversal", ylabel="Canonical signed residual (m)")

    by_road = defaultdict(list)
    for row in cells:
        by_road[row["road_id"]].append(row)
    road = sorted(by_road, key=lambda key: (-len(by_road[key]), key))[0]
    visits = defaultdict(list)
    for row in by_road[road]:
        visits[(row["dataset"], row["traversal_id"])].append(row)
    labeled = set()
    for rows in visits.values():
        rows.sort(key=lambda r: r["station_m"])
        direction = rows[0]["direction"]
        color = COLORS[1] if direction == 1 else COLORS[2]
        label = ("Along canonical way" if direction == 1 else "Against canonical way") if direction not in labeled else None
        axes[0, 1].plot([r["station_m"] for r in rows], [r["residual_m"] for r in rows],
                        ".-", color=color, markersize=3, alpha=.7, lw=.8, label=label)
        labeled.add(direction)
    axes[0, 1].axhline(0, color="#d7dfed", lw=.7)
    axes[0, 1].set(title=f"Most observed way ({road}); all observed visits",
                   xlabel="Canonical road station (m)", ylabel="Canonical signed residual (m)")
    axes[0, 1].legend(fontsize=9)

    bins = [b for b in summary["pooled"]["nearest_agreement"]["spatial_structure"]["bins"] if b["pairs"]]
    axes[1, 0].plot([b["mean_distance_m"] for b in bins],
                    [b["equal_traversal_semivariance_m2"] for b in bins], "o-", color=COLORS[1])
    for b in bins:
        axes[1, 0].annotate(f"{b['pairs']} / {b['traversals']}",
                            (b["mean_distance_m"], b["equal_traversal_semivariance_m2"]),
                            xytext=(0, 8), textcoords="offset points", ha="center", fontsize=7)
    axes[1, 0].set_xscale("log", base=2)
    axes[1, 0].set(title="Spatial differences; labels = pairs / traversals",
                   xlabel="Along-way separation (m)", ylabel="Half mean squared difference (m²)")

    names = ("zero", "translation", "translation_direction")
    display = ("Zero", "Relative translation", "Translation + direction")
    x = np.arange(len(datasets))
    counts = []
    for index, (name, label) in enumerate(zip(names, display)):
        heights = []
        for case in summary["cases"]:
            model = case["nearest_agreement"]["models"]
            metrics = model["spatial_holdout"]["models"][name]["common_support"] if model else {"rmse_m": None}
            heights.append(metrics["rmse_m"] if metrics["rmse_m"] is not None else np.nan)
        axes[1, 1].bar(x+(index-1)*.24, heights, .24, color=COLORS[index], label=label)
    for case in summary["cases"]:
        model = case["nearest_agreement"]["models"]
        counts.append(model["spatial_holdout"]["common_supported_rows"] if model else 0)
    axes[1, 1].set_xticks(x, [f"{LABELS[n]}\nn={count}" for n, count in zip(datasets, counts)])
    axes[1, 1].set(title="Guarded along-road holdout; identical model support", ylabel="Held-out residual prediction RMSE (m)")
    axes[1, 1].legend(fontsize=9)
    for axis in axes.flat:
        axis.grid(alpha=.15)
        axis.set_axisbelow(True)
    fig.supxlabel("Conditional associations • unqualified reference uncertainty • fixed 100 m blocks do not establish independence\nMap data © OpenStreetMap contributors • ODbL • https://www.openstreetmap.org/copyright", fontsize=9)
    save(fig, root, "residual-study")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, required=True)
    args = parser.parse_args()
    manifest, summary, cells = load_verified_evidence(args.run)
    plt.style.use("dark_background")
    plt.rcParams.update({"font.size": 10, "axes.facecolor": "#111a26", "figure.facecolor": "#0c121c",
                         "savefig.facecolor": "#0c121c", "svg.hashsalt": "road-residual-study-v1"})
    study_figure(args.run, summary, cells)
    for name in ("residual-study.png", "residual-study.svg"):
        data = (args.run/name).read_bytes()
        manifest["files"][name] = {"bytes": len(data), "sha256": hashlib.sha256(data).hexdigest()}
    manifest["figure_source_sha256"] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    manifest["figure_runtime"] = {"matplotlib": matplotlib.__version__, "numpy": np.__version__}
    (args.run/"manifest.json").write_text(json.dumps(manifest, indent=2, allow_nan=False)+"\n")
    print("Created residual-study.png and residual-study.svg")


if __name__ == "__main__":
    main()
