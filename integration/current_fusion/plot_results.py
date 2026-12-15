"""Optional NumPy/Matplotlib report figure for the covered-parking replay.

Run from the research root:
  python3 integration/current_fusion/plot_results.py \
    --run-dir runs/current-fusion-full-history \
    --output integration/current_fusion/evidence/parking-outages.png

Reference positions are used only for the displayed trajectory and agreement
reporting. The plot uses the evaluator's exported horizontal errors directly.
This script is separate from the standard-library qualification pipeline.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator
import numpy as np

ROOT = Path(__file__).resolve().parent
DATASET = "covered-parking-urban-drive-gnss-outage-001"
WINDOWS = [(1122.5, 1250.0), (1447.0, 1506.0)]
COLORS = {"background": "#0d1117", "panel": "#141a23", "text": "#e7edf5",
          "muted": "#a6b1c1", "grid": "#2b3544", "road": "#718096",
          "baseline": "#ffb566", "aided": "#61dfd1", "reference": "#e7edf5"}


def ecef(latitude_deg, longitude_deg, height_m):
    """Same WGS84 constants/conversion as tools/src/visualizer/math.rs."""
    lat, lon = np.deg2rad(latitude_deg), np.deg2rad(longitude_deg)
    a, eccentricity_squared = 6378137.0, 6.69437999014e-3
    normal = a / np.sqrt(1 - eccentricity_squared * np.sin(lat)**2)
    return np.stack(((normal + height_m)*np.cos(lat)*np.cos(lon),
                     (normal + height_m)*np.cos(lat)*np.sin(lon),
                     (normal*(1-eccentricity_squared) + height_m)*np.sin(lat)), axis=-1)


def break_time_gaps(times, points):
    steps = np.diff(times)
    positive = np.sort(steps[np.isfinite(steps) & (steps > 0)][:128])
    if len(positive):
        # Match the evaluator's three-times-upper-median gap rule.
        gaps = np.flatnonzero(steps > 3*positive[len(positive)//2]) + 1
        points = np.insert(points, gaps, np.nan, axis=0)
    return points


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", type=Path, default=Path("runs/current-fusion-full-history"))
    parser.add_argument("--graph", type=Path, default=ROOT / "maps/road-graph.json")
    parser.add_argument("--output", type=Path, default=ROOT / "evidence/parking-outages.png")
    args = parser.parse_args()
    directory = args.run_dir / DATASET
    replay_path = directory / "assist.json"
    reference_path = directory / "input/reference_position.csv"
    with replay_path.open() as stream:
        replay = json.load(stream)
    if replay.get("schema") != "road-replay-v1" or replay.get("display_reduced"):
        raise ValueError("A full-resolution road-replay-v1 export is required")
    with args.graph.open() as stream:
        graph = json.load(stream)
    lat_deg, lon_deg, height = graph["origin_lla_deg_m"]
    lat, lon = np.deg2rad([lat_deg, lon_deg])
    origin = ecef(lat_deg, lon_deg, height)
    basis = np.array([[-np.sin(lon), np.cos(lon), 0.],
                      [-np.sin(lat)*np.cos(lon), -np.sin(lat)*np.sin(lon), np.cos(lat)]])
    reference = np.genfromtxt(reference_path, delimiter=",", names=True)
    reference_ecef = ecef(reference["lat_deg"], reference["lon_deg"], reference["height_m"])
    reference_en = (reference_ecef - origin) @ basis.T
    panels, new_updates = [], []
    for start, end in WINDOWS:
        epochs = [e for e in replay["epochs"] if start <= e["epoch_s"] <= end]
        if not epochs or any(e.get("assisted_state") is None for e in epochs):
            raise ValueError(f"Incomplete paired trajectory in {start}–{end} s")
        times = np.array([e["epoch_s"] for e in epochs])
        baseline = (np.array([e["baseline_state"][:3] for e in epochs]) - origin) @ basis.T
        aided = (np.array([e["assisted_state"][:3] for e in epochs]) - origin) @ basis.T
        errors = np.array([[e["baseline_reference_error_m"], e["assisted_reference_error_m"]]
                           for e in epochs], dtype=float)
        selection = (reference["t_s"] >= start) & (reference["t_s"] <= end)
        trace = break_time_gaps(reference["t_s"][selection], reference_en[selection])
        if not np.isfinite(errors).all() or not np.isfinite(trace).any():
            raise ValueError(f"Missing reference agreement in requested window {start}–{end} s")
        panels.append({"times": times, "baseline": baseline, "aided": aided,
                       "reference": trace, "errors": errors, "rmse": np.sqrt(np.mean(errors**2, axis=0))})
        new_updates.append(sum(start <= s["epoch_s"] <= end and
                               (s.get("update") or {}).get("status") == "Applied"
                               for s in replay["associations"]))

    positions = np.vstack([p[key] for p in panels for key in ("baseline", "aided", "reference")])
    low, high = np.nanmin(positions, axis=0)-15, np.nanmax(positions, axis=0)+15
    center = (low+high)/2
    north_span = high[1]-low[1]
    east_span = max(high[0]-low[0], north_span*1.65)
    bounds = [center[0]-east_span/2, center[0]+east_span/2, low[1], high[1]]
    segments, seen = [], set()
    for edge in graph["edges"]:
        for a, b in zip(edge["points_enu_m"], edge["points_enu_m"][1:]):
            key = tuple(sorted((tuple(a), tuple(b))))
            if key in seen:
                continue
            seen.add(key)
            if (max(a[0], b[0]) >= bounds[0] and min(a[0], b[0]) <= bounds[1]
                    and max(a[1], b[1]) >= bounds[2] and min(a[1], b[1]) <= bounds[3]):
                segments.append([a, b])
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10,
        "figure.facecolor": COLORS["background"], "axes.facecolor": COLORS["panel"],
        "text.color": COLORS["text"], "axes.labelcolor": COLORS["muted"],
        "xtick.color": COLORS["muted"], "ytick.color": COLORS["muted"],
        "axes.edgecolor": COLORS["grid"], "grid.color": COLORS["grid"],
        "axes.titleweight": "semibold", "savefig.facecolor": COLORS["background"]})
    fig, axes = plt.subplots(2, 2, figsize=(12.8, 8.8),
                             gridspec_kw={"height_ratios": [1.35, 1]})
    fig.subplots_adjust(left=.075, right=.98, top=.82, bottom=.205, hspace=.39, wspace=.18)
    fig.suptitle("Covered-parking drive: two natural GNSS outages", x=.075, y=.98,
                 ha="left", fontsize=18, fontweight="semibold")
    fig.text(.075, .94, "Shared map-origin ENU coordinates; reference positions are used only for reporting.",
             color=COLORS["muted"], fontsize=10.5)
    handles = [Line2D([], [], color=COLORS["baseline"], lw=2.2, label="Map-free"),
               Line2D([], [], color=COLORS["aided"], lw=1.8, ls="--", label="Road-aided"),
               Line2D([], [], color=COLORS["reference"], lw=1.4, ls=":", label="Recorded reference"),
               Line2D([], [], color=COLORS["road"], lw=1.2, label="Frozen OSM roads")]
    fig.legend(handles=handles, loc="upper center", bbox_to_anchor=(.53, .912),
               ncol=4, frameon=False, handlelength=3)
    error_limit = np.ceil(max(np.max(p["errors"]) for p in panels)/5)*5
    for column, (panel, (start, end)) in enumerate(zip(panels, WINDOWS)):
        ax = axes[0, column]
        ax.add_collection(LineCollection(segments, colors=COLORS["road"], linewidths=1.1, alpha=.65))
        ax.plot(*panel["reference"].T, color=COLORS["reference"], ls=":", lw=1.5, zorder=2)
        ax.plot(*panel["baseline"].T, color=COLORS["baseline"], lw=1.7, zorder=3)
        ax.plot(*panel["aided"].T, color=COLORS["aided"], ls=(0, (5, 3)), lw=1.25, zorder=4)
        ax.set(xlim=bounds[:2], ylim=bounds[2:], xlabel="East (m)", ylabel="North (m)")
        ax.set_aspect("equal", adjustable="box")
        ax.set_title(f"Outage {column+1}  ·  {start:g}–{end:g} s", fontsize=12, pad=10)
        ax.grid(alpha=.5, lw=.5)
        ax.xaxis.set_major_locator(MaxNLocator(5))
        ax.yaxis.set_major_locator(MaxNLocator(4))
        ax.ticklabel_format(style="plain", useOffset=False)
        ax = axes[1, column]
        ax.plot(panel["times"], panel["errors"][:, 0], color=COLORS["baseline"], lw=1.7)
        ax.plot(panel["times"], panel["errors"][:, 1], color=COLORS["aided"], ls=(0, (5, 3)), lw=1.2)
        ax.set(xlim=(start, end), ylim=(0, error_limit), xlabel="Recording time (s)",
               ylabel="Horizontal difference to reference (m)")
        a, b = panel["rmse"]
        ax.set_title(f"RMSE: map-free {a:.2f} m  ·  road-aided {b:.2f} m", fontsize=10.5, pad=9, loc="left")
        ax.grid(alpha=.7, lw=.6)
        ax.xaxis.set_major_locator(MaxNLocator(5))
        ax.yaxis.set_major_locator(MaxNLocator(6))
    note = ("New map observations applied inside both outages: 0. Small differences reflect earlier corrections; the tracks nearly overlap."
            if not any(new_updates) else f"New map observations applied inside the two outages: {new_updates[0]} and {new_updates[1]}.")
    fig.text(.075, .116, note, fontsize=9.3, color=COLORS["text"])
    fig.text(.075, .089, "Reference agreement does not establish surveyed accuracy or parking-interior map coverage.",
             fontsize=9.3, color=COLORS["muted"])
    attribution = graph["source"].get("attribution", "© OpenStreetMap contributors")
    fig.text(.075, .057, f"Road geometry {attribution} · ODbL 1.0 · openstreetmap.org/copyright", fontsize=9, color=COLORS["muted"])
    fig.text(.075, .032, f"ENU origin (WGS84): {lat_deg:g}° latitude, {lon_deg:g}° longitude, {height:g} m ellipsoidal height.",
             fontsize=9, color=COLORS["muted"])
    args.output.parent.mkdir(parents=True, exist_ok=True)
    metadata = {"Title": "Covered-parking road-fusion outage comparison",
                "Description": json.dumps({"run_export_sha256": digest(replay_path),
                    "reference_csv_sha256": digest(reference_path), "road_graph_sha256": digest(args.graph),
                    "windows_s": WINDOWS, "new_map_updates": new_updates,
                    "reference_use": "Reporting only; exported errors are not independent surveyed truth."})}
    fig.savefig(args.output, dpi=180, metadata=metadata)
    plt.close(fig)
    print(json.dumps({"output": str(args.output), "new_map_updates": new_updates,
                      "paired_rmse_m": [p["rmse"].tolist() for p in panels]}, indent=2))


if __name__ == "__main__":
    main()
