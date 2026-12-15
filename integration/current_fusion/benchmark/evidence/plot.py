"""Plot retained scored rows; requires matplotlib (captured version 3.10.8)."""
from pathlib import Path
import csv
import gzip

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent


def read(name):
    with gzip.open(ROOT / name, "rt", newline="") as stream:
        return list(csv.DictReader(stream))


def main():
    epochs = read("outdoor_120s-epochs.csv.gz")
    ellipses = read("outdoor_120s-ellipse.csv.gz")
    plt.rcParams.update({"font.size": 11, "axes.spines.top": False,
                         "axes.spines.right": False, "svg.fonttype": "none",
                         "svg.hashsalt": "road-benchmark-20261214"})
    fig, axes = plt.subplots(2, 1, figsize=(10, 7.5), sharex=True,
                             gridspec_kw={"height_ratios": [1.15, 1]})
    arms = [("none", "baseline", "Map-free baseline", "#586470"),
            ("current_outage", "current_outage", "Current matcher", "#1769aa"),
            ("known_outage", "known_outage", "Supplied road identities", "#c26b0e")]
    for epoch_arm, ellipse_arm, label, color in arms:
        rows = [r for r in epochs if r["arm"] == epoch_arm]
        error = "baseline_reference_error_m" if epoch_arm == "none" else "assisted_reference_error_m"
        clock = "published_at_s" if epoch_arm == "none" else "assisted_published_at_s"
        axes[0].plot([float(r[clock])-700 for r in rows],
                     [float(r[error]) for r in rows], color=color, label=label, lw=1.7)
        rows = [r for r in ellipses if r["arm"] == ellipse_arm]
        axes[1].plot([float(r["published_at_s"])-700 for r in rows],
                     [float(r["normalized_squared_error"]) for r in rows], color=color, lw=1.7)
    axes[0].set_ylabel("Horizontal reference error (m)")
    axes[0].set_title("Outputs available during the 120-second GNSS outage", loc="left", pad=13)
    axes[0].legend(loc="upper right", frameon=False, fontsize=10)
    axes[0].set_ylim(bottom=0)
    axes[1].set_yscale("log")
    axes[1].axhline(5.991464547, color="#9a2733", ls="--", lw=1.1)
    axes[1].text(1, 7.5, "Nominal 95% ellipse boundary", color="#9a2733", fontsize=10)
    axes[1].set_ylabel("Squared error normalized by covariance")
    axes[1].set_xlabel("Seconds since GNSS acquisition mask began")
    for ax in axes:
        ax.grid(alpha=0.2)
        ax.set_xlim(0, 120)
    fig.text(0.09, 0.045, "Reference evaluated at each physical state epoch; published state age is about 100.5 ms.", fontsize=10, color="#586470")
    fig.text(0.09, 0.02, "One recorded drive; provisional supplied-road labels. Reference uncertainty is excluded.", fontsize=10, color="#586470")
    fig.tight_layout(rect=(0, 0.08, 1, 1))
    fig.savefig(ROOT / "outdoor-120s.png", dpi=180)
    fig.savefig(ROOT / "outdoor-120s.svg", metadata={"Date": None})
    plt.close(fig)


if __name__ == "__main__":
    main()
