"""Render a dependency-free SVG of the one-second peak abruptness diagnostics."""
from pathlib import Path
import argparse
import gzip
import json
import math

W, H = 1260, 850
LEFT, RIGHT = 86, 1230
PANELS = [(110, "Direct map correction", 4), (345, "Position–velocity impulse", 2),
          (580, "Excess impulse relative to baseline", 3)]
COLORS = {"schmidt_nhc": "#15847e", "nhc_1m": "#bf691b", "baseline": "#64758b"}
LABELS = {"schmidt_nhc": "Schmidt occupancy · NHC", "nhc_1m": "1 m centerline · NHC", "baseline": "Independent baseline"}
GAPS = [(1122.5, 1250.), (1447., 1506.)]
BOTTOM = 0.001
TOP = 10.
H_PANEL = 170.


def draw(data):
    first = min(v[0][0] for v in data.values())
    last = max(v[-1][0] for v in data.values())
    def x(t):
        return LEFT + (t - first) / (last - first) * (RIGHT - LEFT)
    def y(v, top):
        value = max(BOTTOM, min(TOP, v))
        return top + H_PANEL * math.log10(TOP / value) / math.log10(TOP / BOTTOM)
    fragments = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}">',
        '<rect width="100%" height="100%" fill="#fff"/>',
        '<g font-family="Arial, sans-serif" fill="#172c45">',
        '<text x="86" y="40" font-size="26" font-weight="700">Map-aiding abruptness over the full covered-parking drive</text>',
        '<text x="86" y="70" font-size="15">One-second maxima from full-rate navigation and actual applied road corrections · log scale</text>',
    ]
    # Legend on its own line above the first panel.
    for xpos, mode in ((LEFT, "baseline"), (345, "schmidt_nhc"), (640, "nhc_1m")):
        fragments.append(f'<line x1="{xpos}" y1="89" x2="{xpos+21}" y2="89" stroke="{COLORS[mode]}" stroke-width="3"/>')
        fragments.append(f'<text x="{xpos+28}" y="94" font-size="13">{LABELS[mode]}</text>')
    for top, label, column in PANELS:
        fragments.append(f'<text x="{LEFT}" y="{top-7}" font-size="15" font-weight="700">{label} (m)</text>')
        for lo, hi in GAPS:
            fragments.append(f'<rect x="{x(lo):.2f}" y="{top}" width="{x(hi)-x(lo):.2f}" height="{H_PANEL}" fill="#e7edf4"/>')
        for value in (0.001, 0.01, 0.1, 1., 10.):
            yy = y(value, top)
            fragments.append(f'<line x1="{LEFT}" y1="{yy:.2f}" x2="{RIGHT}" y2="{yy:.2f}" stroke="#d7dfe8"/>')
            fragments.append(f'<text x="{LEFT-9}" y="{yy+4:.2f}" text-anchor="end" font-size="12">{value:g}</text>')
        for t in range(200, 2200, 200):
            xx = x(t)
            if xx > RIGHT:
                continue
            fragments.append(f'<line x1="{xx:.2f}" y1="{top}" x2="{xx:.2f}" y2="{top+H_PANEL}" stroke="#edf1f5"/>')
            fragments.append(f'<text x="{xx:.2f}" y="{top+H_PANEL+16}" text-anchor="middle" font-size="11">{t}</text>')
        xx = x(540)
        fragments.append(f'<line x1="{xx:.2f}" y1="{top}" x2="{xx:.2f}" y2="{top+H_PANEL}" stroke="#8c99a6" stroke-dasharray="4 4"/>')
        if column == 2:
            # Baseline is identical in both replays.
            track = data["schmidt_nhc"]
            points = " ".join(f"{x(r[0]):.2f},{y(r[1],top):.2f}" for r in track)
            fragments.append(f'<polyline points="{points}" fill="none" stroke="{COLORS["baseline"]}" stroke-width="1.1" opacity=".8"/>')
        for mode in ("nhc_1m", "schmidt_nhc"):
            for row in data[mode]:
                value = row[column]
                if value <= BOTTOM:
                    continue
                xx, yy = x(row[0]), y(value, top)
                fragments.append(f'<circle cx="{xx:.2f}" cy="{yy:.2f}" r="1.55" fill="{COLORS[mode]}" opacity=".72"/>')
        fragments.append(f'<line x1="{LEFT}" y1="{top+H_PANEL}" x2="{RIGHT}" y2="{top+H_PANEL}" stroke="#95a2af"/>')
    fragments.append('<text x="660" y="815" text-anchor="middle" font-size="14">Publication time (s) · shaded regions: natural GNSS acquisition gaps · dashed line: centerline-lock activation</text>')
    fragments.append('</g></svg>')
    return '\n'.join(fragments)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeline", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    opts = parser.parse_args()
    timeline = json.loads(gzip.decompress(opts.timeline.read_bytes()))
    opts.output.write_text(draw(timeline))
