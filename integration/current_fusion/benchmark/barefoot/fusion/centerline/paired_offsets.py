"""Compare lateral error relative to identical admitted road segments."""
import gzip
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
CORRIDOR = HERE.parent / "evidence"
CENTERLINE = HERE / "evidence"


def read(path):
    with gzip.open(path, "rt") as stream:
        return {row["epoch_s"]: row for row in json.load(stream)["associations"]}


def offset(row, candidate, window):
    published = row.get("assisted_published_at_s")
    position = row.get("assisted_position_enu_m")
    if published is None or position is None or not window[0] <= published < window[1]:
        return None
    a, b = candidate["segment_enu_m"]
    tangent = candidate["tangent_enu"]
    delta = [position[i]-a[i] for i in range(2)]
    along = sum(x*y for x,y in zip(delta,tangent))
    if not 0 <= along <= math.dist(a,b):
        return None
    return abs(-tangent[1]*delta[0]+tangent[0]*delta[1])


def main():
    cases = json.loads((CENTERLINE/"summary.json").read_text())["cases"]
    results = {}
    for case in cases:
        if case["mask"] is None:
            continue
        name, window = case["variant"], case["mask"]
        results[name] = {}
        for arm in ("native","barefoot"):
            filename = name+"/"+arm+"-window.json.gz"
            old, new = read(CORRIDOR/filename), read(CENTERLINE/filename)
            pairs = []
            for t in sorted(old.keys() & new.keys()):
                row, other = old[t], new[t]
                if row["selected_edge_id"] != other["selected_edge_id"]:
                    raise ValueError("Road selection changed")
                candidate = next((c for c in row["candidates"] if c["edge_id"] == row["selected_edge_id"]), None)
                if candidate is None:
                    continue
                first, second = offset(row,candidate,window), offset(other,candidate,window)
                if first is not None and second is not None:
                    pairs.append((abs(candidate["cross_track_m"]),first,second))
            if not pairs:
                raise ValueError("No comparable finite centerline projections")
            rms = [math.sqrt(sum(row[i]**2 for row in pairs)/len(pairs)) for i in range(3)]
            results[name][arm] = {"comparable_epochs":len(pairs),**dict(zip(("baseline_rms_m","corridor_rms_m","zero_width_rms_m"),rms))}
    with Path(sys.argv[1]).open("x") as stream:
        json.dump(results,stream,indent=2); stream.write("\n")


if __name__ == "__main__":
    main()
