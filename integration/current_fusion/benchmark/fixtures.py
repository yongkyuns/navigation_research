"""Small authored road worlds with exact association labels.

These are position-trace fixtures, not simulated IMU/GNSS recordings. Geometry
and occupied roads are authored first. Independent noise and a correlated drift
then perturb observations; no estimated trajectory is used to create the map.
"""

from __future__ import annotations

import math
import random


def edge(name, points, nodes, successors=(), *, layer=0):
    return {"id": name, "source_way_id": nodes[0], "points_enu_m": points,
            "start_node_id": nodes[0], "end_node_id": nodes[1],
            "successors": list(successors), "half_width_m": 3.0,
            "width_source": "authored_simulation_world", "highway": "residential",
            "direction": 1, "layer": layer, "tags": {}}


def worlds():
    """Geometry and travel schedule. A null road means explicitly unsupported."""
    cases = {
        "straight": ([edge("straight", [[-10, 0], [610, 0]], [1, 2])],
                     [(0, 120, [0, 0], [600, 0], "straight")]),
        "turn": ([edge("east", [[-10, 0], [200, 0]], [1, 2], ["north"]),
                  edge("north", [[200, 0], [200, 200]], [2, 3], ["west"]),
                  edge("west", [[200, 200], [-10, 200]], [3, 4])],
                 [(0, 40, [0, 0], [200, 0], "east"),
                  (40, 80, [200, 0], [200, 200], "north"),
                  (80, 120, [200, 200], [0, 200], "west")]),
        "fork": ([edge("approach", [[-10, 0], [100, 0]], [1, 2], ["upper", "lower"]),
                  edge("upper", [[100, 0], [510, 160]], [2, 3]),
                  edge("lower", [[100, 0], [510, -160]], [2, 4])],
                 [(0, 20, [0, 0], [100, 0], "approach"),
                  (20, 100, [100, 0], [500, 156.09756097560975], "upper")]),
        "parallel": ([edge("occupied", [[-10, 0], [610, 0]], [1, 2]),
                      edge("parallel", [[-10, 12], [610, 12]], [3, 4])],
                     [(0, 120, [0, 0], [600, 0], "occupied")]),
        "disconnected_crossing": (
            [edge("ground", [[-10, 0], [610, 0]], [1, 2]),
             edge("bridge", [[300, -300], [300, 300]], [3, 4], layer=1)],
            [(0, 120, [0, 0], [600, 0], "ground")]),
        "missing_road": ([edge("mapped", [[-10, 0], [200, 0]], [1, 2])],
                         [(0, 40.25, [0, 0], [200, 0], "mapped"),
                          (40.25, 100, [200, 0], [500, 180], None)]),
        "revisit": (
            [edge("east", [[0, 0], [150, 0]], [1, 2], ["north"]),
             edge("north", [[150, 0], [150, 150]], [2, 3], ["west"]),
             edge("west", [[150, 150], [0, 150]], [3, 4], ["south"]),
             edge("south", [[0, 150], [0, 0]], [4, 1], ["east"])],
            [(offset + a, offset + b, p, q, name)
             for offset in (0, 120)
             for a, b, p, q, name in (
                 (0, 30, [0, 0], [150, 0], "east"),
                 (30, 60, [150, 0], [150, 150], "north"),
                 (60, 90, [150, 150], [0, 150], "west"),
                 (90, 120, [0, 150], [0, 0], "south"))]),
    }
    arc = [[120 * math.sin(i * math.pi / 48), 120 * (1 - math.cos(i * math.pi / 48))]
           for i in range(25)]
    cases["curve"] = ([edge("curve", arc, [1, 2])],
                       [(i * 2.5, (i + 1) * 2.5, a, b, "curve")
                        for i, (a, b) in enumerate(zip(arc, arc[1:]))])
    return cases


def make_fixture(name: str, seed: int = 20261214) -> dict:
    edges, segments = worlds()[name]
    graph = {"schema": "road-graph-enu-v1", "schema_version": 1,
             "origin_lla_deg_m": [43.474, -79.71, 0.0],
             "map_horizontal_sigma_m": 1.5,
             "source": {"kind": "authored_association_fixture", "case": name},
             "edges": edges}
    rng = random.Random(seed)
    observations, labels = [], []
    # One shared measurement offset per trace, plus a smooth outage drift.
    # These are prescribed stress inputs, not a fitted GNSS/INS error model.
    shared = [rng.gauss(0, 0.5), rng.gauss(0, 0.5)]
    duration = segments[-1][1]
    for step in range(int(duration * 2)):
        t = step * 0.5
        start, end, a, b, occupied = next(s for s in segments if s[0] <= t < s[1])
        fraction = (t - start) / (end - start)
        truth = [a[i] + fraction * (b[i] - a[i]) for i in range(2)]
        velocity = [(b[i] - a[i]) / (end - start) for i in range(2)]
        speed = math.hypot(*velocity)
        normal = [-velocity[1] / speed, velocity[0] / speed]
        drift = 12.0 * math.sin(math.pi * (t - 30) / 60) ** 2 if 30 <= t < 90 else 0.0
        # At the fork the drift points toward the competing branch.
        drift *= -1 if name == "fork" else 1
        position = [truth[i] + shared[i] + drift * normal[i] + rng.gauss(0, 1.2)
                    for i in range(2)]
        observations.append({"epoch_s": t, "available_s": t + 0.1,
                             "position_en_m": position,
                             "velocity_en_mps": [v + rng.gauss(0, 0.2) for v in velocity],
                             "covariance_en_m2": [[9.0, 0.0], [0.0, 9.0]]})
        labels.append({"epoch_s": t, "road_edge_id": occupied,
                       "truth_position_en_m": truth})
    return {"schema": "road-association-fixture-v1", "name": name, "seed": seed,
            "label_kind": "exact_authored_simulation", "graph": graph,
            "observations": observations, "labels": labels,
            "limitations": ["Position traces, not a GNSS/IMU sensor simulation",
                            "Reported covariance is a matcher input, not calibrated trace truth",
                            "Instantaneous corners test topology, not vehicle dynamics"]}


def association_score(rows: list[dict], labels: list[dict]) -> dict:
    """Keep wrong selections and unsupported epochs in the denominator."""
    if len(rows) != len(labels):
        raise ValueError("Matcher must retain one published result per input observation")
    counts = {key: 0 for key in ("labeled", "correct", "wrong", "withheld",
                                "unsupported", "unsupported_selected", "unsupported_withheld")}
    delays = []
    for row, label in zip(rows, labels):
        if row["epoch_s"] != label["epoch_s"]:
            raise ValueError("Matcher/label timestamps differ")
        epoch, available, published = row["epoch_s"], row.get("available_s", row["epoch_s"]), row["published_s"]
        if not all(math.isfinite(t) for t in (epoch, available, published)) or not epoch <= available <= published:
            raise ValueError("Invalid acquisition, availability or publication time")
        selected, truth = row.get("road_edge_id"), label["road_edge_id"]
        if truth is None:
            counts["unsupported"] += 1
            counts["unsupported_withheld" if selected is None else "unsupported_selected"] += 1
        else:
            counts["labeled"] += 1
            counts["withheld" if selected is None else "correct" if selected == truth else "wrong"] += 1
        delays.append(published - epoch)
    return {**counts, "rows": len(rows),
            "correct_fraction_of_labeled": counts["correct"] / counts["labeled"] if counts["labeled"] else None,
            "mean_publication_delay_s": sum(delays) / len(delays) if delays else None,
            "max_publication_delay_s": max(delays, default=None),
            "confidence_calibration": "not_established; engine scores have different meanings"}
