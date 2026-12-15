"""Run the pinned Leuven engine with explicit causal or batch publication.

The causal arm publishes only the newest emitting state after each incremental
call. Later Viterbi revisions never replace an already published row. Batch
rows use the final Viterbi path and become available only with the complete
input. Scores are path-ranking values, not calibrated road probabilities.

Leuven retains its lattice history and allows ties beyond max_lattice_width.
This host adapter resets causal history at an explicit limit, reports actual
state counts, and withholds after a post-step storage-budget violation. Those
checks do not establish a hard execution-time or temporary-allocation bound.
"""

from __future__ import annotations

from collections import Counter, defaultdict
from dataclasses import asdict, dataclass
import hashlib
from importlib import metadata
import json
import math
import time


LEUVEN_VERSION = "1.1.4"
SCORE_KIND = "Leuven DistanceMatcher Viterbi log score; maximum per source road"


@dataclass(frozen=True)
class MatcherConfig:
    obs_noise_m: float = 5.0
    dist_noise_m: float = 10.0
    max_dist_m: float = 40.0
    max_lattice_width: int = 16
    max_non_emitting: int = 24
    max_history: int = 512
    max_retained_states: int = 100_000
    max_observations: int = 20_000

    def validate(self):
        for key, value in asdict(self).items():
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{key} must be finite and positive")
            if key.startswith("max_") and key != "max_dist_m" and type(value) is not int:
                raise ValueError(f"{key} must be an integer")


class SearchBudgetExceeded(RuntimeError):
    pass


def _load_engine():
    try:
        version = metadata.version("leuvenmapmatching")
    except metadata.PackageNotFoundError as error:
        raise RuntimeError("Install integration/current_fusion/requirements-benchmark.txt") from error
    if version != LEUVEN_VERSION:
        raise RuntimeError(f"Expected leuvenmapmatching {LEUVEN_VERSION}, found {version}")
    from leuvenmapmatching.map.inmem import InMemMap
    from leuvenmapmatching.matcher.distance import DistanceMatcher
    return InMemMap, DistanceMatcher


def _build_map(graph):
    """Preserve source road IDs and successor lists in Leuven's simple graph."""
    InMemMap, _ = _load_engine()
    edges = graph.get("edges", [])
    if not edges or len(edges) > 50_000:
        raise ValueError("Expected 1..50000 road edges")
    nodes, node_ids, owners, successors = {}, {}, {}, {}
    source = {}

    def node(key, point):
        point = tuple(float(x) for x in point)
        if len(point) != 2 or not all(math.isfinite(x) and abs(x) < 1e7 for x in point):
            raise ValueError("Road points must be finite local east/north coordinates")
        if key in node_ids:
            index = node_ids[key]
            if math.dist(nodes[index][0], point) > 0.1:
                raise ValueError("One topological node has inconsistent coordinates")
        else:
            index = len(nodes)
            node_ids[key] = index
            nodes[index] = (point, [])
        return index

    for edge in edges:
        identity = edge.get("id")
        if not isinstance(identity, str) or not identity or identity in source:
            raise ValueError("Road IDs must be unique nonempty strings")
        source[identity] = edge
    direct_arcs = Counter((edge["start_node_id"], edge["end_node_id"])
                          for edge in edges if len(edge.get("points_enu_m", [])) == 2)
    inserted_midpoints = 0
    for identity, edge in sorted(source.items()):
        points = edge.get("points_enu_m", [])
        if len(points) < 2 or any(len(p) != 2 for p in points):
            raise ValueError(f"Invalid polyline on {identity}")
        if any(math.dist(a, b) <= 1e-6 for a, b in zip(points, points[1:])):
            raise ValueError(f"Degenerate segment on {identity}")
        # Only actual duplicate directed arcs need private midpoints. Extra
        # vertices change Leuven's non-emitting-state score, even on a straight
        # line, so ordinary source geometry must not be subdivided here.
        if len(points) == 2 and direct_arcs[edge["start_node_id"], edge["end_node_id"]] > 1:
            points = [points[0], [(a+b)/2 for a, b in zip(*points)], points[1]]
            inserted_midpoints += 1
        labels = [node(("junction", edge["start_node_id"]), points[0])]
        labels += [node(("shape", identity, i), p) for i, p in enumerate(points[1:-1], 1)]
        labels += [node(("junction", edge["end_node_id"]), points[-1])]
        for first, second in zip(labels, labels[1:]):
            nodes[first][1].append(second)
            owners[first, second] = identity
        successors[identity] = set(edge.get("successors", []))
        if len(successors[identity]) != len(edge.get("successors", [])):
            raise ValueError(f"Duplicate successor on {identity}")
        for following in successors[identity]:
            target = source.get(following)
            if target is None or edge["end_node_id"] != target["start_node_id"]:
                raise ValueError(f"Unknown/disconnected successor {identity} -> {following}")
        if len(owners) > 200_000:
            raise ValueError("Road graph exceeds 200000 geometric legs")

    class RoadMap(InMemMap):
        # No geographic-nearness links: crossing lines with different node IDs
        # remain disconnected. The supplied successor lists own connectivity.
        def edges_nbrto(self, edge):
            identity = owners[tuple(edge)]
            return [item for item in super().edges_nbrto(edge)
                    if (item[0], item[2]) in owners
                    and (owners[item[0], item[2]] == identity
                         or owners[item[0], item[2]] in successors[identity])]

        def edges_closeto(self, loc, max_dist=None, max_elmt=None):
            # Leuven's non-rtree lookup tests endpoint boxes. This small segment
            # index also finds a long segment whose endpoints are both far away.
            radius = float(max_dist)
            low = [math.floor((v-radius)/64) for v in loc[:2]]
            high = [math.floor((v+radius)/64) for v in loc[:2]]
            if (high[0]-low[0]+1)*(high[1]-low[1]+1) > 4096:
                raise SearchBudgetExceeded("Geometry query exceeds 4096 grid cells")
            pairs = set()
            for x in range(low[0], high[0]+1):
                for y in range(low[1], high[1]+1):
                    pairs.update(grid.get((x, y), ()))
                    if len(pairs) > 8192:
                        raise SearchBudgetExceeded("Geometry query exceeds 8192 legs")
            self.peak_query_legs = max(self.peak_query_legs, len(pairs))
            results = []
            for first, second in sorted(pairs):
                p, q = nodes[first][0], nodes[second][0]
                distance, projection, fraction = self.distance_point_to_segment(loc, p, q)
                if distance < radius:
                    results.append((distance, first, p, second, q, projection, fraction))
            results.sort()
            if len(results) > 512:
                raise SearchBudgetExceeded("Initial geometry query exceeds 512 candidates")
            return results if max_elmt is None else results[:max_elmt]

    grid = defaultdict(list)
    references = 0
    for pair in owners:
        p, q = (nodes[i][0] for i in pair)
        low = [math.floor(min(a, b)/64) for a, b in zip(p, q)]
        high = [math.floor(max(a, b)/64) for a, b in zip(p, q)]
        references += (high[0]-low[0]+1)*(high[1]-low[1]+1)
        if references > 2_000_000:
            raise ValueError("Road graph index exceeds 2000000 cell references")
        for x in range(low[0], high[0]+1):
            for y in range(low[1], high[1]+1):
                grid[x, y].append(pair)
    result = RoadMap("frozen-road-graph", use_latlon=False, graph=nodes)
    result.owners, result.peak_query_legs = owners, 0
    result.inserted_midpoints = inserted_midpoints
    return result


def _observations(observations, config):
    if len(observations) > config.max_observations:
        raise ValueError("Observation count exceeds explicit run budget")
    result = []
    for observation in observations:
        epoch = float(observation["epoch_s"])
        available = float(observation.get("available_s", epoch))
        position = tuple(float(v) for v in observation["position_en_m"])
        if (len(position) != 2 or not all(math.isfinite(v) for v in (epoch, available, *position))
                or available < epoch):
            raise ValueError("Invalid observation coordinates or availability time")
        if result and (epoch <= result[-1]["epoch_s"] or available < result[-1]["available_s"]):
            raise ValueError("Observations must have increasing epochs and nondecreasing availability")
        result.append({"epoch_s": epoch, "available_s": available, "position_en_m": position})
    return result


def _frontier(matcher, index):
    column = matcher.lattice.get(index) if matcher.lattice else None
    return ([] if column is None else [m for m in column.values(0)
            if not m.stop and m.delayed <= matcher.expand_now and math.isfinite(m.logprob)])


def _state_count(matcher):
    return sum(len(list(c.values_all())) for c in (matcher.lattice or {}).values())


def _row(observation, published, frontier, owners, retained):
    candidates = {}
    for state in frontier:
        identity = owners[state.edge_m.l1, state.edge_m.l2]
        if identity not in candidates or state.logprob > candidates[identity]["log_score"]:
            candidates[identity] = {"road_edge_id": identity, "log_score": float(state.logprob),
                                    "distance_m": float(state.dist_obs)}
    ranked = sorted(candidates.values(), key=lambda c: (-c["log_score"], c["road_edge_id"]))
    for candidate in ranked:
        candidate["relative_log_score"] = candidate["log_score"] - ranked[0]["log_score"]
    gap = ranked[0]["log_score"] - ranked[1]["log_score"] if len(ranked) > 1 else None
    ambiguous = gap is not None and gap <= 1e-12
    selected = ranked[0]["road_edge_id"] if ranked and not ambiguous else None
    return {"epoch_s": observation["epoch_s"], "available_s": observation["available_s"],
            "published_s": published, "road_edge_id": selected,
            "status": "ambiguous" if ambiguous else "matched" if selected else "unsupported",
            "candidates": ranked, "candidate_scope": "prefix_emitting_frontier",
            "log_score_gap": gap, "score_kind": SCORE_KIND,
            "frontier_states": len(frontier), "retained_states": retained}


def match_trace(graph, observations, *, mode="leuven_causal", config=None):
    """Return immutable publication rows with engine/settings metadata.

    Input observations are {epoch_s, available_s, position_en_m:[east,north]}.
    Availability defaults to acquisition time. Out-of-order input is rejected,
    never reordered using future knowledge. CPU wall time is separate from the
    event-time publication model (which assumes no scheduler/transport delay).
    """
    config = MatcherConfig() if config is None else config
    config.validate()
    if mode not in {"leuven_causal", "leuven_offline"}:
        raise ValueError("Expected leuven_causal or leuven_offline")
    inputs = _observations(observations, config)
    map_con = _build_map(graph)
    _, DistanceMatcher = _load_engine()

    def fresh():
        engine = DistanceMatcher(map_con, obs_noise=config.obs_noise_m, dist_noise=config.dist_noise_m,
                                 max_dist=config.max_dist_m, max_dist_init=config.max_dist_m,
                                 min_prob_norm=0, max_lattice_width=config.max_lattice_width,
                                 non_emitting_states=True, avoid_goingback=True)
        engine.non_emitting_states_maxnb = config.max_non_emitting
        return engine

    rows, resets, durations = [], [], []
    peak_retained = peak_frontier = 0
    if mode == "leuven_causal":
        engine, path = fresh(), []
        for index, observation in enumerate(inputs):
            if len(path) >= config.max_history:
                resets.append({"index": index, "reason": "causal_history_limit"})
                engine, path = fresh(), []
            # Give Leuven a new list: mutating engine.path would invalidate its
            # extension check and skip creation of the new lattice column.
            path = path + [observation["position_en_m"]]
            error = None
            start = time.perf_counter()
            try:
                engine.match(path, expand=len(path) > 1)
            except Exception as cause:
                error = cause
            durations.append(time.perf_counter()-start)
            frontier = _frontier(engine, len(path)-1)
            retained = _state_count(engine)
            row = _row(observation, observation["available_s"], frontier, map_con.owners, retained)
            peak_retained = max(peak_retained, retained)
            peak_frontier = max(peak_frontier, len(frontier))
            if error is not None or retained > config.max_retained_states:
                row["road_edge_id"] = None
                row["status"] = ("resource_limit" if isinstance(error, SearchBudgetExceeded)
                                 or retained > config.max_retained_states else "engine_failure")
                row["reason"] = f"{type(error).__name__}: {error}" if error else "Post-step retained-state budget exceeded"
            rows.append(row)
            if row["status"] in {"unsupported", "resource_limit", "engine_failure"}:
                resets.append({"index": index+1, "reason": row["status"]})
                engine, path = fresh(), []
    else:
        offset = 0
        published = inputs[-1]["available_s"] if inputs else None
        while offset < len(inputs):
            engine = fresh()
            start = time.perf_counter()
            error = None
            try:
                engine.match([o["position_en_m"] for o in inputs[offset:]])
            except Exception as cause:
                error = cause
            durations.append(time.perf_counter()-start)
            retained = _state_count(engine)
            peak_retained = max(peak_retained, retained)
            frontiers = [_frontier(engine, i) for i in range(len(inputs)-offset)]
            if error is not None or retained > config.max_retained_states:
                for observation in inputs[offset:]:
                    row = _row(observation, published, [], map_con.owners, retained)
                    row.update(road_edge_id=None, status="resource_limit" if
                               isinstance(error, SearchBudgetExceeded) or retained > config.max_retained_states
                               else "engine_failure", reason=f"{type(error).__name__}: {error}" if error else
                               "Post-step retained-state budget exceeded")
                    rows.append(row)
                break
            count = next((i for i, f in enumerate(frontiers) if not f), len(frontiers))
            path_states = {}
            if count:
                endpoint = min(frontiers[count-1], key=lambda m: (-m.logprob, m.edge_m.l1, m.edge_m.l2))
                # Pinned Leuven's Viterbi predecessor links, with a stable tie
                # break for serialization. No probability model is replaced.
                state = endpoint
                while state is not None:
                    if state.obs_ne == 0:
                        path_states[state.obs] = state
                    state = min(state.prev, key=lambda m: (-m.logprob, m.obs, m.obs_ne,
                                m.edge_m.l1, m.edge_m.l2), default=None)
            for local in range(count):
                frontier = frontiers[local]
                row = _row(inputs[offset+local], published, frontier, map_con.owners, retained)
                state = path_states.get(local)
                row.update(road_edge_id=None if state is None else map_con.owners[state.edge_m.l1, state.edge_m.l2],
                           status="unsupported" if state is None else "matched", log_score_gap=None)
                rows.append(row)
                peak_frontier = max(peak_frontier, len(frontier))
            offset += count
            if offset < len(inputs):
                rows.append(_row(inputs[offset], published, [], map_con.owners, retained))
                offset += 1
                resets.append({"index": offset, "reason": "unsupported"})

    return {"schema": "road-matcher-comparison-v1", "engine": "leuvenmapmatching.DistanceMatcher",
            "version": LEUVEN_VERSION, "mode": mode, "settings": asdict(config),
            "graph_sha256": hashlib.sha256(json.dumps(graph, sort_keys=True, separators=(",", ":"),
                                                       allow_nan=False).encode()).hexdigest(),
            "graph_sha256_kind": "canonical JSON: sorted keys, compact separators, ASCII escapes",
            "dependencies": {name: metadata.version(name) for name in ("leuvenmapmatching", "numpy", "scipy")},
            "engine_source": "https://pypi.org/project/leuvenmapmatching/1.1.4/",
            "incremental_api": "https://leuvenmapmatching.readthedocs.io/en/latest/usage/incremental.html",
            "publication_model": "input availability; CPU/scheduler delay excluded" if mode == "leuven_causal"
                                 else "complete input availability; CPU/scheduler delay excluded",
            "observation_model": "Fixed position noise and distance transitions. Timestamps schedule publication; "
            "they do not supply a speed model. Input covariances and IMU increments are not used by this adapter.",
            "geometry_note": "Source vertices are retained; private midpoints are added only to preserve duplicate "
            "directed arcs. Leuven's non-emitting-state penalties make scores sensitive to vertex density. "
            "Directed successor lists constrain transitions; movement backward within an arc has a soft penalty.",
            "score_kind": SCORE_KIND, "offline_candidate_note": "Batch selections use the final Viterbi path; "
            "candidate scores still describe each prefix, not smoothed road probabilities.",
            "resource_note": "Lattice width is soft at ties; storage budget checked after each library call. "
            "Counts are stored lattice entries, including delayed/non-emitting states, not process RAM. "
            "Causal history resets are explicit. This is not an embedded RAM or deadline qualification.",
            "graph": {"source_edges": len(graph["edges"]), "geometric_legs": len(map_con.owners),
                      "nodes": len(map_con.graph), "inserted_midpoints": map_con.inserted_midpoints,
                      "peak_query_legs": map_con.peak_query_legs},
            "peak_retained_states": peak_retained, "peak_frontier_states": peak_frontier,
            "status_counts": dict(Counter(row["status"] for row in rows)), "resets": resets,
            "runtime_wall_s": {"total": sum(durations), "max_call": max(durations, default=0),
                               "calls": len(durations)}, "rows": rows}


def vertex_density_diagnostic():
    """Retain a counterexample: identical road geometry, different collinear vertices.

    The supplied coordinates and engine parameters are fixed before evaluation.
    This documents a property of the pinned comparator, not a fitted sensor test
    or a claim that its path scores are representation invariant.
    """
    observations = [{"epoch_s": 0.0, "available_s": 0.1, "position_en_m": [5.0, 0.4]},
                    {"epoch_s": 20.0, "available_s": 20.1, "position_en_m": [95.0, 0.4]}]
    cases = []
    for dense in (False, True):
        lower = [[float(x), 0.0] for x in range(0, 101, 10)] if dense else [[0.0, 0.0], [100.0, 0.0]]
        graph = {"edges": [
            {"id": "lower", "points_enu_m": lower, "start_node_id": 1, "end_node_id": 2, "successors": []},
            {"id": "upper", "points_enu_m": [[0.0, 2.0], [100.0, 2.0]],
             "start_node_id": 3, "end_node_id": 4, "successors": []}]}
        cases.append({"name": "lower_collinear_vertices" if dense else "two_point_roads", "graph": graph,
                      "runs": {mode: match_trace(graph, observations, mode=mode,
                                                 config=MatcherConfig(max_dist_m=10))
                               for mode in ("leuven_causal", "leuven_offline")}})
    return {"schema": "leuven-vertex-density-diagnostic-v1", "engine_version": LEUVEN_VERSION,
            "observations": observations, "cases": cases,
            "interpretation": "Only collinear vertex density changes. A selection change exposes the stock "
            "non-emitting-state scoring assumption; no penalty is tuned to remove the counterexample."}
