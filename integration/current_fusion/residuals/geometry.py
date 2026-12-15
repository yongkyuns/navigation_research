"""Reference-to-frozen-road geometry, with explicit association conditioning.

Distances and signed residuals describe reference/map agreement, not map error
alone. Every reference row is retained. The primary projection needs finite
support, usable course, and a separated alternative; missing alternatives are
censored by the declared search radius. No navigation estimate enters this file.
"""
from __future__ import annotations

from collections import defaultdict
import math
import numpy as np
from scipy.spatial import cKDTree

from prepare_map import project_enu

SEARCH_RADIUS_M = 100.0
MIN_SPEED_MPS = 3.0
MAX_HEADING_DEG = 30.0
MIN_COMPETITOR_MARGIN_M = 4.0
PROXY_SPACING_M = 20.0
EQUIVALENT_PROJECTION_M = 1e-7  # Below the frozen map's one-micrometre rounding.
CANDIDATE_FIELDS = ("road_id", "piece_id", "station_m", "road_length_m",
                    "residual_m", "distance_m", "normal_e", "normal_n",
                    "direction", "finite_support", "heading_deg", "closed_way")


def _vector(value, shape, name):
    try:
        array = np.asarray(value, dtype=float)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"Invalid {name}") from exc
    if array.shape != shape or not np.isfinite(array).all():
        raise ValueError(f"Require finite {name} with shape {shape}")
    return array


def _canonical_legs(graph):
    """Deduplicate reverse edges and accumulate station in original-way order."""
    if (graph.get("schema") != "road-graph-enu-v1" or type(graph.get("schema_version")) is not int
            or graph["schema_version"] != 1):
        raise ValueError("Require the frozen road-graph-enu-v1 schema")
    if not isinstance(graph.get("edges"), list) or not graph["edges"]:
        raise ValueError("Road graph has no edges")
    pieces, seen = {}, set()
    for edge in graph["edges"]:
        try:
            identity = edge["id"]
            way, first, last, direction = map(int, identity.split(":"))
        except (KeyError, TypeError, ValueError, AttributeError) as exc:
            raise ValueError("Malformed source-way edge identity") from exc
        if (way <= 0 or first < 0 or last <= first or direction not in (-1, 1)
                or identity != f"{way}:{first}:{last}:{direction}" or identity in seen
                or type(edge.get("source_way_id")) is not int or edge["source_way_id"] != way
                or type(edge.get("direction")) is not int or edge["direction"] != direction):
            raise ValueError("Inconsistent or duplicate source-way edge identity")
        seen.add(identity)
        points = np.asarray(edge.get("points_enu_m"), dtype=float)
        if (points.ndim != 2 or points.shape[1:] != (2,) or len(points) < 2
                or not np.isfinite(points).all()):
            raise ValueError("Require finite road polylines with at least two points")
        if direction == -1:
            points = points[::-1]
        lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
        if not np.isfinite(lengths).all() or np.any(lengths <= 0):
            raise ValueError("Road polyline has a zero or nonfinite leg")
        allowed = {"no": {-1, 1}, "yes": {1}, "-1": {-1}}
        if edge.get("oneway", "no") not in allowed or direction not in allowed[edge.get("oneway", "no")]:
            raise ValueError("Edge contradicts its one-way tag")
        key = (way, first, last)
        if key in pieces:
            piece = pieces[key]
            if (not np.array_equal(piece["points"], points)
                    or any(piece["edge"].get(k) != edge.get(k) for k in ("oneway", "layer", "highway"))):
                raise ValueError("Reverse edges disagree on physical road geometry")
            piece["directions"].add(direction)
        else:
            pieces[key] = {"points": points, "directions": {direction}, "edge": edge}
    by_way = defaultdict(list)
    for key, piece in pieces.items():
        by_way[key[0]].append((key, piece))
    legs = []
    for way, sections in sorted(by_way.items()):
        offset, previous_end, previous_index, first_leg = 0.0, None, 0, len(legs)
        for (way, first, last), piece in sorted(sections):
            points = piece["points"]
            if (first != previous_index or
                    (previous_end is not None and not np.array_equal(previous_end, points[0]))):
                raise ValueError("Cannot recover full source-way station from discontinuous pieces")
            for begin, end in zip(points[:-1], points[1:]):
                length = float(np.linalg.norm(end - begin))
                legs.append({"begin": begin, "end": end, "length": length,
                             "road_id": way, "piece_id": f"{way}:{first}:{last}",
                             "station_start_m": offset, "allowed_directions": sorted(piece["directions"]),
                             "layer": piece["edge"].get("layer"), "highway": piece["edge"].get("highway")})
                offset += length
            previous_end, previous_index = points[-1], last
        if not math.isfinite(offset):
            raise ValueError("Nonfinite source-way length")
        for leg in legs[first_leg:]:
            leg["road_length_m"] = offset
            leg["closed_way"] = bool(np.array_equal(legs[first_leg]["begin"], previous_end))
    return legs


def _candidate_order(candidate):
    return (candidate["distance_m"], candidate["heading_deg"] if candidate["heading_deg"] is not None else 180.0,
            candidate["road_id"], candidate["station_m"], candidate["piece_id"])


def _equivalent(left, right):
    station_difference = abs(left["station_m"] - right["station_m"])
    same_station = station_difference <= EQUIVALENT_PROJECTION_M
    if left["closed_way"] and right["closed_way"]:
        same_station |= abs(station_difference - left["road_length_m"]) <= EQUIVALENT_PROJECTION_M
    return (left["road_id"] == right["road_id"]
            and same_station
            and math.hypot(left["point_e"] - right["point_e"], left["point_n"] - right["point_n"]) <= EQUIVALENT_PROJECTION_M)


def _distinct_projections(candidates):
    """Adjacent vertex projections are one hypothesis; distant way stations are not."""
    ordered = sorted(candidates, key=lambda c: (c["road_id"], c["station_m"], _candidate_order(c)))
    result, first_by_way = [], {}
    for candidate in ordered:
        if result and _equivalent(result[-1], candidate):
            result[-1] = min((result[-1], candidate), key=_candidate_order)
        elif candidate["road_id"] in first_by_way and _equivalent(result[first_by_way[candidate["road_id"]]], candidate):
            first = first_by_way[candidate["road_id"]]
            result[first] = min((result[first], candidate), key=_candidate_order)
        else:
            first_by_way.setdefault(candidate["road_id"], len(result))
            result.append(candidate)
    return sorted(result, key=_candidate_order)


class RoadGeometry:
    """One host spatial index over original finite legs, never densified geometry."""

    def __init__(self, graph, search_radius_m=SEARCH_RADIUS_M):
        if not isinstance(graph, dict):
            raise ValueError("Road graph must be an object")
        try:
            radius = float(search_radius_m)
        except (TypeError, ValueError) as exc:
            raise ValueError("Search radius must be positive and finite") from exc
        if isinstance(search_radius_m, bool) or not math.isfinite(radius) or radius <= 0:
            raise ValueError("Search radius must be positive and finite")
        self.radius = radius
        self.origin = _vector(graph.get("origin_lla_deg_m"), (3,), "map origin").tolist()
        project_enu(self.origin, self.origin)  # Apply the shared geographic range checks.
        self.bounds = graph.get("bbox_south_west_north_east")
        if self.bounds is not None:
            self.bounds = _vector(self.bounds, (4,), "map query bounds").tolist()
            south, west, north, east = self.bounds
            if not -90 <= south < north <= 90 or not -180 <= west < east <= 180:
                raise ValueError("Invalid map query bounds")
        self.legs = _canonical_legs(graph)
        self.begin = np.asarray([leg["begin"] for leg in self.legs])
        self.length = np.asarray([leg["length"] for leg in self.legs])
        self.tangent = (np.asarray([leg["end"] for leg in self.legs]) - self.begin) / self.length[:, None]
        self.normal = np.stack((-self.tangent[:, 1], self.tangent[:, 0]), axis=1)
        self.forward = np.asarray([1 in leg["allowed_directions"] for leg in self.legs])
        self.reverse = np.asarray([-1 in leg["allowed_directions"] for leg in self.legs])
        centers, owners = [], []
        for k, leg in enumerate(self.legs):
            divisions = max(1, math.ceil(leg["length"] / PROXY_SPACING_M))
            points = np.linspace(leg["begin"], leg["end"], divisions + 1)
            centers.extend(points)
            owners.extend([k] * len(points))
        self.proxy_owner = np.asarray(owners)
        self.tree = cKDTree(np.asarray(centers))
        lat, lon = np.deg2rad(self.origin[:2])
        self.basis = np.array([[-math.sin(lon), math.cos(lon), 0.0],
                               [-math.sin(lat)*math.cos(lon), -math.sin(lat)*math.sin(lon), math.cos(lat)]])

    def candidate_legs(self, position):
        """Exact radius enumeration: a finite projection is <=10m from a proxy."""
        position = _vector(position, (2,), "reference EN position")
        radius = np.nextafter(self.radius + PROXY_SPACING_M / 2, math.inf)
        owners = self.proxy_owner[self.tree.query_ball_point(position, radius)]
        ids = np.unique(owners)
        along = np.einsum("ij,ij->i", position - self.begin[ids], self.tangent[ids])
        projected = self.begin[ids] + self.tangent[ids] * np.clip(along, 0, self.length[ids])[:, None]
        distance = np.linalg.norm(position - projected, axis=1)
        inside = distance <= self.radius
        return ids[inside], along[inside], projected[inside], distance[inside]

    def associate_xy(self, position, velocity):
        """Associate a planar sample; public reference ingestion supplies its time."""
        position = _vector(position, (2,), "reference EN position")
        velocity = _vector(velocity, (2,), "reference EN velocity")
        speed = math.hypot(*velocity)
        if not math.isfinite(speed):
            raise ValueError("Reference speed is nonfinite")
        ids, along, projected, distance = self.candidate_legs(position)
        finite = (along >= 0) & (along <= self.length[ids])
        course_usable = speed >= MIN_SPEED_MPS
        cosine = np.clip(self.tangent[ids] @ (velocity / speed), -1, 1) if course_usable else np.zeros(len(ids))
        legal_cosine = np.maximum(np.where(self.forward[ids], cosine, -2), np.where(self.reverse[ids], -cosine, -2))
        heading = np.degrees(np.arccos(np.clip(legal_cosine, -1, 1))) if course_usable else np.full(len(ids), np.nan)
        heading_ok = heading <= MAX_HEADING_DEG + 1e-12  # Angular roundoff at the declared boundary only.
        cache = {}

        def candidate(j):
            if j not in cache:
                k = int(ids[j]); leg = self.legs[k]
                direction = (1 if cosine[j] >= 0 else -1) if course_usable else None
                cache[j] = {"road_id": leg["road_id"], "piece_id": leg["piece_id"],
                            "station_m": float(leg["station_start_m"] + np.clip(along[j], 0, self.length[k])),
                            "road_length_m": leg["road_length_m"],
                            "closed_way": leg["closed_way"],
                            "residual_m": float(self.normal[k] @ (position - projected[j])),
                            "distance_m": float(distance[j]), "normal_e": float(self.normal[k, 0]),
                            "normal_n": float(self.normal[k, 1]), "direction": direction,
                            "finite_support": bool(finite[j]), "heading_deg": float(heading[j]) if course_usable else None,
                            "direction_allowed": direction in leg["allowed_directions"] if course_usable else None,
                            "allowed_directions": leg["allowed_directions"],
                            "endpoint_excess_m": float(max(-along[j], along[j] - self.length[k], 0.0)),
                            "point_e": float(projected[j, 0]), "point_n": float(projected[j, 1]),
                            "layer": leg["layer"], "highway": leg["highway"]}
            return cache[j]

        nearest = None
        if len(ids):
            nearest = min((candidate(int(j)) for j in np.flatnonzero(distance <= distance.min() + EQUIVALENT_PROJECTION_M)),
                          key=lambda c: (c["heading_deg"] if c["heading_deg"] is not None else 180.,
                                         not c["finite_support"], c["road_id"], c["station_m"], c["piece_id"]))
        alternatives = _distinct_projections([candidate(int(j)) for j in np.flatnonzero(finite & heading_ok)])
        best = alternatives[0] if alternatives else None
        competitor = alternatives[1] if len(alternatives) > 1 else None
        margin = competitor["distance_m"] - best["distance_m"] if competitor else None
        lower_margin = margin if competitor else self.radius - best["distance_m"] if best else None
        exclusions = []
        if not len(ids):
            exclusions.append("no_geometry_within_radius")
        if not course_usable:
            exclusions.append("low_speed")
        if len(ids) and not finite.any():
            exclusions.append("endpoint_extrapolation")
        if course_usable and len(ids) and not heading_ok.any():
            exclusions.append("heading_mismatch")
        if course_usable and finite.any() and heading_ok.any() and best is None:
            exclusions.append("no_joint_finite_heading_support")
        if best and lower_margin < MIN_COMPETITOR_MARGIN_M:
            exclusions.append("ambiguous_geometry" if competitor else "competitor_censored")
        per_way = {}
        for item in alternatives:
            per_way.setdefault(item["road_id"], item)
        result = {field: best[field] if best else None for field in CANDIDATE_FIELDS}
        result.update(reference_e=float(position[0]), reference_n=float(position[1]), speed_mps=speed,
                      search_radius_m=self.radius, eligible=best is not None and not exclusions,
                      reason=exclusions[0] if exclusions else "eligible", exclusion_reasons=exclusions,
                      physical_nearest=nearest, physical_nearest_censored=nearest is None,
                      physical_nearest_distance_lower_bound_m=self.radius if nearest is None else nearest["distance_m"],
                      physical_nearest_disagreement=not _equivalent(nearest, best) if nearest and best else None,
                      competitor_distance_m=competitor["distance_m"] if competitor else None,
                      competitor_distance_lower_bound_m=competitor["distance_m"] if competitor else self.radius,
                      competitor_censored=competitor is None, margin_m=margin, margin_lower_bound_m=lower_margin,
                      ambiguity_same_way=bool(best and competitor and margin < MIN_COMPETITOR_MARGIN_M and best["road_id"] == competitor["road_id"]),
                      candidate_count=len(alternatives), candidate_way_count=len(per_way),
                      alternatives=alternatives[:3], way_alternatives=list(per_way.values())[:3])
        return result


def associate_reference(graph, samples, *, search_radius_m=SEARCH_RADIUS_M):
    """Return one row per full reference sample, including every rejected sample.

    Canonical normals/stations follow the original OSM way. ``direction`` is
    observed travel relative to that orientation, so reversing travel changes
    direction but never changes the sign convention of the physical residual.
    ``alternatives`` retains up to three distinct projections, including separate
    stations on one way; ``way_alternatives`` is a separate per-way summary.
    A null competitor has only a radius-derived distance/margin lower bound.
    """
    geometry = RoadGeometry(graph, search_radius_m)
    rows, previous_time = [], -math.inf
    for sample in samples:
        try:
            values = _vector([sample[k] for k in ("t_s", "lat_deg", "lon_deg", "height_m", "vn_mps", "ve_mps", "vd_mps")],
                             (7,), "reference row")
        except (KeyError, TypeError) as exc:
            raise ValueError("Reference row is missing a required field") from exc
        time, latitude, longitude, height, vn, ve, vd = values
        if time <= previous_time:
            raise ValueError("Reference timestamps must be strictly increasing")
        previous_time = time
        position = project_enu([latitude, longitude, height], geometry.origin)[:2]
        lat, lon = math.radians(latitude), math.radians(longitude)
        north = np.array([-math.sin(lat)*math.cos(lon), -math.sin(lat)*math.sin(lon), math.cos(lat)])
        east = np.array([-math.sin(lon), math.cos(lon), 0.0])
        down = np.array([-math.cos(lat)*math.cos(lon), -math.cos(lat)*math.sin(lon), -math.sin(lat)])
        row = geometry.associate_xy(position, geometry.basis @ (north*vn + east*ve + down*vd))
        row["t_s"] = float(time)
        bounds = geometry.bounds
        row["inside_query_extent"] = (bool(bounds[0] <= latitude <= bounds[2] and bounds[1] <= longitude <= bounds[3])
                                      if bounds is not None else None)
        rows.append(row)
    if not rows:
        raise ValueError("Reference stream is empty")
    return rows
