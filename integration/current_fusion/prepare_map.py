#!/usr/bin/env python3
"""Freeze independent OSM roads as a directed graph for the shared evaluator.

Only map data enter the compiler. Optional GNSS coverage statistics describe the
query extent; they neither select roads nor establish road-association accuracy.
The output has no native-bridge, NumPy, browser, or live-service dependency.
"""

from __future__ import annotations

import argparse
from collections import Counter, defaultdict
import csv
from datetime import datetime, timezone
import gzip
import hashlib
import json
import math
from pathlib import Path
import re
import urllib.parse
import urllib.request


HERE = Path(__file__).resolve().parent
MAPS = HERE / "maps"
ORIGIN = (43.474, -79.710, 0.0)  # Same fixed ENU frame as the historical map.
EXPANDED_BBOX = (43.440, -79.750, 43.492, -79.656)
HIGHWAYS = (
    "motorway", "trunk", "primary", "secondary", "tertiary", "unclassified",
    "residential", "service", "living_street", "motorway_link", "trunk_link",
    "primary_link", "secondary_link", "tertiary_link",
)
HALF_WIDTH_M = 6.0
MAP_SIGMA_M = 1.5  # Historical experiment prior, not an OSM accuracy claim.
ROAD_TAGS = {
    "name", "ref", "service", "lanes", "lanes:forward", "lanes:backward",
    "width", "est_width", "oneway", "oneway:conditional", "junction", "layer",
    "bridge", "tunnel", "covered", "indoor", "level", "access", "vehicle",
    "motor_vehicle", "motorcar", "access:conditional", "vehicle:conditional",
    "motor_vehicle:conditional", "motorcar:conditional",
}


def _finite(value, name):
    if isinstance(value, bool):
        raise ValueError(f"{name} must be a finite number")
    try:
        value = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be a finite number") from exc
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    return value


def _lla(values):
    if not isinstance(values, (list, tuple)) or len(values) != 3:
        raise ValueError("Expected latitude, longitude, ellipsoid height")
    lat, lon, height = (_finite(v, "coordinate") for v in values)
    if not -90 <= lat <= 90 or not -180 <= lon <= 180:
        raise ValueError("Latitude/longitude out of range")
    return lat, lon, height


def _bbox(values):
    if not isinstance(values, (list, tuple)) or len(values) != 4:
        raise ValueError("Expected south, west, north, east query bounds")
    south, west, north, east = (_finite(v, "query bound") for v in values)
    if not -90 <= south < north <= 90 or not -180 <= west < east <= 180:
        raise ValueError("Invalid query bounds; antimeridian wrapping is unsupported")
    return south, west, north, east


def _id(value):
    if type(value) is not int or value <= 0:
        raise ValueError("OSM identifiers must be positive integers")
    return value


def _ecef(lla):
    lat, lon, height = _lla(lla)
    lat, lon = math.radians(lat), math.radians(lon)
    sin_lat, cos_lat = math.sin(lat), math.cos(lat)
    e2 = 6.6943799901413165e-3
    radius = 6378137.0 / math.sqrt(1.0 - e2 * sin_lat * sin_lat)
    return ((radius + height) * cos_lat * math.cos(lon),
            (radius + height) * cos_lat * math.sin(lon),
            (radius * (1.0 - e2) + height) * sin_lat)


def project_enu(lla, origin=ORIGIN):
    """WGS84 ECEF difference projected into one fixed east/north/up frame."""
    origin = _lla(origin)
    delta = [a - b for a, b in zip(_ecef(lla), _ecef(origin))]
    lat, lon = map(math.radians, origin[:2])
    s, c, sl, cl = math.sin(lat), math.cos(lat), math.sin(lon), math.cos(lon)
    return [sum(a * b for a, b in zip(row, delta)) for row in
            ((-sl, cl, 0.0), (-s * cl, -s * sl, c), (c * cl, c * sl, s))]


def _tags(element):
    tags = element.get("tags", {})
    if not isinstance(tags, dict) or any(
        not isinstance(k, str) or not isinstance(v, str) for k, v in tags.items()
    ):
        raise ValueError("OSM tags must be a string dictionary")
    return tags


def _oneway(tags):
    if "oneway:conditional" in tags:
        return "unknown"
    value = tags.get("oneway", "yes" if tags.get("junction") == "roundabout"
                     or tags.get("highway") == "motorway" else "no").lower()
    return {"yes": "yes", "true": "yes", "1": "yes", "-1": "-1",
            "no": "no", "false": "no", "0": "no"}.get(value, "unknown")


def _width(tags):
    raw = tags.get("width")
    if raw is None:
        return HALF_WIDTH_M, "assumed_12m_full_width"
    # Do not silently treat lanes, width:lanes, or an unknown unit as metres.
    match = re.fullmatch(r"\s*(\d+(?:\.\d+)?|\.\d+)\s*(?:m)?\s*", raw)
    if match and 0 < float(match[1]) < math.inf:
        return float(match[1]) / 2.0, "osm_width_tag_unsurveyed"
    return HALF_WIDTH_M, "assumed_12m_full_width_invalid_tag"


def compile_graph(document, metadata, origin=ORIGIN):
    """Build physical connectivity from node IDs; crossings never create edges."""
    origin = _lla(origin)
    if not isinstance(metadata, dict):
        raise ValueError("Expected OSM source metadata")
    bounds = _bbox(metadata.get("bbox_south_west_north_east"))
    if not isinstance(document, dict) or document.get("remark"):
        raise ValueError("Incomplete or failed Overpass response")
    elements = document.get("elements")
    if not isinstance(elements, list) or not elements:
        raise ValueError("OSM response contains no elements")
    nodes, ways, relations, seen = {}, [], [], set()
    skipped = Counter()
    for element in elements:
        if not isinstance(element, dict):
            raise ValueError("Malformed OSM element")
        kind, identity = element.get("type"), _id(element.get("id"))
        if kind not in ("node", "way", "relation") or (kind, identity) in seen:
            raise ValueError("Unknown element type or duplicate OSM identifier")
        seen.add((kind, identity))
        tags = _tags(element)
        if kind == "node":
            nodes[identity] = _lla([element.get("lat"), element.get("lon"), 0.0])
        elif kind == "relation":
            if tags.get("type") == "restriction":
                relations.append(element)
        elif tags.get("highway") not in HIGHWAYS:
            skipped["unsupported_highway"] += 1
        elif next((tags[k] for k in ("motorcar", "motor_vehicle", "vehicle", "access")
                   if k in tags), "yes") == "no":
            skipped["motor_vehicle_access_no"] += 1
        elif _oneway(tags) == "unknown":
            skipped["unknown_or_conditional_oneway"] += 1
        else:
            ids = element.get("nodes")
            if not isinstance(ids, list) or len(ids) < 2:
                raise ValueError(f"Way {identity} needs at least two nodes")
            for node_id in ids:
                _id(node_id)
            ways.append(element)
    ways.sort(key=lambda way: way["id"])
    uses = Counter(node for way in ways for node in way["nodes"])
    missing = sorted(set(uses) - set(nodes))
    if missing:
        raise ValueError(f"Missing OSM nodes: {missing[:8]}")
    restrictions = defaultdict(list)
    for relation in sorted(relations, key=lambda r: r["id"]):
        members = relation.get("members")
        if not isinstance(members, list):
            raise ValueError("Restriction relation is missing members")
        for member in members:
            if not isinstance(member, dict) or member.get("type") not in ("node", "way", "relation"):
                raise ValueError("Malformed restriction member")
            ref = _id(member.get("ref"))
            if member["type"] == "way":
                restrictions[ref].append(relation["id"])
    xy = {node: [round(v, 6) for v in project_enu(nodes[node], origin)[:2]] for node in uses}
    edges, outgoing = [], defaultdict(list)
    for way in ways:
        ids, tags, way_id = way["nodes"], _tags(way), way["id"]
        cuts = sorted({0, len(ids) - 1} | {i for i in range(1, len(ids) - 1) if uses[ids[i]] > 1})
        one = _oneway(tags)
        half_width, width_source = _width(tags)
        layer_raw = tags.get("layer", "")
        layer = int(layer_raw) if re.fullmatch(r"-?\d+", layer_raw) else None
        for start, end in zip(cuts, cuts[1:]):
            section = ids[start:end + 1]
            for direction in ([1] if one == "yes" else [-1] if one == "-1" else [1, -1]):
                ordered = section if direction == 1 else list(reversed(section))
                points = []
                for node in ordered:
                    if not points or xy[node] != points[-1]:
                        points.append(xy[node])
                if len(points) < 2:
                    skipped["zero_length_directed_piece"] += 1
                    continue
                edge = {
                    "id": f"{way_id}:{start}:{end}:{direction}", "source_way_id": way_id,
                    "points_enu_m": points, "successors": [], "half_width_m": half_width,
                    "width_source": width_source, "highway": tags["highway"], "layer": layer,
                    "oneway": one, "direction": direction, "start_node_id": ordered[0],
                    "end_node_id": ordered[-1], "tags": {k: v for k, v in tags.items() if k in ROAD_TAGS},
                    "restriction_relation_ids": sorted(set(restrictions[way_id])),
                }
                edges.append(edge)
                outgoing[ordered[0]].append((edge["id"], (way_id, start, end)))
    for edge in edges:
        way, start, end, _ = map(int, edge["id"].split(":"))
        # An immediate reversal of the same piece is withheld. This is physical
        # graph preparation, not a claim that all listed turns are legally allowed.
        edge["successors"] = sorted(identity for identity, piece in outgoing[edge["end_node_id"]]
                                    if piece != (way, start, end))
    if not edges:
        raise ValueError("No usable directed road geometry")
    stats = {
        "source_elements": len(elements), "source_nodes": len(nodes),
        "accepted_ways": len(ways), "directed_edges": len(edges),
        "polyline_vertices": sum(len(edge["points_enu_m"]) for edge in edges),
        "restriction_relations": len(relations),
        "ways_with_width_tag": sum("width" in _tags(way) for way in ways),
        "ways_with_lanes_tag": sum("lanes" in _tags(way) for way in ways),
        "parking_aisle_ways": sum(_tags(way).get("service") == "parking_aisle" for way in ways),
        "ways_with_conditional_access": sum(any(k.endswith(":conditional") for k in _tags(way)) for way in ways),
        "skipped": dict(sorted(skipped.items())),
    }
    return {
        "schema": "road-graph-enu-v1", "schema_version": 1,
        "origin_lla_deg_m": list(origin), "bbox_south_west_north_east": list(bounds),
        "map_horizontal_sigma_m": MAP_SIGMA_M, "source": dict(metadata), "statistics": stats,
        "coverage": {
            "kind": "query_extent_only", "complete_road_coverage_guaranteed": False,
            "geometry_outside_query_extent": "Complete source ways retained; not a coverage guarantee",
            "selection": "Independent OSM roads in a fixed box; no reference-derived geometry or route pruning",
        },
        "assumptions": {
            "default_half_width_m": HALF_WIDTH_M,
            "width": "12m full width fallback is a research assumption, not a measured road boundary; lane tags are not converted to widths",
            "map_horizontal_sigma_m": "1.5m historical experiment prior, not a surveyed OSM accuracy bound",
            "access": "Most-specific motorcar/motor_vehicle/vehicle/access=no is excluded; private and destination access retain geometry without claiming legal permission",
            "height": "OSM vertices use WGS84 ellipsoid height zero only for horizontal projection; no height constraint",
            "coordinates": "Fixed WGS84 east/north frame; polyline coordinates rounded to 0.000001m",
        },
        "unsupported": [
            "Turn-restriction relations are retained in the source and referenced by edges, but not applied",
            "Conditional access, node barriers, legal routing, lane connectivity, and vehicle-specific restrictions are not resolved",
            "Unknown or conditional one-way ways are withheld; immediate reversal of the same piece is withheld",
            "No lane, surveyed elevation, or covered-parking interior coverage guarantee",
            "Map snapshot date may differ from recording date; shared map error is not independent per update",
        ],
        "edges": sorted(edges, key=lambda edge: edge["id"]),
    }


def read_graph(source, provenance):
    source = Path(source)
    archive = source.read_bytes()
    raw = gzip.decompress(archive) if source.suffix == ".gz" else archive
    metadata = json.loads(Path(provenance).read_text())
    if hashlib.sha256(raw).hexdigest() != metadata.get("response_sha256"):
        raise ValueError("OSM response hash mismatch")
    graph = compile_graph(json.loads(raw), metadata)
    graph["source"].update({"archive_file": source.name,
                            "archive_sha256": hashlib.sha256(archive).hexdigest(),
                            "archive_bytes": len(archive), "response_bytes": len(raw)})
    graph["compiler"] = {"file": "prepare_map.py", "sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest()}
    return graph


def gnss_coverage(graph, path):
    """Count raw GNSS fixes in the query box without modifying the graph."""
    path = Path(path)
    south, west, north, east = graph["bbox_south_west_north_east"]
    count = inside = 0
    latitudes, longitudes = [], []
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rt", newline="") as file:
        reader = csv.DictReader(file)
        if not {"lat_deg", "lon_deg"}.issubset(reader.fieldnames or []):
            raise ValueError("GNSS CSV needs lat_deg and lon_deg columns")
        for row in reader:
            lat, lon, _ = _lla([row["lat_deg"], row["lon_deg"], 0.0])
            count += 1
            inside += south <= lat <= north and west <= lon <= east
            latitudes.append(lat)
            longitudes.append(lon)
    if not count:
        raise ValueError("GNSS CSV is empty")
    return {"file": path.name, "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
            "fixes": count, "fixes_in_query_extent": inside, "fraction_in_query_extent": inside / count,
            "gnss_bbox_south_west_north_east": [min(latitudes), min(longitudes), max(latitudes), max(longitudes)],
            "meaning": "Query extent coverage only; does not verify correct road identity or covered-parking geometry"}


def overpass_query(bounds):
    bounds = _bbox(bounds)
    box = ",".join(f"{v:.6f}" for v in bounds)
    return (f'[out:json][timeout:60];\nway["highway"~"^({"|".join(HIGHWAYS)})$"]({box})->.roads;\n'
            'relation(bw.roads)["type"="restriction"]->.restrictions;\n'
            '(.roads;.restrictions;);\n(._;>;);\nout body;\n')


def fetch_snapshot(source, provenance, bounds, endpoint):
    """One explicit network request; failures never replace a frozen snapshot."""
    source, provenance = Path(source), Path(provenance)
    if source.exists() or provenance.exists():
        raise ValueError("Snapshot output already exists; choose new source and provenance paths")
    query = overpass_query(bounds)
    request = urllib.request.Request(endpoint + "?" + urllib.parse.urlencode({"data": query}),
                                    headers={"User-Agent": "navigation-research-map-fixture/1.0 (+https://github.com/yongkyuns/navigation_research)"})
    with urllib.request.urlopen(request, timeout=55) as response:
        raw = response.read()
    document = json.loads(raw)
    metadata = {"endpoint": endpoint, "query": query,
                "retrieved_utc": datetime.now(timezone.utc).isoformat(),
                "response_sha256": hashlib.sha256(raw).hexdigest(),
                "bbox_south_west_north_east": list(_bbox(bounds)),
                "osm_base": document.get("osm3s"), "elements": len(document.get("elements", [])),
                "attribution": "© OpenStreetMap contributors", "license": "ODbL-1.0",
                "license_url": "https://www.openstreetmap.org/copyright"}
    compile_graph(document, metadata)  # Reject incomplete geometry before writing.
    source.parent.mkdir(parents=True, exist_ok=True)
    provenance.parent.mkdir(parents=True, exist_ok=True)
    with source.open("xb") as stream:
        stream.write(gzip.compress(raw, mtime=0) if source.suffix == ".gz" else raw)
    with provenance.open("x") as stream:
        stream.write(json.dumps(metadata, indent=2, ensure_ascii=False) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=MAPS / "osm-roads.json.gz")
    parser.add_argument("--provenance", type=Path, default=MAPS / "provenance.json")
    parser.add_argument("--output", type=Path, default=MAPS / "road-graph.json")
    parser.add_argument("--gnss", type=Path, help="Optional raw-GNSS query-extent coverage report")
    parser.add_argument("--fetch", action="store_true", help="Explicitly download a new snapshot before compiling")
    parser.add_argument("--bbox", nargs=4, type=float, default=EXPANDED_BBOX, metavar=("S", "W", "N", "E"))
    parser.add_argument("--endpoint", default="https://overpass-api.de/api/interpreter")
    args = parser.parse_args()
    try:
        if args.output.exists():
            raise ValueError(f"Graph output already exists; choose a new output path: {args.output}")
        if args.fetch:
            fetch_snapshot(args.source, args.provenance, args.bbox, args.endpoint)
        graph = read_graph(args.source, args.provenance)
        coverage = gnss_coverage(graph, args.gnss) if args.gnss else None
        args.output.parent.mkdir(parents=True, exist_ok=True)
        raw = (json.dumps(graph, sort_keys=True, separators=(",", ":"),
                          ensure_ascii=False, allow_nan=False) + "\n").encode()
        with args.output.open("xb") as stream:
            stream.write(gzip.compress(raw, mtime=0) if args.output.suffix == ".gz" else raw)
    except (OSError, ValueError, TypeError) as exc:
        parser.exit(1, f"Map preparation failed: {exc}\n")
    print(json.dumps({"output": str(args.output), "bytes": args.output.stat().st_size,
                      "sha256": hashlib.sha256(args.output.read_bytes()).hexdigest(),
                      "statistics": graph["statistics"], "coverage": graph["coverage"],
                      "raw_gnss_coverage": coverage}, indent=2))


if __name__ == "__main__":
    main()
