"""Experimental path representation around the unchanged planar tracker.

Geometry is a fixed, versioned snapshot. Coverage remains owned by the source
TileStore. A path needs its entire bounding-tile footprint and every original
edge's tile ownership; partial paths suspend aiding, never eliminate a hypothesis.
"""
from __future__ import annotations

import hashlib
import json
import math

import numpy as np

from routefusion.tiles import Edge, TileStore
from routefusion.tracker import RouteTracker, TrackerConfig


class CoverageUnavailable(Exception):
    """Unavailable map support is not negative geometry evidence."""


def _forward_collinear(a, b):
    return a[0] * b[1] == a[1] * b[0] and float(a @ b) > 0


def _canonical_points(points):
    """Remove exactly redundant forward vertices, without smoothing a bend."""
    result = []
    for point in points:
        while len(result) > 1 and _forward_collinear(
                result[-1] - result[-2], point - result[-1]):
            result.pop()
        result.append(point)
    return np.array(result, dtype=float)


def _check_curve(points):
    """Restrict the opt-in experiment to gently turning, nonreturning paths.

    A 90-degree heading cone makes progress along its bisector monotone, excluding
    crossings and return legs. It does not prove a unique nearest projection.
    Test the whole canonical polyline so a source split cannot bypass the limits.
    """
    delta = np.diff(points, axis=0)
    headings = np.unwrap(np.arctan2(delta[:, 1], delta[:, 0]))
    if (np.any(np.abs(np.diff(headings)) > np.pi / 6 + 1e-12)
            or np.ptp(headings) > np.pi / 2 + 1e-12):
        raise ValueError("Curved paths require chord turns <=30 degrees and a heading range <=90 degrees")


def _cycle_edges(edges, incoming):
    """Find directed-cycle members with iterative strongly connected components."""
    visited, order = set(), []
    for start in sorted(edges):
        if start in visited:
            continue
        visited.add(start)
        stack = [(start, iter(edges[start].successors))]
        while stack:
            node, successors = stack[-1]
            successor = next(successors, None)
            if successor is None:
                order.append(node)
                stack.pop()
            elif successor in edges and successor not in visited:
                visited.add(successor)
                stack.append((successor, iter(edges[successor].successors)))
    visited, cyclic = set(), set()
    for start in reversed(order):
        if start in visited:
            continue
        component, pending = set(), [start]
        visited.add(start)
        while pending:
            node = pending.pop()
            component.add(node)
            for predecessor in incoming[node]:
                if predecessor not in visited:
                    visited.add(predecessor)
                    pending.append(predecessor)
        if len(component) > 1 or start in edges[start].successors:
            cyclic.update(component)
    return cyclic


class PathMap:
    """Immutable canonical paths with live, conservative source coverage.

    By default, only straight degree-2 chains with equal semantics are joined.
    join_curves opts into exact polyline concatenation with _check_curve limits;
    this does not qualify the tracker's nearest-segment approximation generally.
    Source IDs and redundant straight splits do not enter path/cell identity.
    Callers must change the source version when editing geometry or topology.
    An observed version/grid/origin change permanently invalidates this instance.
    """

    def __init__(self, source: TileStore, *, join_curves=False):
        self.source = source
        self.version = source.version
        self.tile_size = source.tile_size
        self.origin_wgs84 = self._origin(source)
        self.invalid_reason = ""
        if not math.isfinite(self.tile_size) or self.tile_size <= 0:
            raise ValueError("Path map requires a positive finite tile size")
        incoming = {eid: set() for eid in source.edges}
        points = {}
        for eid, edge in source.edges.items():
            if (eid != edge.id or not np.isfinite(edge.points).all()
                    or not math.isfinite(edge.half_width)):
                raise ValueError("Invalid source edge identity or geometry")
            # Simplify a curved chain once, after concatenation. Floating-point
            # collinearity simplification is not associative across source seams.
            points[eid] = edge.points.copy() if join_curves else _canonical_points(edge.points)
            for successor in edge.successors:
                if successor in incoming:
                    incoming[successor].add(eid)
        cyclic = _cycle_edges(source.edges, incoming)
        continuation = {}
        for eid, first in source.edges.items():
            if (eid in cyclic or len(first.successors) != 1
                    or (not join_curves and len(points[eid]) != 2)):
                continue
            sid = first.successors[0]
            last = source.edges.get(sid)
            if (last is None or sid in cyclic or incoming[sid] != {eid}
                    or (not join_curves and len(points[sid]) != 2)
                    or (first.group, first.half_width, first.layer)
                    != (last.group, last.half_width, last.layer)
                    or not np.array_equal(points[eid][-1], points[sid][0])
                    or (not join_curves and not _forward_collinear(
                        points[eid][-1] - points[eid][0], points[sid][-1] - points[sid][0]))):
                continue
            continuation[eid] = sid

        self.source_edges = {}
        self.source_to_path = {}
        path_points = {}
        starts = sorted(set(source.edges) - set(continuation.values()))
        for start in starts:
            members = [start]
            while members[-1] in continuation:
                members.append(continuation[members[-1]])
            first = source.edges[start]
            if join_curves:
                geometry = _canonical_points(np.concatenate(
                    [points[start]] + [points[eid][1:] for eid in members[1:]]))
                _check_curve(geometry)
            else:
                geometry = (np.array([points[start][0], points[members[-1]][-1]])
                            if len(members) > 1 else points[start])
            # Normalise signed zero so equivalent numeric endpoints share an ID.
            geometry[geometry == 0] = 0.0
            identity = dict(points=geometry.tolist(), group=first.group,
                            half_width=float(first.half_width), layer=int(first.layer))
            digest = hashlib.sha256(json.dumps(identity, sort_keys=True,
                separators=(",", ":"), allow_nan=False).encode()).hexdigest()
            pid = f"path:{first.group}:{digest}"
            if pid in self.source_edges:
                raise ValueError("Duplicate canonical path identity; distinct topology cannot be collapsed")
            self.source_edges[pid] = tuple(members)
            self.source_to_path.update((eid, pid) for eid in members)
            path_points[pid] = geometry

        compiled = TileStore(self.tile_size, self.version, self.origin_wgs84)
        self._source_tiles = {}
        for pid, members in self.source_edges.items():
            first, last = source.edges[members[0]], source.edges[members[-1]]
            successors = tuple(self.source_to_path.get(sid, f"missing:{sid}")
                               for sid in last.successors)
            compiled.add(Edge(pid, path_points[pid], successors,
                              first.half_width, first.layer, first.group))
            for eid in members:
                edge = source.edges[eid]
                margin = edge.half_width + 5
                self._source_tiles[eid] = tuple(compiled.tile_keys(
                    edge.points.min(axis=0) - margin, edge.points.max(axis=0) + margin))
        self.edges, self.tile_edges = compiled.edges, compiled.tile_edges
        self._path_tiles = {pid: [] for pid in self.edges}
        for key, ids in self.tile_edges.items():
            for pid in ids:
                self._path_tiles[pid].append(key)
        self._path_tiles = {pid: tuple(keys) for pid, keys in self._path_tiles.items()}

    @staticmethod
    def _origin(source):
        return None if source.origin_wgs84 is None else tuple(source.origin_wgs84)

    @property
    def loaded(self):
        return self.source.loaded

    def valid(self):
        if not self.invalid_reason and (
                self.source.version != self.version
                or self.source.tile_size != self.tile_size
                or self._origin(self.source) != self.origin_wgs84):
            self.invalid_reason = "Source version, grid or origin changed; construct a new path tracker"
        return not self.invalid_reason

    def key(self, p):
        return TileStore.key(self, p)

    def tile_keys(self, lo, hi):
        return TileStore.tile_keys(self, lo, hi)

    def is_loaded(self, p):
        return self.valid() and self.key(p) in self.source.loaded

    def require_path(self, pid):
        if not self.valid():
            raise CoverageUnavailable(self.invalid_reason)
        if pid not in self.edges:
            raise CoverageUnavailable("Required source successor is unknown")
        if any(key not in self.source.loaded for key in self._path_tiles[pid]):
            raise CoverageUnavailable("Canonical path has incomplete source tile coverage")
        for eid in self.source_edges[pid]:
            if eid not in self.source.edges or any(
                    eid not in self.source.tile_edges.get(key, ())
                    for key in self._source_tiles[eid]):
                raise CoverageUnavailable("Canonical path lost original source-edge ownership")

    def available(self, pid):
        try:
            self.require_path(pid)
            return True
        except CoverageUnavailable:
            return False

    def candidates(self, p, radius):
        ids = set()
        for key in self.tile_keys(p - radius, p + radius):
            ids.update(self.tile_edges.get(key, ()))
        candidates = [self.edges[pid] for pid in sorted(ids)
                      if self.edges[pid].project(p).distance <= radius]
        # A missing alternative cannot become evidence for the remaining road.
        for edge in candidates:
            self.require_path(edge.id)
        return candidates


class PlanarPathTracker(RouteTracker):
    """Use canonical paths; preserve branch state/cells through coverage outages.

    No filter equations, factor strengths, pruning limits or latch gates change.
    Factor memory retains the original per-branch bounded-history contract.
    """

    def __init__(self, nav, source: TileStore, config=TrackerConfig(), *, join_curves=False):
        super().__init__(nav, PathMap(source, join_curves=join_curves), config)

    def _expand(self, branch):
        self.tiles.require_path(branch.edge_id)
        return super()._expand(branch)

    def _map_update(self, branch):
        self.tiles.require_path(branch.edge_id)
        return super()._map_update(branch)

    def step(self, t, pvt=None):
        previous = self.branches
        try:
            result = super().step(t, pvt)
        except CoverageUnavailable as error:
            result = self._fallback(t, "MAP_UNAVAILABLE", str(error))
        if result.status == "MAP_UNAVAILABLE":
            # super.step already applied this epoch's sensors to these objects.
            # Expanded children are clones: discard any partially updated pool.
            self.branches = previous if self.tiles.valid() else []
            self.last_pruned_mass = 0.0
            reason = self.tiles.invalid_reason or result.note
            result = self._fallback(t, "MAP_UNAVAILABLE", reason)
        return result
