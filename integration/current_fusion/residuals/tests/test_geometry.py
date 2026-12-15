"""Geometry checks use analytic cases and a separate scalar segment oracle."""
from copy import deepcopy
import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from residuals.geometry import RoadGeometry, associate_reference


def road(identity, points, *, directions=(-1, 1), cuts=(), layer=None):
    edges = []
    boundaries = sorted({0, len(points)-1, *cuts})
    for first, last in zip(boundaries[:-1], boundaries[1:]):
        for direction in directions:
            part = deepcopy(points[first:last+1])
            edges.append({"id": f"{identity}:{first}:{last}:{direction}",
                          "source_way_id": identity, "direction": direction,
                          "points_enu_m": part if direction == 1 else part[::-1],
                          "oneway": "no" if len(directions) == 2 else "yes" if direction == 1 else "-1",
                          "layer": layer, "highway": "residential"})
    return edges


def graph(*edges):
    return {"schema": "road-graph-enu-v1", "schema_version": 1,
            "origin_lla_deg_m": [0., 0., 0.],
            "bbox_south_west_north_east": [-1., -1., 1., 1.],
            "edges": [edge for group in edges for edge in group]}


def scalar_projection(point, begin, end):
    """Independent non-normalized scalar formula, not the vector index code."""
    dx, dy = end[0]-begin[0], end[1]-begin[1]
    fraction = ((point[0]-begin[0])*dx + (point[1]-begin[1])*dy) / (dx*dx+dy*dy)
    clamped = min(1., max(0., fraction))
    projected = (begin[0]+clamped*dx, begin[1]+clamped*dy)
    return math.dist(point, projected), fraction, projected


class SpatialEnumerationTests(unittest.TestCase):
    def test_index_matches_independent_scalar_all_leg_search(self):
        rng = np.random.default_rng(104)
        roads = []
        for identity in range(1, 25):
            points = rng.uniform(-600., 600., (5, 2)).tolist()
            roads.append(road(identity, points, cuts=(2,)))
        index = RoadGeometry(graph(*roads))
        for point in rng.uniform(-700., 700., (160, 2)):
            expected = {}
            for k, leg in enumerate(index.legs):
                distance, fraction, projected = scalar_projection(point, leg["begin"], leg["end"])
                if distance <= index.radius:
                    expected[k] = (distance, fraction, projected)
            ids, along, projected, distance = index.candidate_legs(point)
            self.assertEqual(set(map(int, ids)), set(expected))
            for j, k in enumerate(ids):
                oracle = expected[int(k)]
                self.assertAlmostEqual(distance[j], oracle[0], places=9)
                self.assertAlmostEqual(along[j]/index.length[k], oracle[1], places=10)
                np.testing.assert_allclose(projected[j], oracle[2], rtol=0, atol=2e-10)

    def test_long_leg_midpoint_and_finite_endpoints_are_enumerated(self):
        index = RoadGeometry(graph(road(1, [[-10000., 0.], [10000., 0.]])))
        for point in ((-9990., 100.), (0., 100.), (9990., 100.), (10100., 0.)):
            self.assertEqual(len(index.candidate_legs(point)[0]), 1)
        for point in ((0., 100.000001), (10100.000001, 0.)):
            self.assertEqual(len(index.candidate_legs(point)[0]), 0)

    def test_radius_boundary_is_not_an_infinite_line_test(self):
        for radius in (20., 50., 100.):
            index = RoadGeometry(graph(road(1, [[0., 0.], [10., 0.]])), radius)
            self.assertEqual(len(index.candidate_legs((5., radius))[0]), 1)
            self.assertEqual(len(index.candidate_legs((10.+radius, 0.))[0]), 1)
            self.assertEqual(len(index.candidate_legs((11.+radius, 0.))[0]), 0)


class CanonicalGeometryTests(unittest.TestCase):
    def test_reverse_edges_are_one_physical_projection(self):
        index = RoadGeometry(graph(road(1, [[0., 0.], [100., 0.]])))
        self.assertEqual(len(index.legs), 1)
        row = index.associate_xy((50., 3.), (5., 0.))
        self.assertEqual(row["candidate_count"], 1)
        self.assertTrue(row["eligible"])
        self.assertEqual(row["alternatives"][0]["allowed_directions"], [-1, 1])

    def test_travel_reversal_preserves_canonical_residual_normal_and_station(self):
        index = RoadGeometry(graph(road(1, [[0., 0.], [100., 0.]])))
        forward = index.associate_xy((50., 3.), (5., 0.))
        reverse = index.associate_xy((50., 3.), (-5., 0.))
        for key in ("residual_m", "normal_e", "normal_n", "station_m", "road_length_m"):
            self.assertEqual(forward[key], reverse[key])
        self.assertEqual((forward["residual_m"], forward["station_m"]), (3., 50.))
        self.assertEqual((forward["direction"], reverse["direction"]), (1, -1))

    def test_reverse_only_way_keeps_original_way_station(self):
        index = RoadGeometry(graph(road(1, [[0., 0.], [100., 0.]], directions=(-1,))))
        row = index.associate_xy((20., 3.), (-5., 0.))
        self.assertTrue(row["eligible"])
        self.assertEqual((row["station_m"], row["residual_m"], row["direction"]), (20., 3., -1))
        wrong = index.associate_xy((20., 3.), (5., 0.))
        self.assertFalse(wrong["eligible"])
        self.assertEqual(wrong["reason"], "heading_mismatch")

    def test_station_spans_original_way_pieces(self):
        points = [[0., 0.], [100., 0.], [100., 100.]]
        unsplit = RoadGeometry(graph(road(1, points))).associate_xy((103., 40.), (0., 5.))
        split = RoadGeometry(graph(road(1, points, cuts=(1,)))).associate_xy((103., 40.), (0., 5.))
        for key in ("station_m", "road_length_m", "residual_m", "normal_e", "normal_n", "direction", "eligible"):
            self.assertEqual(unsplit[key], split[key])
        self.assertEqual((split["station_m"], split["road_length_m"], split["residual_m"]), (140., 200., -3.))

    def test_collinear_densification_and_source_order_do_not_change_result(self):
        sparse = graph(road(1, [[0., 0.], [100., 0.]]), road(2, [[0., 20.], [100., 20.]]))
        dense = graph(road(1, [[float(x), 0.] for x in range(0, 101, 10)], cuts=(3, 7)),
                      road(2, [[0., 20.], [100., 20.]]))
        a = RoadGeometry(sparse).associate_xy((50., 3.), (5., 0.))
        b = RoadGeometry(dense).associate_xy((50., 3.), (5., 0.))
        dense["edges"].reverse()
        c = RoadGeometry(dense).associate_xy((50., 3.), (5., 0.))
        self.assertEqual(b, c)
        for key in ("road_id", "station_m", "road_length_m", "residual_m", "normal_e", "normal_n", "direction", "candidate_count", "margin_m", "eligible"):
            self.assertEqual(a[key], b[key])
        self.assertEqual(b["candidate_count"], 2)

    def test_closed_way_origin_is_not_a_second_physical_projection(self):
        points = [[50., 0.], [100., 0.], [100., 100.], [0., 100.], [0., 0.], [50., 0.]]
        row = RoadGeometry(graph(road(1, points))).associate_xy((50., -3.), (5., 0.))
        self.assertTrue(row["closed_way"])
        self.assertTrue(row["eligible"])
        self.assertEqual(row["candidate_count"], 1)
        self.assertEqual(row["station_m"], 0.)


class AssociationConditioningTests(unittest.TestCase):
    def test_parallel_ambiguity_and_declared_margin_boundary(self):
        index = RoadGeometry(graph(road(1, [[0., 0.], [100., 0.]]), road(2, [[0., 10.], [100., 10.]])))
        for y, eligible in ((3., True), (3.01, False), (5., False)):
            row = index.associate_xy((50., y), (5., 0.))
            self.assertEqual(row["eligible"], eligible)
            self.assertAlmostEqual(row["margin_m"], 10.-2*y)

    def test_same_way_hairpin_stations_remain_distinct_alternatives(self):
        points = [[0., 0.], [100., 0.], [100., 8.], [0., 8.]]
        row = RoadGeometry(graph(road(1, points))).associate_xy((50., 4.), (5., 0.))
        self.assertFalse(row["eligible"])
        self.assertTrue(row["ambiguity_same_way"])
        self.assertEqual(row["candidate_count"], 2)
        self.assertEqual(row["candidate_way_count"], 1)
        self.assertEqual({r["station_m"] for r in row["alternatives"]}, {50., 158.})
        self.assertEqual(len(row["way_alternatives"]), 1)
        dense = [[0., 0.], [50., 0.], [100., 0.], [100., 8.], [50., 8.], [0., 8.]]
        changed = RoadGeometry(graph(road(1, dense, cuts=(2, 3)))).associate_xy((50., 4.), (5., 0.))
        self.assertEqual(changed["candidate_count"], 2)
        self.assertEqual(changed["margin_m"], 0.)
        self.assertFalse(changed["eligible"])

    def test_crossing_layers_are_not_merged_or_resolved_by_height(self):
        index = RoadGeometry(graph(road(1, [[0., 0.], [100., 0.]], layer=0),
                                   road(2, [[0., 0.], [100., 0.]], layer=1)))
        row = index.associate_xy((50., 2.), (5., 0.))
        self.assertFalse(row["eligible"])
        self.assertEqual({c["layer"] for c in row["alternatives"]}, {0, 1})

    def test_perpendicular_crossing_preserves_heading_rejection(self):
        index = RoadGeometry(graph(road(1, [[-100., 0.], [100., 0.]], layer=0),
                                   road(2, [[0., -100.], [0., 100.]], layer=1)))
        row = index.associate_xy((0., 0.), (5., 0.))
        self.assertTrue(row["eligible"])
        self.assertEqual(row["candidate_way_count"], 1)
        self.assertEqual(row["road_id"], 1)

    def test_endpoints_do_not_become_line_observations(self):
        row = RoadGeometry(graph(road(1, [[0., 0.], [10., 0.]]))).associate_xy((15., 3.), (5., 0.))
        self.assertFalse(row["eligible"])
        self.assertEqual(row["reason"], "endpoint_extrapolation")
        self.assertIsNone(row["road_id"])
        self.assertEqual(row["physical_nearest"]["endpoint_excess_m"], 5.)
        self.assertEqual(row["physical_nearest"]["residual_m"], 3.)
        self.assertAlmostEqual(row["physical_nearest"]["distance_m"], math.sqrt(34.))

    def test_nearest_heading_disagreement_is_retained(self):
        index = RoadGeometry(graph(road(1, [[0., -100.], [0., 100.]]),
                                   road(2, [[-100., 20.], [100., 20.]])))
        row = index.associate_xy((1., 3.), (5., 0.))
        self.assertEqual(row["physical_nearest"]["road_id"], 1)
        self.assertEqual(row["road_id"], 2)
        self.assertTrue(row["physical_nearest_disagreement"])

    def test_missing_competitor_is_a_lower_bound_not_infinite_margin(self):
        index = RoadGeometry(graph(road(1, [[0., 0.], [100., 0.]])))
        for y, expected in ((95., True), (96., True), (98., False), (100., False)):
            row = index.associate_xy((50., y), (5., 0.))
            self.assertIsNone(row["margin_m"])
            self.assertIsNone(row["competitor_distance_m"])
            self.assertTrue(row["competitor_censored"])
            self.assertEqual(row["margin_lower_bound_m"], 100.-y)
            self.assertEqual(row["eligible"], expected)
        self.assertEqual(row["reason"], "competitor_censored")

    def test_no_geometry_preserves_distance_censoring(self):
        row = RoadGeometry(graph(road(1, [[0., 0.], [100., 0.]]))).associate_xy((50., 101.), (5., 0.))
        self.assertIsNone(row["physical_nearest"])
        self.assertTrue(row["physical_nearest_censored"])
        self.assertEqual(row["physical_nearest_distance_lower_bound_m"], 100.)
        self.assertEqual(row["reason"], "no_geometry_within_radius")

    def test_low_speed_is_retained_without_a_course_claim(self):
        row = RoadGeometry(graph(road(1, [[0., 0.], [100., 0.]]))).associate_xy((50., 3.), (2.99, 0.))
        self.assertFalse(row["eligible"])
        self.assertEqual(row["reason"], "low_speed")
        self.assertIsNone(row["heading_deg"])
        self.assertIsNone(row["physical_nearest"]["direction"])
        self.assertEqual(row["physical_nearest"]["distance_m"], 3.)

    def test_speed_and_heading_boundaries(self):
        index = RoadGeometry(graph(road(1, [[0., 0.], [100., 0.]])))
        for angle, expected in ((30., True), (30.000001, False)):
            velocity = 3*np.array([math.cos(math.radians(angle)), math.sin(math.radians(angle))])
            self.assertEqual(index.associate_xy((50., 3.), velocity)["eligible"], expected)

    def test_all_independent_exclusions_survive_primary_reason(self):
        row = RoadGeometry(graph(road(1, [[0., 0.], [10., 0.]], directions=(1,)))).associate_xy((15., 3.), (-5., 0.))
        self.assertIn("endpoint_extrapolation", row["exclusion_reasons"])
        self.assertIn("heading_mismatch", row["exclusion_reasons"])

    def test_alternatives_count_is_not_limited_to_retained_top_three(self):
        index = RoadGeometry(graph(*(road(i+1, [[0., float(10*i)], [100., float(10*i)]]) for i in range(6))))
        row = index.associate_xy((50., 2.), (5., 0.))
        self.assertEqual(row["candidate_count"], 6)
        self.assertEqual(row["candidate_way_count"], 6)
        self.assertEqual(len(row["alternatives"]), 3)
        self.assertEqual(len(row["way_alternatives"]), 3)


class ReferenceIngestionTests(unittest.TestCase):
    def setUp(self):
        self.graph = graph(road(1, [[-100., 0.], [1000., 0.]]))
        self.sample = {"t_s": 0., "lat_deg": 0., "lon_deg": 0., "height_m": 0.,
                       "vn_mps": 0., "ve_mps": 5., "vd_mps": 0.}

    def test_every_input_epoch_survives_including_stopped_rows(self):
        rows = associate_reference(self.graph, [self.sample, dict(self.sample, t_s=1., ve_mps=0.)])
        self.assertEqual([r["t_s"] for r in rows], [0., 1.])
        self.assertEqual([r["reason"] for r in rows], ["eligible", "low_speed"])

    def test_shared_geodetic_projection_matches_equatorial_closed_form(self):
        longitude_radians = 1e-5
        row = associate_reference(self.graph, [dict(self.sample, lon_deg=math.degrees(longitude_radians), vd_mps=2.)])[0]
        self.assertAlmostEqual(row["reference_e"], 6378137.*math.sin(longitude_radians), places=8)
        self.assertAlmostEqual(row["reference_n"], 0., places=10)
        self.assertAlmostEqual(row["speed_mps"], 5.*math.cos(longitude_radians)-2.*math.sin(longitude_radians), places=12)

    def test_repeated_backward_missing_and_nonfinite_reference_inputs_fail(self):
        invalid = [[], [self.sample, self.sample], [dict(self.sample, t_s=1.), self.sample],
                   [dict(self.sample, t_s=math.nan)], [dict(self.sample, ve_mps=math.inf)],
                   [dict(self.sample, lat_deg=91.)], [dict(self.sample, lon_deg=-181.)],
                   [{k:v for k,v in self.sample.items() if k != "height_m"}]]
        for samples in invalid:
            with self.subTest(samples=samples), self.assertRaises(ValueError):
                associate_reference(self.graph, samples)

    def test_malformed_graph_and_radius_fail(self):
        variants = [None, {}, dict(self.graph, schema_version=True), dict(self.graph, edges=[]),
                    dict(self.graph, origin_lla_deg_m=[91., 0., 0.]),
                    dict(self.graph, bbox_south_west_north_east=[1., 0., -1., 1.])]
        for key, value in (("id", "wrong"), ("source_way_id", 9), ("direction", True),
                           ("points_enu_m", [[0., 0.], [0., 0.]]),
                           ("points_enu_m", [[0., 0.], [math.inf, 0.]])):
            bad = deepcopy(self.graph);bad["edges"][0][key] = value;variants.append(bad)
        duplicate = deepcopy(self.graph);duplicate["edges"].append(deepcopy(duplicate["edges"][0]));variants.append(duplicate)
        for value in variants:
            with self.subTest(graph=value), self.assertRaises(ValueError):
                RoadGeometry(value)
        for radius in (0., -1., math.nan, math.inf, None, True):
            with self.subTest(radius=radius), self.assertRaises(ValueError):
                RoadGeometry(self.graph, radius)

    def test_discontinuous_or_overlapping_source_pieces_fail(self):
        base = graph(road(1, [[0., 0.], [10., 0.], [20., 0.]], cuts=(1,)))
        for mode in ("coordinate_gap", "index_gap", "overlap"):
            bad = deepcopy(base)
            for edge in bad["edges"]:
                if edge["id"].split(":")[1] != "1":
                    continue
                direction = edge["direction"]
                if mode == "coordinate_gap":
                    edge["points_enu_m"][0 if direction == 1 else -1][0] += 1.
                else:
                    first, last = (2, 3) if mode == "index_gap" else (0, 2)
                    edge["id"] = f"1:{first}:{last}:{direction}"
            with self.subTest(mode=mode), self.assertRaises(ValueError):
                RoadGeometry(bad)


if __name__ == "__main__":
    unittest.main()
