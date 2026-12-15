"""Independent map-compiler invariants; no bridge or network is required."""

import copy
from contextlib import redirect_stderr
import gzip
import hashlib
import io
import json
from pathlib import Path
import random
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import prepare_map as maps


def node(identity, lat, lon):
    return {"type": "node", "id": identity, "lat": lat, "lon": lon}


def way(identity, nodes, **tags):
    return {"type": "way", "id": identity, "nodes": nodes,
            "tags": {"highway": "residential", **tags}}


def crossing(shared=False):
    return {"elements": [
        node(1, 0, -.001), node(2, 0, 0), node(3, 0, .001),
        node(4, -.001, 0), node(5, 0, 0), node(6, .001, 0),
        way(100, [1, 2, 3], bridge="yes", layer="1"),
        way(200, [4, 2 if shared else 5, 6], layer="0"),
    ]}


META = {"bbox_south_west_north_east": [-.01, -.01, .01, .01],
        "response_sha256": "test source only", "license": "ODbL-1.0"}


def graph(document):
    return maps.compile_graph(document, META, origin=(0.0, 0.0, 0.0))


class MapCompilerTests(unittest.TestCase):
    def test_fixed_enu_projection_orientation_and_height(self):
        self.assertEqual(maps.project_enu(maps.ORIGIN), [0.0, 0.0, 0.0])
        east = maps.project_enu((0, .001, 0), (0, 0, 0))
        north = maps.project_enu((.001, 0, 0), (0, 0, 0))
        self.assertAlmostEqual(east[0], 111.3194907876, places=7)
        self.assertAlmostEqual(east[1], 0, places=8)
        self.assertAlmostEqual(north[0], 0, places=8)
        self.assertAlmostEqual(north[1], 110.5742758161, places=7)
        self.assertEqual(maps.project_enu((0, 0, 37), (0, 0, 0)), [0.0, 0.0, 37.0])

    def test_crossing_bridge_and_coincident_nodes_do_not_create_topology(self):
        result = graph(crossing())
        self.assertEqual(len(result["edges"]), 4)
        self.assertTrue(all(not edge["successors"] for edge in result["edges"]))
        self.assertTrue(all(len(edge["points_enu_m"]) == 3 for edge in result["edges"]))
        forward = next(edge for edge in result["edges"] if edge["id"] == "100:0:2:1")
        self.assertEqual(forward["layer"], 1)
        self.assertEqual(forward["tags"]["bridge"], "yes")

    def test_shared_node_splits_full_way_and_preserves_layer_transition(self):
        result = graph(crossing(shared=True))
        self.assertEqual(len(result["edges"]), 8)
        edges = {edge["id"]: edge for edge in result["edges"]}
        entry = edges["100:0:1:1"]
        self.assertEqual(set(entry["successors"]),
                         {"100:1:2:1", "200:0:1:-1", "200:1:2:1"})
        for edge in edges.values():
            for successor_id in edge["successors"]:
                successor = edges[successor_id]
                self.assertEqual(edge["end_node_id"], successor["start_node_id"])
                self.assertEqual(edge["points_enu_m"][-1], successor["points_enu_m"][0])

    def test_graph_is_invariant_to_source_element_order(self):
        document = crossing(shared=True)
        expected = graph(document)
        random.Random(7).shuffle(document["elements"])
        self.assertEqual(graph(document), expected)

    def test_oneway_reverse_and_roundabout_directions(self):
        for tags, expected in [({"oneway": "yes"}, {1}),
                               ({"oneway": "-1"}, {-1}),
                               ({"junction": "roundabout"}, {1}),
                               ({"highway": "motorway"}, {1}),
                               ({"highway": "motorway", "oneway": "no"}, {1, -1})]:
            with self.subTest(tags=tags):
                document = {"elements": [node(1, 0, 0), node(2, 0, .001), way(100, [1, 2], **tags)]}
                result = graph(document)
                self.assertEqual({e["direction"] for e in result["edges"]}, expected)
                for edge in result["edges"]:
                    self.assertEqual(edge["start_node_id"], 1 if edge["direction"] == 1 else 2)

    def test_unknown_oneway_and_conditional_direction_are_withheld(self):
        document = crossing()
        document["elements"].extend([
            way(300, [1, 6], oneway="reversible"),
            way(400, [3, 4], **{"oneway": "yes", "oneway:conditional": "no @ (Mo-Fr)"}),
        ])
        result = graph(document)
        self.assertEqual(result["statistics"]["skipped"]["unknown_or_conditional_oneway"], 2)
        self.assertEqual({e["source_way_id"] for e in result["edges"]}, {100, 200})

    def test_width_fallback_is_explicit_and_not_inferred_from_lanes(self):
        for tags, half_width, source in [
            ({"lanes": "6"}, 6.0, "assumed_12m_full_width"),
            ({"width": "7.5 m"}, 3.75, "osm_width_tag_unsurveyed"),
            ({"width": "2"}, 1.0, "osm_width_tag_unsurveyed"),
            ({"width": "12 ft"}, 6.0, "assumed_12m_full_width_invalid_tag"),
        ]:
            with self.subTest(tags=tags):
                document = {"elements": [node(1, 0, 0), node(2, 0, .001), way(100, [1, 2], **tags)]}
                edge = graph(document)["edges"][0]
                self.assertEqual(edge["half_width_m"], half_width)
                self.assertEqual(edge["width_source"], source)
                self.assertIsNone(edge["layer"])

    def test_explicit_motor_vehicle_access_and_private_geometry_policy(self):
        document = crossing()
        document["elements"].extend([
            way(300, [1, 6], access="no"),
            way(400, [3, 4], access="private"),
            way(500, [1, 4], access="no", motor_vehicle="yes"),
            way(600, [3, 6], access="yes", motor_vehicle="no"),
        ])
        result = graph(document)
        self.assertEqual({e["source_way_id"] for e in result["edges"]}, {100, 200, 400, 500})
        self.assertEqual(result["statistics"]["skipped"]["motor_vehicle_access_no"], 2)
        self.assertIn("private", result["assumptions"]["access"])

    def test_restrictions_are_retained_but_not_claimed_as_applied(self):
        document = crossing(shared=True)
        document["elements"].append({"type": "relation", "id": 300,
                                     "tags": {"type": "restriction", "restriction": "no_left_turn"},
                                     "members": [{"type": "way", "ref": 100, "role": "from"},
                                                 {"type": "node", "ref": 2, "role": "via"},
                                                 {"type": "way", "ref": 200, "role": "to"}]})
        result = graph(document)
        self.assertEqual(result["statistics"]["restriction_relations"], 1)
        self.assertTrue(all(edge["restriction_relation_ids"] == [300] for edge in result["edges"]))
        self.assertIn("not applied", result["unsupported"][0])

    def test_incomplete_or_malformed_map_fails(self):
        cases = []
        missing = crossing(); missing["elements"].pop(1); cases.append(missing)
        duplicate = crossing(); duplicate["elements"].append(node(1, 1, 1)); cases.append(duplicate)
        bad_number = crossing(); bad_number["elements"][0]["lat"] = float("nan"); cases.append(bad_number)
        bad_nodes = crossing(); bad_nodes["elements"][-1]["nodes"] = [False, 4]; cases.append(bad_nodes)
        bad_tags = crossing(); bad_tags["elements"][-1]["tags"] = []; cases.append(bad_tags)
        cases.extend([{}, {"elements": []}, {"elements": [{"type": "area", "id": 1}]},
                      {"remark": "runtime timeout", "elements": crossing()["elements"]}])
        for document in cases:
            with self.subTest(document=document):
                with self.assertRaises(ValueError):
                    graph(document)

    def test_checksum_is_verified_before_compiling(self):
        with tempfile.TemporaryDirectory() as directory:
            source, provenance = Path(directory) / "osm.json.gz", Path(directory) / "source.json"
            raw = json.dumps(crossing()).encode()
            source.write_bytes(gzip.compress(raw, mtime=0))
            provenance.write_text(json.dumps(META))
            with self.assertRaisesRegex(ValueError, "hash mismatch"):
                maps.read_graph(source, provenance)
            provenance.write_text(json.dumps({**META, "response_sha256": hashlib.sha256(raw).hexdigest()}))
            self.assertEqual(len(maps.read_graph(source, provenance)["edges"]), 4)

    def test_query_coverage_is_diagnostic_and_never_prunes_roads(self):
        result = graph(crossing())
        before = copy.deepcopy(result)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "gnss.csv"
            path.write_text("t_s,lat_deg,lon_deg\n0,0,0\n1,0.01,-0.01\n2,0.02,0\n")
            coverage = maps.gnss_coverage(result, path)
            self.assertEqual(coverage["fixes"], 3)
            self.assertEqual(coverage["fixes_in_query_extent"], 2)
            self.assertAlmostEqual(coverage["fraction_in_query_extent"], 2 / 3)
            self.assertFalse(result["coverage"]["complete_road_coverage_guaranteed"])
        self.assertEqual(result, before)

    def test_geographic_query_includes_restrictions_without_reference_route(self):
        query = maps.overpass_query(maps.EXPANDED_BBOX)
        self.assertIn('(43.440000,-79.750000,43.492000,-79.656000)', query)
        self.assertIn('relation(bw.roads)["type"="restriction"]', query)
        with self.assertRaises(ValueError):
            maps.overpass_query([43, -79, 42, -78])

    def test_existing_snapshot_is_never_overwritten_or_refetched(self):
        with tempfile.TemporaryDirectory() as directory:
            source, provenance = Path(directory) / "osm.json.gz", Path(directory) / "source.json"
            for existing in (source, provenance):
                existing.write_bytes(b"retained snapshot")
                with patch.object(maps.urllib.request, "urlopen") as request:
                    with self.assertRaisesRegex(ValueError, "already exists"):
                        maps.fetch_snapshot(source, provenance, maps.EXPANDED_BBOX,
                                            "https://example.invalid")
                    request.assert_not_called()
                self.assertEqual(existing.read_bytes(), b"retained snapshot")
                existing.unlink()

    def test_existing_graph_output_fails_before_fetch(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "road-graph.json"
            output.write_bytes(b"retained graph")
            with patch.object(sys, "argv", ["prepare_map.py", "--fetch", "--output", str(output)]), \
                 patch.object(maps, "fetch_snapshot") as request, redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as failure:
                    maps.main()
                self.assertEqual(failure.exception.code, 1)
                request.assert_not_called()
            self.assertEqual(output.read_bytes(), b"retained graph")


if __name__ == "__main__":
    unittest.main()
