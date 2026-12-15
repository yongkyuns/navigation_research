import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from fixtures import association_score, make_fixture, worlds
from labels import reference_labels


class CaseTests(unittest.TestCase):
    def test_authored_labels_lie_on_the_declared_geometry(self):
        for name in worlds():
            case = make_fixture(name)
            edges = {e["id"]: e for e in case["graph"]["edges"]}
            for label in case["labels"]:
                if label["road_edge_id"] is None:
                    continue
                point = label["truth_position_en_m"]
                distances = []
                edge = edges[label["road_edge_id"]]
                for a, b in zip(edge["points_enu_m"], edge["points_enu_m"][1:]):
                    d = [b[i]-a[i] for i in range(2)]
                    fraction = max(0, min(1, sum((point[i]-a[i])*d[i] for i in range(2))/sum(x*x for x in d)))
                    distances.append(math.hypot(*(point[i]-a[i]-fraction*d[i] for i in range(2))))
                self.assertLess(min(distances), 1e-8, (name, label))

    def test_noise_does_not_define_geometry_or_labels(self):
        for name in worlds():
            a, b = make_fixture(name, 1), make_fixture(name, 2)
            self.assertEqual(a["graph"], b["graph"])
            self.assertEqual(a["labels"], b["labels"])
            self.assertNotEqual(a["observations"], b["observations"])

    def test_missing_road_labels_start_beyond_the_finite_endpoint(self):
        for label in make_fixture("missing_road")["labels"]:
            if label["road_edge_id"] is None:
                self.assertGreater(label["truth_position_en_m"][0], 200)

    def test_score_retains_wrong_withheld_and_unsupported_epochs(self):
        labels = [{"epoch_s": t, "road_edge_id": edge} for t, edge in enumerate(["a", "a", "a", None, None])]
        rows = [{"epoch_s": t, "published_s": t + 0.2, "road_edge_id": edge}
                for t, edge in enumerate(["a", "b", None, "a", None])]
        score = association_score(rows, labels)
        self.assertEqual([score[k] for k in ("labeled", "correct", "wrong", "withheld")], [3, 1, 1, 1])
        self.assertEqual(score["unsupported_selected"], 1)
        self.assertEqual(score["unsupported_withheld"], 1)
        with self.assertRaises(ValueError):
            association_score(rows[:-1], labels)
        for stamp in (-1, float("nan"), float("inf")):
            invalid = [{**row, "published_s": stamp} for row in rows]
            with self.assertRaises(ValueError):
                association_score(invalid, labels)

    def test_reference_labels_remain_provisional_and_do_not_bridge_gaps(self):
        graph = make_fixture("straight")["graph"]
        origin = graph["origin_lla_deg_m"]
        samples = [{"t_s": t, "lat_deg": origin[0], "lon_deg": origin[1], "height_m": 0,
                    "vn_mps": 0, "ve_mps": 5, "vd_mps": 0} for t in (0, 5)]
        labels = reference_labels(graph, samples, 6)
        self.assertFalse(labels["independently_verified_road_truth"])
        self.assertEqual(labels["known_roads"][0]["end_s"], 0.5)
        self.assertEqual(labels["known_roads"][1]["start_s"], 5)
        with self.assertRaises(ValueError):
            reference_labels(graph, samples[::-1], 6)
        for invalid in (float("inf"), float("nan"), 0):
            with self.assertRaises(ValueError):
                reference_labels(graph, samples, 6, period_s=invalid)


if __name__ == "__main__":
    unittest.main()
