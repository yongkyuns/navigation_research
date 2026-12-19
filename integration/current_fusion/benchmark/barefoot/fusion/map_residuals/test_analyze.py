"""Checks for time support and common-position geometry changes."""
import unittest

from analyze import correlation, runs, transition_events


def sample(t, residual, way=1, admitted=True):
    return {
        "epoch_s":t, "admitted":admitted, "speed_mps":4., "way_id":way,
        "direction":1, "raw_edge_id":str(way), "segment_en_m":[[0.,0.],[100.,0.]],
        "tangent_en":[1.,0.], "projection_en_m":[t,0.],
        "position_en_m":[t,residual], "residual_m":residual,
    }


class AnalysisTests(unittest.TestCase):
    def test_correlation_does_not_bridge_abstention_road_change_or_gap(self):
        rows = [sample(0.,0.),sample(.1,1.),sample(.2,0.,admitted=False),
                sample(.3,5.),sample(.4,6.),sample(.5,20.,way=2),
                sample(.6,21.,way=2),sample(1.,40.,way=2)]
        groups = runs(rows,"moving")
        self.assertEqual([len(g) for g in groups],[2,2,2,1])
        lag = correlation(groups)[0]
        self.assertEqual(lag["pairs"],3)
        self.assertEqual(lag["semivariance_m2"],.5)
        self.assertAlmostEqual(lag["raw_pearson"],1.)

    def test_parallel_road_switch_decomposes_geometry_and_motion(self):
        a,b = sample(0.,2.),sample(.1,-2.,way=2)
        b["segment_en_m"] = [[0.,5.],[100.,5.]]
        b["position_en_m"] = [.1,3.]
        b["projection_en_m"] = [.1,5.]
        events = transition_events([a,b],{"1":{"successors":["2"]}})
        self.assertEqual(events[0]["kind"],"connected_way_switch")
        self.assertAlmostEqual(events[0]["motion_m"],1.)
        self.assertAlmostEqual(events[0]["geometry_m"],-5.)
        self.assertAlmostEqual(events[0]["delta_m"],-4.)


if __name__=="__main__":
    unittest.main()
