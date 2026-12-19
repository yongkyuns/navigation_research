import math
import unittest

import numpy as np
from registration import Graph, Registration, ordered_assignment


def graph():
    return Graph({"edges":[
        {"id":"east","points_enu_m":[[0,0],[30,0]],"successors":["north","straight"]},
        {"id":"north","points_enu_m":[[30,0],[30,30]],"successors":[]},
        {"id":"straight","points_enu_m":[[30,0],[60,0]],"successors":[]},
        {"id":"disconnected","points_enu_m":[[100,0],[200,0]],"successors":[]},
    ]})


def row(epoch,edge,point,tangent,projection,speed=5.):
    normal=(-tangent[1],tangent[0])
    return {"epoch_s":epoch,"position_en_m":point,"speed_mps":speed,"admitted":True,
            "raw_edge_id":edge,"tangent_en":tangent,"projection_en_m":projection,
            "residual_m":sum((point[i]-projection[i])*normal[i] for i in range(2))}


class RegistrationTests(unittest.TestCase):
    def test_straight_road_estimates_only_lateral_displacement(self):
        estimator=Registration(graph())
        result=None
        for i in range(8):
            x=3.+3*i
            result=estimator.estimate(row(0.6*i,"east",[x+2.,3.],[1.,0.],[x+2.,0.]))
        self.assertEqual(result["status"],"Registered")
        self.assertAlmostEqual(result["profile_translation_en_m"][0],0.,places=8)
        self.assertAlmostEqual(result["profile_translation_en_m"][1],-3.,delta=0.05)
        self.assertAlmostEqual(result["normal_rank_ratio"],0.,places=8)

    def test_connected_corner_resolves_shared_translation(self):
        estimator=Registration(graph())
        rows=[]
        for i in range(8):
            x=3.+3*i
            rows.append(row(0.6*i,"east",[x+2.,3.],[1.,0.],[x+2.,0.]))
        rows.append(row(4.8,"east",[29.,3.],[1.,0.],[29.,0.]))
        for i in range(5):
            y=3.*i
            rows.append(row(5.4+0.6*i,"north",[32.,y+3.],[0.,1.],[30.,y+3.]))
        results=[estimator.estimate(r) for r in rows]
        result=results[-1]
        self.assertEqual(result["status"],"Registered")
        self.assertGreater(result["normal_rank_ratio"],0.1)
        self.assertTrue(np.allclose(result["profile_translation_en_m"],[-2.,-3.],atol=0.25))
        self.assertAlmostEqual(result["profile_lateral_en_m"][1],0.,places=8)
        self.assertLess(result["profile_lateral_en_m"][0],0.)
        # Only geometry and already-acquired positions participate at each epoch.
        prefix=Registration(graph())
        self.assertEqual([prefix.estimate(r) for r in rows[:9]],results[:9])
        self.assertEqual(graph().extensions("east",10.),[("north",),("straight",)])

    def test_ordered_assignment_uses_plausible_alternative_projection(self):
        cost=np.array([[0.2,0.],[0.,10.]])
        stations=np.array([[0.,10.],[1.,11.]])
        chosen=ordered_assignment(cost,stations,np.array([0.,1.]))
        self.assertEqual(chosen.tolist(),[0,0])

    def test_disconnected_transition_has_no_fresh_profile(self):
        estimator=Registration(graph())
        for i in range(6):
            x=3.+3*i
            estimator.estimate(row(0.6*i,"east",[x,2.],[1.,0.],[x,0.]))
        result=estimator.estimate(row(3.6,"disconnected",[105.,2.],[1.,0.],[105.,0.]))
        self.assertEqual(result["status"],"Insufficient history")

    def test_robust_history_reduces_single_corner_like_outlier(self):
        estimator=Registration(graph())
        for i in range(8):
            x=3.+3*i
            offset=9. if i==7 else 2.
            result=estimator.estimate(row(0.6*i,"east",[x,offset],[1.,0.],[x,0.]))
        self.assertEqual(result["status"],"Registered")
        self.assertLess(abs(result["profile_lateral_en_m"][1]),3.)
        self.assertEqual(result["segment_en_m"],[0.,-9.])


if __name__=="__main__":unittest.main()
