"""Independent numerical/model checks; no external data or package dependency."""

import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from consistency.lab import (Cell, JointMoments, Scenario, condition, covariance_valid,
                             gaussian_interval, joseph_reference, matmul, prior,
                             quadrature_interval, run_filter, sample_conditioned_truth,
                             sample_moments, scenarios, transpose, validate_cells)
from consistency.native import check_native_trace


class RoadConsistencyTests(unittest.TestCase):
    def assert_matrix_close(self, actual, expected, tolerance=2e-10):
        for row_a, row_e in zip(actual, expected):
            for a, e in zip(row_a, row_e):
                self.assertLessEqual(abs(a - e), tolerance)

    def test_closed_form_moments_match_independent_physical_quadrature(self):
        for distance, sigma, width in ((0.0, 2.0, 5.0), (1.3, 2.0, .02),
                                       (8.0, 2.0, 1.0), (-8.0, 2.0, 1.0),
                                       (9.0, 2.0, 2.0)):
            with self.subTest(distance=distance, width=width):
                actual = gaussian_interval(distance, sigma, width)
                reference = quadrature_interval(distance, sigma, width)
                for field in ("probability", "standard_mean", "standard_variance"):
                    self.assertLess(abs(getattr(actual, field) - getattr(reference, field)), 3e-11)
        self.assertIsNone(gaussian_interval(30.0, 1.0, 1.0))
        self.assertIsNone(quadrature_interval(30.0, 1.0, 1.0))

    def test_schmidt_matches_joseph_without_requiring_full_augmented_agreement(self):
        lower = [[3.0, 0.0, 0.0, 0.0], [.4, 2.0, 0.0, 0.0],
                 [.3, -.1, 1.2, 0.0], [.2, .2, .1, 1.5]]
        before = JointMoments([1.2, -.4, 0.0, 0.0], matmul(lower, transpose(lower)))
        cell = Cell("oblique", (.6, .8), offset_m=2.0)
        actual, note = condition(before, cell)
        reference = joseph_reference(before, cell)
        augmented, _ = condition(before, cell, "augmented")
        self.assertEqual(note["status"], "Applied")
        self.assert_matrix_close(actual.covariance, reference.covariance)
        self.assert_matrix_close([actual.mean], [reference.mean])
        self.assertEqual(actual.mean[2:], before.mean[2:])
        self.assertEqual([row[2:] for row in actual.covariance[2:]],
                         [row[2:] for row in before.covariance[2:]])
        self.assertNotEqual(augmented.mean[2:], before.mean[2:])
        self.assertLess(augmented.covariance[3][3], actual.covariance[3][3])
        self.assertTrue(covariance_valid(actual.covariance))

    def test_straight_road_does_not_create_along_road_information(self):
        straight = scenarios()[1]
        state, events = run_filter(straight)
        self.assertEqual(events, {"Applied": 16})
        self.assertEqual(state.covariance[0][0], 100.0)
        self.assertEqual(state.mean[0], 0.0)
        self.assertEqual(state.covariance[0][2:], [0.0, 0.0])
        self.assertLess(state.covariance[1][1], 100.0)
        turned, _ = run_filter(scenarios()[2])
        self.assertLess(turned.covariance[0][0], 10.0)
        self.assertLess(turned.covariance[1][1], 10.0)

    def test_shared_map_error_is_not_averaged_away(self):
        straight = scenarios()[1]
        shared, _ = run_filter(straight)
        independent, _ = run_filter(straight, "white_map")
        self.assertGreater(shared.covariance[1][1], 7.0)
        self.assertLess(independent.covariance[1][1], 1.0)
        self.assertGreater(shared.covariance[1][3], 7.0)
        self.assertEqual(shared.covariance[3][3], 9.0)

    def test_revisiting_same_static_cell_is_the_same_event_in_filter_and_truth(self):
        repeated = scenarios()[3]
        once = Scenario("once", repeated.cells[:1], map_sigma_m=repeated.map_sigma_m)
        actual, events = run_filter(repeated)
        single, _ = run_filter(once)
        incorrect, _ = run_filter(repeated, reuse_cells=True)
        self.assertEqual(events, {"Applied": 1, "DuplicateCell": 15})
        self.assertEqual(actual, single)
        self.assertLess(incorrect.covariance[1][1], actual.covariance[1][1] / 5.0)
        truth_a, sample_a = sample_conditioned_truth(repeated, 100, 44)
        truth_b, sample_b = sample_conditioned_truth(once, 100, 44)
        self.assertEqual(truth_a, truth_b)
        self.assertEqual(sample_a, sample_b)

    def test_one_cell_cannot_change_its_noise_or_geometry_on_revisit(self):
        with self.assertRaisesRegex(ValueError, "One cell ID"):
            validate_cells(Scenario("bad", (Cell("same", (0.0, 1.0)),
                                            Cell("same", (1.0, 0.0)))))

    def test_conditional_sampler_matches_one_event_gaussian_moments(self):
        # Independent rejection sampling checks all four latent moments, including
        # the map mean which the deliberately approximate Schmidt arm freezes.
        cell = Cell("known", (0.0, 1.0), offset_m=1.0, half_width_m=.4, local_variance_m2=0.0)
        scene = Scenario("one", (cell,), position_sigma_m=1.0, map_sigma_m=.5)
        samples, details = sample_conditioned_truth(scene, 16000, 412)
        observed = sample_moments(samples)
        expected, _ = condition(prior(scene), cell, "augmented")
        self.assertEqual(details["accepted_independent_draws"], 16000)
        self.assertTrue(all(abs(truth[1] - truth[3] - 1.0) <= .4 for truth in samples))
        self.assert_matrix_close([observed.mean], [expected.mean], .04)
        self.assert_matrix_close(observed.covariance, expected.covariance, .05)

    def test_probability_rejection_and_no_information_leave_moments_unchanged(self):
        initial = prior(scenarios()[0])
        for cell, status in ((Cell("far", (0.0, 1.0), offset_m=1000.0), "InconsistentCorridor"),
                             (Cell("wide", (0.0, 1.0), half_width_m=1e6), "NoInformation")):
            result, note = condition(initial, cell)
            self.assertIs(result, initial)
            self.assertEqual(note["status"], status)

    def test_invalid_joint_cross_covariance_is_rejected(self):
        initial = prior(Scenario("bad", (Cell("known", (0.0, 1.0)),), 1.0, 1.0))
        initial.covariance[1][3] = initial.covariance[3][1] = 2.0
        self.assertFalse(covariance_valid(initial.covariance))
        with self.assertRaisesRegex(ValueError, "Invalid joint covariance"):
            condition(initial, Cell("known", (0.0, 1.0)))

    def test_native_check_cannot_pass_an_empty_export(self):
        with self.assertRaisesRegex(ValueError, "Incomplete native probe"):
            check_native_trace("scenario,step,cell_id,status\n")


if __name__ == "__main__":
    unittest.main()
