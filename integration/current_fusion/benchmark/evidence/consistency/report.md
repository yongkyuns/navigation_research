# Controlled road-interval consistency

Independent accepted trials per scenario: 4096; seed: 20261214.

Truth is sampled from the stated Gaussian joint prior conditioned on the unique fixed corridor events. This is final-event posterior qualification, not an IMU driving simulation or real-map accuracy result. The conditional posterior can be non-Gaussian; nominal Gaussian ellipse coverage is reported, not forced to 95%.

The augmented arm also projects each interval posterior to Gaussian moments; it is not an exact sequential posterior. Its map marginal changes, while Schmidt retains the prior map marginal. They need not agree.

| Scenario | Arm | Applied / duplicates | Nominal 95% ellipse coverage (Wilson interval) | Mean normalized squared error |
| --- | --- | --- | --- | --- |
| single_offset_interval | schmidt | 1 / 0 | 0.9526 (0.9457–0.9587) | 1.9634 |
| single_offset_interval | augmented_moment_projection | 1 / 0 | 0.9526 (0.9457–0.9587) | 1.9634 |
| single_offset_interval | wrong_independent_map_noise | 1 / 0 | 0.9526 (0.9457–0.9587) | 1.9634 |
| single_offset_interval | wrong_repeat_cell_independence | 1 / 0 | 0.9526 (0.9457–0.9587) | 1.9634 |
| shared_translation_straight | schmidt | 16 / 0 | 0.9541 (0.9473–0.9601) | 1.9382 |
| shared_translation_straight | augmented_moment_projection | 16 / 0 | 0.9521 (0.9452–0.9583) | 1.9912 |
| shared_translation_straight | wrong_independent_map_noise | 16 / 0 | 0.4705 (0.4552–0.4858) | 12.7845 |
| shared_translation_straight | wrong_repeat_cell_independence | 16 / 0 | 0.9541 (0.9473–0.9601) | 1.9382 |
| shared_translation_turn | schmidt | 16 / 0 | 0.9595 (0.9530–0.9651) | 1.9481 |
| shared_translation_turn | augmented_moment_projection | 16 / 0 | 0.9500 (0.9428–0.9562) | 2.0354 |
| shared_translation_turn | wrong_independent_map_noise | 16 / 0 | 0.3838 (0.3690–0.3988) | 12.4160 |
| shared_translation_turn | wrong_repeat_cell_independence | 16 / 0 | 0.9595 (0.9530–0.9651) | 1.9481 |
| persistent_cell_revisit | schmidt | 1 / 15 | 0.9534 (0.9465–0.9594) | 1.9568 |
| persistent_cell_revisit | augmented_moment_projection | 1 / 15 | 0.9534 (0.9465–0.9594) | 1.9568 |
| persistent_cell_revisit | wrong_independent_map_noise | 1 / 15 | 0.9534 (0.9465–0.9594) | 1.9568 |
| persistent_cell_revisit | wrong_repeat_cell_independence | 16 / 0 | 0.5012 (0.4859–0.5165) | 11.3003 |

## Native equation check

```json
{
  "passed": true,
  "rows": 51,
  "scenario_rows": {
    "single_offset_interval": 1,
    "shared_translation_straight": 16,
    "shared_translation_turn": 16,
    "persistent_cell_revisit": 16,
    "rejected_far": 1,
    "uninformative_wide": 1
  },
  "statuses": {
    "Applied": 34,
    "DuplicateCell": 15,
    "InconsistentCorridor": 1,
    "NoInformation": 1
  },
  "maximum_mean_difference_m": 4.354330762623704e-08,
  "maximum_covariance_difference_m2": 4.7417185733422684e-07,
  "tolerance": {
    "absolute": 1e-05,
    "relative": 2e-06
  },
  "reference": "Independent physical-unit Simpson integration and zero-map-gain Joseph form",
  "scope": "Actual public-API position/map subblocks, not full navigation coverage",
  "executable_sha256": "342be72e55024bf3774f4d701a7bf92294481dd940dbd137b48b7355225f4d42",
  "trace_sha256": "48f0641e818cd7fc6ca4e3feae0031fc6fb16e2f59ab068f09e3751a00830a22"
}
```

The two wrong-model arms are intentional negative controls. Their failures do not diagnose the deployed filter. `summary.json` retains each fixed geometry, prior, sampling attempt count, sample checksum, conditional truth moments, estimated moments and execution/source details.
