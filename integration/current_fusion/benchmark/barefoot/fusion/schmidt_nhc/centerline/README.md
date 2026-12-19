# Continuous zero-width Schmidt centerline at NHC epochs

Does the shared map covariance alone change centerline adherence and abruptness? The [experimental patch](continuous-schmidt.patch) retains the previous [1 m exact-map NHC configuration](../../centerline/latch/lateral_position/nhc_synchronized/README.md), including the zero-width equality, lateral-position gain, accepted NHC trigger, finite-segment checks, continuous update policy, and activation at 540 s. The shared map translation has a 1.5 m standard deviation instead of zero covariance. Navigation/map cross-covariance is retained. Repeated cells are permitted, which treats the local residual errors as independent while retaining the shared map component. This is an explicit sensitivity experiment.

The complete natural covered-parking recording ends at 2,148.69 s. The independent baseline states and display samples match the prior exact-map replay. All 19 road-conditioning tests pass, including the new repeated-cell test with nonzero shared map covariance and a decreasing correction as navigation/map cross-covariance develops.

## Centerline adherence and continuity

| Diagnostic | Baseline | Barefoot exact map | Barefoot Schmidt |
|---|---:|---:|---:|
| Full-drive nearest-centerline RMS (m) | 13.023 | 12.601 | 12.985 |
| Trafalgar Road RMS, 540–650 s (m) | 7.203 | 0.682 | 6.646 |
| Trafalgar Road RMS, 1030–1070 s (m) | 0.852 | 0.362 | 0.747 |
| Near-road RMS after 540 s (m) | 2.477 | 1.470 | 2.327 |
| Near-road samples within 1 m of the centerline | 29.3% | 60.0% | 32.3% |
| Adjacent offset changes greater than 1 m after 540 s | — | 32 | 4 |
| Maximum adjacent offset change (m) | — | 4.310 | 2.735 |

The near-road cohort contains the same 11,265 publication epochs where the baseline is within 5 m of a mapped road. Full-drive metrics include unmapped indoor travel. All measurements use frozen road geometry and exclude the reference CSV.

Of 16,006 accepted NHC updates after activation, 12,064 road factors are applied in the Schmidt arm, including 11,039 repeat-cell contributions. There are zero duplicate-cell rejections and zero applied factors outside accepted NHC epochs. The previous exact-map arm applied 11,384 factors. Median direct map correction decreases from 0.0374 m to 0.0072 m, and maximum direct correction decreases from 4.051 m to 2.730 m. The full-rate position–velocity impulse P99 after 540 s is 0.034 m for the baseline, 0.127 m for the exact map, and 0.050 m for the Schmidt arm.

This isolates the effect of the assumed shared map covariance and its cross-covariance evolution. The Schmidt arm applies more factors than the exact-map arm and achieves much weaker centerline adherence. The model is maintaining uncertainty in persistent map alignment instead of repeatedly averaging it away. A smaller lateral offset to an arbitrary mapped centerline cannot establish absolute positioning accuracy.

## Inspect and reproduce

The local `.cache/barefoot-map-view/Fusion Barefoot Schmidt Centerline.app` includes three distinct trajectories over the full recording. The [summary](evidence/summary.json), [comparison data](evidence/comparison.json.gz) and [test results](evidence/road-tests.log) retain the measured outputs, including the geometry-change and abruptness diagnostics.

Prepare the evaluator as in the [Schmidt NHC corridor experiment](../README.md), stage its patch, and apply `continuous-schmidt.patch` without staging. Build the release visualizer and run:

```sh
python3 integration/current_fusion/benchmark/barefoot/fusion/schmidt_nhc/centerline/run.py \
  --build /path/to/prepared-evaluator --binary /path/to/visualizer \
  --jar /path/to/barefoot-0.1.5-matcher-jar-with-dependencies.jar \
  --output /tmp/road-schmidt-centerline
```
