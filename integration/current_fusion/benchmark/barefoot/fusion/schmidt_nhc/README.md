# Barefoot Schmidt road occupancy at NHC epochs

The [abruptness analysis](abruptness/README.md) compares direct corrections, full-rate kinematic impulses and changes in selected road geometry.
The [continuous Schmidt centerline comparison](centerline/README.md) matches the earlier 1 m NHC equality's update policy and local variance to isolate the shared map uncertainty.

Can the road map constrain the navigation state while respecting persistent map uncertainty? This experiment uses the existing Barefoot association and finite-width Schmidt interval factor. Road corrections are eligible at accepted NHC rear-axle velocity updates from initialization. The frozen graph supplies each road's width, the map has a shared 1.5 m horizontal standard deviation, the local residual standard deviation is 1 m, and each 10 m spatial cell contributes at most once. Navigation/map cross-covariance is propagated through the existing filter. Barefoot road identity remains a single selected hypothesis.

The initial unrestricted Schmidt navigation gain stopped at 1392.59 s with `ObservationTooLate`, consistent with the earlier full-recording corridor replay. Its [partial summary](evidence/full-state-attempt.json) preserves that outcome. The completed comparison retains the same uncertain corridor and map cross-covariance, with the map gain restricted to the lateral position subspace as in the earlier continuity experiment. Both the unrestricted and restricted versions are covered by the new integration test. All 18 road-conditioning tests passed.

## Full-recording comparison

Both navigation trajectories cover all 2,148.69 s of the covered-parking recording. The independent baseline state hash matches the previous experiments. The map measurement is synchronized with 20,170 accepted NHC epochs at a median interval of 0.100496 s. Of these, 1,192 unique cells contribute road factors, and 14,805 requests are withheld as duplicate cells. No applied factors occur outside an accepted NHC epoch or during the two natural GNSS acquisition gaps through the unmapped parking structure.

Nearest mapped centerline RMS distance in meters, using approximately 10 Hz samples and excluding the reference CSV:

| Interval | Baseline | Barefoot Schmidt |
|---|---:|---:|
| Entire recording | 13.023 | 13.014 |
| Baseline within 5 m of mapped road | 2.493 | 2.487 |
| Trafalgar Road, 540–650 s | 7.203 | 7.057 |
| Trafalgar Road, 1030–1070 s | 0.852 | 0.852 |

The maximum horizontal separation from the baseline is 0.767 m. The median applied map correction is 0.011 m, the largest is 0.555 m, and no adjacent approximately 0.1 s aided-minus-baseline offset changes exceed 1 m. The broad occupancy model supplies little additional lateral information during these GNSS-supported intervals. The centerline-distance metric measures geometry adherence independently of the chosen road and cannot establish true localization accuracy.

## Inspect and reproduce

The local `.cache/barefoot-map-view/Fusion Barefoot Schmidt NHC.app` native egui viewer shows the complete baseline and Barefoot trajectories on the geographic basemap. The [summary](evidence/summary.json), [map trajectories](evidence/comparison.json.gz), and [tests](evidence/road-tests.log) retain the measured result.

Prepare the evaluator from the [NHC-synchronized experiment](../centerline/latch/lateral_position/nhc_synchronized/README.md). Stage that patch and the [egui comparison patch](../map_view/egui-comparison.patch) and [focus patch](../centerline/latch/focus-view.patch), then apply `schmidt-nhc.patch` without staging. Build the release visualizer and run:

```sh
python3 integration/current_fusion/benchmark/barefoot/fusion/schmidt_nhc/run.py \
  --build /path/to/prepared-evaluator --binary /path/to/visualizer \
  --jar /path/to/barefoot-0.1.5-matcher-jar-with-dependencies.jar \
  --output /tmp/road-schmidt-nhc
```

Use `--full-state-gain` for the unrestricted Schmidt variant. The runner checks that applied factors share accepted NHC epochs, use causal geometry, and consume unique physical map cells.
