# Road aiding with zero corridor width

What happens if the road-aiding factor treats the selected road polyline as a centerline? This experiment sets the road-update half-width to **0 m** and compares it with the earlier [12 m corridor](../README.md). Both matchers, their candidate search and geometric admission gates, the frozen graph, map prior, 1 m² local residual variance, one-use-per-10 m map cell and publication-time rules are the same. Only the factor's half-width changes. The graph's width metadata remains available to the association stage.

A zero-width interval has zero probability mass. The [native patch](zero-width.patch) therefore implements the exact Gaussian equality limit: the observed lateral residual is zero, with the original map and local measurement covariance. The standardized residual mean is `-distance / sqrt(variance)` and its conditional variance is zero. The same Schmidt cross-covariance and finite-segment checks apply. The relative Gaussian likelihood gate uses `exp(-12)` (squared standardized residual ≤24), since the prior interval probability gate is unavailable for a point. No position is hard-snapped and no width-dependent noise is removed. In particular, the map-error standard deviation stays 1.5 m.

The [540–650 s offset diagnostic](latch/README.md) investigates the visible full-drive lateral displacement and a stronger continuous-lock sensitivity.

## Outdoor outage results

Horizontal RMSE (m) against recorded reference across the same publication-time outage windows in full-drive replays. The baseline and corridor columns are the previously executed, matched full-drive controls. Each new arm recomputes the independent baseline, verifies exact baseline state/publication hashes, and verifies the original shadow road association at every outage epoch, including selected candidate and geometry. The aided states are identical to baseline until each outage boundary.

| Outage | Baseline | Native 12 m | Native 0 m | Barefoot 12 m | Barefoot 0 m |
|---|---:|---:|---:|---:|---:|
| 15 s | 4.411 | 4.467 | 4.874 | 4.466 | 4.872 |
| 30 s | 4.108 | 4.489 | 6.425 | 4.479 | 6.335 |
| 60 s | 14.481 | 14.816 | 20.175 | 15.122 | 20.062 |
| 120 s | 11.651 | 11.633 | 13.170 | 13.757 | 13.093 |

### Road adherence versus reference agreement

The following RMS lateral offsets are measured relative to exactly the same selected road centerline, requiring a finite segment projection in both aided arms and matched publication epochs. [Paired-offset evidence](evidence/paired-offsets.json) includes the cohort counts.

| Outage | Native 12 m → 0 m | Barefoot 12 m → 0 m |
|---|---:|---:|
| 15 s | 2.20 → 1.32 m | 2.20 → 1.34 m |
| 30 s | 2.81 → 1.33 m | 2.81 → 1.37 m |
| 60 s | 2.36 → 4.86 m | 2.15 → 1.07 m |
| 120 s | 0.93 → 0.86 m | 6.95 → 1.55 m |

The zero-width factor generally moves the state closer to its selected geometry, yet average recorded-reference accuracy worsens on most masks. On 60 s, both zero-width arms have large along-track reference errors (19.70 m native and 19.47 m Barefoot), which a lateral road condition does not directly resolve. The native centerline-distance diagnostic also worsens on that window. At 120 s, however, the last published error improves substantially:

| Endpoint error (m) | Baseline | Native 12 m | Native 0 m | Barefoot 12 m | Barefoot 0 m |
|---|---:|---:|---:|---:|---:|
| 120 s mask | 17.440 | 19.048 | 10.685 | 23.407 | 6.299 |

The 120 s zero-width Barefoot arm also improves its own corridor RMSE, while remaining above the independent baseline. The end-of-outage benefit and the average error reflect different aspects of the trajectory. These results demonstrate centerline adherence with uncertainty, and do not validate the assumption that the centerline describes the vehicle's lane.

## Full-recording results

All nine cases were attempted through their complete recorded duration. Eight complete for both matchers; the iOS recording still fails in the independent navigation pass on `ObservationTooLate` at 543.613 s. The unmasked covered-parking Barefoot replay completes with width zero; the earlier corridor arm stopped at 1392.589 s. The width change therefore altered the later estimator behavior, but it does not establish immunity to timing failures.

| Full recording | Baseline | Native 12 m | Native 0 m | Barefoot 12 m | Barefoot 0 m |
|---|---:|---:|---:|---:|---:|
| Short-turn 001 | 3.578 | 3.578 | 3.580 | 3.578 | 3.580 |
| Short-turn 002 | 0.598 | 0.597 | 0.592 | 0.598 | 0.593 |
| Stop-go tight turns | 0.726 | 0.726 | 0.727 | 0.726 | 0.727 |
| Covered parking, natural | 3.112 | 3.071 | 3.069 | Incomplete | 3.080 |
| Covered parking, 15 s | 3.136 | 3.096 | 3.096 | 3.110 | 3.107 |
| Covered parking, 30 s | 3.148 | 3.115 | 3.159 | 3.128 | 3.168 |
| Covered parking, 60 s | 3.977 | 4.267 | 4.683 | 4.408 | 4.693 |
| Covered parking, 120 s | 4.184 | 4.812 | 4.402 | 4.537 | 4.391 |

## Validation and map replay

Seven road-conditioning unit tests and six native road-corridor integration tests passed. The zero-width update was checked against an independently constructed full augmented Joseph covariance update with considered map/calibration states, including preservation of the state when a high-residual observation is rejected. All eight masked-arm RMSEs reproduce from the retained full-resolution epochs. Each mask's native and Barefoot road selections exactly match the retained corridor association rows. [Summary](evidence/summary.json), [paired offsets](evidence/paired-offsets.json), [file hashes](evidence/manifest.json).

The existing egui full-recording mode reads [comparison.json.gz](evidence/comparison.json.gz) after decompression and shows the four trajectories including the zero-width estimates on the actual geographic basemap. The local `.cache/barefoot-map-view/Fusion Centerline Comparison.app` combines the earlier corridor and width-zero recording menus, preserving the original viewer. Select the 120 s masked case, then **Fit GNSS outage** for the local comparison. The recordings are independent of the display downsampling.

## Reproduce

Prepare the same pinned upstream evaluator and pinned Barefoot jar described in [the prior fusion report](../README.md#reproduce). Apply the Barefoot patch with `--index`, then apply the zero-width patch to the working tree. The runner verifies that the working changes exactly match this last patch.

```sh
git -C /path/to/evaluator apply --index \
  "$PWD/integration/current_fusion/benchmark/barefoot/fusion/road-barefoot.patch"
git -C /path/to/evaluator apply \
  "$PWD/integration/current_fusion/benchmark/barefoot/fusion/centerline/zero-width.patch"
(cd /path/to/evaluator && cargo +1.90.0 build --release --locked -p fusion_tools --bin visualizer)
python3 integration/current_fusion/benchmark/barefoot/fusion/centerline/run.py \
  --build /path/to/evaluator --binary /path/to/evaluator/target/release/visualizer \
  --jar /path/to/barefoot-0.1.5-matcher-jar-with-dependencies.jar \
  --output /tmp/centerline-results
```

The old map-free/12 m full-run artifacts remain the comparison control; each new arm verifies its independent baseline against those controls. The experiment contains one drive with the four artificial GNSS masks, three shorter referenced runs, and the unreferenced phone recording. It establishes behavior for this fixed model and data, not general positioning accuracy or a deployed real-time change.
