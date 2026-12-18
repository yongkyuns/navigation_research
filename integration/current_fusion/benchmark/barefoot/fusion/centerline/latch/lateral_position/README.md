# Continuous lateral-position road correction

The [GNSS-synchronized 1 m comparison](gnss_synchronized/README.md) measures the effect of weaker corrections applied only at accepted GNSS position epochs.

Can the fusion state follow a mapped centerline throughout the drive without the large excursions seen with continuous full-state map conditioning? The earlier 0.1 m residual model constrains the lateral position through all correlated EKF states. At 600 s, for example, the strongly aided native speed is 18.11 m/s while the independent baseline speed is 8.15 m/s. Native and Barefoot both develop large position excursions elsewhere in the recording, including where the baseline remains near mapped roads.

The [experimental patch](lateral-position.patch) projects the map gain onto the road normal in the position subspace. Direct map corrections then act only on lateral position. Sensor updates continue to estimate velocity, attitude and calibration states. The generalized Joseph covariance update retains the covariance and cross-covariance effects of the restricted gain. It uses the same 0.1 m local residual standard deviation, exact-map assumption, causal road selection, finite-segment checks and activation at 540 s as the previous [continuous experiment](../README.md). All nine road-conditioning unit tests and six road-corridor integration tests pass, including a new unit test with correlated position and non-position states.

## Full-recording results

Both aided replays complete the 2,148.69 s natural covered-parking recording with 201,708 published states and an identical independent baseline hash. The scores use the frozen road geometry and all 20,172 retained approximately 10 Hz trajectory samples. No recorded reference position is used to score the experiment. Baseline separation is a stability diagnostic and has no claim to absolute position accuracy.

| Diagnostic | Native, previous | Native, lateral only | Barefoot, previous | Barefoot, lateral only |
|---|---:|---:|---:|---:|
| Maximum separation from baseline after 540 s, common times (m) | 411.51 | 12.71 | 858.59 | 13.73 |
| Samples separated by more than 50 m, common times | 3,563 | 0 | 6,001 | 0 |
| RMS nearest-road distance, baseline within 5 m of a road, common times (m) | 6.41 | 0.91 | 13.77 | 1.31 |
| Completion | Stopped at 1375.6 s | Complete | Complete | Complete |

The native lateral-only maximum separation over the entire recording is 13.59 m. The common-time comparison accounts for the earlier native run's termination. The baseline-near-road subset contains 5,463 native and 11,265 Barefoot paired samples after activation. This subset describes map proximity and avoids interpreting all travel through the parking structure as on-road travel.

RMS distance to the nearest mapped centerline in meters during selected intervals:

| Interval | Baseline | Lateral-only native | Lateral-only Barefoot |
|---|---:|---:|---:|
| 540–650 s, Trafalgar Road only | 7.20 | 0.17 | 0.19 |
| 730–860 s | 3.42 | 1.73 | 1.91 |
| 1030–1070 s, Trafalgar Road only | 0.85 | 0.03 | 0.04 |
| 1620–1900 s | 3.63 | 0.35 | 0.37 |
| 1950–2065 s | 2.26 | 0.43 | 1.07 |

The full-recording nearest-road RMS decreases from 13.02 m for the baseline to 12.38 m for native and 12.34 m for Barefoot. The recording includes unmodeled indoor travel, where nearest-road distance is of limited value. The lateral-only model remains a strong-map sensitivity experiment on this one full recording. Correct-road identity, absolute accuracy and behavior during the artificial outdoor GNSS masks for this new mode have yet to be established.

## Measurement formulation and trajectory discontinuities

For a selected finite segment with point `q` and horizontal unit normal `n`, the road factor observes zero signed cross-track distance, `r = nᵀ(p − q)`. Both matchers provide the segment through the independent causal shadow trajectory. The EKF evaluates the residual on the sensor-conditioned aided position and retains the segment-support checks. Its Jacobian `H = [nᵀ, 0, …, 0]` acts on the 21-state error vector. With exact map geometry, `S = nᵀPpp n + 0.01 m²`. The restricted gain is `G = [n(nᵀPpp n)/S, 0, …, 0]`, and the correction is `−Gr`. The covariance follows `(I − GH)P(I − GH)ᵀ + GRGᵀ` for this equality measurement.

The continuous mode disables the original normalized-innovation rejection and spatial-cell reuse limit. There is no correction-step bound, temporal blending of changing segment normals, or matching uncertainty in the factor variance. The direct correction also leaves velocity unchanged, so successive reported positions can jump despite smooth inertial motion.

An audit of the retained samples after 540 s (16,008 paired positions) measures changes in the horizontal aided-minus-baseline offset between adjacent approximately 0.1 s samples. This includes all intervening sensor and map updates.

| Diagnostic | Native | Barefoot |
|---|---:|---:|
| Offset changes greater than 1 m | 79 | 75 |
| Maximum adjacent offset change | 17.60 m | 12.08 m |
| Nearest-road distance exceeds baseline by over 0.1 m | 9.5% | 11.0% |

At 792.73 s the Barefoot-aided position moves 7.89 m in 0.1 s while the baseline moves approximately 0.005 m. These discontinuities demonstrate that the restricted gain resolves the earlier large excursions while leaving excessive instantaneous road corrections. A road constraint with finite uncertainty, a robust innovation rule and a smooth correction model is needed to evaluate trajectory continuity as well as road adherence.

## Inspect and reproduce

The local macOS bundle `.cache/barefoot-map-view/Fusion Lateral Position Comparison.app` opens the new full-recording comparison by default. Its selector retains all 19 earlier comparisons, so the original and lateral-position-only continuous runs can be inspected against the same basemap.

Prepare the pinned benchmark evaluator with the Barefoot, zero-width and continuous-centerline patches staged, as described in the [earlier experiment](../README.md). Apply `lateral-position.patch` to that checkout without staging it, then build the release visualizer. Run with the pinned Barefoot matcher jar and JDK:

```sh
python3 integration/current_fusion/benchmark/barefoot/fusion/centerline/latch/lateral_position/run.py \
  --build /path/to/prepared-evaluator --binary /path/to/visualizer \
  --jar /path/to/barefoot-0.1.5-matcher-jar-with-dependencies.jar \
  --output /tmp/road-lateral-position
```

The [summary](evidence/summary.json), [map trajectories](evidence/comparison.json.gz) and [unit tests](evidence/road-tests.log) retain the data and verification results. Two independent executions produced identical display position samples for each matcher. The runner verifies the original recording and graph hashes, baseline state hash, old archived comparison, CSV/JSON consistency and complete publication-time pairing.
