# Nearest-road centerline comparison

The [continuous lateral-position experiment](../centerline/latch/lateral_position/README.md) tests restricting strong map corrections to lateral position and evaluates the resulting trajectories over the entire covered-parking recording.

How closely do the published fusion states follow the mapped road network? The recorded reference CSV is not reliable enough to score position accuracy, so this evaluation uses the same frozen road graph for all three estimators. It measures geometric road adherence, including the distance to a segment that the matcher did not select. A low distance cannot establish correct road selection or along-road position. Indoors, no road constraint is expected, so distance to a road is not a meaningful navigation error.

The evaluator measures the horizontal Euclidean distance from every retained map trajectory sample to the nearest of 27,416 unique finite road segments. It includes the entire available recording at approximately 10 Hz, including the final state. The graph and retained input archives are hash-verified, and the segment index is tested against exhaustive search. The reference trace is removed from the viewer and all scores exclude the reference CSV. The recorded GNSS input remains visible for the failed iOS run.

## The 540–650 s offset

Root-mean-square nearest-centerline distance in meters over 1,094 common sampled publication epochs of the natural parking recording, during which GNSS is available.

| Road constraint | Baseline | Native | Barefoot |
|---|---:|---:|---:|
| 12 m corridor | 7.144 | 6.919 | 6.919 |
| Zero width | 7.144 | 6.590 | 6.589 |
| Continuous centerline lock | 7.144 | 13.636 | 0.414 |

Continuous Barefoot, activated at 540 s, brings 94.1% of its samples within 1 m of a mapped road. Native's strong lock becomes unstable. The ordinary zero-width models leave most of the lateral offset in place. In the separate 120 s outdoor mask replay, road aiding starts at 700 s, so all three trajectories coincide with the baseline throughout 540–650 s.

### Trafalgar Road in both directions

Restricting the geometric scoring to the 183 directed edges named Trafalgar Road confirms the offset on the outbound pass and the much smaller offset near 1050 s. RMS distance in meters:

| Interval | Baseline | Native 0 m | Barefoot 0 m | Native continuous | Barefoot continuous |
|---|---:|---:|---:|---:|---:|
| 540–650 s (1,094 samples) | 7.203 | 6.642 | 6.641 | 17.721 | 0.415 |
| 1030–1070 s (398 samples) | 0.852 | 0.846 | 0.849 | 0.130 | 0.122 |

The frozen graph represents way `187118797` near 1050 s with identical centerline geometry in both directions. The baseline is 0.938 m from that line at the closest sampled time to 1050 s. Continuous native and Barefoot reduce the distance to 0.015 and 0.014 m respectively.

The replay's ordinary zero-width factor retains a 1.5 m static map standard deviation, 1 m local residual standard deviation and one update per 10 m spatial cell. A native full-recording re-run reproduced the baseline hash and all 20,172 retained aided display positions exactly. Its median applied position step over 540–650 s was 0.069 m despite a median prior cross-track residual of 6.778 m. The continuous experiment uses a zero map covariance, 0.1 m local standard deviation and permits repeated factors. The actual factor outcomes for the outbound interval were:

| Mode | Applied | Duplicate cell | Outside finite segment | No factor |
|---|---:|---:|---:|---:|
| Native 0 m | 146 | 938 | 0 | 10 |
| Native continuous | 181 | 0 | 902 | 11 |
| Barefoot continuous | 784 | 0 | 233 | 77 |

Every applied factor in the continuous arms selected Trafalgar Road. Of the finite-segment rejections, 901 native and 232 Barefoot occurred before conditioning because the aided state had lost support on the chosen finite segment. The native return pass at 1030–1070 s received just one ordinary zero-width factor and 397 duplicate-cell rejections. The continuous-lock behavior is therefore sensitive to the matcher's ability to keep selecting geometry supported by the aided state.

## Simulated outdoor GNSS outages

RMS nearest-centerline distance in meters during each outage, using the original full-recording replays. Both road-aided modes are shown for the same baseline and GNSS mask.

| Mask | Baseline | Native 12 m | Barefoot 12 m | Native 0 m | Barefoot 0 m |
|---|---:|---:|---:|---:|---:|
| 15 s | 2.576 | 2.224 | 2.227 | 1.341 | 1.345 |
| 30 s | 3.766 | 2.810 | 2.837 | 1.334 | 1.350 |
| 60 s | 4.519 | 2.372 | 2.593 | 3.363 | 1.436 |
| 120 s | 4.459 | 2.570 | 3.133 | 2.265 | 3.070 |

## Full natural recordings

RMS nearest-centerline distance in meters over all available sampled publication epochs. The covered-parking drive includes indoor travel and other areas where mapped road adherence is not expected.

| Recording | Baseline | Native 12 m | Barefoot 12 m | Native 0 m | Barefoot 0 m |
|---|---:|---:|---:|---:|---:|
| Short-turn loop 001 | 3.101 | 3.094 | 3.094 | 3.072 | 3.073 |
| Short-turn loop 002 | 2.743 | 2.740 | 2.740 | 2.724 | 2.724 |
| Stop-go tight turns | 3.995 | 3.993 | 3.993 | 3.989 | 3.989 |
| Covered parking | 13.023 | 13.003 | Incomplete | 12.974 | 12.970 |
| iOS mixed road | — | — | — | — | — |

The continuous lock was tested only on the natural covered-parking recording. Its full-drive RMS was 15.292 m for Barefoot, and native stopped early. The iOS baseline failed before exporting estimator states. The [complete machine-readable results](evidence/summary.json) cover 19 cases, with full recording, outage and focus statistics, partial-run flags and pairings at common sampled times.

## View and reproduce

Open `.cache/barefoot-map-view/Fusion Nearest Road Comparison.app` on the experiment host. It uses the native egui geographic map, with all available recording trajectories and the frozen graph overlaid on the basemap. The initial view is the zero-width case focused on 540–650 s. Select the continuous-lock case to inspect the stronger centerline constraint.

To regenerate the comparison from the retained replay trajectories and load it in the [focused fusion visualizer](../centerline/latch/README.md#focused-geographic-viewer), run from the repository root:

```sh
python3 integration/current_fusion/benchmark/barefoot/fusion/nearest_road/evaluate.py \
  --output /tmp/nearest-road
/path/to/visualizer --outage-comparison /tmp/nearest-road/comparison.json
```
