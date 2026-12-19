# Characterizing map-aiding abruptness

Does map aiding introduce position jumps, and are they associated with changes in road segment? This analysis separates actual map-induced position corrections from overall trajectory roughness and sensor-driven corrections. It uses the complete covered-parking recording, independent baseline and published navigation states. All results exclude the reference CSV.

The two full-rate replays use the same current evaluator binary and frozen graph. The 1 m zero-width NHC arm starts at 540 s, while the Schmidt corridor operates from initialization. Both reproduce the previously retained trajectories exactly. Comparisons below use the common interval after 540 s. The [summary](evidence/summary.json) retains full-recording statistics as well.

## Three complementary measures

1. **Actual map correction magnitude.** The EKF exports `position_step_m` for every applied road factor. This is the magnitude of the direct state correction caused by that factor, independent of its ordinary vehicle displacement.
2. **Sampled relative offset change.** For the approximately 10 Hz map display states, let the horizontal offset be `e[k] = p_aided[k] − p_baseline[k]`. Measure `||e[k] − e[k−1]||` and the corresponding apparent relative speed. These capture visible changes in the offset, including subsequent sensor updates.
3. **Kinematic impulse.** At every physical IMU aperture, approximate the velocity integral by the trapezoidal rule and compute `j[k] = p[k] − p[k−1] − 0.5 Δt (v[k] + v[k−1])` in horizontal EN coordinates. Compare the magnitude for each estimator and the paired excess `||j_aided[k] − j_baseline[k]||`. The position and velocity are both published nominal states, so this measures abrupt corrections and position–velocity inconsistency rather than physical acceleration. Independent baseline GNSS corrections can also create impulses.

Use percentiles, exceedance counts and the maximum, with the sample cadence stated. In particular, a low RMS distance to the centerline says little about these discontinuities.

## Results

The visible change in the aided-minus-baseline offset over the 16,007 common adjacent approximately 0.1 s samples after 540 s:

| Barefoot aiding model | RMS (m) | P99 (m) | Maximum (m) | Changes >0.1 m | Changes >1 m |
|---|---:|---:|---:|---:|---:|
| Continuous 0.1 m centerline | 0.294 | 0.470 | 12.078 | 1,347 | 75 |
| 1 m centerline at GNSS | 0.118 | 0.496 | 3.434 | 2,446 | 16 |
| 1 m centerline at NHC | 0.123 | 0.324 | 4.310 | 1,784 | 32 |
| Schmidt corridor at NHC | 0.012 | 0.059 | 0.554 | 26 | 0 |

The Schmidt and 1 m exact-centerline NHC configurations also have full-rate, approximately 100 Hz impulse measurements:

| Kinematic impulse (m), after 540 s | Baseline | Schmidt corridor | 1 m centerline |
|---|---:|---:|---:|
| RMS | 0.0132 | 0.0136 | 0.0405 |
| P99 | 0.0344 | 0.0404 | 0.1271 |
| Maximum | 1.483 | 1.417 | 4.281 |
| Apertures exceeding 0.1 m | 238 | 277 | 2,411 |
| Apertures exceeding 1 m | 5 | 5 | 31 |

The Schmidt baseline and aided impulses are both large in the 1253 s time bin, immediately after GNSS returns, even though no map factor applies during that second. Comparing raw impulse differences alone can attribute sensor corrections occurring at different apertures to the map. Direct road-factor instrumentation resolves that ambiguity.

## Road-geometry changes

For each accepted NHC epoch, use the selected finite segment from the causal association. Classify the event as follows:

- Same leg, when the undirected geometry endpoints are identical.
- New leg on the same OSM way, when the endpoints change and the way ID stays the same.
- Way change, when the geometry and OSM way ID change. A way change may occur within a single named road.
- Reacquisition, when available road geometry returns after an unsupported association or an association gap longer than 0.25 s.

For supported transitions, the analysis also evaluates both old and new line projections at the same shadow position. Their separation and normal-angle difference characterize the geometry discontinuity, independent of the vehicle's own progress. This is a counterfactual geometry diagnostic. The estimator still enforces finite-segment support.

Actual applied map corrections after 540 s, by event category:

| Event | Schmidt applied | Schmidt P95 (m) | Schmidt >0.1 m | 1 m centerline applied | Centerline P95 (m) | Centerline >0.1 m |
|---|---:|---:|---:|---:|---:|---:|
| Same leg | 674 | 0.094 | 22 (3.3%) | 11,173 | 0.157 | 1,360 (12.2%) |
| New leg, same way | 20 | 0.094 | 1 (5.0%) | 57 | 0.245 | 12 (21.1%) |
| Way change | 7 | 0.046 | 0 (0%) | 23 | 0.150 | 7 (30.4%) |
| Reacquisition | 73 | 0.167 | 10 (13.7%) | 131 | 0.687 | 84 (64.1%) |
| All applied | 774 | 0.096 | 33 (4.3%) | 11,384 | 0.166 | 1,463 (12.9%) |

The largest direct map corrections occur on unchanged segments near the exit from the first GNSS acquisition gap. At 1252.29 s, the 1 m NHC equality applies a 4.051 m correction. At 1261.33 s, the Schmidt corridor's maximum direct correction is 0.555 m. At 1809.14 s, the association moves from a motorway link to Trafalgar Road, and the old and new line projections at the same input position differ by 11.742 m. The exact-centerline update moves the state 0.472 m, and the Schmidt interval update moves it just 0.005 m.

Reacquisition is the highest-risk event per applied factor in this recording. Most large corrections by count occur on unchanged segments because those epochs are much more frequent. These diagnostics motivate tracking both road-association transitions and the state uncertainty and residual at each actual correction.

## Evidence and reproduction

The [timeline plot](evidence/timeline.svg) shows one-second maxima, with shaded natural GNSS acquisition gaps. The [NHC events](evidence/nhc-events.json.gz) retain every accepted NHC epoch, its geometry category, selected edge, projection-change diagnostic, actual map correction and paired kinematic impulse. The [timeline](evidence/timeline.json.gz) retains columns `[time_s, baseline_impulse_max_m, aided_impulse_max_m, paired_excess_impulse_max_m, map_step_max_m]` for each model. The analysis verifies the pinned recording hash, binary and map hashes, baseline state hash, both complete aided trajectories, and timing against the accepted NHC epochs.

Run using the completed Schmidt experiment's evaluator (the local application includes the same executable) and pinned Barefoot jar:

```sh
python3 integration/current_fusion/benchmark/barefoot/fusion/schmidt_nhc/abruptness/analyze.py \
  --binary /path/to/visualizer --jar /path/to/barefoot.jar \
  --dataset /path/to/covered-parking-urban-drive-gnss-outage-001 \
  --output /tmp/road-abruptness
python3 integration/current_fusion/benchmark/barefoot/fusion/schmidt_nhc/abruptness/plot_timeline.py \
  --timeline /tmp/road-abruptness/timeline.json.gz --output /tmp/road-abruptness/timeline.svg
```
