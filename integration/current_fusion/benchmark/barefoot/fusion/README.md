# Barefoot road-aiding research

## Tentative method selection

The [continuous road-profile design](trajectory_profile/DESIGN.md) combines Barefoot's causal road selection, robust connected-route 2D registration and a rate-limited correction of the independent INS/GNSS position and velocity. It is the tentative choice because the [nine full-replay comparison](trajectory_profile/fusion/continuous/README.md) retains substantial road convergence while bounding the added position change to 0.101 m per approximately 100 ms. The 60 s and 120 s outage results expose slower convergence, and the stop-go case exposes stale displacement after extended gaps. All recorded results remain geometry diagnostics without surveyed position or lane truth.

Use the design and continuous comparison for the current method, parameters, reproduction and limitations. The remaining experiments document the path to this choice and preserve their original results and evidence.

## Research history

Does replacing the native road matcher with Barefoot improve the aided INS/GNSS trajectory? After the [eight-trace association comparison](../README.md), this experiment runs Barefoot inside the host sensor-fusion evaluator for the four previously fixed GNSS masks. Every arm uses the same pinned navigation implementation, frozen OSM graph, GNSS acquisition masks and IMU inputs. Aiding starts at the outage boundary, after warming the matcher on the available independent navigation stream.

**The measured Barefoot configuration does not improve reference agreement during these outages.** It is close to the native arm on short masks and substantially worse on the longest. The results are from one drive with overlapping 30- and 60-second masks. They do not establish a population performance or absolute positioning accuracy.

**Research status:** The map-aided filter variants below are diagnostic experiments. Exact-centerline aiding introduced discontinuities, shared Schmidt uncertainty substantially reduced correction strength, and the GNSS-anchored offset constraint covered only 12–48% of the artificial outages. The residual and observability studies motivated a joint navigation, map and lane filter. Its 60 s and 120 s outage runs exposed large position injections despite probabilistic lane and map uncertainty. Retain the independent navigation baseline and Barefoot association as the comparison foundation. Use nearest-road distance as a geometry diagnostic because the reference CSV cannot establish absolute navigation accuracy.

The [full-recording egui comparison](map_view/README.md) extends each mask through the entire drive and runs the five original recordings with no artificial mask.
The [zero-width centerline experiment](centerline/README.md) compares the same full drives and masks with the road-update half-width set to zero.
The [nearest-road evaluation](nearest_road/README.md) measures map adherence without the recorded reference CSV. The [NHC-synchronized 1 m experiment](centerline/latch/lateral_position/nhc_synchronized/README.md) compares stronger road adherence and trajectory continuity during the full covered-parking recording.
The [Barefoot Schmidt NHC comparison](schmidt_nhc/README.md) restores the uncertain finite-width corridor and repeated-cell protection at accepted NHC epochs, with the full independent baseline for comparison.
The [GNSS-anchored road-relative experiment](road_relative/README.md) constrains drift relative to the initial road offset and evaluates all four outdoor masks.
The [observe-only residual study](map_residuals/README.md) measures signed map residuals, empirical temporal correlation and road-transition steps across the full map-free navigation replays.
The [joint map measurement model and observability analysis](joint_model/README.md) derives the hybrid geometric factors and evaluates normal excitation before integrating another navigation estimator.
The [joint full-state map and lane filtering experiment](joint_model/fusion/README.md) compares the 24-dimensional augmented estimator at accepted NHC epochs with the clean baseline on all nine full replays in egui.
The [GNSS-anchored lateral drift experiment](joint_model/anchored_drift/README.md) uses a correlated offset and probabilistic graph-connected transitions to increase outage coverage. Direct map corrections remain below 1 m across the nine replays, while the longest mask still exhibits worse centerline proximity and higher abruptness than baseline.
The [observe-only trajectory profile registration experiment](trajectory_profile/README.md) returns to the committed Barefoot adapter and compares instantaneous segment displacement with robust lateral and 2D profile estimates. It reduces typical displacement changes and preserves the large Trafalgar Road offset, while exposing rare large registration changes and weak along-track observability.
The [2D profile fusion experiment](trajectory_profile/fusion/README.md) applies the causal profile translation with geometry-dependent information at accepted NHC epochs. It improves typical abruptness relative to the segment factor and retains centerline convergence, with occasional large corrections during GNSS outages.

## Recorded comparison

Horizontal reference RMSE (m) across states published during each outage. Endpoints are the last paired states available within the same mask.

| Outage (acquisition time) | Baseline RMSE | Native RMSE | Barefoot RMSE | Applied factors, native / Barefoot |
|---|---:|---:|---:|---:|
| 15 s (160–175 s) | 4.411 | 4.467 | 4.466 | 35 / 34 |
| 30 s (180–210 s) | 4.108 | 4.489 | 4.479 | 39 / 36 |
| 60 s (180–240 s) | 14.481 | 14.816 | 15.122 | 76 / 70 |
| 120 s (700–820 s) | 11.651 | 11.633 | 13.757 | 70 / 62 |

| Outage | Baseline endpoint (m) | Native endpoint (m) | Barefoot endpoint (m) | Native / Barefoot reference ellipse fraction |
|---|---:|---:|---:|---:|
| 15 s | 8.641 | 8.763 | 8.763 | 100% / 100% |
| 30 s | 11.266 | 11.917 | 11.910 | 100% / 100% |
| 60 s | 16.989 | 17.104 | 18.629 | 74.20% / 74.20% |
| 120 s | 17.440 | 19.048 | 23.407 | 72.53% / 46.15% |

The 120-second Barefoot RMSE is 18.1% above baseline. Its endpoint is 5.97 m farther from the reference. Along-track RMSE on moving epochs is 12.42 m versus 11.91 m baseline; cross-track RMSE is 5.14 m versus 4.70 m baseline. The reference-ellipse fractions use the existing covariance diagnostic, with reference uncertainty excluded.

### Association and factor outcomes

The first three columns for each matcher are provisional road-label agreement / disagreement / withheld. Labels come from the existing benchmark's reference-supported intervals and are used **only for offline diagnostics**. Missing or uncertain labels are excluded from these counts, so disagreement is not independently verified wrong-road truth. The final column counts all shadow associations withheld during the mask. Applied factors are shown in the RMSE table.

| Outage | Provisional labeled epochs | Native agreement / disagreement / withheld | Barefoot agreement / disagreement / withheld | Shadow withheld, native / Barefoot |
|---|---:|---:|---:|---:|
| 15 s | 143 | 140 / 3 / 0 | 135 / 0 / 8 | 0 / 8 |
| 30 s | 282 | 274 / 7 / 1 | 242 / 4 / 36 | 1 / 39 |
| 60 s | 480 | 428 / 46 / 6 | 408 / 29 / 43 | 11 / 56 |
| 120 s | 667 | 517 / 99 / 51 | 381 / 93 / 193 | 383 / 336 |

Barefoot's HMM produced a candidate at every outage association epoch. The finite/heading/lateral gate withheld 8, 39, 56 and 336 selections in the four masks respectively. In the 120-second mask, the aided filter additionally rejected 187 requests as `InconsistentCorridor` for Barefoot, against zero for native, even though Barefoot applied fewer factors (62 versus 70). The result gives no support for a simple assumption that fewer provisional label disagreements or fewer factors will improve fusion. Association, finite-support checks, the applied road factors and the estimator response all matter.

## Integration and validation

The [opt-in evaluator patch](road-barefoot.patch) adds a host Java matcher process to the existing road-replay association stage. The native evaluator already implements independent shadow navigation followed by causal association and aided replay with publication-time gates. Barefoot follows this architecture. It receives each 10 Hz shadow position and its acquisition/publication time through a single request/response stream, computes the current filtered endpoint via `Matcher.execute` and `MatcherKState`, and supplies the source edge ID. The aided pass uses the same `CorridorObservation`, map prior, cell accounting and interval-update API used by native. A correction is withheld when the matching result is unavailable at the request time. There is no reference label or future position in the matcher input. No production navigation filter changes or deployable real-time JVM timing claim are made.

The [Java adapter](BarefootFusion.java) loads all 18,963 directed map edges, with WGS84 conversion from the frozen local EN coordinates. Its directed-road successor iterator uses the exact explicit successor list so forbidden transitions are not recreated from shared endpoint IDs. Each directed edge uses a separate `BaseRoad` and the upstream speed/priority defaults for its road class; opposite directions have separate base IDs, which means upstream same-base U-turn shortening does not apply. It retains only the current HMM frontier, abstains on an empty candidate vector, and uses positions and timestamps without a separate heading emission. Parameters are fixed to the previous 40 m radius / 5 m emission sigma configuration, with adaptive lambda and upstream route cost. No settings were changed in response to the outage results.

The selected road must pass the common finite projection, heading and covariance-scaled lateral compatibility checks. Barefoot provides its own candidate/transition ranking; the native connected-road/relative-support ranking is used in the native arm. All existing aided-state segment and corridor-update gates remain active. The replay exports both the raw Barefoot pick and the admitted road. Engine failures terminate the experiment.

Validation includes exact agreement of the independent baseline states and their publication times across all arms, exact pre-outage agreement of both aided states with baseline, full reference pairing and publication coverage within the 50 ms gap allowance, and the existing JSON/CSV event consistency check. The 15- and 120-second masks additionally check previously published states, associations and updates against replay of physically truncated inputs and changed future IMU/GNSS values. Two complete independent runs produced identical compressed outage rows and all metrics. All 24 native road benchmark, map and replay unit tests passed on the patched evaluator. The frozen graph and input manifest hashes match the original benchmark; the stored graph is used byte-for-byte because regenerating WGS84 coordinates on this host produces a few micrometre-rounding differences. Native and baseline were rerun on the same host build rather than copied from the historical summary.

## Reproduce

Use the pinned Barefoot source build described in the [standalone matcher report](../README.md#reproduce), then prepare the upstream evaluator and apply the additional opt-in patch. With the existing benchmark Python requirements installed, run from the research repository root:

```sh
python3 integration/current_fusion/benchmark/build.py \
  --upstream /path/to/imu_gnss_fusion --output /tmp/road-barefoot-evaluator
git -C /tmp/road-barefoot-evaluator apply \
  "$PWD/integration/current_fusion/benchmark/barefoot/fusion/road-barefoot.patch"
(cd /tmp/road-barefoot-evaluator && \
  cargo +1.90.0 build --release --locked -p fusion_tools --bin visualizer)
python3 integration/current_fusion/benchmark/barefoot/fusion/run.py \
  --build /tmp/road-barefoot-evaluator \
  --binary /tmp/road-barefoot-evaluator/target/release/visualizer \
  --jar /tmp/barefoot-source/target/barefoot-0.1.5-matcher-jar-with-dependencies.jar \
  --output /tmp/road-barefoot-run
```

The [executed summary](evidence/summary.json) includes all metrics, settings, source/binary/input hashes and prefix checks. The per-arm compressed outage windows preserve the paired state and association/update rows used for scoring. Full evaluator outputs and input derivatives can be regenerated by the runner.
