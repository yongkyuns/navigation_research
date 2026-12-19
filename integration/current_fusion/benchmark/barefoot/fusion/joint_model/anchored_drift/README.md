# GNSS-anchored lateral drift and road transitions

Can Barefoot constrain errors accumulated since a GNSS fix without repeatedly pulling the vehicle onto an assumed road centerline? The earlier [anchored-offset test](../../road_relative/README.md) lost its anchor at most road changes, while the [full-state joint filter](../fusion/README.md) produced large corrections during the longer outages. This experiment estimates a single correlated road-relative offset, propagates it across probabilistic connected-road transitions and compares the entire recordings with the independent baseline.

Nearest-centerline distance is a map proximity diagnostic. An independent surveyed trajectory and physical lane location are unavailable. The anchor-relative metric below measures drift with respect to a shared GNSS-conditioned baseline offset and is available only where the road model has support.

## Joint error-state model

Let \(n\) be the directed lateral normal, \(c\) a point on the finite road segment, and \(p_R(x)\) the navigation rear-axle position. The 22-dimensional joint error state augments the existing 21 navigation errors with a scalar offset \(o\).

\[
h(x,o)=n^\top[p_R(x)-c]-o,\qquad H=[n^\top J_R,-1].
\]

On an accepted GNSS position update with compatible causal Barefoot geometry, initialize from the sensor-conditioned moments. With \(j=n^\top J_R\),

\[
\hat o=n^\top[\hat p_R-c],\quad
P_{xo}=P_{xx}j^\top,\quad P_{oo}=jP_{xx}j^\top+\sigma_a^2.
\]

This augmentation leaves the navigation marginal unchanged. The offset includes both actual lane placement and local map alignment. Its mean and cross-covariance are retained, with a random-walk variance of 0.01 m²/s. The anchor and local residual standard deviations are each 1 m. The existing INS dynamics, GNSS and NHC condition the joint covariance, including the error-state reset. Map corrections can affect all correlated navigation errors at accepted 10 Hz NHC epochs between GNSS anchors. The measurement uses no road-width term. The original Barefoot geometry admission still uses the frozen graph's compatibility settings.

### Road transitions and gaps

The previous support is retained through brief missing-association periods. For elapsed time \(T\) since support, define survival \(s(T)=\exp[-\max(0,T-0.2)/2]\). Retire the anchor when survival falls below 0.05 or directed graph progression is unsupported. A bounded path through skipped graph edges is allowed if its route distance lies within \((v+3)T+2T^2+5\) m, where \(v\) is the current aided speed in m/s. This is a compatibility gate with speed, acceleration and station uncertainty margins.

At a connected transition, the offset continuation probability is \(p=s(T)\max(0,t_{old}^\top t_{new})^2\), multiplied by 0.5 for a changed directed way or a path through intermediate edges. In the alternative component, the new offset is initialized from the current navigation moments using the augmentation above. The continuation component retains the old offset with added variance \(4(1-p)\) m². The two Gaussian components are moment matched, including the between-component variance and navigation cross-covariance. Both components share the same navigation marginal, so the transition itself applies no navigation correction. The alternative chart maintains the covariance of a propagated GNSS-conditioned navigation state while relinquishing some information about the original lateral offset.

Geometry factors are withheld when the vehicle has no valid road support. A fresh accepted GNSS observation is needed after anchor retirement. This design replaces the preliminary 0.5 s timeout, which discarded nearly one-second connected transitions on Eighth Line.

### Observation mixture

The admitted drift factor has a Gaussian component with innovation variance \(S=HPH^\top+1\,\mathrm{m}^2\) and a state-independent wrong-association predictive component with a Cauchy scale of 10 m. Their prior weights are 0.9 and 0.1. A moment-matched posterior uses the Gaussian conditioning result and the unchanged prior, weighted by their normalized predictive densities. This reduces the influence of an inconsistent residual while retaining between-component covariance.

The model is conditional on Barefoot's causal selected road. The probabilistic transitions describe continuity and re-entry of the offset on the supported graph, and the observation mixture represents potential wrong associations. Separate navigation hypotheses for alternative road identities and a fixed-lag smoother remain outside this experiment. The prior parameters express assumptions and require independent calibration.

## Evaluation and viewer

The full-rate horizontal kinematic impulse is the difference between the position increment and trapezoid-integrated velocity over each physical aperture. It captures abrupt position changes, including GNSS corrections. The maximum direct map step is the three-dimensional position injection of a single map factor. The anchor drift diagnostic compares both rear-axle trajectories with the same offset initialized from the independent baseline at accepted GNSS anchors, carrying it through the same transition probabilities. This diagnostic reference is never conditioned by the aided road measurements.

The native egui viewer includes nine complete replays, full-drive and artificial outage fit controls, the geographic map and frozen graph, both trajectories, and a publication-time cursor. Its diagnostics panel shows centerline distance, anchor-relative drift at supported epochs, and the maximum kinematic impulse over each approximately 0.1 s display bin. The table reports the full recording and masked interval proximity, the focus-interval impulse statistics and map injection maximum.

### Full recordings

| Recording | Centerline RMS baseline / aided (m) | Anchor drift RMS baseline / aided (m) | Impulse P99 baseline / aided (cm) | Max map step (m) |
|---|---:|---:|---:|---:|
| Short loop 001 | 3.101 / 3.100 | 0.212 / 0.211 | 1.55 / 1.53 | 0.004 |
| Short loop 002 | 2.736 / 2.736 | 0.276 / 0.271 | 1.66 / 1.68 | 0.015 |
| Stop-go | 3.993 / 3.992 | 0.227 / 0.224 | 1.44 / 1.45 | 0.003 |
| iOS mixed road | 3.689 / 3.599 | 0.490 / 0.434 | 6.10 / 6.38 | 0.712 |
| Covered parking | 13.022 / 13.018 | 0.257 / 0.250 | 3.47 / 3.46 | 0.311 |

The covered-parking trajectories differ by only 0.057 m horizontal RMS across the full drive. The 540–650 s Trafalgar Road interval retains its GNSS-conditioned offset (7.207 / 7.205 m nearest named road RMS). The 1030–1070 s return has 0.857 / 0.855 m RMS. There are zero applied road factors in the indoor windows 1122.5–1250 s and 1447–1506 s. Their baseline/aided impulse P99 is 5.30/5.24 cm and 4.05/4.03 cm respectively.

### Artificial outages

| Mask | Centerline RMS baseline / aided (m) | Anchor drift RMS baseline / aided (m) | Impulse P99 baseline / aided (cm) | Max map step in mask (m) | Applied / accepted NHC |
|---|---:|---:|---:|---:|---:|
| 15 s | 2.552 / 2.967 | 0.544 / 0.241 | 0.73 / 1.66 | 0.017 | 140 / 149 |
| 30 s | 3.749 / 2.238 | 0.625 / 2.134 | 3.03 / 7.63 | 0.157 | 246 / 298 |
| 60 s | 4.511 / 2.570 | 1.086 / 2.095 | 22.19 / 38.11 | 0.995 | 424 / 597 |
| 120 s | 4.452 / 5.358 | 1.032 / 2.046 | 9.48 / 17.88 | 0.893 | 515 / 1,194 |

The gap-aware transition model improves supported coverage over the earlier anchored-road experiment's 72, 69, 69 and 143 factors. Here 1, 6, 8 and 19 transitions are admitted during the respective masks. The 60 s and 120 s maximum direct map steps over the whole recordings decrease from 4.575 and 14.991 m in the previous joint experiment to 0.995 and 0.893 m. The 60 s trajectory still differs from baseline by up to 29.47 m during the mask. All four masked replays have higher kinematic impulse P99 than baseline, and the 120 s maximum total impulse increases from 14.93 to 17.14 m.

Centerline distance improves during the 30 and 60 s masks, while the shared baseline-anchored drift diagnostic worsens. This diagnostic establishes the fresh transition component from baseline navigation, so it measures departures relative to that common reference instead of absolute error. The disagreement between the metrics, prolonged unsupported portions of the 120 s replay and remaining corrections prevent qualification as a general navigation improvement. The model is a research experiment.

## Reproduce

Use the [pinned Barefoot jar](../../../README.md#reproduce), Python 3.11 or later, and the pinned upstream navigation repository. From the research repository root:

```sh
fusion="$PWD/integration/current_fusion/benchmark/barefoot/fusion"
checkout=/tmp/anchored-drift-evaluator
python3 integration/current_fusion/benchmark/build.py \
  --upstream /path/to/imu_gnss_fusion --output "$checkout"
git -C "$checkout" apply --index "$fusion/road-barefoot.patch"
git -C "$checkout" apply --index "$fusion/map_view/egui-comparison.patch"
git -C "$checkout" add tools/examples/road_consistency_probe.rs
git -C "$checkout" apply "$fusion/joint_model/anchored_drift/anchored-drift.patch"
git -C "$checkout" add -N sensor_fusion/src/research_road/joint.rs
(cd "$checkout" && cargo +1.90.0 build --release --locked -p fusion_tools --bin visualizer)
python3 "$fusion/joint_model/anchored_drift/run.py" \
  --build "$checkout" --binary "$checkout/target/release/visualizer" \
  --jar /path/to/barefoot-0.1.5-matcher-jar-with-dependencies.jar \
  --output /tmp/anchored-drift-run
"$checkout/target/release/visualizer" --outage-comparison /tmp/anchored-drift-run/comparison.json
```

The prepared local `Fusion Barefoot Anchored Drift.app` displays the retained comparison. The [viewer layout patch](viewer-layout.patch) shortens and adds horizontal scrolling to the diagnostic table. Apply it after reproducing the evaluator results and rebuild the viewer to reproduce that app layout.

All nine full replays completed with 1,160,158 paired states, 64,335 applied factors, 12,719 GNSS anchors and 1,879 road transitions. The runner verified causal availability, accepted GNSS anchors, NHC factors and transitions, covariance validity, and baseline state/publication hashes against the preceding full-state observability experiment. There were no new late receiver rejections. The iOS full continuation uses the same 79 explicitly excluded late GNSS records. The [executed summary](evidence/summary.json), [map and diagnostics](evidence/comparison.json.gz), per-case anchor archives, [test log](evidence/tests.log), and [manifest](evidence/manifest.json) retain the comparison. All 93 executed navigation and road evaluation tests passed. The hardware visualization test was ignored.
