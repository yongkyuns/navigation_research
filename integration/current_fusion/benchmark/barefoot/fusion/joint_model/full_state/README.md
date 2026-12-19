# Full 21-state observability on map-free navigation trajectories

How much do the sensors and a plausible road constraint reveal about initial navigation errors during a real drive and a GNSS outage? This study executes the [joint model's observability test](../README.md#full-navigation-and-hybrid-observability-condition) using the actual 21-state prediction and accepted measurement factors of the pinned sensor-fusion runtime, including the common IMU noise columns. The host evaluator captures linearizations without changing any filter operation.

All five original recordings and all four artificial outdoor GNSS-mask replays completed through the full input span, giving 1,160,158 initialized navigation states in nine replays. Each baseline state and publication-time hash is identical to the previously retained baseline. The iOS recording uses the same 79 individually rejected late-packet exclusions as the [residual study](../../map_residuals/README.md); its verified unmodified prefix is also scored. No map measurements are injected.

**Result.** The GNSS-inclusive full recordings have numerical data rank 21 with weak antenna height and timing offset. Strictly GNSS-free intervals have two exactly insensitive calibration states (height and delay), extremely weak absolute position directions, and differing amounts of relative inertial excitation. Conditional road geometry substantially improves one horizontal velocity combination and some attitude/gyro-correction combinations. Once map alignment and lane offsets are free nuisance variables, absolute lateral position remains extremely weak during the outages.

## Captured runtime factors

The [host diagnostic patch](capture.patch) is applied to the pinned benchmark checkout with only the original Barefoot adapter enabled. It stages the exact leading 21 columns and common noise columns assembled by the native dense conditioner after physical block gating. Thus GNSS position, selected GNSS velocity dimensions, rear-axle velocity and gyro-turn use the actual transported or time-integrated Jacobians and timing treatment. Only the final accepted timing-retry candidate is emitted on commit. Forecast records contain the actual covariance-batch propagation factor, including the averaged measured input and latent process-noise quadrature. The two left-error reset matrices of the committed correction are retained.

The factor at a materialized covariance epoch has the form

\[
\begin{bmatrix}\delta x_{k+1}\\\delta z_k\end{bmatrix}
=\begin{bmatrix}F_k\\H_k\end{bmatrix}\delta x_k
+\begin{bmatrix}L_{x,k}\\L_{z,k}\end{bmatrix}w_k,
\qquad \operatorname{Cov}(w_k)=I.
\]

The captured reset matrices multiply the next-state rows \(F_k,L_{x,k}\) in the analysis. A read-only pending-batch transition at a Barefoot association epoch supplies a geometrical sensitivity row without advancing the materialized covariance timeline. This respects the five-aperture covariance batching and exact measurement scheduling. The analysis verifies row counts, chronological continuity, association coverage and input/state hashes.

For every scoring window the first materialized boundary within the window initializes a fresh sensitivity to its 21 local errors. The parameter scaling is the actual configured initialization standard-deviation vector (e.g. horizontal position 10 m, velocity 1 m/s, delay 0.01 s, height 0.25 m); position, velocity and attitude error axes are rotated to fixed NED and the other coordinate conventions remain native. The scaling sets the units for the SVD. No initialization prior rows are included, and the GNSS data before an outage are not counted in the outage-only information.

### Deterministic and process-noise-conditioned observability

The deterministic matrix stacks \(H_k\Phi_{k,0}D\), where \(D\) denotes the scaling/frame transformation and \(\Phi\) contains the actual propagation and coordinate resets. Accepted measurement blocks are locally whitened by \(R_k=L_{z,k}L_{z,k}^{\top}\). This gives a structural and relative-conditioning reference.

For finite-horizon stochastic information, treat the initial state perturbation as a deterministic parameter and propagate the sensitivity \(E_k\) and the conditional covariance \(P_k\) due only to process disturbances, initialized at \(E_0=D,\ P_0=0\). At each materialized aperture define

\[
\begin{aligned}
Y_k&=H_kE_k, & V_k&=H_kP_kH_k^\top+L_{z,k}L_{z,k}^\top,\\
C_k&=F_kP_k H_k^\top+L_{x,k}L_{z,k}^\top, & K_k&=C_k V_k^{-1}.
\end{aligned}
\]

The whitened likelihood Jacobian is \(V_k^{-1/2}Y_k\), with Cholesky whitening. Condition the state sensitivity and disturbance covariance:

\[
\begin{aligned}
E_{k+1}&=(F_k-K_kH_k)E_k,\\
P_{k+1}&=(F_k-K_kH_k)P_k(F_k-K_kH_k)^\top
 +(L_{x,k}-K_kL_{z,k})(L_{x,k}-K_kL_{z,k})^\top .
\end{aligned}
\]

This is an observability/likelihood calculation on the fixed linearization, with the actual shared process-measurement noise. The gain here conditions the disturbance model for the likelihood; it does not drive the navigation filter. Summing the whitened row outer products gives initial-state data information, including process noise. A dense two-aperture reference reproduces it to \(3.41\times10^{-13}\) maximum absolute matrix difference.

Use QR reduction and SVD on the whitened row matrices to preserve weak directions. The reported rank uses relative singular-value tolerance \(10^{-10}\), with \(10^{-8}\) also retained. A singular value of at least one means a unit **scaled** parameter direction produces at least one unit of whitened observation norm under this model. It is a descriptive finite-window sensitivity measure, not a qualification threshold. For each state block, eliminate the other navigation coordinates by orthogonal projection before taking its singular values. This identifies whether a change in that block can be compensated by changes to the other states.

### Road geometry alternatives

There are two related map diagnostics.

- Structural: admit moving Barefoot geometry at the actual association epochs, using the real materialized transition or read-only pending-batch transition from the same map-free trajectory. Measure the 21-state geometric Jacobian with equal 1 m local map-factor weight. This includes all admitted moving road-association epochs.
- Stochastic: record the actual post-step states at every accepted rear-axle NHC aperture in a separate map-free replay with the same baseline bits. Use the most recent causally published moving Barefoot admission no older than 0.2 s, with the actual rear-axle finite segment and speed/heading checks at that epoch. The source admission supplies road identity and geometry. There is no map feedback. The observed source ages are about 0.0905 s. This synchronizes the hypothetical factor to a materialized covariance epoch and allows exact process-noise conditioning without assuming an unexported joint noise law for intermediate covariance peeks.

At the rear axle the lateral row is the [derived Jacobian](../README.md#4-local-lateral-measurement-and-covariance). Compare two conditional map models on the same admitted geometry and the same 1 m hypothetical **local** measurement standard deviation:

1. Fixed map and known lateral offset, an idealized upper limit.
2. A free common two-dimensional map translation and one freely estimated lateral offset per continuous moving directed-way run in the source association history. Their Jacobian columns are \(-n^\top\) and \(-1\), respectively.

The latter is the conservative independent-offset limit of the previously derived transition model. It does not impose unqualified across-junction lane continuity or external map priors. Accumulate the whitened likelihood for the initial navigation errors and these deterministic nuisance parameters, treating their sensitivities correctly across conditional noise updates. Eliminate the free nuisance columns by orthogonal projection, then inspect the navigation spectrum. Both the structural and process-aware comparisons are conditional on the selected road identities. The 1 m local variance is only a sensitivity experiment; the residual study did not identify it as an independent noise level. No absolute position accuracy or probabilistic calibration is inferred.

## Full-recording results

| Recording | Accepted NHC | Aligned map rows | Sensor rank | Sensor modes ≥1 | Smallest sensor singular value | Smallest with free map/offset |
|---|---:|---:|---:|---:|---:|---:|
| Short loop 001 | 1,610 | 1,235 | 21 | 20 | 0.661 | 0.661 |
| Short loop 002 | 1,824 | 1,259 | 21 | 20 | 0.446 | 0.447 |
| Stop-go tight turns | 5,263 | 2,370 | 21 | 20 | 0.870 | 0.871 |
| iOS mixed road, full continuation | 6,463 | 4,699 | 21 | 19 | 0.724 | 0.733 |
| Covered parking | 20,170 | 11,773 | 21 | 20 | 0.701 | 0.703 |

All results in this table are process-noise-whitened. The weakest mode in the four unmodified drives is dominated by antenna height; timing offset is the next weakest. The iOS clean prefix has rank 21 and 19 modes at least one, with coupled height/timing weakness (smallest singular value 0.584). All nine full recording replays have numerical rank 21; their complete spectra, weak singular vectors, state block marginal spectra, accepted/rejected counts, and exact time bounds are in the retained evidence.

## Strict GNSS-free intervals

A receiver fix just outside an acquisition mask can be processed inside the corresponding estimated physical-time window due to the GNSS timing model. Inspect the *accepted* GNSS factors instead of assuming a user-provided acquisition mask exactly describes observation support. The last GNSS-containing aperture is excluded in the 120 s window and in both natural outage windows; it crosses the ending boundary in the other three masks. Every strict window has zero admitted GNSS position and velocity blocks.

| Outdoor outage | NHC epochs | Aligned map rows | Numerical rank, all three designs | Modes ≥1, sensors | Fixed map / known lane | Free map / free lane |
|---|---:|---:|---:|---:|---:|---:|
| 15 s | 149 | 141 | 19 | 5 | 8 | 7 |
| 30 s | 298 | 257 | 19 | 8 | 11 | 10 |
| 60 s | 597 | 536 | 19 | 11 | 15 | 13 |
| 120 s | 1,194 | 581 | 19 | 13 | 17 | 15 |

The timing-offset and antenna-height columns are exactly insensitive in these strict windows. Extremely small nonzero position singular values arise through the actual ECEF dynamics and their numerical linearizations, so numerical rank 19 does not establish practically observable absolute position.

The following are marginal **horizontal position** spectra, showing the best-informed direction after freely eliminating the other navigation coordinates. All values are dimensionless because the columns are scaled. The weaker direction is retained in the evidence.

| Outage | Sensors | Fixed map / known lane | Free map / free lane |
|---|---:|---:|---:|
| 15 s | 5.36e-8 | 26.85 | 4.33e-7 |
| 30 s | 4.52e-7 | 36.74 | 1.66e-6 |
| 60 s | 2.79e-5 | 45.07 | 2.96e-5 |
| 120 s | 1.90e-5 | 43.71 | 1.95e-5 |

For comparison, the two marginal **horizontal velocity** singular values are

| Outage | Sensors | Free map / free lane |
|---|---:|---:|
| 15 s | 0.024 / 0.00073 | 0.361 / 0.033 |
| 30 s | 0.0447 / 0.00455 | 3.12 / 0.0563 |
| 60 s | 0.289 / 0.139 | 12.03 / 0.188 |
| 120 s | 0.542 / 0.382 | 13.03 / 0.456 |

This is the main benefit supplied by road geometry despite unknown map translation and lane offset: one combination of horizontal velocity error gains information. The second direction can remain weak. A known map/lane also creates strong absolute position information in one direction, but its nuisance-free assumption requires an independent alignment/lane prior.

All 21 state coordinates are represented in the following block-marginal spectra for the strictly GNSS-free 120 s masked replay. The other 21-state blocks and the map nuisances are freely eliminated for each listed block.

| State block | Sensors | Free map / free lane |
|---|---|---|
| Position (NED) | 6.86e-5, 1.90e-5, 1.65e-5 | 8.78e-5, 1.95e-5, 1.68e-5 |
| Velocity (NED) | 1.44, 0.542, 0.382 | 13.1, 1.49, 0.455 |
| Attitude | 1.10, 0.948, 0.691 | 13.9, 1.12, 0.968 |
| Accel corrections | 6.73, 2.62, 0.218 | 8.76, 2.86, 0.281 |
| Gyro corrections | 12.8, 6.83, 0.638 | 13.4, 7.68, 7.06 |
| Mount | 46.5, 43.4, 14.5 | 46.5, 43.6, 16.1 |
| Timing offset | 0 | 0 |
| Antenna height | 0 | 0 |
| Rear-axle distance | 1.37 | 1.67 |

The observable directions of each block may rotate between the two designs. The map's relative information about attitude and the weakest gyro-correction direction is relevant to inertial drift suppression, through the actual navigation dynamics. The map supplies no direct receiver timing or antenna-height information.

The two strictly GNSS-free natural parking outages have only 9 and 5 causal aligned map rows, respectively. They have numerical rank 19 and 14 sensor modes at least one. Adding the free-map/free-lane factor changes those counts to 15 and 14. The lack of admitted outdoor geometry limits their map-aiding interpretation.

## Validation and reproduction

The [validation log](evidence/validation.log) confirms that adding map factors with free nuisance cannot remove sensor-only data information across all 24 evaluated time windows. The fixed-map idealization upper-bounds the free-map result. The exact rear-axle map Jacobian matches a finite-difference check to \(4.49\times10^{-11}\). The nine original baseline bit hashes, trace continuity, accepted block dimensions, aligned map epochs, and causal publication checks passed.

Prepare the [pinned benchmark evaluator](../../README.md#reproduce), apply the original Barefoot adapter with `--index` and then the host-only [capture patch](capture.patch) without staging. Mark the newly created `sensor_fusion/src/navigation/observability_trace.rs` as intent-to-add so the unstaged git diff includes it. Build the release visualizer, using the same pinned Rust and Barefoot jar as the earlier residual study. From the research repository root:

```sh
python3 integration/current_fusion/benchmark/barefoot/fusion/joint_model/full_state/replay.py \\
  --build /path/to/prepared-evaluator --binary /path/to/visualizer \\
  --jar /path/to/barefoot-0.1.5-matcher-jar-with-dependencies.jar \\
  --output /tmp/full-observability
python3 integration/current_fusion/benchmark/barefoot/fusion/joint_model/full_state/nhc_alignment.py \\
  --run /tmp/full-observability --binary /path/to/visualizer
python3 integration/current_fusion/benchmark/barefoot/fusion/joint_model/full_state/analyze.py \\
  --run /tmp/full-observability --output /tmp/observability.json
python3 integration/current_fusion/benchmark/barefoot/fusion/joint_model/full_state/validate.py \\
  --summary /tmp/observability.json
```

Analysis used NumPy 2.5.5. The compressed [complete observability summary](evidence/observability.json.gz) retains all 21-state spectra, block-marginal spectra, weak modes, ranks and scoring windows. The [replay manifest](evidence/manifest.json), [NHC-state manifest](evidence/nhc-state-manifest.json), and [artifact hashes](evidence/artifacts.json) retain the identities of the original inputs, actual linearization traces, source, and results. Full binary traces and replay derivatives are regenerable and are removed after analysis.

These are conditional observability and local information results, with no estimator tuning or production filter integration.
