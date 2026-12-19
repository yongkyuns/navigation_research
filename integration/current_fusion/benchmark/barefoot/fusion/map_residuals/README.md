# Barefoot residuals on the independent navigation baseline

How much independent lateral information does a road association provide over time? This study replays the five full benchmark recordings with the existing map-free navigation estimator. Barefoot supplies causal directed-road candidates in observe mode, using the original 5 m emission sigma and 40 m candidate radius. The estimator never receives a road factor. All map-aiding experiment patches after the original Barefoot adapter are omitted.

The four recordings with historical complete baselines reproduced their independent states bit-for-bit. The fifth, iOS mixed road, requires explicit late-packet handling. Across the five recordings there are 353,326 initialized navigation epochs and 35,335 association epochs. The prior four complete baselines contribute 288,691 navigation epochs and 28,871 associations. The reference CSV does not enter residual measurement, road selection or statistics.

**Main finding.** Residuals contain several metres of persistent road-relative offset, are highly correlated at NHC cadence, and can change abruptly when road identity changes. The observed residual combines navigation error, map geometry error, lane position and association uncertainty. These data characterize that aggregate residual. Identifying the independent covariance of each component requires additional evidence.

## Full-recording residuals

![Full recording signed road residuals](evidence/residual-timelines.png)

For road point \(q\) on the finite selected segment, directed unit tangent \(t\), left normal \(n=(-t_N,t_E)\), and independent navigation position \(p\), the signed residual is \(r=n^\top(p-q)\) in metres. Positive is left of the directed road and negative is right. Barefoot picks pass the existing finite-projection, heading (when speed is at least 2 m/s) and map-width/covariance proximity checks before admission. The width is used only for these existing association gates. The residual itself is the centerline offset.

| Recording | Association epochs | Admitted | No candidate | Geometry rejected | Moving residual mean ± SD (m) | Moving residual RMS (m) | Moving absolute P95 (m) |
|---|---:|---:|---:|---:|---:|---:|---:|
| Short loop 001 | 1,611 | 91.1% | 0 | 143 | −2.48 ± 2.21 | 3.32 | 5.68 |
| Short loop 002 | 1,825 | 90.2% | 0 | 179 | −1.93 ± 1.91 | 2.72 | 4.36 |
| Stop-go tight turns | 5,264 | 90.0% | 0 | 527 | −1.43 ± 2.69 | 3.05 | 7.25 |
| iOS mixed road* | 6,464 | 93.4% | 0 | 427 | −1.29 ± 3.43 | 3.66 | 6.91 |
| Covered parking | 20,171 | 79.6% | 1,266 | 2,840 | −2.31 ± 3.28 | 4.01 | 7.71 |

Moving means speed at least 2 m/s. All admitted samples, stopped samples, rejected raw picks, nearest finite-road distance and the individual geometrical rejection checks remain in the summary. Rejection causes can overlap. The gate censors the residual distribution, so even its empirical variance is conditional on admission. The map geometry is unqualified as an absolute positioning reference.

*The iOS baseline aborts at 543.612842560 s because the filter rejects a late GNSS packet before conditioning. To cover the whole recording, the evaluator is rerun after excluding each individually observed late packet, preserving all other original inputs and the same unchanged filter. There are 79 such packets out of 673, starting at 543.61 s. The prefix through 543.611333251 s matches a separate, unmodified map-free replay bit-for-bit and contains 5,174 association epochs. The full continuation is reported separately and excluded from pooled correlation and transition results.

## Temporal structure

![Distribution, empirical correlation and geometry switches](evidence/residual-structure.png)

The primary population consists of moving admitted epochs, grouped into continuous runs of the same directed OSM way. Runs end on a withheld sample, a way/direction change, a gap over 0.25 s or a projected-position jump greater than maximum adjacent speed times elapsed time plus 5 m. An additional sensitivity keeps only the same finite line segment, avoiding tangent rotation at vertices.

For each target time lag, pair observations with the nearest future timestamp within ±0.06 s, restricted to the same run. Each lag reports the actual mean elapsed time, number of pairs and contributing runs. Raw Pearson correlation uses the paired signed residuals. Run-centered correlation subtracts each run's observed mean before pooling the pairs. The latter is descriptive and uses the whole run, including future samples. Semivariance is half the mean squared residual difference. No interpolation crosses an abstention or road change.

| Lag | Pairs | Runs | Raw correlation | Run-centered correlation | Same-segment raw correlation | P95 absolute increment (m) |
|---|---:|---:|---:|---:|---:|---:|
| 0.1 s | 16,669 | 345 | 0.9995 | 0.9947 | 0.9995 | 0.195 |
| 0.2 s | 16,324 | 338 | 0.9983 | 0.9799 | 0.9983 | 0.379 |
| 0.5 s | 15,333 | 318 | 0.9907 | 0.8893 | 0.9911 | 0.852 |
| 1 s | 13,812 | 284 | 0.9713 | 0.6577 | 0.9750 | 1.439 |
| 2 s | 11,208 | 230 | 0.9278 | 0.2328 | 0.9415 | 2.215 |
| 5 s | 6,256 | 119 | 0.8538 | −0.1813 | 0.9161 | 3.236 |
| 10 s | 2,534 | 43 | 0.7463 | −0.2226 | 0.8808 | 4.077 |

The high adjacent correlation persists after excluding stationary epochs, removing the observed run mean, and restricting to one straight map segment. At 0.1 s the semivariance is 0.00453 m² (increment RMS 0.095 m), rising to 0.251 m² at 1 s and 1.026 m² at 5 s on the same-way population.

Pairs are weighted by sample and are dependent. Different lags use different supported runs. At 20 and 30 s only eight and two moving same-way runs contribute respectively. Finite-run centering can induce negative long-lag correlations. Therefore the observed decay and semivariogram do not identify an independent map-noise correlation time or justify an effective sample count.

## Road identity changes

For adjacent admitted moving states, evaluate the old and new road lines at the same current navigation position. The difference isolates the instantaneous change in residual due to the geometry representation.

\[
\Delta r = [r_{\mathrm{old}}(p_k)-r_{\mathrm{old}}(p_{k-1})]
          +[r_{\mathrm{new}}(p_k)-r_{\mathrm{old}}(p_k)].
\]

The first term is apparent motion along the old normal and the second is the geometry-induced residual step. At a junction the old infinite line may extend beyond its finite leg. This is a diagnostic only, using both lines at one position.

| Adjacent moving transition | Events | P95 absolute geometry step (m) | Maximum (m) |
|---|---:|---:|---:|
| Same line segment | 16,377 | 0.000 | 0.000 |
| Same directed way, new segment | 292 | 0.165 | 0.601 |
| Connected different-way switch | 77 | 3.059 | 8.058 |
| Other different-way switch | 8 | 10.709 | 11.827 |

Connected means the new directed edge is in the previous edge's explicit successor list. The geometry-change statistics preserve all adjacent admitted moving transitions. They are separate from the restricted lag correlation runs. The eight other-way switches have small support and are road-association diagnostics, since no independently verified road identity is available.

## Persistent offsets and coverage during GNSS loss

The covered-parking baseline has a Trafalgar Road signed residual mean of −7.18 m and standard deviation of 0.92 m on 1,018 admitted epochs at 540–650 s. At 1030–1070 s the admitted mean is +0.82 m with standard deviation 0.25 m on 372 epochs. A persistent offset can dominate the much smaller within-pass variation.

For same-location revisits, average the residual in each 10 m cell of the same physical canonical line segment within a moving directed-way run. Compare each cell's first visit to later visits separated by at least 30 s, reversing sign where travel changes direction to preserve canonical orientation. The parking drive gives 33 same-direction comparisons with a canonical difference RMS of 3.96 m and 416 opposite-direction comparisons with RMS 7.83 m. The stop-go drive gives 29 opposite-direction comparisons with RMS 9.02 m. The two short loops lack eligible repeated cell comparisons. Cell visits share roads, so these are descriptive pairs; direction and lane position, navigation error and map displacement are confounded.

Receiver availability is measured by elapsed time since the last unmasked GNSS acquisition. An age exceeding 2 s is a descriptive marker and says nothing about position-block acceptance. During the two long natural parking gaps, Barefoot admission is just 17/1,249 (1.36%) and 11/567 (1.94%). Across all 1,826 stale receiver epochs of that recording only 38 roads are admitted. No meaningful sustained outdoor-outage correlation model can be estimated from these indoor-dominated gaps. The highly correlated results above primarily describe road-supported GNSS-present navigation.

These findings explain the main risks for any subsequent filter model. A zero-centered independent residual at 10 Hz does not represent the observed conditional residual distribution. Geometry changes have a separate transient component, and map coverage itself is highly variable. Absolute accuracy cannot be established by centerline distance.

## Reproduce

Prepare the pinned benchmark evaluator using [the existing build procedure](../README.md#reproduce) and apply only [the original Barefoot adapter patch](../road-barefoot.patch), leaving it unstaged. Build the release visualizer, then use the pinned Barefoot jar to run the observe-only study:

```sh
python3 integration/current_fusion/benchmark/barefoot/fusion/map_residuals/run.py \\
  --build /path/to/prepared-evaluator --binary /path/to/visualizer \\
  --jar /path/to/barefoot-0.1.5-matcher-jar-with-dependencies.jar \\
  --output /tmp/barefoot-map-residuals
python3 integration/current_fusion/benchmark/barefoot/fusion/map_residuals/analyze.py \\
  --run /tmp/barefoot-map-residuals
python3 -m unittest discover -s integration/current_fusion/benchmark/barefoot/fusion/map_residuals -p 'test_*.py'
python3 integration/current_fusion/benchmark/barefoot/fusion/map_residuals/plot.py \\
  --run /tmp/barefoot-map-residuals
```

The plotting script uses Matplotlib 3.10.6. The replay and analysis scripts use the Python standard library and existing local helpers. The [executed manifest](evidence/manifest.json) records source, input and baseline hashes, the exact late-fix rejection history, and the archived observations. The [summary](evidence/summary.json) includes complete per-recording statistics, pair support, transition extrema and five raw/centered correlation populations. [Artifact hashes](evidence/artifacts.json) cover the figures and residual rows. Both analysis tests pass.

Frozen map data and derived geometry retain © OpenStreetMap contributors under ODbL 1.0.
