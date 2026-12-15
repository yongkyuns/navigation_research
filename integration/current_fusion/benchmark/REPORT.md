# Road-aiding benchmark: execution and research decision

Research date: **2026-12-14, America/Toronto**. This report records the completed
`runs/road-benchmark-publication` execution; the machine clock may show the following
UTC date. [Machine-readable evidence](evidence/summary.json) has
`complete: true` and `qualification_passed: true`.

**The update equations pass their controlled checks, but these recorded results
do not justify deploying the current road-aiding model.** Supplied road identities
help the longer cases, yet the short cases worsen and the longer cases retain
poor reference-ellipse coverage. The current-matcher aided arm and supplied-road
arm also end differently despite similar average errors.

The next experiment should identify the road-error and association assumptions
responsible for these behaviors. No covariance inflation, changed corridor width,
relaxed road-update gate, or production filter change was used to obtain a pass.

## 1. Recorded outage results

Four masks were fixed from outdoor map/reference support before estimator
outcomes were inspected. They use one drive; the 30- and 60-second windows overlap.
The [method](README.md) gives their intervals and provisional label construction.
Road geometry remains the independently frozen OSM extract.

The main comparison starts road factors at the outage boundary. Both aided arms
match the independent baseline exactly before that boundary. Errors below are
horizontal distance from the recorded reference, across outputs published inside
each half-open acquisition-time outage. Both paired states must be available
inside the window. Reference agreement uses the physical state epoch, and the
recorded output age is approximately 100.50 ms. These are not independently
surveyed accuracy or errors extrapolated to the publication time.

| Mask | Navigation epochs per arm | Baseline RMSE | Current matcher RMSE | Supplied-road RMSE | Applied factors, current / supplied |
|---|---:|---:|---:|---:|---:|
| 15 s | 1,493 | 4.412 m | 4.467 m | 4.467 m | 35 / 35 |
| 30 s | 2,985 | 4.110 m | 4.489 m | 4.489 m | 39 / 39 |
| 60 s | 5,970 | 14.484 m | 14.815 m | 14.291 m | 76 / 63 |
| 120 s | 11,940 | 11.649 m | 11.637 m | 11.096 m | 70 / 62 |

Unlike the natural parking gaps in the earlier POC, these windows admit new road
factors. That removes the earlier zero-update limitation, but does not establish
that the factors are useful. The current matcher gives little average benefit;
the supplied-road arm improves 120-second RMSE by about 4.7% relative to the
baseline, while the 15- and 30-second results worsen.

### Endpoint errors distinguish the aided arms

| Mask | Baseline endpoint | Current matcher endpoint | Supplied-road endpoint |
|---|---:|---:|---:|
| 15 s | 8.642 m | 8.763 m | 8.763 m |
| 30 s | 11.270 m | 11.916 m | 11.916 m |
| 60 s | 16.984 m | 17.103 m | 13.696 m |
| 120 s | 17.429 m | **19.042 m** | **4.041 m** |

The 120-second current-matcher RMSE is almost unchanged while its endpoint is
about 1.61 m worse. The supplied-road arm improves the endpoint substantially.
It changes both provisional identity and factor admission: 62 applied factors
versus 70, with incomplete label coverage. This motivates investigating
association and withholding, but does not isolate wrong-road selection as the
cause or establish a real-world wrong-road rate.

The [availability-boundary audit](evidence/availability-boundary-audit.json)
preserves the correction to the earlier physical-epoch-only score. The old
120-second endpoint represented epoch 819.990629 s but was published at
820.091125 s, after the unmasked GNSS fix acquired at 820.0 s became available.
Its baseline error was 2.693 m. The correct last paired output available during
the outage represents epoch 819.890133 s, published at 819.990629 s. All primary
distributions, plots and endpoints now use publication-window cohorts. This was
a scoring issue, not a violation of the native estimator's causal contract.

![120-second outage error and reference-ellipse diagnostic](evidence/outdoor-120s.png)

The plot uses publication time on the horizontal axis and the same samples as
the metrics. The lower panel is the squared
horizontal error normalized by the estimator covariance; 5.991 is the nominal
2-D Gaussian 95% boundary. Recorded-reference uncertainty is excluded.

### Covariance remains a separate problem

The fraction of recorded-reference samples inside the nominal horizontal 95%
ellipse is:

| Mask | Association epochs | Baseline | Current matcher | Supplied road |
|---|---:|---:|---:|---:|
| 15 s | 150 | 100% | 100% | 100% |
| 30 s | 298 | 100% | 100% | 100% |
| 60 s | 597 | 100% | **74.20%** | **91.96%** |
| 120 s | 1,194 | 100% | **72.53%** | **81.32%** |

These are diagnostic fractions from correlated samples in one recording. They
are not independent-trial confidence bounds or proof that the reference is
correct. Nevertheless, supplying a road identity does not restore nominal
coverage in the longest window. This supplied-identity diagnostic does not
establish calibrated uncertainty; incomplete and provisional labels prevent
isolating the remaining cause. Conversely, baseline coverage of 100%
does not prove that the baseline covariance is properly tuned.

The directional metrics add context. In the 30-second mask, cross-track RMSE
rises from 0.341 m to 1.517 m with either outage-start aided arm. In the 60-second
mask, the supplied-road arm reduces cross-track RMSE from 4.630 m to 3.488 m, while
along-track RMSE remains about 13.9 m. These are reference-velocity directions,
not body-frame axes. In the 120-second case only 8,939 of 11,940 epochs meet the
2 m/s reference-speed condition for directional metrics; the headline horizontal
RMSE still includes every epoch.

### Continuous aiding and label support

The from-initialization arms remain in the comparison:

| Mask | Current matcher, from initialization | Supplied road, from initialization |
|---|---:|---:|
| 15 s | 4.496 m | 4.486 m |
| 30 s | 4.514 m | 4.488 m |
| 60 s | 14.827 m | 14.286 m |
| 120 s | 11.679 m | 11.129 m |

These small differences do not change the research decision. Supplied labels
cover 94.6%, 94.7%, 80.4% and 56.0% of each window's duration. They come from
reference/map geometry checks and remain provisional. Null labels, gaps,
finite-segment withholding and rejected factors are retained. The supplied-road
arm is neither a perfect oracle nor a guaranteed upper bound on performance.

## 2. Actual online and offline matcher comparison

The benchmark executes the existing native matcher and Leuven.MapMatching
1.1.4 `DistanceMatcher` on eight authored position traces. It uses Leuven's actual
incremental API for the causal arm and final Viterbi path for the batch arm.
Geometry and labels precede observation-noise generation. These fixtures are
not a GNSS/IMU simulator or a representative fleet benchmark.

Entries below are **correct / wrong / withheld** over labeled epochs:

| Fixture | Labeled epochs | Current native | Leuven causal | Leuven offline |
|---|---:|---:|---:|---:|
| Straight | 240 | 235 / 0 / 5 | 240 / 0 / 0 | 240 / 0 / 0 |
| Turn | 240 | 235 / 0 / 5 | 239 / 1 / 0 | 240 / 0 / 0 |
| Fork | 200 | 197 / 0 / 3 | 200 / 0 / 0 | 200 / 0 / 0 |
| Parallel roads | 240 | 178 / 60 / 2 | 240 / 0 / 0 | 240 / 0 / 0 |
| Disconnected crossing | 240 | 235 / 0 / 5 | 240 / 0 / 0 | 240 / 0 / 0 |
| Missing road, supported portion | 81 | 80 / 0 / 1 | 81 / 0 / 0 | 81 / 0 / 0 |
| Revisit | 480 | 461 / 0 / 19 | 467 / 8 / 5 | 468 / 12 / 0 |
| Curve | 120 | 120 / 0 / 0 | 120 / 0 / 0 | 120 / 0 / 0 |

The missing-road fixture also has **119 unsupported epochs**. The current
matcher withholds all 119; both Leuven modes select a mapped road on 13 of them.
Thus higher labeled accuracy does not by itself mean safer map feedback. The
revisit case also shows that batch matching need not minimize the number of
wrong selections under this scoring model.

All native and causal Leuven fixtures pass exact published-prefix and changed
future-suffix checks. Their declared availability delay is 0.1 s; it is not CPU
latency. Batch output is withheld until the complete trace is available, giving
mean publication delays of 29.85–119.85 s across these fixtures.

Leuven here consumes positions with fixed 5 m observation noise and 10 m distance
transition noise. It does not consume the native position covariance, velocity
or IMU increments. No parameters were tuned to these outcomes. Its Viterbi scores
and the native relative-support scores are uncalibrated and have different
meanings. This is evidence for a useful comparator, not a recommendation to
substitute its output directly into the navigation filter.

A separate full-map recorded comparison uses the same 79 causal baseline
positions at approximately 1 Hz. Native and causal Leuven each select 78 rows;
offline Leuven selects 79. No independent real road identities are available, so
these counts are not reported as accuracy. All adapter execution failures are
disqualifying, distinct from legitimate abstention or explicit resource limits.

### Retained representation counterexample

Two parallel roads and two observations select the lower road when both roads
have two vertices. Adding collinear vertices every 10 m to only the lower road
changes its final Leuven score from **−0.0064 to −2.3110566**; the upper road stays
at **−0.1024**. Both causal and offline selections switch to the upper road even
though geometry and observations are unchanged.

This reflects non-emitting-state scoring in the tested implementation. The
adapter avoids unnecessary midpoint insertion and retains the counterexample.
Any route-hypothesis implementation should test representation sensitivity
explicitly before interpreting scores as evidence about road identity.

## 3. Controlled consistency and actual native equations

The four-variable lab models horizontal position and a shared map translation,
with a Gaussian joint prior. A road observation is a finite-width interval event
with one local error per unique physical cell. For each scenario, 4,096 accepted
independent joint draws are sampled from the stated posterior conditioned on all
unique events. The lab reports final-event coverage only; it does not score
earlier prefixes against truth selected using later events.

| Stated model | Schmidt 95% ellipse coverage | Full augmented moment projection | Relevant deliberately incorrect control |
|---|---:|---:|---:|
| One offset corridor | 95.26% | 95.26% | 95.26%, no repeated-information distinction yet |
| Straight, shared translation | 95.41% | 95.21% | **47.05%**, map error treated as fresh noise |
| Turn, shared translation | 95.95% | 95.00% | **38.38%**, map error treated as fresh noise |
| Same physical cell repeated | 95.34% | 95.34% | **50.12%**, persistent local error counted repeatedly |

Wilson intervals, exact priors, accepted-sample checksums and rejection counts
are in the [consistency evidence](evidence/consistency/summary.json). The interval
posterior is not exactly Gaussian, so matching 95% is not imposed as a test gate.

In the straight case, empirical cross-track variance is 8.348 m², the Schmidt
estimate is 8.909 m², and the full augmented estimate is 8.432 m². Treating map
error as independent yields only 0.709 m². The symmetric cases have identical
point estimates across these arms: RMSE alone would miss the confidence failure.
Along-road variance stays at its 100 m² prior in the straight experiment.

The native probe does not reimplement the update. It calls the actual public
navigation API, records predicted and corrected subblocks, and compares them
with independent physical-unit Simpson integration and a zero-map-gain Joseph
reference. All **51 expected events** pass: 34 applied factors, 15 duplicate-cell
rejections, one inconsistent corridor and one uninformative corridor. Maximum
mean discrepancy is **4.35e-8 m**; maximum covariance/cross-block discrepancy is
**4.74e-7 m²**, below the unchanged `1e-5 + 2e-6 × abs(reference)` tolerance.

This supports the intended equations under the stated model. It does not show
that real OSM residuals follow that model, or that the full navigation filter is
consistent. The deliberately incorrect controls demonstrate test sensitivity;
they are not evidence that the current native code has those defects.

### A numerical limitation remains explicit

The original native fixture had a valid positive-semidefinite rank-two prior.
At the third millisecond, full-state propagation produced near-perfect
correlations among extremely small quantities. The existing unpivoted joint
covariance validator rejected the predicted prior before interval conditioning.
A control with **zero applied road factors** reproduces the same rejection.

Equation qualification now uses positive coordinate-wise prior magnitudes from
the existing initialization configuration. The original fixture remains an
executable, separately labeled 67-event stress diagnostic. It reproduces three
early covariance rejections and verifies that every rejected factor preserves
the ordinary prediction, full covariance, map cross block and cell history.
The [detailed diagnosis](../consistency/evidence/singular-prior-diagnosis.md)
records the failing pivot and explains why the original input is valid PSD.
No production covariance floor or relaxed validity threshold was introduced.

## 4. Qualification and retained evidence

The source is pinned upstream commit `54c46be42e56a877b046d8de00d6f52f7c27682b`,
Rust 1.90.0, the unchanged POC patch and the separate benchmark patch. The final
prepared benchmark tree is `c7a4479398eeeefcb7fe5486569544216164a45c`. Python 3.12.16,
NumPy 2.3.5, SciPy 1.17.0 and Leuven 1.1.4 were used. The run records source,
dependency-lock, graph, input, binary and export hashes.

Local validation passed:

- **80 Python tests**: 33 existing/consistency tests and 47 benchmark tests.
- **141 native library tests**, with five pre-existing ignored tests.
- **Two replay-equivalence tests**, Rust formatting and the shared WASM build.
- Four complete recorded masks, eight authored matcher worlds, all 51 native
  equation events and the separately labeled singular-prior stress diagnostic.
- Native published-prefix equality at **122.110921842 s** and **162 s**, covering
  respectively 50 and 4,019 published baseline/aided epochs, with physical file
  truncation, changed future input and delayed pre-outage GNSS delivery.

All recorded arms initialize and publish before their masks. Every scored epoch
has a reference pair; the largest internal publication gap is about 10.05 ms,
below the declared 50 ms eligibility allowance. Failures, missing published
states/covariances, incomplete outage coverage and caught matcher exceptions
cannot pass by producing equal empty or corrupted outputs.

The separate GitHub workflow executes one recorded window, `outdoor_15s`, and
1,024 conditional samples per model, plus the authored suite and native checks.
It is a CI regression gate, not a claim to rerun all four windows on every PR.

The committed evidence retains all scored native CSV rows for all five arms,
all in-window association/covariance records, complete authored matcher results,
recorded comparator results, native probe traces and validation logs. No scored
window is downsampled. Full replay exports outside the windows and materialized
raw input copies are reproducible from the runner and their retained hashes;
they are not duplicated in git. The OSM-derived evidence retains the attribution
and licensing context in the [map record](../maps/README.md).

Preflight runs exposed the singular-prior limitation, fail-open qualification
paths, the outage publication-boundary issue, a one-ULP native/Python JSON
timestamp round trip, and workspace exhaustion.
The final run uses lossless compressed exports. Cross-language timestamp mapping
allows at most two ULPs; native prefix and state comparisons remain exact. These
are harness/numerical qualification findings, not favorable estimator results
selected after tuning.

## 5. Next research decision

1. **Identify the map-error model before tuning confidence.** Audit signed lateral
   reference-to-map residuals by road, direction and canonical cell, with their
   spatial correlation and revisit persistence. Distinguish a shared translation,
   segment shape/offset error, vehicle lane placement and reference error. Test
   justified alternatives to independent local cells in the conditional lab,
   then repeat the fixed recorded windows. These data alone cannot uniquely
   separate map error from persistent reference error.
2. **Retain road alternatives through ambiguity.** Use the parallel-road and
   missing-road counterexamples as fixed regression targets. Measure wrong-road
   decisions, unsupported selections, abstention and publication delay together.
   Check vertex-density sensitivity before using HMM scores as weights. The
   supplied-road gap in the long outage motivates this work without establishing
   that Leuven is a deployable solution.
3. **Add independent evidence before an embedded integration decision.** Obtain
   independently reviewed road labels and an external GNSS/IMU dataset, then
   evaluate complete outages and uncertainty coverage across independent drives.
   Physical MCU memory/CPU measurements belong after a useful bounded algorithm
   is established; host lattice counts are not an embedded resource budget.
4. **Track singular-prior robustness separately.** A deliberate rank-aware
   validation or stable-propagation change should address the retained numerical
   counterexample with its own evidence. It should not be concealed by arbitrary
   variance floors in the navigation model.

The [method and primary references](README.md#why-these-checks) connect these
experiments to the literature survey. The measured evidence supports continued
R&D on modeling and association, while keeping the current road feedback out of
the production navigation path.
