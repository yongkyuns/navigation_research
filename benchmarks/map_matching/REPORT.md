# Executed comparison: external matchers and road-aided filtering

## Findings

The upstream engines expose useful differences in road association and history,
but do not repair geometric anchoring on the native recorded stress cases under
the existing common soft-corridor model.

The older planar prototype has a concrete representation issue: splitting an
otherwise identical straight road can trigger branch pruning, loss of latch and
an abrupt return to the biased fallback. A controlled equivalent-geometry probe
reproduces the issue and its removal. It is not yet a general runtime fix.

All numbers here were freshly executed using actual upstream engines. The
earlier unpublished local archive was unavailable after a workspace reset; this
report describes the new execution. See [reproduction and provenance](README.md),
[summary.json](evidence/summary.json), [per-case metrics](evidence/per-case-metrics.csv)
and the [complete evidence archive](evidence/executed-data.tar.gz).

## 1. Scope

The principal corpus has **66 cases and 8,938 aligned positions**: six existing
synthetic scenarios across seeds 100–109 (7,200 epochs), four mapped recordings
and two existing injected stresses (1,738 initialized epochs). Synthetic sensor
assumptions are invented stress conditions, not measured M9/LSM6DSO specifications.
Recorded references have unverified independence; iOS has no position reference.

External engines receive unchanged map-free positions and scalar uncertainty.
They do not directly receive the prototype's IMU, velocity, branch state or full
covariance. The source map geometry is shared, but native graph/access policies
can differ. Unmatched samples retain the same raw position and remain in error
denominators. Matched-coordinate error is separated from persistent native filter
updates; a snapped point is never injected as an independent GNSS measurement.

Completed-trace matching can use future observations. The 20-second causal window
uses `[t-20,t]`; the causal prefix uses every observation through `t`. Prefix
recomputation removes a history disadvantage but is not bounded streaming.

## 2. Synthetic position results

Arithmetic mean of per-run horizontal RMSE across ten seeds, in metres. Meili and
OSRM use all-past causal matching in this main table.

| Scenario | Map-free | Prototype | Meili prefix | OSRM prefix | Ferrostar planned-route snap |
|---|---:|---:|---:|---:|---:|
| Persistent bias / parallel road | 17.699 | 5.816 | 17.339 | **3.516** | 3.511 |
| Turn and GNSS outage | 8.859 | 2.297 | 2.232 | 2.224 | 2.186 |
| Symmetric parallel roads | 13.054 | 13.054 | 13.899 | 25.502 | 1.181 |
| Map displaced 6 m | **2.115** | 4.013 | 6.170 | 6.215 | 6.217 |
| Departure from mapped road | 3.840 | **3.752** | 8.515 | 4.608 | 292.481 |
| Missing-map interval | 2.115 | 1.986 | 1.674 | 1.663 | 1.657 |

OSRM uses the explicit 5 m accuracy floor discussed below. Its measured synthetic
batch and 20-second point outputs/error records are identical with and without
the floor, although 645 of 7,200 input sigmas are below 5 m. The prefix/20-second
history comparison holds the 5 m floor constant.

Ferrostar receives an additional planned-route prior and exercises only the
ungated snapping component. Its offroad result is not a full SDK rerouting test:
the supplied plan remains the original road when the vehicle leaves it.

![Synthetic comparison](evidence/synthetic_rmse.png)

### Earlier road evidence matters

| Parallel-bias scenario | Trailing 20 s | All past, causal | Completed trace |
|---|---:|---:|---:|
| Meili | 20.742 | 17.339 | 26.221 |
| OSRM | 20.632 | **3.516** | 3.513 |

The short-window result alone would understate OSRM's capability. Full causal
history preserves useful earlier road evidence in this scenario. Meili's
completed-trace result selects the parallel road across the trace; every returned
Meili best-path confidence remains 1.0. These configurations do not establish a
universal HMM ranking or an efficient embedded implementation.

### Correct association does not repair a displaced map

With a 6 m map shift, even the post-scoring oracle that knows the correct road
and projects onto its original mapped geometry produces **6.217 m RMSE**.
The prototype's softer corridor is less aggressive at 4.013 m but still degrades
the 2.115 m map-free estimate. This failure cannot be explained solely by missing
a better road candidate; geometry and lateral vehicle offset remain uncertain.

### Apparent success in a symmetric case can be a tie decision

Rescoring the same symmetric-case inputs/outputs against the equally plausible
physical road at north 26 m instead of north 0 m reverses apparent success.
The observed north position is 13 m in both worlds, with opposite receiver bias.
This is an identifiability counterfactual, not a separate independent replay.

| Method | Original declared road RMSE | Mirrored declared road RMSE |
|---|---:|---:|
| Map-free / abstaining prototype | 13.054 | 13.054 |
| Meili completed trace | 1.183 | 26.056 |
| OSRM completed trace | 1.181 | 26.005 |
| Meili causal prefix | 13.899 | 22.007 |
| OSRM causal prefix | 25.502 | 5.133 |

Numerical conversion, quantization and deterministic ordering can break ties
without adding physical evidence. The oracle and Ferrostar are excluded from
this diagnostic because they receive extra road information.

## 3. Controlled segmentation diagnostic

In `parallel_bias_seed100`, retained top road-group weight stays approximately
1.0, but pruning removes 8.48% of mass at 65 s and 7.36% at 66 s, exceeding the
existing 5% gate. The output falls back at 65–68 s and relatches at 69 s after the
dwell requirement. This occurs around the internal split at east 512 m.

Removing the degree-2 collinear split preserves physical geometry, width, layer,
direction, origin and coverage, including the same 56 loaded tiles and road-group
membership. Twenty paired diagnostic cases verify bit-identical complete
map-free states and covariances, original observations and timestamps. Fresh
diagnostic baselines also match the preparation-stage baseline records exactly.

| Parallel-bias diagnostic, ten seeds | Original split | Equivalent merged |
|---|---:|---:|
| Mean horizontal RMSE | 5.816 m | **4.373 m** |
| Route-latch availability | 95.33% | **98.33%** |
| Wrong-road latch fraction | 0% | 0% |
| Maximum change in map-induced correction | 21.787 m | **5.462 m** |

![Segmentation effect](evidence/segmentation_effect.png)

This changes finite-edge conditioning, node-related heading suppression, cell
identity and branch expansion together; it is not a pure beam-cap ablation.
Merging the map-offset case changes its RMSE only from 4.013 to 3.891 m, leaving
the inaccurate-map problem intact.

Eleven focused regressions cover the controlled equivalence and reject forks,
gaps, bends/reversal, group/width/layer changes and missing coverage. No original
tracker was changed. The next implementation must retain source-edge coverage:
a long merged edge alone can hide an unavailable successor. Existing native
`PathIndex` permits bends and relies on later `CausalSupport` checks, so it is not
a drop-in planar canonicalizer. See the concrete [next-step gates](NEXT.md).

## 4. Accuracy parameter semantics

Input accuracy is `sqrt(max eigenvalue(P_horizontal))`, ranging from 0.1916 to
25.501 m. This describes filter uncertainty, not all map displacement or lateral
vehicle-to-centerline uncertainty. In the tested OSRM release, candidate search
radius is three times supplied sigma. A 0.19 m sigma yields only about 0.57 m.

The explicit 5 m floor comes from OSRM's default precision, not error-score tuning.

| Recorded inputs, 1,738 epochs | Original sigma | 5 m minimum |
|---|---:|---:|
| Completed-trace matched coverage | 30.90% | **99.19%** |
| Causal 20 s matched coverage | 28.08% | **97.01%** |
| Causal request `NoSegment` / `NoMatch` | 506 / 202 | **0 / 0** |

This is an adapter interpretation issue, not a new RoadBank defect: RoadBank
already uses a minimum search radius. Meili's tested JSON API truncates accuracy
to unsigned integer metres; its default 50 m search radius dominates the corpus
and configured emission `sigma_z` is 4.07. All measured Meili point outputs and
error records are identical with the 5 m floor, excluding timings.

More matches do not ensure better coordinates. Short-loop 002 has raw reference
discrepancy 0.608 m; causal-prefix snapped coordinates yield 2.729 m for Meili and
2.595 m for OSRM. Stop/go produces 0.744, 4.618 and 4.508 m respectively. These
are reference discrepancies, not independently established absolute accuracy.

## 5. Actual native filter aiding

Original RoadBank seeds and external selections drive the same persistent
`SupportedMapEKF`, `PathIndex` and `CausalSupport`. Every original IMU/GNSS event
is processed by every arm. Support uses independent raw state; corrected states
never become new association evidence. Configuration retains local sigma 0.25 m,
map sigma 1.5 m, finite width, boundary taper and one-use 10 m cells. This is the
independent-noise corridor model, not the later Schmidt correlated-map model.

| Common-corridor seed source | Updates over six cases | Outage 90–120 s RMSE | North-bias 90–120 s RMSE |
|---|---:|---:|---:|
| Map-disabled control | 0 | **2.926696 m** | 17.505961 m |
| Original RoadBank accepted seeds | 514 | 3.040151 m | 17.506001 m |
| Meili causal prefix | 1,024 | 3.103660 m | 17.490706 m |
| OSRM causal prefix, 5 m floor | 1,027 | 3.106764 m | 17.490702 m |

The two stressed-case outputs are identical to the 20-second-history experiment.
Truncating matcher history therefore does not explain this native result. The
RoadBank row is its seeds driving a new common persistent corridor, not the
original branch-bank candidate; the latter retains outage discrepancy 2.928411 m
in its separate unchanged replay.

Additional associations roughly double updates without materially improving
reference agreement under this model. Many updates are weak: in the 20-second
reference-bearing replays the median applied step is approximately 0.9 mm, with
most below 1 cm. This does not prove every stronger or differently calibrated
map model would fail.

iOS produces larger changes without a reference: maximum individual steps rise
from 0.725 m with RoadBank seeds to about 1.931 m with external seeds, and maximum
displacement from raw is about 3.74 m. This cannot be classified as an accuracy
gain or loss.

### Acceptance and execution boundaries

External matches are experimental seeds only when they translate to one compatible
directed source edge. RoadBank retains its stricter latch policy. The factor is
shared, but acceptance/integrity policies are not calibrated equivalently. Match
confidence never sets Kalman covariance. Ambiguous directed-edge translation
abstains; its existing path may continue only through normal causal support
gates. The bridge does not retain all external directed-path history.

Each common-corridor replay passes **197,583 sensor-event bit-identity checks**
between its map-disabled arm and independent raw filter, over 1,738 initialized
epochs. Checks also cover source/input hashes, exact baseline positions, complete
event counts, persistent handles, skipped-factor identity, unchanged arrays,
normalized full-covariance validity and one-use cells. **All 35 tests pass:** the
24 existing planar tests plus 11 new segmentation regressions. Independent source
reviews found no blocking frame, causality, reference-leakage or scoring defect.

## 6. Next decision

Prioritize representation invariance with explicit source coverage, retaining
the existing pruning/latch policy. Keep OSRM's full causal history as a reference
and separate candidate-search support from map-factor uncertainty. Before
strengthening native map feedback, examine geometry quality, reference quality
and factor information. Symmetric-road tests must retain ambiguity and abstention.

The native map is unsurveyed, independent carriageway/exit labels are unavailable,
and engine tile eviction was not tested. Host timing scopes differ and are not
MCU memory or deadline measurements. These are engineering comparisons with
retained failure cases, not field qualification or evidence for replacing the
estimator with snapped coordinates.
