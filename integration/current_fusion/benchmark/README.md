# Causal road-aiding benchmark

This experiment separates three questions: whether the estimator benefits from
a supplied road identity, whether an online matcher can recover that identity,
and whether the stated road-error model produces defensible uncertainty. See the
[executed report](REPORT.md) for measurements and the next research decision.
The [Barefoot follow-up](barefoot/README.md) compares another actual online and
offline HMM matcher on the same eight retained labeled traces.
The [Barefoot-aided sensor-fusion replay](barefoot/fusion/README.md) evaluates
that matcher inside the existing online estimator replay during all four GNSS masks.
The later [continuous road-profile method](barefoot/fusion/trajectory_profile/DESIGN.md)
is the tentative choice after comparing filter feedback with a continuous 2D output correction.
Its [nine complete replay results](barefoot/fusion/trajectory_profile/fusion/continuous/README.md)
use nearest-centerline distance and trajectory continuity because the recorded reference CSV has uncertain absolute accuracy.

The implementation remains in `navigation_research`. It uses the existing native
evaluator and actual road-update API, with a second checked patch layered over
the preserved [current-filter POC](../README.md). It adds no production filter
state, changes no tuning, and does not publish an upstream navigation feature.

## Experiments and evidence boundaries

| Experiment | What it measures | What it does not establish |
|---|---|---|
| Four outdoor GNSS masks | Paired native trajectories, applied factors and reference agreement | Independent absolute accuracy or population outage performance |
| Supplied-road arm | Behavior with reference-supported road identities and explicit gaps | A perfect oracle, autonomous association, or performance with complete road labels |
| Eight authored position traces | Exact road-label decisions, abstentions, unsupported selections and publication rules | IMU dynamics, alignment, or a statistically representative driving distribution |
| Actual Leuven incremental and batch runs | Prefix-only versus whole-trace matching with a pinned implementation | Calibrated road probabilities, an embedded port, or Barefoot/OSRM results |
| Conditional consistency lab | Independent interval moments and coverage under a specified small model | Full INS/GNSS consistency or empirical OSM-error calibration |
| Native equation probe | Actual position/map subblocks against an independent numerical reference | Whole-filter covariance calibration or robustness for all singular priors |

Passing qualification means the selected experiments completed with the stated
provenance, causal checks and numerical checks. It does **not** require road
aiding to improve accuracy. Negative results remain in the report.

## Fixed recorded cases

All cases use the outdoor part of
`covered-parking-urban-drive-gnss-outage-001`. The natural parking outages remain
in the earlier experiment; they did not admit new road factors. These masks were
chosen from map/reference support before estimator outcomes were inspected.

| Case | GNSS acquisition mask, seconds | Replay horizon | Duration with a supplied label |
|---|---|---:|---:|
| `outdoor_15s` | `[160, 175)` | 200 s | 14.188 s / 94.59% |
| `outdoor_30s` | `[180, 210)` | 240 s | 28.404 s / 94.68% |
| `outdoor_60s` | `[180, 240)` | 270 s | 48.222 s / 80.37% |
| `outdoor_120s` | `[700, 820)` | 850 s | 67.144 s / 55.95% |

The 30- and 60-second windows overlap. These are four diagnostics from one
recording, not four independent trials. A selected reference sample does not
imply continuous label coverage: intervals last at most 0.5 seconds, and the
reference selection cadence can leave small gaps.

[`labels.py`](labels.py) derives provisional identities using only the retained
map and recorded reference position/velocity. Its fixed checks include distance,
heading, speed and competing-road separation. The evaluated navigation estimate
never creates a label or changes map geometry. Null labels and gaps withhold
updates. They can mean uncertain association, low speed or missing geometry;
they do not establish that the vehicle was physically off-road. No video,
surveyed lane truth or independent road-identity review is available here.

Each window runs five arms:

- `none`: independent INS/GNSS baseline.
- `current_all`: the existing causal matcher and road factors from initialization.
- `current_outage`: the same matcher, with road factors first admitted at mask start.
- `known_all`: supplied labels and road factors from initialization.
- `known_outage`: supplied labels, with road factors first admitted at mask start.

The two `outage` arms must exactly match the baseline state before the mask.
Every arm must retain the same independent baseline states and publication
times. Supplied labels bypass association search, ranking and transition gates;
finite segment support, actual aided-state support and the road-update validity
checks remain in force. This arm therefore diagnoses association versus update
behavior without forcing a correction onto an unsupported segment.

Primary metrics include every output published during the acquisition-time
mask. Reference agreement is evaluated at the reported physical state epoch;
published state age is recorded separately. This matters because buffered states
with an epoch before mask end can contain resumed GNSS if published after it.
Paired comparisons require both states to have been published within the window.
Shadow associations use their publication time, admission uses request time,
and factor outcomes and aided covariance use aided publication time.

Metrics report paired
reference errors, endpoint error, applied-factor counts, all withholding reasons,
along/cross-track errors and velocity-heading error. Track directions come from
the interpolated reference velocity above 2 m/s in the fixed map EN frame;
velocity heading is not body yaw. Reference-position uncertainty is not modeled
in the ellipse diagnostic. Serially correlated samples from one drive cannot
provide independent-trial coverage confidence intervals.

Eligibility requires initialization and its publication before the outage,
reference pairing at every scored navigation epoch, and publication coverage of
both boundaries without internal gaps beyond the declared 50 ms allowance. That
allowance checks completeness of this approximately 100 Hz recording; it is not
an estimator parameter. First and last physical/publication times, the largest
publication gap and pairing fractions are retained.

## Causal replay contract

The optional `--road-benchmark` JSON sidecar is accepted only by the research
evaluator. For example:

```json
{
  "schema": "road-benchmark-v1",
  "until_s": 240,
  "assist_from_s": 180,
  "gnss_masks_s": [[180, 210]],
  "gnss_arrival_delay_s": 0,
  "known_roads": [
    {"start_s": 180, "end_s": 180.5, "edge_id": "retained-map-edge-id", "source": "reviewed label"},
    {"start_s": 180.5, "end_s": 181, "edge_id": null, "source": "unknown identity"}
  ]
}
```

The illustrated edge ID must be replaced with an actual graph ID. Omit
`known_roads` for the existing matcher; an empty array withholds every supplied
road. Intervals are finite, ordered, nonoverlapping and half-open. Unknown fields,
unknown edges and missing source provenance are rejected before replay.

GNSS masks use acquisition time. A pre-mask fix arriving during an outage is
legitimate and remains visible. Configured arrival delay does not rewrite the
sensor timestamp or replace the filter's learned clock offset. `until_s` limits
input availability/publication; `assist_from_s` gates the physical correction
epoch. Benchmark replay uses causal automatic alignment, disallows reference or
manual mounting seeds, and does not flush unpublished buffered results at EOF.

Native checks compare published baseline/aided states, associations, update
requests and covariance under three executions: a capped replay of the full
input, physically truncated input files, and changed future IMU/GNSS values.
Checks include initialization and an outage with a delayed pre-mask fix. Offline
reference-error interpolation is excluded from the causal comparison. Published
event times model availability, not measured CPU or scheduler deadlines.

## Matcher comparison

The authored worlds are straight, turn, fork, parallel roads, disconnected
crossing, missing road, revisit and curve. Geometry and exact identities are
fixed before adding measurement noise and a correlated position-drift stress.
They are position-trace fixtures, with instantaneous corners where specified;
they are not a vehicle/IMU simulator. Scores preserve wrong, withheld and
unsupported epochs in their denominators.

The Rust adapter calls the actual current `RoadMatcher`. The external adapter
calls [Leuven.MapMatching 1.1.4](https://pypi.org/project/leuvenmapmatching/1.1.4/)
`DistanceMatcher`, including its documented
[incremental API](https://leuvenmapmatching.readthedocs.io/en/latest/usage/incremental.html).
The causal arm publishes only the current endpoint and never revises published
rows. The offline arm uses the final Viterbi path and records the complete-input
availability time. Offline candidate scores still describe each prefix; they
are not smoothed probabilities.

Leuven uses fixed position noise and distance transitions here. It does not use
the supplied input covariance, velocity or IMU increments, and timestamps do not
create a speed model. This is an untuned comparison of different models. Neither
engine's ranking score is a calibrated probability of correct road identity.

Source road identities and directed successors are preserved. Geometric
crossings do not create junctions. Private midpoints are inserted only when
needed to preserve duplicate directed arcs. A retained counterexample shows
that adding collinear vertices can still change Leuven's selected road through
its non-emitting-state penalties. The benchmark exposes this dependency without
tuning it away.

Search-history and stored-lattice limits produce explicit withholding/reset
records. Width can exceed its soft limit at ties, and the storage budget is
checked after a library call. Stored-state counts are not process RAM or a bound
on temporary allocation. The full frozen graph is used for one recorded 1 Hz
matcher comparison; it is not clipped using reference truth. Its selections are
retained without claiming real-world road-identity accuracy.

## Reproduce

Requirements are Python 3.11 or newer, Rust 1.90.0 and the pinned Python
dependencies. From the repository root, prepare new destinations:

```sh
python3 -m venv .venv-benchmark
.venv-benchmark/bin/pip install -r integration/current_fusion/requirements-benchmark.txt
git clone https://github.com/yongkyuns/imu_gnss_fusion.git .cache/upstream
python3 integration/current_fusion/benchmark/build.py \
  --upstream .cache/upstream --output .cache/road-benchmark
.venv-benchmark/bin/python -m unittest discover -s integration/current_fusion/tests -v
.venv-benchmark/bin/python -m unittest discover -s integration/current_fusion/benchmark/tests -v
.venv-benchmark/bin/python integration/current_fusion/benchmark/run.py \
  --build .cache/road-benchmark --output runs/road-benchmark --trials 4096
```

Use `--case outdoor_15s` for the CI smoke-sized recorded comparison; the exact
association worlds, native prefix tests and native equation check still run.
`--target-dir` can reuse a compilation cache. The runner always rebuilds and
records binary hashes. Source validation reconstructs both patch layers from the
upstream pin, checks tracked changes and the three allowed probe adapters, and
validates dataset manifests before replay. Existing output directories are
refused. Source changes during a run invalidate qualification.

Full-resolution native JSON/CSV exports are validated together, then compressed
losslessly as `.json.gz` and `.csv.gz`. Command records retain both original and
archive digests and sizes. Inputs, sidecars, logs, exact model parameters, runtime
versions and failure reasons remain attributable. Recorded cases continue after
an arm failure; a failed replay, covariance reconstruction, empty comparison or
failed prefix check cannot count as qualified.

The separate [consistency lab](../consistency/README.md) explains the conditional
sampler, independent numerical integration, Schmidt/Joseph comparison and
intentionally incorrect controls. The workflow also checks Rust formatting,
native replay tests and the shared WASM build, and retains fresh artifacts for
30 days. No external dataset, physical MCU run, Barefoot or OSRM execution is
claimed by this benchmark.

## Why these checks

[Newson and Krumm](https://www.microsoft.com/en-us/research/publication/hidden-markov-map-matching-noise-sparseness/)
motivate a whole-trajectory HMM comparison, with future evidence made explicit.
[Geneva et al.](https://arxiv.org/abs/1903.08636) motivate retaining uncertain map
quantities and navigation/map correlation; their visual-inertial application is
not validation of this road model. The benchmark therefore checks its own
equations and conditional coverage separately from recorded navigation results.
