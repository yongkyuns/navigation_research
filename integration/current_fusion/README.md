# Current-filter road-map POC

The tentative research choice is [continuous road-profile aiding](benchmark/barefoot/fusion/trajectory_profile/DESIGN.md).
The [full-drive and outage comparison](benchmark/barefoot/fusion/trajectory_profile/fusion/continuous/README.md)
measures the position and velocity output from the independent native filter plus
a continuously tracked 2D map displacement. Its geometry and output correction
have separate timing and evidence contracts. Earlier filter-feedback experiments
remain available through the [Barefoot research history](benchmark/barefoot/fusion/README.md).

This experiment updates the research integration to the refactored
`imu_gnss_fusion` filter and uses its existing evaluation tool. The experiment is
owned entirely by `navigation_research`. It does not change upstream branches,
publish an upstream feature, or replace the preserved experiments in
[`../imu_gnss`](../imu_gnss/README.md).

See the [executed comparison](REPORT.md) for measured results, exact baseline
checks, the phone timing-profile exception, and the limits of available parking
geometry.

The follow-up [causal benchmark](benchmark/README.md) adds fixed outdoor outages,
provisional supplied-road diagnostics, actual incremental/offline Leuven
comparisons and an independently checked consistency lab. It is a separate
patch layer, with its own [executed report](benchmark/REPORT.md); the POC results
and patch below remain preserved.

The [residual study](residuals/README.md) examines full reference-to-map lateral
residuals, physical-cell revisits, spatial differences and guarded explanatory
mean models. Its [executed report](residuals/REPORT.md) keeps association selection,
travel direction and unqualified reference error explicit before changing a
navigation uncertainty model.

The [reference and road evidence audit](qualification/README.md) reconstructs
three recordings from their pinned raw receiver messages and makes the exported
accuracy-field scaling explicit. It retains unresolved parking provenance and
road membership as separate limits on covariance and map-error conclusions.

## Source boundary

[`upstream.json`](upstream.json) pins upstream commit
`54c46be42e56a877b046d8de00d6f52f7c27682b` and Rust 1.90.0. The standalone research change
is based on `navigation_research` main commit
`17d7eded1f13cd0a943a009f6cc164321a3afaf7`. Earlier map-matcher, path-invariance,
curve and map-uncertainty studies remain separate experiments.

[`prepare.py`](prepare.py) creates an isolated checkout from committed upstream
objects and applies [`road-map-poc.patch`](patches/road-map-poc.patch) with Git's
context checks. It refuses an existing destination or a missing pin. A source
checkout's uncommitted changes are neither copied nor edited. Each prepared
checkout records its upstream tree, patch checksum and dependency-lock checksum.
The same command with `--baseline` prepares the unmodified current-filter
control. Patch conflicts on a future pin require review; preparation does not
silently rewrite Rust source strings.

The patch adds a typed road observation to the current 21-state implementation
and extends the existing `fusion_tools` replay/evaluation path. The research
repository owns the map compiler, frozen map, comparison runner and evidence.
There is no separate estimator or playback application in the runner.

## Reproduce

Run from the research repository root. Rust 1.90.0 and Python 3.11 or newer are
required. Python preparation and qualification use only the standard library.

```sh
git clone --filter=blob:none https://github.com/yongkyuns/imu_gnss_fusion.git .cache/upstream
python3 integration/current_fusion/prepare.py --upstream .cache/upstream --output .cache/current-control --baseline
python3 integration/current_fusion/prepare.py --upstream .cache/upstream --output .cache/current-research

cargo +1.90.0 build --manifest-path .cache/current-research/Cargo.toml --release --locked -p fusion_tools --bin visualizer
python3 -m unittest discover -s integration/current_fusion/tests -v
python3 integration/current_fusion/evaluate.py \
  --build .cache/current-research --control-build .cache/current-control \
  --output runs/current-fusion

# Separate matched profile for the phone's learned delay:
python3 integration/current_fusion/evaluate.py \
  --build .cache/current-research --control-build .cache/current-control \
  --case ios-mixed-road-drive-001 \
  --navigation-profile integration/current_fusion/profiles/phone-buffer-200ms.json \
  --output runs/phone-buffer-200ms
```

The default-profile sweep attempts all five recordings. With the pinned source,
it returns exit status 1 because both original and patched map-free evaluators
reject the phone fix at 543.612842560 s as `ObservationTooLate`. The completed
summary retains that failed case and the other four successful comparisons.
The separate 200 ms profile changes only `bufferLatencyS`, is applied to both
baseline probes and all three arms, and completes the phone recording. The
default rejection remains a negative result; it is not counted as numerical
parity. CI checks this exact rejection explicitly before requiring the separate
200 ms comparison to pass.

The runner verifies every input file against the pinned upstream dataset
manifest, decompresses recordings into the new run directory, and uses the
built-in evaluator for all three arms. It refuses to overwrite an existing run.
Pass `--case urban-short-turn-loop-nominal-002` for the shortest comparison, or
repeat `--case` to choose a subset of [`cases.json`](cases.json).

Qualification includes an identical small
[`baseline_probe.rs`](baseline_probe.rs) adapter in both checkouts. It calls
the existing replay job and records navigation, covariance, alignment and map
trace values as IEEE-754 bits. It contains no filter or replay algorithm. The
unmodified and patched no-map outputs must match exactly before a case can pass.
The exported independent baseline must also match across `none`, `observe` and
`assist`. These checks establish migration parity for the tested recordings;
they do not establish statistical covariance calibration or absolute accuracy.

Before running, qualification reconstructs the expected source tree from the
pin and patch, rejects other source changes, and rebuilds the evaluator. Input
manifests must match the verified upstream control. An old binary or a locally
edited recording cannot silently become a new baseline.

The complete run retains input hashes, the effective navigation profile,
full-resolution JSON/CSV exports, diagnostic logs, window metrics and checksums.
CSV `corridor_status` is a discrete update at its exact navigation epoch; it is
empty on rows without an update. `road_edge` and `association_reason` retain the
last observed association context. Qualification checks CSV row counts,
timestamps and update statuses against the JSON events before accepting an arm.
An aided failure remains in the report with its epoch and reason; missing aided
epochs make `qualification_passed` false even if all experiments ran to completion.
Replay-command failures are retained per case while later cases continue.
`complete` means every selected case was attempted; `qualification_passed`
remains false for a failed case. Source, input, export-shape or baseline-parity
failures leave the summary incomplete. CI also checks the shared WASM build and
uploads fresh run artifacts for 30 days.

## Inspect with the existing evaluator

After qualification has materialized a recording:

```sh
.cache/current-research/target/release/visualizer \
  --generic-replay-dir runs/current-fusion/urban-short-turn-loop-nominal-002/input \
  --road-map integration/current_fusion/maps/road-graph.json \
  --road-mode observe
```

`observe` leaves navigation unchanged and shows the causal road candidates and
withholding reasons. Change to `--road-mode assist` to add the separate aided
trace. Omit `--road-map` for the existing no-map evaluator. Batch experiments use
the same executable with `--profile-only --export-run NEW_OUTPUT_PREFIX`.
Exports refuse existing output files.

The map background and the estimator map are separate data sources. OSM/Mapbox
background imagery supports inspection; the frozen graph supplies road
geometry. A background tile appearing on screen is not evidence that the
estimator has a usable road constraint there.

## Estimation and association assumptions

Road feedback is a finite-width lateral occupancy constraint in a fixed local
east/north map plane. Positions remain ECEF in the native navigation filter;
sensor/car frames and attitude conventions remain those of the pinned upstream
implementation. The patch propagates the navigation/map cross-covariance with
the native forecast, accepted sensor updates and rotation resets. GNSS timing
retries and withheld road observations preserve transactional update behavior.
Finite longitudinal support is checked for the shadow association, the actual
sensor-conditioned aided position, and the proposed corrected position. A failed
check withholds the factor; it does not pull the vehicle toward a road endpoint.

The map model retains one shared 2-D translation covariance for the extract.
Its mean and marginal covariance remain fixed while the navigation and cross
blocks change. This is a Schmidt-style moment projection of the interval
constraint, not an exact nonlinear joint posterior. Geometry residuals in
distinct canonical spatial cells are assumed independent; repeat visits to a
used cell cannot create new independent information. These are explicit POC
assumptions, not measured properties of OSM.

The fixed history holds 2,048 cell IDs (16 KiB). The covered-parking replay
proposes 1,229 distinct cells; the earlier 512-cell preflight exhausted its
budget before the outages. The retained preflight and full-budget comparison
make this resource effect visible. History exhaustion still withholds further
new cells; it does not evict old cells and treat a revisit as independent data.

Association uses a bounded spatial index and past/current map-free navigation.
It does not use the recorded reference trajectory, future fixes, or the aided
estimate to select its next road. Candidate support is a geometric ranking,
not a calibrated probability that the road is correct. Missing map support,
ambiguous roads and resource limits must remain visible rather than being
counted as successful corrections.

The [frozen-map record](maps/README.md) documents the expanded geographic query,
source and compilation hashes, topology rules and unsupported attributes. No
accepted way in this extract has an explicit width tag. The 12 m total-width
fallback and map translation prior are hypotheses for this experiment.

## What this POC can establish

The first questions are whether the current filter can retain coherent map
correlation, whether independent map data supplies useful unambiguous corridors,
and whether those corridors improve or harm the same recorded-reference
comparisons. The five fixed recordings include the historical four-map subset
and the natural covered-parking GNSS gaps at approximately 1122.5–1250 s and
1447–1506 s. Metrics keep all initialized epochs and pair the same reference
epochs; acceptance-only metrics are not the primary score.

Query-extent coverage does not establish parking-interior geometry, correct
road identity, or vertical separation. Reference agreement is not surveyed
absolute accuracy. This POC has no independent road-identity labels and cannot
report a wrong-road rate. It also cannot identify a persistent map translation
versus a persistent receiver-position bias without additional assumptions or
independent information.

Upstream adoption remains a later decision, after reviewing the measured
association availability, correction behavior, covariance tests, resource cost
and failures. The current work keeps that decision reversible.
