# Reference-to-road residual study

This host study measures signed lateral agreement between recorded reference
positions and the frozen road map. It asks which simple mean patterns explain
the residuals, how they vary along a road, and what repeats on later visits.
The [executed report](REPORT.md) records findings; [retained evidence](evidence/)
contains the scored observations and execution records.

Association uses the reference itself. Its accuracy, sensor independence and
road identities remain unqualified. These results describe **conditional
reference/map agreement**. They do not identify map-error variance, calibrate
navigation confidence, or justify a filter correction. Production filter
settings, road widths and uncertainty parameters are unchanged.

## Fixed inputs and sampling

[inputs.json](inputs.json) fixes four recordings from
`yongkyuns/imu_gnss_fusion` at
`54c46be42e56a877b046d8de00d6f52f7c27682b`, following research base
`361c2cf21564d4b6ad962dc3cf18f8c547e81034`:

| Recording | Input files |
|---|---|
| `urban-short-turn-loop-nominal-001` | `reference_position.csv.gz`, `manifest.json` |
| `urban-short-turn-loop-nominal-002` | Same two files |
| `urban-stop-go-tight-turns-nominal-001` | Same two files |
| `covered-parking-urban-drive-gnss-outage-001` | Same two files |

Each archive and manifest has a recorded source path, Git blob ID, byte count
and SHA-256. The runner verifies the SHA-256 values. The existing phone recording
is excluded because it has no `reference_position` file.

The study audits **all 89,092 reference rows once**, including stationary,
ambiguous and unsupported observations. It does not duplicate reference samples
from the earlier benchmark's five arms or overlapping outage windows. Required
columns are time, WGS84 latitude/longitude/height, and north/east/down velocity.
Malformed rows, nonfinite values and unordered timestamps fail validation.

The [frozen graph](../maps/README.md) is pinned by SHA-256. Its query extent is a
geographic bound, not evidence of correct roads or parking-interior support.
The map is later than the recordings. No evaluated navigation state, new map
download or reference-derived map geometry enters this study.

## Canonical geometry and sign

Reference positions use the existing WGS84-to-fixed-ENU projection. Reference
NED velocities are rotated into that map plane before computing course. For a
finite road projection `q`, canonical unit tangent `t` and left normal
`n = (-t_n, t_e)`, the signed residual is:

```text
r = n · (reference_position - q)
```

Canonical orientation follows the original OSM way. Reversing travel changes
`direction` between `+1` and `-1`, while preserving the residual's sign convention.
Reverse directed edges are deduplicated; split pieces are reassembled in
original-way order. Discontinuous or contradictory geometry is rejected.
Station is distance along the full way. A physical cell is
`(road_id, floor(station_m / 10))`, shared across directions and recordings.

The spatial index uses proxy points at most 20 m apart to enumerate original
legs. Scored distances and normals still use the original finite segments.
Searching an extra 10 m recovers every projection inside the declared radius,
followed by an exact radius check. Proxies do not replace the road geometry.

Adjacent-vertex projections at the same point and station are one hypothesis.
Distinct stations on the **same way** remain competing hypotheses, including
nearby branches of a bend or loop. A closed way's coincident start/end projection
is deduplicated. The equivalence tolerance is `1e-7 m`, below the graph's
one-micrometre coordinate rounding.

## Association populations and censoring

The original primary population uses these fixed rules:

| Check | Rule |
|---|---|
| Geometric search | Original finite legs within 100 m |
| Usable course | Horizontal reference speed at least 3 m/s |
| Longitudinal support | Unclamped projection lies inside the finite leg |
| Direction/course | An allowed travel direction agrees within 30 degrees |
| Distinct competitor | Next supported projection is at least 4 m farther away |

Candidates satisfying finite support and course are ordered by distance, with
deterministic ties. The nearest physical projection is retained before those
gates. A heading-compatible candidate can therefore be farther away than the
physically closest road.

An absent competitor means only that none was found within 100 m. Its distance
has a lower bound of 100 m; the margin lower bound is `100 - selected_distance`.
An insufficient bound causes withholding. An absent physical projection likewise
gives a censored distance bound, never a fabricated exact distance. Every row
retains eligibility, rejection reasons, nearest geometry, competitor bounds and
up to three distinct alternatives. Nulls remain explicit.

### Secondary population added after preflight

The **nearest-distance-agreement population is post-preflight**. It was added
after the short-loop-001 preflight exposed replacement of nearby geometry by a
much farther heading-compatible projection. It retains an otherwise eligible
candidate only when its distance equals the physical minimum within `1e-7 m`.
Any tied nearest candidate is eligible; matching an arbitrarily chosen nearest
road ID is not required. The same way ID also does not establish the same
projection. The `physical_nearest_disagreement` flag compares one chosen nearest
identity/station; it cannot alone define this distance-based population.

The broad primary scores and all original rows are retained. Secondary
withholding also breaks traversals. This is a diagnostic on a different
observation population, **not a navigation performance gain or predeclared
independent validation**. The overview figure explicitly shows this secondary
population.

Distance sensitivity reports **6, 20, 50 and 100 m** limits while keeping full
100 m competition fixed. Only the final selected-distance limit changes; a
smaller limit cannot hide competitors. The 6 m row does not reproduce the older
chain-based supplied labels. These geometry/course-selected distributions
cannot supply an uncensored Gaussian noise estimate.

## Cells, traversals and weighting

A traversal is one continuous eligible run on a way in one direction. It ends
at a rejected row, road/direction change, reference gap over 0.5 s, or projected
station jump greater than `max(previous_speed, speed) × dt + 5 m`. Backward
movement over 1 m from the traversal's **furthest progress** also ends it; small
reversals cannot accumulate indefinitely below a per-step threshold. No
interpolation bridges these breaks.

A complete traversal has at least two observations and reaches both way ends
within `min(10 m, 0.1 × way_length)`, in the declared direction. This
length-aware tolerance prevents a short way's middle fragment from passing
overlapping endpoint checks. Completeness means observed geometric coverage,
not verified road truth.

Within each cell/traversal, residuals, station and normal components are
arithmetic means. Normals are **not renormalized**: preserving
`mean(r) = mean(n) · b` matters on curves. Counts, times and station ranges remain
available. Summaries distinguish:

- Individual eligible samples, which can weight dwell time heavily.
- Equal cell-visit means, used by the explanatory models.
- Equal physical-cell weights, divided among that cell's visits before
  evaluating absolute or squared residuals.
- The separately named distribution of signed cell means, where opposite
  visits can cancel.

Unweighted percentiles use NumPy's linear interpolation; equal-cell weighted
percentiles use the weighted empirical cumulative distribution. Neither is a
confidence bound.

Partial-cell sensitivity reports station spans of at least **0%, 50% and 80%**
of the physical cell length, shortened at a way's end. Station span is not
uniform sampling or complete observation of the interval. All three bands are
retained; no band is chosen as primary or used to tune model fits.

## Spatial structure and revisits

Semivariograms use cell means from the same recording, traversal and way, with
at least three cells. Lag bins are `(0,10]`, `(10,20]`, `(20,40]`, `(40,80]`,
`(80,160]`, `(160,320]` and `(320,640]` metres along the way. Each bin reports
pair/traversal/road counts, half the mean squared residual difference with equal
traversal weights, and a separately labeled pair-weighted value. Different bins
can contain different roads and traversals.

Correlations use descriptively centered traversal values; that centering never
enters held-out fitting. A raw variogram cannot identify local-noise covariance:
rotating normals under one constant translation already create spatial
differences. The zero-local-noise fixture has residuals `[10, 8, 6, 0] m` and
increasing semivariances `22/3, 20, 50 m²`. Centering each traversal does not
remove this effect. Removing the known shared component makes them zero.
Measured persistence is therefore not an identified local-map noise process or
a measured decorrelation length.

Observed revisit differences compare each cell's first visit with later visits
starting at least 30 s after its end. Same-direction and opposite-direction
differences are separate; station mismatch is reported. Relative times from
different recordings never establish chronology.

The stricter predictive experiment uses the first **complete** traversal to
predict later, non-overlapping complete traversals within the same recording
and road. At least three shared cells are required. Zero, the first-pass mean,
and the first-pass value at the same cell are compared on identical shared
support. Test visits never update the predictor. Missing completeness or support
produces an explicit unsupported result. Lane placement, reference bias and
persistent map structure remain confounded.

## Three explanatory mean models

The models predict canonical residual `r` using mean normal `n` and direction
`d`:

| Model | Prediction |
|---|---|
| M0: zero | `0` |
| M1: relative translation | `n · b` |
| M2: translation and direction | `n · b + d × l` |

These predict **centerline residual means**. The native experimental factor
instead conditions on a finite-width corridor event. A repeatable lane-side
mean can lie inside that corridor; improved M2 prediction alone does not
establish a likelihood/calibration defect or justify a centerline correction.

Fits run separately per recording and on the pooled population. Pooling imposes
one relative translation despite possible recording-dependent reference bias.
Neither `b` nor `l` uniquely identifies map displacement or lane offset. Adding
the same displacement to map and reference biases leaves residuals unchanged;
an exact fixture retains this ambiguity. Direction-imbalanced populations can
also make the direction term behave mostly as an intercept.

Deterministic folds hold out one `(road_id, floor(station/100 m))` block,
including all repeated visits. Adjacent 100 m blocks on that way are excluded
from training. Fits require six cell visits, two training blocks and full column
rank, using a relative singular-value threshold of `1e-10`. Deficient fits are
reported without regularization. Parameters, conditioning and per-fold errors
remain visible.

Headline comparisons use the exact common supported held-out rows; individual
available-support scores have separate denominators. Empty common support
cannot become a successful comparison. The 100 m design is fixed, not a measured
decorrelation distance. Neighboring roads and whole-recording biases can remain
dependent, and blocking can introduce heading/direction extrapolation. The
rationale follows [Roberts et al., 2017, DOI 10.1111/ecog.02881](https://www.biom.uni-freiburg.de/mitarbeiter/dormann/roberts-et-al-2017-ecography.pdf/at_download/file);
our block size remains an experiment-specific choice.

## Reproduce and inspect

Use Python 3.11 or newer and the pinned [host dependencies](requirements.txt).
From the research repository root, create new destinations:

```sh
python3 -m venv .venv-residuals
.venv-residuals/bin/python -m pip install -r integration/current_fusion/residuals/requirements.txt
git clone --filter=blob:none --sparse https://github.com/yongkyuns/imu_gnss_fusion.git .cache/residual-upstream
git -C .cache/residual-upstream sparse-checkout set web/datasets
git -C .cache/residual-upstream checkout --detach 54c46be42e56a877b046d8de00d6f52f7c27682b
.venv-residuals/bin/python -m unittest discover -s integration/current_fusion/residuals/tests -v
.venv-residuals/bin/python integration/current_fusion/residuals/run.py \
  --datasets .cache/residual-upstream/web/datasets \
  --output runs/road-residuals-reproduction
.venv-residuals/bin/python integration/current_fusion/residuals/plot.py \
  --run runs/road-residuals-reproduction
```

An existing dataset directory may replace the clone if its bytes match the
pins. `--graph` accepts only the pinned graph bytes. Existing output directories
are refused. The dedicated [CI workflow](../../../.github/workflows/qualify-road-residuals.yml)
runs all tests, all four complete recordings and plotting, then retains artifacts
for 30 days. It does not require better residual predictions to pass.

## Qualification, artifacts and source layout

The runner checks input and graph hashes before and after processing, preserves
every row and timestamp in order, and checks that study Python/test files,
`inputs.json`, pinned requirements and the shared projection helper remain unchanged. Runtime
versions and source hashes accompany results. Success means complete verified
execution; model identifiability and support have separate statuses. Errors
after output creation write `failure.json` and remove a successful summary.

Artifacts include per-recording compressed row audits, primary and secondary
cell-visit archives, `summary.json`, and a size/SHA-256 manifest. The committed
[full summary](evidence/summary.json.gz) is losslessly compressed to keep Git
review focused on source changes; plotting accepts either representation.
Compression has a fixed timestamp. Plotting verifies retained artifacts and cell counts before
writing PNG/SVG figures and adding their hashes to the manifest. The overview
uses the most-observed way by cell-visit count, not a road selected for favorable
prediction error.

| Module | Responsibility |
|---|---|
| [geometry.py](geometry.py) | Canonical ways, exact projections, candidates and withholding |
| [residual_statistics.py](residual_statistics.py) | Traversals, cell weights, spatial differences and observed revisits |
| [models.py](models.py) | Guarded mean-model fits and complete-pass prediction |
| [run.py](run.py) | Pins, input accounting, both populations and artifacts |
| [plot.py](plot.py) | Verified descriptive figures |

Map data and derived geometry retain **© OpenStreetMap contributors**, under
[ODbL 1.0](https://www.openstreetmap.org/copyright). The
[map source record](../maps/README.md) documents attribution, snapshot timing and
unsupported attributes. The [result report](REPORT.md) makes the research
decision; this procedure introduces no production tuning.
