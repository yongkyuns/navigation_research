# Planar path invariance: executed validation

**The experimental adapter removes the measured straight-road segmentation
sensitivity.** All 54 alternative split comparisons produced exactly matching
navigation outputs, covariance, route weights, branch histories and factor-cell
ownership. All 60 original scenario/seed pairs retained bit-identical map-free
states and covariances, with no increased wrong-road or off-road latch count in
any case.

Parallel-bias mean per-run position RMSE improved from **5.816173 m to
4.372571 m**, a **24.82% reduction**. This reproduces the earlier controlled
merging diagnostic with a general straight-chain compiler, original source
ownership, conservative coverage checks and explicit outage recovery.

The result is a planar representation fix. It does not establish reliable
absolute anchoring on an inaccurate map, resolve indistinguishable roads, or
qualify the native INS/GNSS implementation.

## Implementation and comparison

The preserved reference is commit
`17d7eded1f13cd0a943a009f6cc164321a3afaf7`. This follow-up builds on the matcher
benchmark commit `bb58961526130e996ebc7b171665ae1d24fe150f`.

The [adapter](adapter.py) compiles explicit, exactly forward-collinear,
degree-2 continuations with equal road group, width and layer. The canonical
geometry determines the path ID and along-path cell coordinates. A source-edge
split therefore no longer creates an artificial finite-edge factor, heading
exemption, cell reset or branch transition. Actual junctions and semantic or
geometric boundaries remain.

The original filter equations, noise parameters, branch cap, pruning policy and
latch gates are inherited without modification. The separate tracker wrapper
adds source-coverage checks and preserves conditional branch state and cell
ownership through coverage-only outages. A version/grid/origin change invalidates
the instance permanently. The [usage and coverage contract](README.md) describes
these choices and their limits.

Neither `routefusion_prototype/` nor `integration/imu_gnss/` changed. This experiment
does not change the default planar output, native output or published reference
files. No external matcher was rerun for this change.

## All six synthetic scenarios

Each value is the arithmetic mean of the ten per-run position RMSEs, using the
existing seeds 100–109. Every run lasts 120 seconds with 5 Hz IMU predictions and
1 Hz map/PVT epochs. These are the existing regression cases, not newly collected
field data or a new unseen evaluation set.

| Scenario | Independent raw filter | Original tracker | Path adapter |
|---|---:|---:|---:|
| Parallel-road GNSS bias | 17.698824 m | 5.816173 m | **4.372571 m** |
| Turn with GNSS outage | 8.858501 m | 2.297059 m | 2.297059 m |
| Departure from mapped road | 3.840119 m | 3.752165 m | 3.752165 m |
| Indistinguishable parallel roads | 13.053822 m | 13.053822 m | 13.053822 m |
| Map displaced by 6 m | 2.115105 m | 4.013458 m | **3.890705 m** |
| Missing map tiles | 2.115105 m | 1.986426 m | **1.788395 m** |

Sources: [aggregate scores](evidence/summary.json) and
[all per-case metrics](evidence/per-case-metrics.json).

The parallel-bias improvement accompanies latch availability of **95.33% →
98.33%**. The largest change in map-induced position correction between adjacent
1 Hz outputs falls from **21.786626 m to 5.462323 m**, taking the maximum over all
ten runs. This measures the change in `output - fallback`, so vehicle motion is
not counted as a correction jump. The summary JSON also contains a different
statistic—the mean of each run's maximum—which is **19.727649 → 4.007175 m**.

The turn/outage, off-road departure and symmetric-parallel cases have unchanged
per-run position RMSEs. Symmetric parallel roads remain ambiguous throughout;
the adapter does not manufacture a road choice. Wrong-road latched epochs total
zero in both arms across the suite. The existing off-road rejection delay
remains **three latched off-road epochs per run**, at seconds 41–43, in both arms.
It is not fixed by canonical paths.

### Coverage recovery is a separate behavior change

In `missing_tiles`, both arms publish raw fallback during seconds 45–70. The
original tracker clears its branches; the adapter suspends map factors while
retaining sensor-updated branch state and used-cell ownership. After restoration,
ordinary latch dwell applies. For seed 100, the adapter relatches at second 73;
the original remains ambiguous for the rest of that run.

Mean latch availability, measured only on mapped epochs with available tiles,
changes from **44.89% to 95.74%**. This recovery result combines canonical paths
with branch preservation; it should not be attributed solely to removing a
straight split.

The transition back to raw fallback is not automatically smoother: the largest
correction change in the missing-tiles scenario increases from **3.003912 m to
5.458838 m** across the ten runs. More persistent aiding makes the raw/aided
transition more visible. No output smoothing or threshold tuning was added to
hide that tradeoff.

### Geometry bias remains unresolved

With the 6 m map displacement, **3.890705 m** RMSE is still worse than the
independent raw filter's **2.115105 m**. Canonical paths remove a representation
artifact; they do not make a biased road centerline an accurate physical anchor.
The modest mean improvement in this case is not evidence of solved map error,
and individual-run improvements are not guaranteed.

## Exact partition-invariance checks

For seed 100 in each of the six scenarios, the evaluator independently rebuilt
the original straight main/parallel chains as an unsplit reference and as:

- A single split at 28, 255, 256, 257, 511, 512, 513 or 900 m.
- A chain with all eight splits together.

This yields **54 comparisons** against the unsplit representation. All pass with
**exact equality**, not a numerical tolerance. Six additional comparisons verify
that the original partition also matches the unsplit reference. Source IDs are
deliberately different; original real turn/fork/curve geometry remains intact.
All 56 loaded tiles and per-tile road-group coverage are preserved.

The compared output hash covers position, covariance, latch status, group
weights, mixture diagnostics, pruning mass, branch counts, canonical IDs, branch
histories, used-cell histories and hashes of full conditional branch states and
covariances. Canonical graph hashes are checked separately. Detailed results are
in [invariance-checks.json](evidence/invariance-checks.json).

The paired suite performs **43,200 full raw-state/covariance byte comparisons**;
the partition runs perform another **43,200**, totaling **86,400 event-level
checks**. Each compared replay also checks the initial raw state and the input,
truth, timestamp and loaded-mask hashes. The original simulator generates inputs;
the adapter receives no evaluation truth. Source arrays and loaded masks are
checked for unintended mutation.

## Focused correctness tests

**65 tests pass:** 24 original algorithm tests, 11 earlier segmentation-probe
tests, 24 new adapter tests and six publication/provenance tests. The
[test log](evidence/tests.log) records the combined invocation.

The new tests exercise actual forks and merges; bends, gaps, reversals and
semantic changes; unknown successors and directed cycles; duplicate canonical
identity rejection; missing source ownership despite another tile still owning
the edge; and missing plausible alternatives.

Ownership tests cross a source split at 28 m while moving from 25 to 29 m inside
the same 8 m cell, perform two loss/restoration cycles in a used cell, and compare
the resulting branch state and covariance with an identical sensor-only
control. A separate test injects coverage loss after an expanded child already
received a factor and verifies that its partial correction is discarded. Version,
grid and origin invalidation remain sticky after an observed change-and-restore.
Duplicate epochs are rejected before sensor mutation.

The independent snapshot verifier also passes, including the original source,
numerical records, report and published archive checks. The original byte checks
were not relaxed.

## Retained evidence and reproduction

Run the commands in [README.md](README.md#reproduce) to reproduce the experiment
into a new output directory. The captured environment is Linux x86-64 with
Python 3.12.16, NumPy 2.3.5, SciPy 1.17.0 and pytest 9.0.2. Numerical-library
thread counts were set to one.

[executed-data.tar.gz](evidence/executed-data.tar.gz) contains all 60 paired-case
traces, all six partition-comparison trace bundles, metrics, checks and an internal
`SHA256SUMS.json`. The traces retain map-epoch output covariance, per-event raw
state hashes, conditional branch state hashes, exact used cells, source geometry,
ownership mappings and evaluation truth. The evaluator checks actual raw bytes
during execution; retained hashes permit compact audit and replay comparison.

[execution-manifest.json](evidence/execution-manifest.json) records source and
archive hashes, environment, exact commands and preservation checks. The adapter
and evaluator files were checked unchanged throughout execution. Host test
runtime is execution metadata, not a firmware latency claim.

## Remaining limits

Coverage is conservative over the whole canonical path footprint. One remote
missing tile can suspend a long path; local streaming support remains future
work. The source graph must be a fixed snapshot with version changes for geometry
or topology edits. Exact collinearity deliberately does not smooth nearly
collinear geometry. Distinct topology with identical geometry/semantics is
rejected instead of silently merged.

The original bounded per-branch cell history remains in force; this is not an
unbounded lifetime factor ledger. Previously pruned alternatives are not
rediscovered during normal tracking. Route weights remain conditional research
quantities, not calibrated integrity probabilities.

The next association experiment can now be evaluated without this straight-split
confound. A bounded persistent association reference and a separate treatment of
map geometry error still need their own controlled evaluation before any native
estimator change.
