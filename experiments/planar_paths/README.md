# Experimental planar path invariance

This adapter removes arbitrary straight-road splits from the planar tracker's
geometry, branch transitions and spatial map-factor cells. It addresses the
representation sensitivity isolated in the [matcher benchmark](../../benchmarks/map_matching/REPORT.md).
The [executed results](REPORT.md) compare it with the unchanged research tracker.

The implementation is deliberately separate from `routefusion_prototype/` and
`integration/imu_gnss/`. It does not change either default estimator or the
preserved reference results.

The straight-only policy remains the default. The separate
[opt-in curve extension](../curve_paths/README.md) concatenates eligible curved
degree-2 chains and retains exact comparisons against this experiment's evidence.

## What changes

`PathMap` compiles explicit straight degree-2 continuations into canonical paths.
It requires equal road group, half-width and layer, exact shared endpoints, and
exact forward collinearity. It removes redundant collinear vertices and derives
path IDs from the resulting geometry and semantics, so source names and straight
split positions do not change path coordinates or cell identity.

Forks, merges, bends, gaps, direction reversals, semantic changes, dead ends and
unknown successors remain boundaries. Members of directed cycles remain
unjoined. There is no proximity-based connection. Distinct unconnected paths
with identical geometry and semantics are rejected explicitly because a
geometry-based ID cannot distinguish their ownership safely.

`PlanarPathTracker` inherits the original `RouteTracker`; it does not copy the
filter or change factor noise, branch limits, pruning policy or latch thresholds.
It adds coverage checks and retains the existing conditional branches during
coverage outages. Retained branches continue to receive IMU, NHC and original
PVT updates once. The published output is the independent map-free filter while
coverage is unavailable. After restoration, the same conditional states and
used-cell histories resume, and the ordinary latch dwell starts again. A partly
processed pool from a failed map epoch is discarded.

This avoids attaching remembered map cells to fresh raw clones: retaining the
conditioned state and its factor ownership together matters.

## Coverage and ownership contract

`source_edges[path_id]` retains the ordered original edge IDs, and
`source_to_path[edge_id]` provides the inverse mapping. The adapter reads the
source store's live loaded-tile set, including replacement of that set.

Availability is intentionally conservative: every tile in a canonical path's
bounding footprint must be loaded, and every source edge must still own every
tile required by the original `TileStore.add` indexing. A remote missing tile can
therefore suspend the entire path before the vehicle approaches the gap. This
is suitable for this experiment's small map snapshots; it is not a streaming
tile-cache design or a claim about production map availability.

Candidate search includes the known geometry of unavailable alternatives. A
missing parallel road therefore suspends the candidate set instead of creating
confidence in the remaining road. Missing support yields `MAP_UNAVAILABLE`, not
negative geometry evidence or `OFF_MAP`.
Previously pruned roads are not rediscovered during ordinary tracking; the
candidate and retained-hypothesis checks preserve the original search policy.

Geometry and topology are a fixed source snapshot. **Change the source version
when changing either.** An observed version, tile-grid or origin change
permanently invalidates the adapter and clears its branches; changing back does
not revive them. Construct a new tracker explicitly for a new map snapshot.
An unobserved change-and-restore between calls cannot be detected.

The existing bounded factor-memory contract is retained: each branch remembers
at most `TrackerConfig.max_event_memory` cells (256 by default). Coverage-only
suspension preserves that history. This experiment does not add an unbounded
session ledger or change the original geometry-rejection/reseeding behavior.

## Use

From the repository root, with the original package on the Python path:

```python
from experiments.planar_paths.adapter import PlanarPathTracker

tracker = PlanarPathTracker(initial_filter, source_tile_store)
tracker.predict(accel_body, gyro_z, dt)
estimate = tracker.step(timestamp, original_receiver_pvt)
```

The navigation filter, tile store, IMU convention and PVT objects are the same
ones used by the original prototype. The tracker owns the supplied initial
filter, as the original tracker does. Supply each sensor event once; do not
feed a map-corrected position back as receiver PVT.

## Reproduce

The experiment needs only the original planar dependencies:

```sh
python -m venv .venv
.venv/bin/python -m pip install -r routefusion_prototype/requirements-tested.txt

OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONPATH=.:routefusion_prototype \
  .venv/bin/python -m pytest -q experiments/planar_paths/tests \
  routefusion_prototype/tests benchmarks/map_matching/tests tests

OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONPATH=.:routefusion_prototype \
  .venv/bin/python -m experiments.planar_paths.evaluate \
  --output runs/planar-path-invariance

.venv/bin/python scripts/verify_snapshot.py
```

The evaluator refuses to overwrite its output directory. Its default replay
uses all six scenarios and seeds 100–109, followed by seed-100 comparisons of
equivalent road partitions. The evidence includes full-state/covariance hashes,
sensor-stream hashes, per-case metrics and compressed map-epoch traces.
Test runtime is recorded as execution metadata; replay timing is excluded from
the deterministic metrics. Neither is an embedded performance qualification.
No external routing engine or native Rust build is needed.

## Scope

This is an experimental representation fix for the planar prototype. It does
not estimate map geometry bias, resolve indistinguishable parallel roads,
calibrate route confidence or establish surveyed absolute accuracy. It has not
been ported to the native estimator or validated on field recordings.
