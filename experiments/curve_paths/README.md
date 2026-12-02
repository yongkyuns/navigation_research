# Opt-in curve path invariance

This experiment extends the existing planar path compiler across eligible curved
degree-2 continuations. It concatenates the supplied vertices without smoothing
the road and retains original source-edge coverage. The [executed report](REPORT.md)
explains the post-turn dropout that motivated it and the measured improvement.

The change is local to `experiments/planar_paths/adapter.py`: 36 added lines and
12 removed lines, including comments. It adds no filter state, history buffer,
worker, runtime dependency or new matcher. The evaluator, tests and plotting
script are separate research tooling.

## Use

With the original planar package and repository root on the Python path:

```python
from experiments.planar_paths.adapter import PlanarPathTracker

tracker = PlanarPathTracker(initial_filter, source_tile_store, join_curves=True)
```

The default remains `join_curves=False`. All 60 default-arm replays exactly match
the retained PR17 outputs, including conditional branch-state hashes and cells.
The original planar estimator and native integration are untouched.

Joining still requires explicit degree-2 connectivity, exact shared endpoints,
and equal road group, width and layer. Forks, merges, unknown successors, semantic
boundaries and cycle members remain separate. Every source vertex is retained
until the entire chain is concatenated; the existing exact forward-collinear
simplifier runs once on that chain. This order matters because floating-point
collinearity simplification is not associative across source partitions.

## Geometry contract

The opt-in mode accepts a resulting canonical polyline only when:

- Adjacent segment headings change by at most 30 degrees.
- The range of unwrapped segment headings is at most 90 degrees.

These fixed engineering limits apply to the whole resulting geometry, including
a single-edge path. An unsupported chain raises `ValueError`; moving a source
seam cannot hide a sharp corner or returning path from the checks. The angle
comparisons allow only a `1e-12` radian numerical margin.

The heading cone makes progress along a fixed axis monotonic, excluding a
self-crossing or returning leg within an eligible chain. **It does not prove
unique nearest-point projection.** For example, the center of a small-radius
sampled arc can have multiple equally near projections. Curvature relative to
road width and navigation uncertainty still limits the original nearest-segment
approximation. This is not general curved-road or junction qualification.

Exact partition invariance is claimed for the tested eligible acyclic degree-2
chains. Preserved, unjoined cycles remain outside that guarantee.

The existing [coverage and ownership contract](../planar_paths/README.md#coverage-and-ownership-contract)
continues to apply: conservative complete-path coverage, original source tile
ownership, sensor-updated branch suspension, bounded used-cell history and sticky
version/grid/origin invalidation. Changing map geometry or topology requires a
new source version.

## Reproduce

The replay and tests need the original planar dependencies:

```sh
python -m venv .venv
.venv/bin/python -m pip install -r routefusion_prototype/requirements-tested.txt

OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONPATH=.:routefusion_prototype \
  .venv/bin/python -m pytest -q -s routefusion_prototype/tests \
  benchmarks/map_matching/tests experiments/planar_paths/tests \
  experiments/curve_paths/tests tests

OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv/bin/python experiments/curve_paths/evaluate.py \
  --output runs/curve-path-check

.venv/bin/python scripts/verify_snapshot.py
```

Choose a new output directory; prior evidence is never overwritten. The evaluator
checks all six scenarios and seeds 100–109 in three arms: original PR17 behavior,
an explicit floating-point normalization control, and normalized geometry with
curve joining enabled. Ten additional curve-partition replays use seed 100.
The test suite also drives straight through the same fork across ten seeds as
an independent negative control.

The original synthetic arc ends at north `29.999999999999996`, while its next
edge starts at `30`. The experiment normalizes this **3.55e-15 m discrepancy in
both transformed arms**, with a fixture-only `1e-10 m` guard. The compiler itself
does not repair endpoints; a separate regression preserves even a one-ULP gap.
The original simulator file is unchanged.

To regenerate the figure, optionally install `matplotlib==3.11.2` and run:

```sh
.venv/bin/python experiments/curve_paths/plot.py \
  --evidence runs/curve-path-check --output runs/curve-path-check/turn_handoff.png
```

Keep geometry/association availability separate from physical accuracy. The
shifted-map failure and the original off-road delay remain in the evidence.
