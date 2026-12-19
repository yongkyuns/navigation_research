# Next: make equivalent road segmentation consistent

The controlled diagnostic reproduces a temporary loss of latch at an arbitrary
straight-road split. Removing that split improves the parallel-bias result from
5.816 m to 4.373 m without changing sensors or physical geometry. This is a concrete
implementation target. It does not repair a displaced map.

## Current deliverable

`probe_segmentation.py` and its regressions preserve the historical tracker and
restrict the transformation to two known complete, static synthetic maps. They
verify the same physical geometry, width, layer, direction, origin, 56 loaded tiles
and road-group coverage. Full map-free states and covariances are bit-identical.
Tests reject forks, gaps, bends/reversals, semantic changes and missing coverage.
This is an isolated diagnostic, not a runtime canonicalizer or production fix.

## Smallest next implementation

Use a separate experimental planar path adapter, retaining source-edge ownership.
Join only explicit, forward-collinear, degree-2 continuations with identical
route group, width and layer. A true junction, semantic boundary, cycle or unknown
continuation remains a boundary. No nearest-road link is invented.

The adapter must preserve the source edges' coverage requirements. A long merged
edge alone is insufficient: `TileStore.available()` can consider an edge available
when only one of its tiles is loaded. Removing a missing-successor boundary could
otherwise manufacture map support. Every used path section must remain backed by
available source geometry, with explicit invalidation on coverage/version changes.

Reuse the ideas in native `PathIndex` and `CausalSupport`, not their output blindly.
`PathIndex` permits bends up to 60 degrees and ignores route-group changes; later
native support checks enforce coverage. The planar tracker has different gates.

## Acceptance gates

1. Split the same straight road at several positions, including around tile seams.
   Navigation outputs, covariance, cell ownership and latch decisions should be
   invariant within a documented numerical tolerance.
2. Preserve distinct behavior at real forks, merges, width/layer/group changes,
   bends, dead ends and reversed links. No new map information is introduced.
3. Remove required source tiles before and after a join. Availability must fall
   back at least as conservatively as the original source graph; restored geometry
   must not reuse earlier cells as fresh independent measurements.
4. Replay all six synthetic scenarios across the same ten seeds. Preserve the
   independent map-free state exactly. Do not worsen wrong-road/offroad acceptance
   or change the pruning/latch thresholds to obtain the segmentation improvement.
5. Keep the native estimator and published default output unchanged. Evaluate any
   native adaptation separately after the planar invariance mechanism is proven.

After this gate, investigate a bounded persistent association reference informed
by OSRM's causal-history result. Keep search support separate from map-factor
uncertainty. Geometry bias, reference independence and factor information remain
separate research questions; more associations alone did not fix the native stresses.
