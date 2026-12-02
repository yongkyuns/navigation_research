# Curve-to-straight handoff: executed validation

**The opt-in curve extension removes 39 unnecessary post-turn fallback epochs
across the ten existing turn/outage runs.** Correct latches increase from
1,074/1,200 to **1,113/1,200 epochs**, or **89.50% to 92.75%**. Mean per-run
position RMSE improves from **2.297059 m to 2.200720 m** (4.19%). All five other
scenario families retain exactly identical full-output hashes.

The actual fork ambiguity remains. No extra history buffer or association model
was needed for the measured late gap. This is a representation correction in the
experimental compiler, with the original estimator and latch gates retained.

## Why this was the next experiment

After PR17, every parallel-bias run already latches the correct main road from
second 3 onward. Its remaining coordinate error is not a loss of association
history. The turn/outage trace contains two different episodes:

1. Near the real fork, main/east alternatives compete. The tracker abstains.
2. After the turn resolves, the curve ends at a degree-2 boundary and the north
   section begins. All retained road-group weight is on `main`, but branch
   pruning resets the latch, followed by the ordinary three-epoch dwell.

Across the ten original turn runs, the 126 non-latched epochs divide as follows:

| Cause | PR17 default | Curve option |
|---|---:|---:|
| Initial dwell | 20 | 20 |
| Genuine group-weight/odds ambiguity near the fork | 47 | 47 |
| Normal dwell after the fork resolves | 20 | 20 |
| Late pruning rejection with eligible main-road weight | 19 | **0** |
| Dwell following that late rejection | 20 | **0** |

In seed 100, the late discarded mass reaches 0.142183 at second 44 and 0.063796
at second 45, exceeding the existing 0.05 gate. The main-road weight stays
essentially one. Latch resumes at second 48. The curve option stays latched from
second 43 through this handoff. Seed 101 previously resumes at 47; the other
nine resume at 48.

![Pruning and publication at the actual fork and the artificial handoff](evidence/turn_handoff.png)

The old bank retains three curve branches and three north branches near the
handoff. Repeated transition expansion creates north alternatives with different
conditional states and cell histories; the three-per-edge cap discards some of
their mass. They cannot simply be fused as independent measurements or treated
as interchangeable filter states.

Joining also removes the artificial finite-edge extent, changes heading-factor
eligibility near the old endpoint and makes cell progress cumulative. The result
therefore demonstrates representation sensitivity; it is not a pure pruning-only
ablation.

## Change and controls

The [implementation](../planar_paths/adapter.py) adds `join_curves=True` to the
existing `PathMap` and `PlanarPathTracker`. It concatenates eligible explicitly
connected degree-2 polylines, preserves their vertices, and simplifies the full
chain once. The default remains false. Full-chain geometry checks reject sharp
or returning shapes under the bounded [geometry contract](README.md#geometry-contract).

Original source ownership, conservative coverage checks, branch suspension,
version invalidation and used-cell memory remain with their existing owners.
Filter state dimensions, measurement strengths, branch limits, pruning rules and
latch thresholds are unchanged. No coordinate smoothing is applied.

Each of the 60 existing cases is replayed in three arms:

| Arm | Geometry | Compiler policy |
|---|---|---|
| Original | Unmodified simulator geometry | PR17 default |
| Normalization control | One fixture endpoint normalized at floating-point scale | PR17 default |
| Joined | Exactly the same source geometry as the normalization control | Opt-in curve concatenation |

The sampled arc ends at `[330, 29.999999999999996]`, while north starts at
`[330, 30]`. Normalizing that 3.552713678800501e-15 m discrepancy is confined to
the experiment fixture. A `1e-10 m` fixture guard is not a general gap-repair rule;
the compiler still requires exact endpoints and preserves a one-ULP gap in its
regression test. Both transformed arms receive identical normalized source
geometry and retain all 56 loaded tiles and per-tile road-group coverage.

**Normalization alone leaves published position, covariance, status and route
group exactly unchanged in all 60 cases.** Internal diagnostics are not all
bit-identical in the ten turn controls: their largest mixture-position element
difference is 2.27e-13 m, mixture-covariance difference 5.68e-14 m², route-weight
difference 3.33e-16 and pruned-mass difference 1.11e-15. Ninety retained conditional
branch-state hash instances differ; hashes establish the difference but do not
quantify its magnitude. These details are retained rather than calling the whole
normalization control bit-identical. See the [normalization audit](evidence/normalization-audit.json).

## Position and association results

Values below are arithmetic means of per-run position RMSE over seeds 100–109.
These are existing synthetic regression scenarios, not newly collected field
data or an unseen evaluation set.

| Scenario | PR17 default | Normalization control | Curve option |
|---|---:|---:|---:|
| Parallel-road bias | 4.372571 m | 4.372571 m | 4.372571 m |
| Turn with GNSS outage | 2.297059 m | 2.297059 m | **2.200720 m** |
| Off-road departure | 3.752165 m | 3.752165 m | 3.752165 m |
| Symmetric parallel roads | 13.053822 m | 13.053822 m | 13.053822 m |
| Displaced map | 3.890705 m | 3.890705 m | 3.890705 m |
| Missing tiles | 1.788395 m | 1.788395 m | 1.788395 m |

Sources: [summary](evidence/summary.json) and
[per-case metrics and timing-window diagnostics](evidence/per-case-metrics.json).

Every turn seed improves in RMSE. All 47 genuine group-ambiguity epochs and all
20 post-fork dwell epochs remain. In the late window at seconds 44–47, correct
latches rise from **1/40 to 40/40** across seeds. Wrong-road latch counts remain
zero. No original case increases its off-road latch count; the existing
three-epoch off-road delay remains in the separate departure scenario.

This change does not make every correction transition smaller. In turn/outage,
the mean of each run's largest correction change is 10.444352 → 10.445961 m;
the overall maximum is 27.848934 → 27.848936 m. The metric is the adjacent-epoch
change in `output - raw fallback`, excluding normal vehicle displacement.

### Straight-through negative control

A separate ten-seed test drives straight east through the same fork, preserving
the outage, GNSS bias schedule, noise and RNG progression. Both arms use the same
normalized map. It explicitly rejects any newly wrong-latched epoch, rather than
only checking an aggregate count, and rejects increased `OFF_MAP` statuses.

Both arms have **1,089 correct latches out of 1,200 epochs**, zero wrong latches
and zero `OFF_MAP` statuses. Per-seed RMSEs are identical; the mean is
**8.923197 m** in both arms. There is no off-road motion in this control, so its
zero off-road latch count is not an off-road detection result. The retained
[straight-exit metrics](evidence/straight-exit-metrics.json) and
[test log](evidence/tests.log) record the comparison.

## Verification

The main evaluator completes 180 three-arm replays and ten additional curve
representations. It performs **93,600 direct full raw-state/covariance byte
comparisons** after every IMU prediction and map epoch. Initial states and input,
truth, timestamp and coverage hashes match. No evaluation truth reaches the
tracker. The straight-exit regression adds another **7,200** raw-state checks.

All **60 default-arm outputs exactly match the retained PR17 evidence**, including
canonical graph, input/truth, raw-event and conditional branch-state hashes. All
50 non-turn cases also have identical full-output hashes under the curve option.

All **ten curve representation comparisons pass exact equality** of compiled
geometry/IDs, positions, covariance, route weights, conditional branch-state
hashes, histories and used cells. They use turn/outage seed 100: one unsplit
representation; splits at original curve vertices 1, 5, 10, 15 and 20; north
coordinates 60, 256 and 512 m; and all eight splits together. Curve vertices are
copied, not resampled. Details are in [invariance-checks.json](evidence/invariance-checks.json).

**97 tests pass:** the previous 65 plus 22 curve tests and ten straight-exit
controls. New tests include partition-independent sharp/return/crossing rejection,
source ownership loss, coverage suspension, version/grid/origin invalidation,
floating-point default compatibility and single-pass canonicalization. The
original snapshot verifier passes without relaxing its byte checks.

## Evidence and limits

The baseline is PR17 commit `6147774e43c8fd799b07b94454e1434e4e726d21`.
The original planar sources remain pinned to
`17d7eded1f13cd0a943a009f6cc164321a3afaf7`. Native integration, prior benchmark
code/evidence and published reference files are unchanged.

[executed-data.tar.gz](evidence/executed-data.tar.gz) retains all three-arm
traces, partition traces, exact cell histories, source ownership, hashes and
internal checksums. [execution-manifest.json](evidence/execution-manifest.json)
records source/environment hashes, commands, archive readback and preservation
checks. The replay uses the pinned original Python dependencies; the figure uses
Matplotlib. See [reproduction instructions](README.md#reproduce).

The opt-in 30-degree corner and 90-degree heading-range limits are engineering
eligibility restrictions, not a sensor or map-error calibration. They exclude
self-crossings and returning legs within an eligible chain, but do not prove
unique nearest-point projection or validate tight curvature relative to road
width and uncertainty. Cycles remain unjoined and outside the acyclic-chain
invariance guarantee. Whole-path tile coverage remains conservative.

Map geometry bias is still unresolved: the displaced-map RMSE remains 3.890705 m
versus 2.115105 m for the independent raw filter. Symmetric road ambiguity and
the original off-road delay remain. These results support the bounded compiler
extension; they do not qualify arbitrary junction geometry, native feedback,
embedded memory/latency or surveyed absolute accuracy.
