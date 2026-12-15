# Executed reference-to-road residual study

**Research date: 15 December 2026 (America/Toronto).**

The next justified step is to qualify road membership and reference quality
before choosing a map-error covariance. This study finds useful conditional
mean structure, but also large association failures and unsupported transfer
between passes. A direction term improves held-out centerline-residual
prediction in all four recordings in the secondary nearest-agreement
population. That result does not identify lane width, map-noise variance or
navigation gain.

The [method and reproduction instructions](README.md),
[complete machine-readable results](evidence/summary.json.gz) and
[retained evidence manifest](evidence/manifest.json) preserve both favorable
and contrary findings. Values below are rounded from that summary; the
compressed JSON retains full precision.

## 1. All reference rows were audited

The study uses the four fixed public recordings listed in [inputs.json](inputs.json)
from `yongkyuns/imu_gnss_fusion` at commit
`54c46be42e56a877b046d8de00d6f52f7c27682b`. Each source archive and manifest has
a recorded path, Git blob ID and SHA-256. The road graph is the existing frozen
graph, following research base `361c2cf21564d4b6ad962dc3cf18f8c547e81034`.
Neither the map nor the reference was adapted to improve agreement.

Every reference row was analyzed once, including periods outside the earlier
outage windows. The five earlier benchmark arms were not duplicated. The first
table also defines the short names used below.

| Recording | All rows | Broad eligible | Secondary eligible | Secondary cell visits |
|---|---:|---:|---:|---:|
| Short loop 001: `urban-short-turn-loop-nominal-001` | 5,361 | 3,867 | 3,688 | 136 |
| Short loop 002: `urban-short-turn-loop-nominal-002` | 5,758 | 4,140 | 4,026 | 154 |
| Stop-go: `urban-stop-go-tight-turns-nominal-001` | 16,140 | 7,164 | 6,859 | 312 |
| Parking: `covered-parking-urban-drive-gnss-outage-001` | 61,833 | 43,121 | 36,554 | 1,562 |
| **Total** | **89,092** | **58,292** | **51,127** | **2,164** |

Required fields are finite and timestamps strictly increase. Median cadence
is 33 ms. Parking has three gaps over 0.5 s, lasting 0.528, 2.541 and 0.528 s;
the other recordings have none. These gaps break traversals. All positions lie
inside the map query extent, which establishes geographic coverage only.

The reference files lack qualified covariance, surveyed-road truth and
independent sensor provenance. Four files do not establish four independent
truth sources. The map postdates the recordings, and relative recording times
cannot establish chronology across files. The phone recording has no reference
file and is excluded. Covered-parking geometry, road elevations and actual lane
placement remain unverified.

## 2. Association determines the population

Signed residuals use the left normal of the original OSM-way orientation;
travel direction is a separate variable. Full-way station survives graph
splits and reverse-edge deduplication. Distinct projections on different parts
of the same way remain competitors. Physical cells are 10 m station intervals,
shared across travel directions. Each continuous visit contributes one mean
per cell, avoiding weighting the explanatory fits by recording cadence or dwell
time. Mean normals are not renormalized.

The primary broad policy was fixed: search original finite legs within 100 m,
require speed at least 3 m/s, a projection within the finite leg, legal course
agreement within 30 degrees and a distinct competitor at least 4 m farther
away. Every rejected row and its reasons remain in the evidence. When no
competitor is found within 100 m, its distance is only lower-bounded by 100 m.
An insufficient margin lower bound withholds the row; eight parking rows are
withheld for competitor censoring. Every reference row here has a physical
candidate within the search radius, without establishing correct membership.

This policy can replace nearby geometry with a remote heading-compatible road.
At 69.861 s in short loop 001, the physical nearest road is 0.952 m away with
62.20-degree heading disagreement; the selected road is 94.963 m away with
4.58-degree disagreement. At 47.454 s, a 2.453 m nearest projection lacks finite
longitudinal support, while the selected road is 85.107 m away. These are
association counterexamples, not evidence of enormous local map noise.

The **secondary nearest-distance-agreement population was added after the
short-loop-001 preflight exposed those replacements**. It retains an eligible
candidate only when its distance equals the physical minimum within `1e-7 m`,
including ties. Arbitrary nearest-road identity does not define this condition.
It removes 7,165 broad-eligible rows and breaks traversals at those exclusions.
The original primary results remain below. This secondary analysis changes the
observation population; it is neither predeclared independent validation nor
an improvement in navigation performance.

Even secondary agreement does not verify road truth: a parking cell-visit mean
remains **−67.081 m**. Distance sensitivities at 6, 20, 50 and 100 m retain the
same 100 m competitor search and vary only the final selected-distance limit.
The old supplied labels already selected through a 6 m gate; their selected
residuals cannot estimate an uncensored noise distribution. The new 6 m
sensitivity does not reproduce that older chain-based labeling procedure.

## 3. Mean-model evidence is conditional

Three models predict canonical residual means: M0 predicts zero; M1 predicts
`n · b`, a relative horizontal translation projected onto the normal; M2 adds
`d × l`, a signed direction term. Fits give equal weight to cell visits.
Spatial folds hold out every visit in one road's 100 m station block and
exclude adjacent blocks on that road from training. Training needs six rows,
two blocks and full column rank. Scores below use identical supported held-out
observations for all three models; every planned row has common support here.

### Broad primary population

| Recording | Common-support cell visits | Folds | M0 RMSE, m | M1 RMSE, m | M2 RMSE, m |
|---|---:|---:|---:|---:|---:|
| Short loop 001 | 154 | 28 | 21.817 | 22.574 | 22.843 |
| Short loop 002 | 163 | 18 | 9.457 | 9.672 | 9.652 |
| Stop-go | 324 | 45 | 9.237 | 9.046 | 8.876 |
| Parking | 1,809 | 207 | 21.285 | 21.047 | 20.961 |
| Pooled fit | 2,450 | 245 | 19.536 | 19.391 | 19.291 |

The fitted models worsen RMSE in both short loops. Pooled M2 reduces RMSE only
slightly and increases mean absolute error from 8.478 to 8.498 m. The broad
population therefore does not support a generally useful fitted correction.

### Secondary nearest-distance agreement

| Recording | Common-support cell visits | Folds | M0 RMSE, m | M1 RMSE, m | M2 RMSE, m |
|---|---:|---:|---:|---:|---:|
| Short loop 001 | 136 | 17 | 3.661 | 3.679 | 1.814 |
| Short loop 002 | 154 | 16 | 2.366 | 2.092 | 1.624 |
| Stop-go | 312 | 38 | 2.943 | 2.497 | 1.824 |
| Parking | 1,562 | 164 | 6.784 | 6.611 | 5.876 |
| Pooled fit | 2,164 | 191 | 5.976 | 5.794 | 5.066 |

M2 improves over both simpler models in all four secondary recordings. Pooled
mean absolute error falls from 3.378 to 2.468 m. This is evidence that direction
helps explain the selected conditional mean. It is not an identified lane
offset: short loop 001 has 135 positive-direction cell visits and only one
negative-direction visit, so its direction term largely acts as an intercept.

A shared translation of reference and map biases leaves their residuals
unchanged. Neither per-recording fits nor pooled fits remove that ambiguity;
pooling additionally imposes one relative translation despite possible
recording-specific reference bias. Neighboring roads and recording-wide errors
can remain dependent after blocking. A held-out score does not qualify the
reference or independently establish the physical cause of its fitted terms.

The native road factor is a **finite-width occupancy likelihood**, whereas
these models predict centerline-residual means. A repeatable lane-side mean may
already lie inside the corridor. Better M2 prediction alone does not establish
a defect in that likelihood, prove that a lane-bias state fixes confidence, or
resolve the earlier poor real-data ellipse calibration. Membership and
reference independence remain prerequisites for that interpretation.

![Secondary nearest-distance-agreement residuals, spatial structure and held-out model scores](evidence/residual-study.png)

## 4. Spatial structure does not identify local noise

The pooled secondary semivariogram measures half the squared difference between
cell means from the same traversal. Each contributing traversal has equal
weight within a bin:

| Station separation, m | Semivariance, m² | Cell pairs | Traversals | Roads |
|---|---:|---:|---:|---:|
| (0, 10] | 0.121 | 944 | 259 | 102 |
| (10, 20] | 0.299 | 1,420 | 259 | 102 |
| (20, 40] | 0.416 | 2,067 | 181 | 80 |
| (40, 80] | 0.920 | 2,663 | 100 | 50 |
| (80, 160] | 1.440 | 2,776 | 49 | 22 |
| (160, 320] | 1.791 | 2,034 | 18 | 8 |
| (320, 640] | 2.135 | 567 | 5 | 2 |

Longer separation changes both the measured difference and the population:
the last bin has only five traversals on two roads. Pair-weighted values are
retained separately and differ; the last bin is 0.748 m² under that weighting.
Traversal-centered correlation is 0.620 in the first bin and approximately
0.004 in the second, but neither value identifies a decorrelation distance.
Finite-traversal centering and changing road composition affect the curve.

A controlled counterexample makes the identification problem explicit. One
constant translation, rotating road normals and **zero local noise** produce
residuals `[10, 8, 6, 0] m` and increasing semivariances `22/3, 20, 50 m²`.
Removing the known shared component makes those differences zero. The observed
rise therefore cannot, by itself, calibrate independent cells or a correlated
local-map noise process. The 100 m holdout block is a declared test design,
not a measured correlation length.

## 5. Revisits do not justify copying a correction

Secondary observed revisits include 44 same-direction and 457 opposite-direction
pairings in parking, plus 31 opposite-direction pairings in stop-go. These compare
a cell's first visit with later visits starting at least 30 seconds after its
end. They include incomplete traversals and different positions within the same
cell, so they describe differences without establishing predictive transfer.

The stricter prediction requires two complete, non-overlapping traversals and
at least three shared cells. Completeness requires observations near both way
ends, with a length-aware tolerance; it does not establish road truth. There are
**no qualified same-direction complete revisits in the secondary population**.
The only supported prediction consists of 35 shared-cell observations across
five opposite-direction parking pairs:

| Predictor on those same 35 observations | RMSE |
|---|---:|
| Zero residual | **1.656 m** |
| First complete pass's mean residual | **7.071 m** |
| First complete pass's residual at the same cell | **7.080 m** |

Another parking pair has only two shared cells and remains unsupported. The
other three recordings provide no qualified complete-pass prediction. The
broad primary population is also unfavorable: copying the first-pass cell gives
78.705 m RMSE on nine same-direction predictions versus 4.077 m for zero, and
6.957 m on 221 opposite-direction predictions versus 2.230 m for zero.

This rejects unconditional transfer for these tested cases. It does not reject
every persistent-road model: direction changes, association and reference error
remain confounded, while the cleaner same-direction prediction is unsupported.

## 6. Partial-cell coverage changes the population

Retaining only visits spanning more of a cell can remove brief remote
associations, but it also changes roads, directions and sample support. The
pooled descriptive results retain all three declared span bands:

| Minimum station span | Broad cell visits | Broad residual RMSE | Secondary cell visits | Secondary residual RMSE |
|---|---:|---:|---:|---:|
| 0% | 2,450 | 19.536 m | 2,164 | 5.976 m |
| 50% | 1,943 | 12.459 m | 1,787 | 5.116 m |
| 80% | 1,772 | 12.122 m | 1,568 | 5.056 m |

The effect is not uniformly favorable. Secondary short loop 002 rises from
2.366 m to 2.494 m at 50% span. Broad short loop 001 drops from 21.817 m to
3.754 m, but its 113 remaining visits are all in one direction. No band is
selected as primary or used to retune model fits. Station span also does not
guarantee uniform coverage of the interval.

## 7. Qualification and next experiment

All four full recordings completed with verified input and source hashes, and
**81 tests passed**. Tests cover geometry against an independent scalar oracle,
orientation and segmentation, ambiguity and censoring, cell weighting,
traversal completeness, blocked fitting, rank failures and controlled
identification counterexamples. The execution used Python 3.12.16, NumPy 2.3.5
and SciPy 1.17.0. Retained compressed row and cell archives, fold details,
withholding counts, plots and their hashes make positive and contrary results
inspectable. Qualification establishes completion and checks; it does not
require a model to improve the score.

The next experiment should establish independent road membership and explicitly
label off-map or unsupported periods, then qualify reference quality and
repeated passes in both directions. That would allow bounded association
alternatives and a directional or persistent-road component to be tested
without attributing all residual structure to map error. Their effect should
first be checked in the controlled finite-corridor lab and then in the fixed
native outage cases.

The present evidence supports those hypotheses for further testing. It supplies
neither an identified covariance scale nor a demonstrated navigation gain.
Production road widths, covariance parameters and filter behavior remain
unchanged.
