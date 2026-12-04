# Map uncertainty and source attribution

## Decision

**Increasing map uncertainty reduces the displaced-map failure, but is not a
general navigation improvement.** The existing planar filter already contains
a persistent map-error state. Its physical position, GNSS bias and map offset
can explain the same disagreement in different ways. Their priors determine
how strongly each explanation is favored.

On the retained ten-seed displaced-map scenario, changing map standard deviation
from 3 to 6 m reduces mean per-run position RMSE from **3.890705 to 2.357163 m**.
The independent raw filter remains better at **2.115105 m**. The same change
worsens the receiver-bias and turn/outage cases. At 12 m, the straight-road
cases publish raw output because association remains ambiguous, not because the
map/GNSS disagreement has been correctly diagnosed.

This study therefore **does not change the default prior, strengthen native map
feedback, or add an automatic map-versus-GNSS fault classifier**. It supplies
controlled evidence for a source-quality/calibration decision before such a
change. All code is separate offline research tooling.

## Existing mechanism and scope

The base is PR #18, `c12edd7b46d938b89641eb7a3ae676829d2a88f9`, following the
straight and curved representation fixes. The original 14-state planar model
contains physical position `p`, colored receiver position bias `g`, and persistent
map translation `m`. Its key observation relationships are

```
GNSS position:       z = p + g + receiver noise
Road cross-track:    n' (p - m - road_point) lies within the road corridor
```

Map translation has zero process noise and retains its full covariance and
cross-covariance. The GNSS bias has an 80 s mean-reversion time constant and
15 m stationary and initial standard deviation. The historical map prior is 3 m per
axis. Those are simulator/model assumptions, not measured M9 or OSM calibration.
The new experiment changes only a newly seeded alternative branch's map prior
to 3, 6 or 12 m. It does not repeatedly inflate factor noise, reset a conditioned
map state, change the road width, or alter latch/pruning thresholds.

The source map shifted north by +6 m has **true model map error −6 m**, because
the estimator projects `p-m`. A positive geometric map displacement and the
model's map-error state have opposite signs.

The original planar sources, native 3-D integration, previous evidence and
published viewers remain unchanged. The map-free filter receives the original
sensor observations and remains independent of every map-conditioned branch.

## Retained scenarios

Values are arithmetic means of the ten per-run position RMSEs at seeds 100–109,
over all 120 output epochs, including raw fallback. They are not errors measured
only when map aiding succeeds.

| Scenario | Independent raw | Map σ = 3 m | Map σ = 6 m | Map σ = 12 m |
|---|---:|---:|---:|---:|
| Persistent GNSS bias | 17.698824 m | 4.372571 m | 4.614769 m | 17.698824 m |
| Turn with GNSS outage | 8.858501 m | 2.200720 m | 2.481922 m | 2.802399 m |
| Off-road departure | 3.840119 m | 3.752165 m | 3.784319 m | 3.840119 m |
| Symmetric parallel roads | 13.053822 m | 13.053822 m | 13.053822 m | 13.053822 m |
| Map displaced north by 6 m | 2.115105 m | 3.890705 m | 2.357163 m | 2.115105 m |
| Missing tiles | 2.115105 m | 1.788395 m | 1.947365 m | 2.115105 m |

![Position-error and association tradeoff across fixed map priors](evidence/map_prior_tradeoff.png)

The 6 m prior reduces displaced-map RMSE by 39.42%, while receiver-bias RMSE
increases by 5.54% and turn/outage RMSE by 12.78%. These are different physical
stress cases: the older receiver-bias scenario also contains a velocity bias.
The matched controls below isolate position-only faults.

Association availability explains the 12 m straight-road results:

| Scenario | Latched epochs, 3 m | Latched epochs, 6 m | Latched epochs, 12 m |
|---|---:|---:|---:|
| Persistent GNSS bias | 1,180 / 1,200 | 1,180 / 1,200 | 0 / 1,200 |
| Displaced map | 1,180 / 1,200 | 1,180 / 1,200 | 0 / 1,200 |
| Turn/outage | 1,113 / 1,200 | 1,110 / 1,200 | 777 / 1,200 |

No wrong-road latched epoch occurs in these six retained scenarios under any
prior. The original off-road departure still produces **30 off-road latched
epochs** at both 3 and 6 m: three per run. The 12 m arm has none because it does
not latch this route. Symmetric parallel roads remain ambiguous throughout.
Neither abstention result should be described as improved off-road detection.

## Matched signed-error experiment

The [fixed plan](PLAN.md) declares seven signed map/GNSS position-offset pairs,
three map priors and fresh seeds 300–309. Each seed is run with continuous GNSS
and, separately, an outage from seconds 45 through 75 inclusive. The source
simulator emits 5 Hz IMU predictions and 1 Hz map/PVT epochs. Offsets are present
from the start, and the initial estimate is copied without moving it toward a
preferred error explanation.

Within a seed and schedule, all cases retain the same initial state, IMU,
receiver velocity, covariance, timestamp and noise realization. Only the declared
GNSS position and map translations change. Continuous and outage schedules
consume the original simulator's RNG differently and are distinct paired sets.
There is no extra GNSS velocity bias in these controls.

With continuous GNSS, the mean per-run RMSEs are:

| Map north shift | GNSS north bias | Raw | Map σ = 3 m | Map σ = 6 m |
|---|---|---:|---:|---:|
| 0 m | 0 m | 2.491201 m | 1.905358 m | 1.994365 m |
| +6 m | 0 m | 2.491201 m | 3.897557 m | 2.275674 m |
| −6 m | 0 m | 2.491201 m | 4.111898 m | 2.750462 m |
| 0 m | +6 m | 3.408490 m | 1.892781 m | 1.961593 m |
| 0 m | −6 m | 3.729704 m | 1.945566 m | 2.084244 m |
| +6 m | +6 m | 3.408490 m | 4.087542 m | 2.468782 m |
| +6 m | −6 m | 3.729704 m | 3.711512 m | 2.123891 m |

The 3 m arm has 1,180/1,200 latched epochs in every row. The 6 m arm does too,
except for the **−6 m map shift**, which has only **823/1,200**. Its three
zero-latch runs publish raw output; all seven runs with some aiding have worse
RMSE than raw. Even the +6 m shift, where the 6 m prior improves the average,
has **three of ten runs worse than raw** (maximum increase 0.478284 m).

The signed cases are not mirrored road networks: the additional road is always
26 m north of the main road. Translating the map by +6 m places the roads at
+6/+32 m; translating by −6 m places them at −6/+20 m. The alternate road is
closer to the raw trajectory in the latter case. This exposes interaction
between map uncertainty and the topology around the vehicle; it does not prove
a numerical preference for a particular sign. The three fully ambiguous runs
never reach the unchanged 0.97 group-weight gate. No wrong road is published.

With the common outage, all-epoch RMSEs are:

| Map north shift | GNSS north bias | Raw | Map σ = 3 m | Map σ = 6 m |
|---|---|---:|---:|---:|
| 0 m | 0 m | 3.560105 m | 2.821721 m | 2.899252 m |
| +6 m | 0 m | 3.560105 m | 4.399927 m | 3.050855 m |
| −6 m | 0 m | 3.560105 m | 4.690600 m | 3.681583 m |
| 0 m | +6 m | 4.229269 m | 2.826002 m | 2.882647 m |
| 0 m | −6 m | 4.574888 m | 2.824006 m | 2.942835 m |
| +6 m | +6 m | 4.229269 m | 4.574489 m | 3.205407 m |
| +6 m | −6 m | 4.574888 m | 4.221776 m | 2.921594 m |

The same association totals hold. During the **45–75 s outage window alone**,
the +6 m map / clean-GNSS case has 4.837876 m raw RMSE, versus 5.331709 m at
σ=3 m and 4.112343 m at σ=6 m. For the −6 m map, the corresponding aided errors
are 5.441243 and 4.613229 m. Its 6 m full-run error is still worse than raw; a
favorable outage-only average does not erase the other windows.

**Every matched case at σ=12 m has zero latched epochs and published position
and covariance identical to raw.** These 140 replays therefore offer no map-aiding benefit. No wrong-road
latched epoch occurs in the full 600-replay study. The only off-road latches are
the retained departure scenario's original 30 epochs at each of σ=3 and σ=6 m.

### Where the disagreement goes

At the final epoch of the original displaced-map scenario, all ten runs at 3
and 6 m end latched on the main road. Their mean conditional north states are:

| Quantity at 120 s | Truth | Map σ = 3 m | Map σ = 6 m |
|---|---:|---:|---:|
| Physical north position | 0 m | +3.447841 m | +1.497223 m |
| GNSS north position bias | 0 m | −3.995642 m | −2.057892 m |
| Persistent map-error state | −6 m | −2.400474 m | −4.451921 m |

The estimator invents receiver bias despite clean GNSS and moves physical
position toward the shifted road. A wider map prior assigns more of the
disagreement to map error, but does not uniquely recover the true attribution.
These states are strongly correlated: mean position/GNSS-bias correlations are
approximately −0.845/−0.879 at the two priors, while position/map-error
correlations are +0.682/+0.776. They are not independent error explanations.
Per-run means and covariance blocks are retained in the traces.

## What is and is not observable

For any common translation `c`,

```
p -> p+c,  g -> g-c,  m -> m+c
```

leaves both `p+g` and `p-m` unchanged. The test witness checks the actual GNSS
update and road projection/factor implementation, not only a symbolic formula.
For the six coordinates `[p_e,p_n,g_e,g_n,m_e,m_n]`, GNSS plus one road normal
has rank 3; GNSS plus two orthogonal road normals has rank 4. The latter still
retains both common translation directions. This local measurement calculation
is not a full nonlinear turning-trajectory observability proof.

The equivalent-world control makes the practical implication explicit:

| Same estimator-visible input | World A | World B |
|---|---|---|
| Supplied road map | North +6 m | North +6 m |
| Physical trajectory | Original trajectory | Original trajectory +6 m north |
| GNSS bias | 0 m | −6 m north |
| True model map error | −6 m north | 0 m |
| IMU, receiver velocity and GNSS positions | Identical | Identical |
| Initial estimator prior | Identical | Identical |

The same trajectory output is scored against both truths. A residual-only
classifier receives the same observations in these worlds. It cannot uniquely
identify which source has the constant translation without an additional
assumption or independent anchor. These worlds need not have equal prior
probability: the unchanged initial mean and covariance favor positions near
the original trajectory.

The configured filter also includes GNSS-bias mean reversion, so **the complete
filter is not translation-invariant over time**. After a one-second propagation,
the initially equivalent predicted GNSS positions differ by
`(1-exp(-1/80))*c`. For `c=(4,-6)` m, the witness obtains approximately
`(0.049689,-0.074533)` m. The finite initialization prior also gives the translated
state a different prior cost. These are model assumptions supplying a preference;
they are not new independent physical position measurements.

For the continuous-GNSS equivalent-world controls, the identical outputs have
the following mean per-run RMSEs when scored against the two possible truths:

| Prior / output | World A: shifted map | World B: accurate map, biased GNSS |
|---|---:|---:|
| Map σ = 3 m | 3.897557 m | 3.370935 m |
| Map σ = 6 m | 2.275674 m | 5.225102 m |
| Map σ = 12 m / raw | 2.491201 m | 6.809149 m |

Changing the map prior from 3 to 6 m improves World A and worsens World B on
the same input stream. The shared initialization prior is closer to World A's
truth, so this is an observational indistinguishability
demonstration, not a claim that the worlds are equally likely under that prior.

## Interpretation and next work

The evidence does not justify automatically choosing 6 m for every road. A larger
prior changes both the correction and the ability to distinguish the nearby
parallel road. The 12 m results show why lower position error alone can conceal
the complete loss of useful aiding. The 6 m results retain useful corrections
but still worsen some cases, and still fail to outperform raw under the original
shifted-map stress.

The next justified step is to estimate map alignment/uncertainty for independently
validated map regions and evaluate on separate routes or regions. Any reference
used to calibrate the map must have its own accuracy evidence. The same receiver
track and the same road residual should not both define the supposedly correct
map and validate its correction. If the available evidence cannot distinguish
source error, retain the uncertainty and an explicit abstention/output policy.
An extra matcher, association buffer or nuisance state does not supply that
missing absolute information.

Prior-map localization literature separately treats map uncertainty, correlation
and estimator consistency. Geneva and Huang compare joint map estimation,
Schmidt updates and noise-inflation approaches in a visual-inertial setting;
Zhang et al. show that combining map uncertainty with a filter does not by itself
guarantee the correct observability properties. These support examining the
assumptions explicitly; their visual-inertial results are not road-aiding accuracy
evidence for this implementation.

- Geneva and Huang, *Map-based Visual-Inertial Localization: A Numerical Study*,
  ICRA 2022: https://pgeneva.com/downloads/papers/Geneva2022ICRA.pdf
- Zhang et al., *Toward Consistent and Efficient Map-based Visual-inertial
  Localization: Theory Framework and Filter Design*, T-RO 2023:
  https://arxiv.org/abs/2204.12108

## Evidence and limits

**600 replays completed:** 180 retained-scenario replays and 420 matched controls.
All **60 historical 3 m cases match PR #18** in output, canonical graph, inputs,
truth, initial raw state and raw trajectory hashes. There are **345,600 direct
complete raw x/P byte comparisons** across matched sensor streams, plus 420
checks of identical initialization/IMU/velocity/covariance/time fingerprints in
the matched controls. The maximum residual when subtracting the declared GNSS
translation is 1.4210854715202004e-14 m, attributable to floating-point addition.

**122 focused and existing Python tests pass**, including 25 new tests for prior
isolation, independent truncated-normal moments, measurement symmetry, prior/
mean-reversion counterexamples, matched inputs and independent scoring. The
original snapshot verifier passes all 441 published-project file checks. Its
pre-existing exact-bisector nearest-road tie diagnostics remain explicitly
qualified by that verifier; its checks were not relaxed.

See [reproduction instructions](README.md), the [fixed plan](PLAN.md),
[per-case metrics](evidence/per-case-metrics.json), [summary](evidence/summary.json)
and [observation witness](evidence/observability.json). The traces retain complete
published position/covariance, road decisions, branch histories and used cells,
full-state hashes, and the selected conditional branch's position/GNSS/map
means and 6×6 covariance block. The latter is a diagnostic conditional on that
branch; averaging it across runs is not one posterior or a mixture covariance.
Ambiguous-branch state means must not be presented as published estimates.

The [trace archive manifest](evidence/trace-archive.json) lists checksum-verified
parts of `executed-traces.tar.xz`, containing every replay's logical JSON trace
and execution metadata. The five-part layout accommodates the connected
GitHub app's 16 MiB request limit; concatenating them reproduces the complete
archive byte for byte. [Reassembly instructions](README.md#reading-the-evidence)
verify every part and the final archive before use. Packaging verifies the original run
checksums, converts gzip trace containers to identical uncompressed JSON bytes
inside the XZ archive, and independently reads back every member against the
embedded `ARCHIVE_SHA256SUMS.json`. The original `SHA256SUMS.json` is retained as
provenance for the source run's gzip containers. It is not the manifest for the
repacked logical names. [execution-manifest.json](evidence/execution-manifest.json)
records commands, packaging checks and the source/artifact hashes.

The reported `sqrt(trace(P_position))` is horizontal RMS uncertainty, not a 1-D
standard deviation or a 95% radius. Empirical 95% coverage uses the 2-D quadratic
position error threshold 5.991464547 against synthetic truth. These scenarios
deliberately do not sample every error from the filter's assumed generative
model; coverage/NEES are diagnostics, not certified integrity probabilities.

Covariance validation covers every published 2×2 position covariance and the
recorded selected branch's normalized 6×6 covariance block. It does not qualify
every full 14-state covariance or every pruned branch. Fresh seeds supply new
noise realizations, not new road geometry or field data. No native 3-D replay,
surveyed road accuracy or embedded timing claim is made by this experiment.
