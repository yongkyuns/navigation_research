# Map uncertainty: fixed experiment plan

Base: PR #18, `c12edd7b46d938b89641eb7a3ae676829d2a88f9`.

The existing planar model already estimates persistent map translation. This
study tests how its existing priors allocate disagreement between physical
position, receiver position bias and map error. It adds no estimator state or
production policy. The map-error standard deviations are fixed at **3, 6 and
12 metres**; 3 m is the existing setting. No setting is selected per scenario.

1. Replay the six retained scenarios at seeds 100–109 with each prior. Require
   the 3 m arm to match all PR #18 joined-arm output hashes. Other settings are
   sensitivity results, including any extra wrong-road or off-road latches.
2. Use fresh seeds **300–309** for matched straight-road controls. A seed-200
   exploratory pilot was inspected; it is excluded from this evaluation.
   Change only map translation and GNSS **position** translation. Do not add
   the velocity bias present in the older `parallel_bias` scenario.
3. Use seven signed (map north displacement, GNSS north bias) pairs in metres:
   `(0,0), (+6,0), (-6,0), (0,+6), (0,-6), (+6,+6), (+6,-6)`.
   Run all seven with continuous GNSS and with the same 45–75 s outage.
   Offsets are present from the start; initialization is copied from the same
   original prior, not shifted to favor an error source.
4. Retain IMU, receiver velocity, reported PVT covariance, initial state,
   timestamps, noise draws and tile availability within each seed/schedule.
   Check complete raw x/P bytes across priors and map shifts for each identical
   sensor stream. Continuous and outage schedules consume the original
   simulator's random stream differently and are separate paired experiments.
5. Report all-epoch and pre/during/post-outage error, raw error, latch/abstention,
   wrong-road/off-road counts, reported position uncertainty, empirical coverage,
   correction changes, and conditional GNSS/map-error allocation. Truth is for
   scoring only. A reduction achieved by withholding aided output is explicit.
6. Demonstrate measurement translation ambiguity separately. The transformation
   `p -> p+c, g -> g-c, m -> m+c` leaves `p+g` and `p-m` unchanged. Initial priors
   and GNSS Gauss–Markov mean reversion are assumptions that break the full
   temporal symmetry; do not call the complete configured filter unobservable.
   Score identical output against two physically translated, observation-
   equivalent worlds to show why a residual-only classifier cannot solve that
   ambiguity without additional assumptions.

The new scenarios remain synthetic planar research. Fresh random seeds do not
constitute unseen roads, surveyed map accuracy, native 3-D qualification or MCU
timing measurements. Preserve the native estimator, original planar sources,
published viewer, historical evidence and default configuration.
