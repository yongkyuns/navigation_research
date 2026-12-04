# Map uncertainty and error attribution

This experiment asks how the existing planar filter allocates disagreement
between physical position, receiver position bias and persistent map error.
It varies the **initial map-error standard deviation: 3, 6 and 12 m**. The
3 m setting is the inherited configuration; the other two are fixed sensitivity
arms, not settings chosen for particular scenarios.

No estimator state, matcher, output policy or production default is added. The
wrapper changes only a newly seeded branch's independent map-error covariance.
Existing conditional branches retain their map means, full covariance and
used-cell history. The separate raw filter remains unchanged.

Start with the [fixed plan](PLAN.md), [executed report](REPORT.md) and
[retained evidence](evidence/). The base is PR #18 at
`c12edd7b46d938b89641eb7a3ae676829d2a88f9`.

## Experimental design

The full evaluation contains **600 replays**:

| Suite | Cases | Seeds | Priors | Replays |
|---|---:|---|---:|---:|
| Retained regression scenarios | 6 | 100–109 | 3 | 180 |
| Matched signed-error controls | 7 offsets × 2 GNSS schedules | 300–309 | 3 | 420 |

Every replay lasts 120 s, with 5 Hz inertial predictions and 1 Hz map/PVT epochs.
The regression suite retains the six existing scenarios. Its 3 m arm must match
the retained PR #18 joined-arm output, input, graph, truth, initialization and raw
trajectory hashes. The other priors are evaluated for both gains and regressions;
successful preservation checks do not imply improved navigation.

The matched controls use these `(map north displacement, GNSS north bias)` pairs,
in metres:

```text
(0, 0), (+6, 0), (-6, 0), (0, +6), (0, -6), (+6, +6), (+6, -6)
```

Each pair runs with continuous GNSS and with GNSS withheld at **45–75 s inclusive**.
Offsets are present from the start. Within each seed and schedule, initialization,
IMU, receiver velocity, reported PVT covariance, timestamps, noise draws and
available tiles remain fixed. Only map coordinates and GNSS position change.
The additional velocity bias in the older `parallel_bias` fixture is absent.
Map/prior comparisons with identical sensor inputs check complete raw x/P bytes
after every event.

Continuous and outage schedules consume the original simulator's random stream
differently; they are two separate paired experiments. Seeds 300–309 were fixed
for this evaluation after an exploratory seed-200 pilot. Fresh random seeds do
not constitute unseen road geometry or an independent field dataset.

## Reproduce

Run from the repository root in a checkout containing the base commit and its
retained curve evidence. The replay uses the original pinned numerical and test
dependencies:

```sh
python -m venv .venv
.venv/bin/python -m pip install -r routefusion_prototype/requirements-tested.txt

OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv/bin/python experiments/map_uncertainty/evaluate.py \
  --output runs/map-uncertainty-check
```

Choose a new output directory; the evaluator refuses to overwrite existing
evidence. It verifies preserved source files against the base and checks its
source/plan hashes again after execution. A short smoke run uses one seed per
suite and explicitly marks its summary as partial:

```sh
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv/bin/python experiments/map_uncertainty/evaluate.py \
  --quick --output runs/map-uncertainty-smoke
```

Run the focused numerical, isolation and measurement-symmetry tests with:

```sh
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONPATH=.:routefusion_prototype \
  .venv/bin/python -m pytest -q experiments/map_uncertainty/tests
```

For the combined regression suite and original snapshot preservation check:

```sh
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONPATH=.:routefusion_prototype \
  .venv/bin/python -m pytest -q routefusion_prototype/tests \
  benchmarks/map_matching/tests experiments/planar_paths/tests \
  experiments/curve_paths/tests experiments/map_uncertainty/tests tests

.venv/bin/python scripts/verify_snapshot.py
```

To regenerate the static figure, install `matplotlib==3.10.8` and run:

```sh
.venv/bin/python experiments/map_uncertainty/plot.py \
  --evidence runs/map-uncertainty-check \
  --output runs/map-uncertainty-tradeoff.png
```

To preserve every logical trace in a verified compact archive:

```sh
.venv/bin/python experiments/map_uncertainty/package.py \
  --input runs/map-uncertainty-check \
  --output runs/map-uncertainty-traces.tar.xz
```

The packaging command verifies the exact run inventory and source checksums,
stores each gzip-compressed trace as identical logical JSON bytes in XZ, and
reads every archive member back against a new internal manifest. Keep plots and
other extra files outside the run directory so its original manifest stays
valid. The archive command refuses to overwrite an existing output; choose a
new figure path when preserving an earlier rendering.

## Map-error sign and measurement ambiguity

The filter models receiver position as `p + g` and projects `p - m` onto the
mapped road, where `p` is physical position, `g` is receiver position bias and
`m` is the persistent map-error state. Consequently, a map displaced **6 m north**
of the physical road corresponds to **`m_north = -6 m`**, while a receiver
measurement biased 6 m north corresponds to **`g_north = +6 m`**.

The transformation `p -> p + c`, `g -> g - c`, `m -> m + c` leaves both measurement
expressions unchanged. The paired-world diagnostic therefore scores identical
recorded outputs against two translated physical worlds; their labels never
enter the estimator. It illustrates why measurement residuals alone cannot
identify which source carries a constant translation.

This is a measurement-model ambiguity. The configured initialization priors and
GNSS Gauss–Markov mean reversion add assumptions that break the full temporal
symmetry. The study does not claim that every state of the complete configured
dynamic filter is unobservable. The [observability evidence](evidence/observability.json)
and its focused tests retain that distinction.

## Reading the evidence

- [summary.json](evidence/summary.json) records source hashes, environment,
  execution checks and aggregates. Aggregate error statistics are arithmetic
  means of per-run statistics, including mean per-run RMSE, rather than pooled
  RMSE. Count fields distinguish mean counts from totals.
- [per-case-metrics.json](evidence/per-case-metrics.json) retains every seed,
  prior and signed-error result, including all-epoch and before/during/after
  45–75 s scores. The same windows are reported for continuous-GNSS runs; those
  labels do not imply an outage in that schedule.
- [retained-pr18-checks.json](evidence/retained-pr18-checks.json) contains the
  historical 3 m preservation comparisons.
- [equivalent-worlds.json](evidence/equivalent-worlds.json) retains the two truth
  interpretations of identical inputs and outputs. These are rescored worlds,
  not two independently collected recordings.
- The per-case compressed traces retain epoch outputs, covariance, truth,
  branch allocation, source geometry and raw-state hashes. `SHA256SUMS.json`
  identifies the execution's generated payloads.
- The [trace archive manifest](evidence/trace-archive.json) lists the five parts
  retaining the complete logical traces and metadata. Use the assembled
  archive's `ARCHIVE_SHA256SUMS.json` for the repacked
  logical filenames; the original `SHA256SUMS.json` refers to the source run's
  gzip containers. [execution-manifest.json](evidence/execution-manifest.json)
  records the commands, packaging readback and source/artifact hashes.

The connected GitHub app limits each request to 16 MiB. The archive is therefore
stored as five byte-exact parts. From the repository root, reassemble and verify
them without extracting files:

```sh
python - <<'PY'
import hashlib, json
from pathlib import Path
source = Path('experiments/map_uncertainty/evidence')
manifest = json.loads((source/'trace-archive.json').read_text())
Path('runs').mkdir(exist_ok=True)
destination = Path('runs')/manifest['archive_file']
digest = hashlib.sha256()
with destination.open('xb') as output:
    for part in manifest['parts']:
        data = (source/part['file']).read_bytes()
        assert len(data) == part['bytes']
        assert hashlib.sha256(data).hexdigest() == part['sha256']
        output.write(data)
        digest.update(data)
assert digest.hexdigest() == manifest['archive_sha256']
print(destination)
PY
```

Choose a new destination or move an existing assembled archive before rerunning.

`mean_horizontal_sigma_m` is the mean of **`sqrt(trace(P_horizontal))`**. It is
horizontal RMS uncertainty under the reported covariance, not a per-axis standard
deviation, a 95% radius, or an integrity bound. Empirical `coverage95` counts
position errors inside the reported two-dimensional covariance ellipse using
the 5.991464547 threshold. Correlated epochs and conditional selection limit its
interpretation as calibration evidence.

Each epoch's allocation diagnostic records the **highest-weight individual
conditional branch**: position, GNSS position bias, map error, and their 6×6
covariance block in `[p_e, p_n, g_e, g_n, m_e, m_n]` order. A branch can exist
while published output uses raw fallback; the `published` flag distinguishes
latched output. These diagnostics are not a posterior mixture over road
hypotheses. Aggregate final allocations average the available per-run selected
branches; their average covariance excludes between-run mean spread and is not
the covariance of a combined posterior.

Read coordinate errors alongside latch availability, wrong-road/off-road counts
and corrections from raw. A weaker prior can lower error by withholding aided
output. A numerical/preservation pass neither hides that tradeoff nor qualifies
an uncertainty setting. All cases are synthetic planar research, with no surveyed
map calibration, native 3-D evaluation, embedded resource measurement or field
accuracy claim.
