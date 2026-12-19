# External map-matcher benchmark

Actual upstream implementations run beside the unchanged planar prototype and
native INS/GNSS replay. Road association, matched-coordinate presentation and
persistent filter corrections are evaluated separately.

Read [the executed report](REPORT.md) and [next-step design](NEXT.md).

## Tested versions

| Component | Pin |
|---|---|
| Research baseline | `17d7eded1f13cd0a943a009f6cc164321a3afaf7` |
| Native SensorFusion | `8a34212c7befe30f8d3eae4ad708cc0dcd4aa0d6` |
| Valhalla/Meili | `pyvalhalla==3.9.3`, release `5c7f918e61306521d79cc4496d40c19c5305fa4b` |
| OSRM Match | `osrm-bindings==26.10.0`, release `26a73bd16dd0fba18dc4adc92b5c022bcc40cabe` |
| Ferrostar snap component | 0.60.0, `689d77d25b7266f007b367f25bc6fa1252b77ef0` |

The official Python distributions contain native graph builders and matchers.
The Rust driver calls the exported snapping function. No matching algorithm is
reimplemented in Python and no recordings are sent to hosted matching APIs.

## Reproduce

Tested on Linux x86-64, Python 3.12 and Rust 1.90.0. From the repository root:

```bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r benchmarks/map_matching/requirements.txt
rustup toolchain install 1.90.0 --profile minimal
git clone https://github.com/yongkyuns/imu_gnss_fusion.git ../fusion-upstream
git -C ../fusion-upstream checkout --detach 8a34212c7befe30f8d3eae4ad708cc0dcd4aa0d6
bash benchmarks/map_matching/run.sh runs/matcher-benchmark-reproduction ../fusion-upstream
```

Use a new output directory. Native source hashes are checked before building.
Each preparation, engine, replay and analysis stage was executed for the retained
evidence. `run.sh` consolidates those tested commands; the consolidated script was
reviewed and syntax-checked, not rerun as one shell invocation. The original
estimator and integration modules remain unchanged.

Tests:

```bash
PYTHONPATH=routefusion_prototype python -m pytest routefusion_prototype/tests benchmarks/map_matching/tests -q
```

## Files

| File | Responsibility |
|---|---|
| `prepare.py` | Shared source geometry, original replays, observation-only matcher inputs and separate evaluation records |
| `run_meili.py`, `run_osrm.py` | Actual engines; batch, trailing 20 s or all-past causal history; explicit accuracy floor |
| `run_ferrostar.py`, `ferrostar_driver/` | Ungated supplied-route geometric component |
| `replay_aiding.py` | Causal selections through the same existing persistent soft-corridor owner |
| `probe_segmentation.py`, `tests/` | Strict complete-map representation diagnostic and regression |
| `analyze.py` | All-epoch scores, ambiguity counterfactual, sensitivity comparison and figures |

## Comparison contract

- Six existing synthetic scenarios, seeds 100–109: 60 runs and 7,200 epochs.
- Four mapped recordings plus two labelled injected stresses:6 runs and 1,738
  initialized epochs. Reference independence is unverified; iOS has no reference.
- Matchers receive the same 1 Hz map-free positions and scalar accuracy equal to
  the square root of the largest horizontal covariance eigenvalue. They do not
  directly receive the prototype's IMU, velocity, full covariance or branch state.
- The cached OSM source geometry is shared. Effective graph compilation and access
  policies can differ between engines. Optional Valhalla administrative/timezone
  databases are absent; exact configs are retained.
- Batch matching can use the future. `causal_20s` receives `[t-20,t]` and
  `causal_prefix` receives all samples through `t`. Prefix recomputation is a
  diagnostic reference, not a bounded streaming implementation.
- Current unavailable-map outputs are masked and current causal calls suppressed.
  Earlier observations remain usable after coverage returns. This tests an
  availability mask, not engine tile eviction/reloading.
- Unmatched/failed samples retain raw positions and remain in error denominators.
- Ferrostar receives an additional planned-route prior. Recorded cases with no
  plan are inapplicable. This does not benchmark full SDK deviation/rerouting.
- Native aiding reuses `SupportedMapEKF`, `PathIndex` and `CausalSupport`, with
  local sigma 0.25 m, map sigma 1.5 m and one-use 10 m cells. It is the existing
  independent-noise corridor model, not the later Schmidt experiment.
- External matches become fresh seeds only when they identify one compatible
  directed edge within 0.5 m. Above 2 m/s, independent raw velocity must agree with
  edge direction. RoadBank retains its stricter latch policy. Shared factor code
  does not imply equivalent calibrated integrity policies.

## Evidence and recovery provenance

`evidence/summary.json` holds all aggregate scores, native replay proofs and
configuration provenance. `per-case-metrics.csv` contains per-run scores.
`execution-manifest.json` records source/runtime hashes and the archive checksum.
`executed-data.tar.gz` includes exact matcher inputs, maps, held-out evaluation
records, complete normalized engine results, native diagnostics, logs and build
provenance. Internal `SHA256SUMS.json` covers every retained file. Packages,
compiled binaries and routing graph caches are excluded; original raw sensor
recordings remain at the pinned upstream revision.

The earlier unpublished local benchmark commit and archive were lost after the
execution workspace was cleared. This change contains a reconstructed harness
and **freshly executed evidence**, not recovered byte-identical files. The native
filter binary and installed Meili/OSRM native modules match the earlier recorded
hashes. Ferrostar's transitive lockfile was freshly resolved and is now pinned.

Map data © OpenStreetMap contributors, ODbL 1.0. Original retrieval provenance and
attribution are retained in the archive and the existing map cache.
