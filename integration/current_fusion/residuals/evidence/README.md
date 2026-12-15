# Executed residual-study evidence

This is the complete `runs/road-residuals-reviewed` execution on 2026-12-15
(America/Toronto), with the validation log and retained association
counterexamples. See [the report](../REPORT.md) for findings and
[the method](../README.md) for interpretation and reproduction.

`summary.json.gz` has `complete: true` and `qualification_passed: true`. This
qualifies source-verified execution, not a navigation model or map-error variance.
It preserves both the declared broad population and the separately labeled
physical-nearest/heading-agreement population, every fold, each model's support,
all per-road summaries and the unsupported revisit cases.

| File | Contents |
|---|---|
| `summary.json.gz` | Full per-recording and pooled results, input/source hashes, runtime, cohorts, mean-model folds and limitations; lossless compression keeps the Git review focused on source changes |
| Four recording-named `.jsonl.gz` files | Every one of the 89,092 source reference epochs; chosen projection, physical nearest, up to three projection/way alternatives, candidate counts, censoring and all applicable exclusions |
| `cell-visits.jsonl.gz` | Every primary broad-population cell visit, with raw sample count, station range, mean normal, direction and traversal metadata |
| `cell-visits-nearest-agreement.jsonl.gz` | Every cell visit in the explicitly secondary agreement population |
| `association-counterexamples.json` | Exact short-loop preflight cases where heading or finite-endpoint rejection promotes a distant road |
| `residual-study.png` / `.svg` | Scientific plots from the secondary population, with its limitations displayed |
| `validation.log` | All 81 independent geometry, modeling, aggregation and execution tests |
| `manifest.json` | Byte sizes and SHA-256 hashes of retained artifacts; plot source and dependency versions |

No reference epoch is downsampled. Only the declared top-three candidate
summaries are retained, with full candidate counts; this is not an export of
every spatial-index candidate. All rejected reference epochs remain present.
Raw reference archives are not duplicated here: `../inputs.json` identifies the
exact eight public upstream source files. The unchanged frozen graph and source
OSM archive remain in `../../maps/`.

The runner writes an ordinary `summary.json`; the committed copy is compressed
without changing its contents. The plot tool accepts either representation.

The earlier `runs/road-residuals-preflight` was intentionally not qualified:
tests were still being written while it ran, and the source-freeze check rejected
it. No successful summary from that run is used here. The complete final run
passed the unchanged source/input checks.

Map data © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright),
available under the [Open Database License](https://opendatacommons.org/licenses/odbl/1-0/).
Map-derived identities and geometry retain their frozen source record. Reference
accuracy and independence remain unqualified.
