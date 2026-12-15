# Retained benchmark evidence

`summary.json` is the complete, qualified `road-benchmark-publication` run.
Its source and input hashes describe the executed experiment. The source is
pinned upstream plus the two research patches; preparation is described in the
[benchmark method](../README.md). Publication-window scoring is authoritative.

The retained files contain:

- `outdoor_*-epochs.csv.gz`: every scored native CSV row in each window for all
  five arms. Publication timestamps are joined from the same native JSON export
  by validated row order. The original CSV physical timestamps and values remain
  unchanged. There is no downsampling.
- `outdoor_*-associations.json.gz`: complete native association records relevant
  by shadow publication, aided publication or request time. These retain all
  candidates, admission decisions, factor outcomes and horizontal covariance.
- `outdoor_*-ellipse.csv.gz`: the exact error/covariance pairs for every evaluated
  horizontal ellipse, including physical/publication time and projected recorded
  reference. Counts and coverage are checked against `summary.json`.
- `association.json.gz`: all authored fixtures, engine results, prefix/suffix
  evidence and the vertex-density counterexample, indexed by original filename.
- `matcher-*.json.gz`: actual full-map comparator inputs and outputs. These do not
  establish real-world road-identity accuracy. The OSM-derived input uses the
  [retained map's attribution and licensing](../../maps/README.md).
- `consistency/`: model parameters, independent-sample checksums, native probe
  CSV, numerical comparisons and separately labeled singular-prior stress output.
- `native-validation/` and `python-tests.log`: the captured successful local
  native/WASM/formatting and Python checks.
- `availability-boundary-audit.json`: the superseded physical-window metrics
  alongside publication-window results and their original summary hashes. It
  documents why a post-reacquisition sample cannot be an outage endpoint.

`plot.py` recreates `outdoor-120s.png` and its SVG from these retained CSVs. The
captured plotting version is matplotlib 3.10.8; it is optional for benchmarking.
The plot uses publication time on its horizontal axis and physical-epoch
reference error vertically. The two times differ by about 100.50 ms here.

`manifest.json` hashes the retained files. Full native exports outside the scored
windows and materialized raw recordings are not duplicated in git. Their hashes,
commands, profiles and input manifests remain in the run summary and reproduce
through the benchmark runner. Fresh CI artifacts contain the full exports for
its declared single-window regression run, with 30-day retention.
