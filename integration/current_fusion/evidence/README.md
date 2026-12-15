# Retained evaluation evidence

The [results report](../REPORT.md) explains the measurements and their limits.
The evaluation date is 2026-12-14 in America/Toronto. Source revisions, profiles,
inputs and outputs are identified by hashes; absolute workspace paths in logs
identify the original execution environment and are not required for reproduction.

## Final comparison

- [Default profile](default-profile-summary.json): all five recordings attempted,
  four qualified, phone rejected by both the original and patched filter at the
  default 100 ms buffer. The aggregate qualification remains false.
- [Explicit phone profile](phone-buffer-200ms-summary.json): the same input with
  a 200 ms buffer selected identically in all arms; qualified with exact baseline
  parity. This recording has no position reference.
- [Validation](validation.json): test counts, build checks, source identity and
  the scope of the checks. Logs named `*-release.txt` are the final native core
  and evaluator test executions. The earlier `evaluator-tests.txt` is retained
  as additional history and is not counted again.
- [Default export hashes](default-profile-output-sha256.json) and
  [phone export hashes](phone-buffer-200ms-output-sha256.json) identify every
  generated arm. Each retained baseline log also records the effective physical
  profile and measured host object sizes.
- [Association audit](association-audit-2048.json): finite-geometry support and
  factor status, using the map-free estimate and frozen graph. Reference positions
  are not inputs to this audit.
- [Parking plot](parking-outages.png): frozen geometry, paired trajectories and
  recorded-reference errors. Neither parking window receives a new road factor.

The full-resolution paired JSON/CSV outputs are preserved separately in
`road_segment_fusion_paired_exports_2026-12-14.zip` (115,806,981 bytes; corrected revision 2).
[Its manifest](paired-export-archive.json) records the archive and member hashes.
Each paired JSON includes both baseline and aided state series, association
samples, errors where a reference exists, and the effective settings. The [CSV correction record](csv-export-review.json) verifies that only event-status
reporting changed; the [earlier archive manifest](paired-export-archive-before-csv-fix.json)
identifies the superseded CSVs. Source code and recording inputs are not duplicated
in that archive. The normal
qualification command can regenerate all arms from the pinned inputs.

## Diagnostic and preflight records

The `phone-timing-diagnostic.*` files expose the default admission failure.
The `phone-buffer-200ms-diagnostic.*` files record successful delivery and EOF
draining with the explicit buffer. Their Rust adapters call the original filter;
they are retained as diagnostic evidence, not as a second evaluation application.

The `preflight-512-cell*` and `parking-association-audit-512.json` files retain the
earlier fixed-capacity run. It exhausted history before either parking gap. Its
metrics must not be substituted for the final 2,048-cell results.

## Regenerate optional reports

Preparation and qualification use Python's standard library. The optional audit
uses NumPy; the plot also uses Matplotlib. The retained reports used NumPy 2.3.5
and Matplotlib 3.10.8. After following the [replay instructions](../README.md),
run from the repository root with new output paths:

```sh
python3 integration/current_fusion/audit_association.py \
  --run-dir runs/current-fusion \
  --graph integration/current_fusion/maps/road-graph.json \
  --window covered-parking-urban-drive-gnss-outage-001:1122.5:1250 \
  --window covered-parking-urban-drive-gnss-outage-001:1447:1506 \
  --output runs/current-fusion/association-audit.json

python3 integration/current_fusion/plot_results.py \
  --run-dir runs/current-fusion \
  --graph integration/current_fusion/maps/road-graph.json \
  --output runs/current-fusion/parking-outages.png
```

The frozen road data is © OpenStreetMap contributors under ODbL 1.0; see the
[source record](../maps/README.md) for provenance and assumptions.
