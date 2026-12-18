# Full-recording comparison in the fusion egui map

For the current reference-free scoring method and viewer, see the [nearest-road centerline comparison](../nearest_road/README.md).

What happens to road-aided navigation over an entire recorded drive, including after GNSS resumes? The native sensor-fusion visualizer now has a `--outage-comparison` mode that uses its existing egui geographic map, OpenStreetMap/Mapbox tile provider, trajectory overlay, colors, zoom/pan and cursor marker. The frozen estimator road graph overlays the geographic basemap. The recording selector includes all five original current-fusion datasets and four additional full-recording replays of the parking drive with the existing GNSS masks.

Select a recording, show or hide the reference and three estimators, scrub publication time, fit the entire drive or fit the acquisition mask in a masked run. Full and masked RMSE are shown separately. The reference path is evaluated at the navigation state epoch and the map time is the recorded publication time. Only the map rendering is downsampled to about 10 Hz; metrics use full-resolution exports.

## Full-recording results

Horizontal reference RMSE (m) over the full initialized navigation output. Exact reference-pair counts and all masks are in [summary.json](evidence/summary.json).

| Recording | Baseline | Native | Barefoot |
|---|---:|---:|---:|
| Short-turn loop 001 | 3.578 | 3.578 | 3.578 |
| Short-turn loop 002 | 0.598 | 0.597 | 0.598 |
| Stop-go tight turns | 0.726 | 0.726 | 0.726 |
| Covered parking, natural recording | 3.112 | 3.071 | Incomplete |
| iOS mixed road | Failed at 543.61 s | — | — |
| Covered parking, 15 s mask | 3.136 | 3.096 | 3.110 |
| Covered parking, 30 s mask | 3.148 | 3.115 | 3.128 |
| Covered parking, 60 s mask | 3.977 | 4.267 | 4.408 |
| Covered parking, 120 s mask | 4.184 | 4.812 | 4.537 |

The natural recording arms activate aiding at initialization. Each artificial mask run has a separate independent replay of the entire 2,148.69 s recording, with aiding enabled from the mask start and continuing afterward. All four masked comparisons completed with identical baseline states and publication times between arms and the same pre-outage aided states as baseline. The short nominal recordings show practically identical RMSE. During the unmodified parking recording, Barefoot failed with `ObservationTooLate` at input epoch 1392.589 s. The screen retains its actual aided trajectory through publication 1392.579 s and the complete native and baseline routes. It withholds full-drive Barefoot RMSE rather than comparing a partial path to a full path. The iOS independent baseline also rejected a late GNSS fix and could not export a complete run. Its original input GNSS path is displayed with the failure status; no estimator rows or accuracy are invented. No late-fix rejection was suppressed to complete these experiments.

The full comparison includes one drive with four overlapping/different masks and three shorter referenced recordings. Results are recorded-reference diagnostics, not an independent accuracy or runtime qualification. Maps use a display basemap and separately overlay the exact frozen OSM geometry, which still supplies the estimator factors.

## Reproduce the viewer and full replays

Prepare the pinned evaluator with the benchmark and [Barefoot fusion patch](../road-barefoot.patch), as in the [outage report](../README.md#reproduce). Apply [the egui comparison patch](egui-comparison.patch) after those patches. Build from the prepared evaluator checkout with `cargo +1.90.0 build --release --locked -p fusion_tools --bin visualizer`.

The viewer can use the retained full-recording dataset without either replay engine:

```sh
gzip -dc integration/current_fusion/benchmark/barefoot/fusion/map_view/evidence/comparison.json.gz > /tmp/road-comparison.json
/path/to/visualizer --outage-comparison /tmp/road-comparison.json
```

On this host the generated application bundle is `.cache/barefoot-map-view/Fusion Outage Comparison.app` and already includes the comparison JSON. It can be opened directly. The raw data and map tile provider remain local to the host application; no public viewer was deployed.

To reproduce the full experiments, use the prepared checkout, binary and pinned Barefoot jar:

```sh
python3 integration/current_fusion/benchmark/barefoot/fusion/map_view/full_drive.py \
  --build /path/to/prepared-evaluator --binary /path/to/visualizer \
  --jar /path/to/barefoot-0.1.5-matcher-jar-with-dependencies.jar \
  --output /tmp/road-full-run
python3 integration/current_fusion/benchmark/barefoot/fusion/map_view/retain_full_map.py \
  --run /tmp/road-full-run --binary /path/to/visualizer \
  --output /tmp/road-full-map
```

The full runner records unsuccessful cases and continues the remaining cases, returning a failure status at completion if any arm failed. The retention step keeps those failures visible and reconstructs the native route for the incomplete parking case using the identical evaluator binary, with full export hash verification. `prepare.py` can also load the earlier outage-window exports for a window-only comparison. The retained [map dataset](evidence/comparison.json.gz) and summary include the original input, baseline state, and export hashes, all full-run metrics, partial result details and the actual display coordinates.
