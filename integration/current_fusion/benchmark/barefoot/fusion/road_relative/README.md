# GNSS-anchored road-relative lateral aiding

Can the map help maintain lateral continuity during GNSS loss while allowing a vehicle to travel with a persistent offset from the mapped road? The [experimental road factor](road-relative.patch) compares one full covered-parking drive and all four existing outdoor GNSS masks against the independent navigation baseline. Each replay starts at the beginning of the recording, enabling the filter to establish road offset estimates before the artificial outage. The reference CSV is excluded from the diagnostics.

## Model

For road point \(q\), directed lateral normal \(n\), navigation position \(p\), and a scalar offset \(l\), the local constraint is

\[
r = n^\top(p-q)-l = 0.
\]

The offset combines lane displacement and local map alignment. On an accepted GNSS position update with an admitted Barefoot association, initialize its mean and joint covariance from the sensor-conditioned navigation state.

\[
\hat l=n^\top(\hat p-q),\qquad
P_{xl}=P_{xp}n,\qquad
P_{ll}=n^\top P_{pp}n+1\,\mathrm{m}^2.
\]

Anchoring introduces no position correction. Between accepted GNSS anchors, the offset mean remains fixed and the marginal variance grows by \(0.01\,\mathrm{m}^2/\mathrm{s}\). The Schmidt state retains the cross-covariance through navigation prediction, sensor updates, and the 1 m local residual factor. The lateral-only gain corrects position at accepted NHC (nominally 10 Hz) epochs. The residual variance includes the correlated anchor uncertainty

\[
S=n^\top P_{pp}n-2n^\top P_{pl}+P_{ll}+1\,\mathrm{m}^2.
\]

A changed directed OSM source way, unsupported interval longer than 0.5 s, or inconsistent lateral residual invalidates the anchor. Fresh accepted GNSS is required to initialize another anchor. Lane changes, map curvature, and road transitions can violate the constant-offset assumptions. The model deliberately treats supported changes in the road-relative offset as drift with the stated uncertainty.

## Results

All five replays contain 201,708 navigation epochs, including the complete natural recording after each artificial mask. The independent baseline state hashes match the earlier full-recording comparisons. There are zero factors applied outside an accepted NHC epoch and zero offset initializations without an accepted GNSS position update. All 20 targeted navigation and road-conditioning tests pass.

| Mask | Baseline nearest road RMS (m) | Aided nearest road RMS (m) | Valid NHC factors | Baseline offset drift RMS (m) | Aided offset drift RMS (m) |
|---|---:|---:|---:|---:|---:|
| 15 s | 2.576 | 2.978 | 72/149 | 0.616 | 0.415 |
| 30 s | 3.766 | 3.698 | 69/298 | 0.086 | 0.064 |
| 60 s | 4.519 | 4.439 | 69/597 | 0.086 | 0.064 |
| 120 s | 4.459 | 4.525 | 143/1194 | 0.275 | 0.204 |

Offset drift is measured against the same estimated GNSS anchor on applied factor epochs only. Nearest-centerline RMS covers the complete mask. These diagnostics characterize map consistency and lateral motion with respect to the anchor. Absolute position accuracy is unknown. The 30 s and 60 s masks share their first seven seconds of applied factors.

On Trafalgar Road (540–650 s), centerline RMS is 7.203 m for both the baseline and road-relative arm. The earlier exact-centerline experiment achieved 0.682 m and the continuous Schmidt centerline experiment achieved 6.646 m on the same interval. Those experiments activated at 540 s. With the relative constraint, the large estimated offset survives GNSS reanchoring. The full natural replay applies 14,965 factors, has a maximum direct map injection of 0.046 m, and has an overall nearest-centerline RMS of 13.025 m compared with 13.023 m baseline. The largest outdoor-mask map injection is 0.0104 m.

The relative constraint reduces lateral drift while attached to an anchor. Association loss and directed-way changes reduce sustained outage coverage to 12–48%. Continuous aiding over connected road geometry would require a model for transferring the offset and its uncertainty between roads.

## Inspect and reproduce

The local `Fusion Barefoot Road Relative.app` in `.cache/barefoot-map-view/` displays the complete trajectories on a geographic basemap, including all four mask cases. The [executed summary](evidence/summary.json), [comparison data](evidence/comparison.json.gz), and [tests](evidence/road-tests.log) retain the measurements.

Prepare the evaluator as described in the [continuous Schmidt centerline experiment](../schmidt_nhc/centerline/README.md). Stage that patch in the prepared checkout and apply `road-relative.patch` without staging. Build the release visualizer and run from the research repository root:

```sh
python3 integration/current_fusion/benchmark/barefoot/fusion/road_relative/run.py \
  --build /path/to/prepared-evaluator --binary /path/to/visualizer \
  --jar /path/to/barefoot-0.1.5-matcher-jar-with-dependencies.jar \
  --output /tmp/road-relative-run
```
