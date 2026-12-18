# NHC-synchronized 1 m lateral road aiding

Does the 1 m centerline measurement adhere to the road more closely when conditioned at the non-holonomic constraint (NHC) cadence? The [experimental patch](nhc-synchronized.patch) extends the GNSS-synchronized mode to use the accepted rear-axle velocity measurement as its update trigger. The zero-width centerline and lateral-position-only gain are retained. A road observation is requested on the existing NHC aperture, and the EKF applies it only when the NHC block is accepted and the selected finite road segment supports the state.

Both arms complete the full 2,148.69 s covered-parking recording with aiding enabled from 540 s and identical independent baseline state hashes. There are 16,006 accepted NHC epochs after activation with a median interval of 0.100496 s (9.95 Hz). Every applied road factor coincides with one of these epochs. All 17 road-conditioning unit and integration tests pass, including the new accepted, rejected and unscheduled NHC cases.

| Update diagnostic | Native | Barefoot |
|---|---:|---:|
| Applied road factors | 12,618 | 11,384 |
| Applied outside accepted NHC epochs | 0 | 0 |
| Median map correction (m) | 0.035 | 0.037 |
| Maximum map correction (m) | 19.38 | 4.05 |

The NHC trigger allows road updates during GNSS unavailability. In this recording there were no applied factors in either natural GNSS acquisition gap (1122.5–1250 s and 1447–1506 s), where the parking structure has no supported mapped road.

## Road adherence and continuity

The comparison uses the full retained 10 Hz trajectories and distances to the frozen road geometry. All scores exclude the reference CSV.

| Diagnostic | Native 1 m GNSS | Native 1 m NHC | Barefoot 1 m GNSS | Barefoot 1 m NHC |
|---|---:|---:|---:|---:|
| Trafalgar Road RMS, 540–650 s (m) | 5.21 | 0.59 | 5.27 | 0.68 |
| Trafalgar Road RMS, 1030–1070 s (m) | 0.62 | 0.34 | 0.63 | 0.36 |
| RMS nearest-road distance, baseline within 5 m of road after 540 s (m) | 1.95 | 1.44 | 1.93 | 1.47 |
| Adjacent offset changes greater than 1 m after 540 s | 18 | 29 | 16 | 32 |
| Maximum adjacent offset change (m) | 10.75 | 19.39 | 3.43 | 4.31 |

The recording baseline RMS on Trafalgar Road is 7.20 m over 540–650 s. Increasing the cadence substantially improves centerline adherence for both matchers. The native trajectory still jumps 19.12 m between the sampled positions around 1506.55 s, at the end of the second GNSS acquisition gap, while the baseline moves 0.63 m. The standard deviation controls the gain and permits a large correction when the position uncertainty is high. Barefoot's largest adjacent offset change is 4.31 m near 1277.62 s. These are map-adherence and continuity diagnostics, and absolute localization accuracy remains unknown.

## Inspect and reproduce

The `.cache/barefoot-map-view/Fusion NHC Synchronized Comparison.app` native viewer opens the new full recording and retains the previous 21 comparisons. Results and the timing audit are in [summary.json](evidence/summary.json), with the [map trajectories](evidence/comparison.json.gz) and [test log](evidence/road-tests.log).

Prepare the evaluator as in the [GNSS-synchronized experiment](../gnss_synchronized/README.md), stage its patch, and apply `nhc-synchronized.patch` without staging. Build the release visualizer and run:

```sh
python3 integration/current_fusion/benchmark/barefoot/fusion/centerline/latch/lateral_position/nhc_synchronized/run.py \
  --build /path/to/prepared-evaluator --binary /path/to/visualizer \
  --jar /path/to/barefoot-0.1.5-matcher-jar-with-dependencies.jar \
  --output /tmp/road-nhc-synchronized
```
