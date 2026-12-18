# GNSS-synchronized 1 m lateral road aiding

The [NHC-synchronized comparison](../nhc_synchronized/README.md) uses the same 1 m factor with the existing approximately 10 Hz rear-axle constraint cadence.

Can less frequent, lower-trust road corrections reduce the discontinuities in the continuous lateral-only experiment? This opt-in [patch](gnss-synchronized.patch) uses a 1 m local cross-track standard deviation and conditions the road factor in the same physical IMU aperture as an accepted GNSS position block. The estimated GNSS-to-IMU offset can differ between the shadow and aided filters. The aided filter therefore uses the latest available causal shadow road association (at most 0.2 s old) when the aperture differs, and still checks support on the selected finite segment. The zero-width, exact-map and lateral-position-only assumptions remain in use. Road factors are withheld whenever GNSS position is absent or rejected, including GNSS outages.

Both matchers completed the same full 2,148.69 s covered-parking recording, with identical independent baseline state hashes, aiding enabled from 540 s and no additional GNSS masks. The 16 road-conditioning tests passed, including an integration test covering absent, rejected and accepted GNSS position blocks. The replay exports independently record the accepted GNSS position epochs. Every applied map factor coincided with one of these epochs and had a causal road association.

| Diagnostic | Native | Barefoot |
|---|---:|---:|
| Accepted GNSS position updates after 540 s | 2,831 | 2,836 |
| Applied road factors | 2,641 | 2,393 |
| Applied with preceding shadow association | 2,279 | 2,071 |
| Applied outside accepted GNSS epochs | 0 | 0 |
| Median map correction (m) | 0.18 | 0.18 |
| Maximum map correction (m) | 10.78 | 2.70 |

## Result

The new configuration reduces abrupt changes in the horizontal aided-minus-baseline offset, at the cost of weaker centerline adherence. Metrics use the approximately 10 Hz retained trajectories and frozen road geometry, without the reference CSV.

| Diagnostic | Native 0.1 m continuous | Native 1 m GNSS | Barefoot 0.1 m continuous | Barefoot 1 m GNSS |
|---|---:|---:|---:|---:|
| Adjacent offset changes above 1 m after 540 s | 79 | 18 | 75 | 16 |
| Maximum adjacent offset change (m) | 17.60 | 10.75 | 12.08 | 3.43 |
| Trafalgar Road RMS distance, 540–650 s (m) | 0.17 | 5.21 | 0.19 | 5.27 |
| RMS nearest-road distance where baseline is within 5 m of road, after 540 s (m) | 1.15 | 1.95 | 1.31 | 1.93 |

The Trafalgar baseline RMS remains 7.20 m, and baseline RMS on the near-road subset is 2.48 m. The local standard deviation does not impose a bound on correction magnitude, so native still exhibits a large individual correction. The full-drive nearest-road RMS is 12.95 m native and 12.92 m Barefoot versus the baseline's 13.02 m. This includes unmapped indoor travel and describes map adherence only.

## Inspect and reproduce

The local native viewer `.cache/barefoot-map-view/Fusion GNSS Synchronized Comparison.app` opens the new full-recording case and retains the 20 previous comparisons. The [summary](evidence/summary.json), [map trajectories](evidence/comparison.json.gz) and [test log](evidence/road-tests.log) retain the results.

Prepare the pinned evaluator using the [lateral-position experiment](../README.md), stage its patch, and apply `gnss-synchronized.patch` without staging. Build the release visualizer and run:

```sh
python3 integration/current_fusion/benchmark/barefoot/fusion/centerline/latch/lateral_position/gnss_synchronized/run.py \
  --build /path/to/prepared-evaluator --binary /path/to/visualizer \
  --jar /path/to/barefoot-0.1.5-matcher-jar-with-dependencies.jar \
  --output /tmp/road-gnss-synchronized
```
