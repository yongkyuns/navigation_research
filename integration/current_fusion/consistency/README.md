# Controlled road-interval consistency

This small lab qualifies a stated probability model before changing the road
filter's tuning. It uses Python's standard library and the existing Rust filter
through an optional public-API probe. It adds no production filter state.

## What is being measured

The four latent variables are two position offsets and one shared two-dimensional
map translation. They have an explicitly specified Gaussian prior. Relative
motion is known exactly; the position offset stays constant as the path supplies
different road normals. This isolates the map update without simulating IMU,
alignment, timing, association, map acquisition or vehicle dynamics.

For each fixed cell, the observed event is

`abs(normal · (position − map_translation) − offset + local_error) <= half_width`.

Geometry and cell IDs are defined before drawing any truth. Each attempted trial
draws the shared map translation once and one independent local error per unique
cell. Only joint draws satisfying every unique event are accepted. Accepted
trials are independent samples of this specified conditional posterior; they are
not arbitrary paths chosen inside a road. Duplicate cells repeat the same latent
error and the same event in this static-offset model. They add no information.
This does not assert that all revisits in a moving filter are redundant.

The four fixed cases cover an offset corridor, repeated straight-road cells, a
turn, and a repeated physical cell with persistent local error. Their priors,
widths and local variances are retained in the output. Values are diagnostic
choices, not calibrated OSM statistics or proposed sensor tuning.

Only final-event coverage is scored. Scoring an earlier prefix using samples
conditioned on the final events would select its truth using future information.

## Three separate checks

1. Closed-form interval moments are checked against independent Simpson
   integration in physical lateral units. The Rust implementation uses Gauss
   quadrature, so the reference has a different numerical construction.
2. The intended Schmidt update is compared with an augmented Joseph update whose
   map gain is zero. The full augmented arm, which *does* update its map marginal,
   is a separate approximation and need not give identical results.
3. Independent conditional truth samples measure final errors and nominal
   Gaussian 95% ellipse coverage. The interval posterior can be non-Gaussian;
   coverage is reported with a Wilson interval, not forced to equal 95%. The
   sequential full augmented arm also projects moments and is not an exact
   multi-event posterior. The samples provide the independent comparison.

Two intentionally incorrect controls treat shared map error as fresh white
measurement noise or count a repeated cell as an independent new event. They
show whether this experiment can expose lost correlation. Their failure is not
evidence that the current native implementation has either defect.

## Run

From the research repository root:

```sh
python3 -m unittest discover -s integration/current_fusion/tests -p test_consistency.py -v
python3 integration/current_fusion/consistency/run.py --output runs/consistency --trials 4096 --seed 20261214
```

The destination must not exist. `summary.json` retains the model, source hashes,
seed, rejection counts, accepted-sample checksums, moments, coverage and runtime;
`report.md` is a compact interpretation. Samples need not be retained because
the draw procedure and seed reproduce them with the recorded Python runtime.
No native probe is reported as passed when its executable is absent.

To check actual native updates, install `native_probe.rs` as
`tools/examples/road_consistency_probe.rs` in an isolated prepared POC checkout,
build that example with the pinned Rust toolchain, and pass its executable:

```sh
cargo +1.90.0 build --manifest-path .cache/benchmark-native/Cargo.toml --release --locked -p fusion_tools --example road_consistency_probe
python3 integration/current_fusion/consistency/run.py --output runs/consistency-native --native-probe .cache/benchmark-native/target/release/examples/road_consistency_probe
```

The probe contains no interval equations. It advances a clone without road input
to obtain the native predicted moments, then applies a typed road observation
through `NavigationFilter::step_with_road`. The checker compares the actual
position/map subblocks with independent quadrature/Joseph results, including
new cells, a turn, duplicate cells, improbable intervals and uninformative width.
All 51 expected events must be present. Its zero-noise short apertures isolate
the algebra and are not a physical sensor configuration. The executable and
trace are hashed; the caller must also retain its preparation/build record.

The equation probe uses the existing initialization uncertainty magnitudes as a
positive, coordinate-wise prior. This is not the full production initializer.
The original valid rank-two prior is retained separately with
`road_consistency_probe --singular-stress`: full-state propagation exposes a
numerical covariance rejection even when a control applies no road factors.
The [diagnosis](evidence/singular-prior-diagnosis.md) records its source, failing
pivot and safe rejection behavior. A passing stress diagnostic means the known
limitation was reproduced and rejected transactionally; it does not mean the
singular case passed equation qualification. No production variance floor,
covariance tolerance or validity check was changed.

Passing these checks qualifies the stated small model and numerical update. It
does not qualify the full navigation filter's real-world covariance, map-error
assumptions, road identity, timing, resource cost or outage accuracy.
