# Ferrostar component driver

This adapter calls the real public
`ferrostar::algorithms::snap_user_location_to_line` function from Ferrostar 0.60.0,
pinned at `689d77d25b7266f007b367f25bc6fa1252b77ef0`. It does not implement a
replacement snapping algorithm. `Cargo.lock` fixes transitive dependencies.

Build from the repository root with Rust 1.90.0:

```bash
cargo +1.90.0 build --release --locked \
  --manifest-path benchmarks/map_matching/ferrostar_driver/Cargo.toml \
  --target-dir runs/ferrostar-build
python benchmarks/map_matching/run_ferrostar.py \
  --manifest runs/matcher-benchmark/inputs/inputs.json \
  --binary runs/ferrostar-build/release/ferrostar-benchmark-driver \
  --output runs/matcher-benchmark/results/ferrostar.json
```

The executable consumes JSON on stdin and returns JSON on stdout. Coordinates
are longitude, latitude in degrees. All point IDs are preserved. Samples with an
unavailable map remain unmatched. A recording without a supplied planned route
is explicitly inapplicable; the driver does not infer a route from its future
observations or reference positions.

The supplied route is additional information compared with unknown-road matching.
Snapping is deliberately ungated: there is no route-deviation detection, step
advancement or rerouting here. An offroute vehicle can therefore be snapped far
back to the old plan. This must not be reported as a failure of the full SDK.
The function does not supply an independently calibrated position covariance.
No snapped point is injected into the navigation filter by this driver.

Native call timings exclude process startup and JSON work; they are host
diagnostics, not embedded performance measurements.
