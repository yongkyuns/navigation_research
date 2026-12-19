#!/usr/bin/env bash
# From repository root, with the pinned requirements and Rust1.90.0 installed.
set -euo pipefail
experiment=${1:-runs/matcher-benchmark-reproduction}
fusion_source=${2:-../fusion-upstream}
if [[ -e "$experiment" ]]; then
    echo 'Choose a new output directory; existing evidence is not overwritten.' >&2
    exit 1
fi
test "$(git -C "$fusion_source" rev-parse HEAD)" = 8a34212c7befe30f8d3eae4ad708cc0dcd4aa0d6
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLBACKEND=Agg
mkdir -p "$experiment/build" "$experiment/results"
python integration/imu_gnss/prepare_native.py --upstream "$fusion_source" --output "$experiment/build/native"
cargo +1.90.0 build --manifest-path "$experiment/build/native/Cargo.toml" --target-dir "$experiment/build/native/target" -p routefusion_native_bridge --release --locked
native_library="$experiment/build/native/target/release/libroutefusion_native_bridge.so"
python benchmarks/map_matching/prepare.py maps --output "$experiment"
python benchmarks/map_matching/prepare.py synthetic --output "$experiment" --seeds 10
python benchmarks/map_matching/prepare.py recorded --output "$experiment" --upstream "$fusion_source" --library "$native_library"
inputs="$experiment/inputs/inputs.json"
maps="$experiment/inputs/maps"
for engine in meili osrm; do
    python "benchmarks/map_matching/run_${engine}.py" --inputs "$inputs" --maps "$maps" --output "$experiment/results/$engine.json"
    python "benchmarks/map_matching/run_${engine}.py" --inputs "$inputs" --maps "$maps" --accuracy-floor-m 5 --output "$experiment/results/${engine}_floor5.json"
done
python benchmarks/map_matching/run_meili.py --inputs "$inputs" --maps "$maps" --regimes causal_prefix --output "$experiment/results/meili_prefix.json"
python benchmarks/map_matching/run_osrm.py --inputs "$inputs" --maps "$maps" --regimes causal_prefix --accuracy-floor-m 5 --output "$experiment/results/osrm_floor5_prefix.json"
cargo +1.90.0 build --manifest-path benchmarks/map_matching/ferrostar_driver/Cargo.toml --target-dir "$experiment/build/ferrostar" --release --locked
python benchmarks/map_matching/run_ferrostar.py --manifest "$inputs" --binary "$experiment/build/ferrostar/release/ferrostar-benchmark-driver" --output "$experiment/results/ferrostar.json"
python benchmarks/map_matching/replay_aiding.py --experiment "$experiment" --upstream "$fusion_source" --library "$native_library" \
    --engine "meili=$experiment/results/meili.json" --engine "osrm=$experiment/results/osrm.json" \
    --engine "osrm_floor5=$experiment/results/osrm_floor5.json" --output "$experiment/aiding_current"
python benchmarks/map_matching/replay_aiding.py --experiment "$experiment" --upstream "$fusion_source" --library "$native_library" \
    --engine "meili_prefix=$experiment/results/meili_prefix.json" \
    --engine "osrm_floor5_prefix=$experiment/results/osrm_floor5_prefix.json" --output "$experiment/aiding_prefix"
python benchmarks/map_matching/probe_segmentation.py --experiment "$experiment"
python benchmarks/map_matching/analyze.py --output "$experiment" --plots
