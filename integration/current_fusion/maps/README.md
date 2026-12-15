# Road map fixture for the current fusion experiment

This fixture extends the existing independent OpenStreetMap experiment to the
entire geographic extent of **Covered-parking urban drive, GNSS outage 001**.
It is input to the shared Rust evaluation path. Map preparation does not require
the historical patched native bridge, and it does not create another application.

The original snapshot in `integration/imu_gnss/map_cache/` remains unchanged.
Its box contains 1,301 of the recording's 3,710 raw GNSS fixes (35.07%). The new
box contains all 3,710 fixes. **This measures geographic query coverage only:**
it does not prove the correct road was selected, that a parking interior exists
in OSM, or that map feedback improves navigation.

## Source and scope

The new query box is `[43.440, -79.750, 43.492, -79.656]`, in south, west, north,
east order. It contains the old box and the raw GNSS extent with approximately
0.5–0.7 km of neighboring margin. Every supported road class in that rectangle
is requested. There is no route pruning and no reference-derived geometry.
Source ways are retained in full, including geometry outside the box; that
extra geometry is not an expanded coverage guarantee.

The source was downloaded on **2026-12-14 at 21:49:34 UTC** from the documented
[North America Overpass instance](https://ovp.dresel.systems/api-na/interpreter).
Its OSM base timestamp is **2026-12-13 at 21:20:59 UTC**. The exact query, source
hash, retrieval time, attribution, selection basis and earlier failed download
attempts are in [provenance.json](provenance.json). The primary endpoint returned
HTTP 503; the Private.coffee instance returned an OSM3S database error. Those
responses were not accepted as source data.

| Property | Historical snapshot | Expanded snapshot |
| --- | ---: | ---: |
| Source elements | 12,714 | 30,036 |
| Accepted road ways | 1,949 | 5,106 |
| Directed edges | 7,333 | 18,963 |
| Retained directed polyline vertices | 29,528 | 70,460 |
| Restriction relations in the source | 0 | 132 |
| Ways with an explicit width tag | 0 | 0 |
| Ways with a lane-count tag | 1,259 | 3,200 |
| Parking-aisle ways | 389 | 1,110 |
| Raw GNSS fixes in the query box | 1,301 / 3,710 | 3,710 / 3,710 |

The source archive is 494,387 bytes. The compiled graph is 8,780,493 bytes of
compact JSON; ordinary gzip transport compresses it to 976,309 bytes. Only one
compiled graph is stored. These are file sizes, not measurements of Rust heap,
embedded RAM, or lookup cost. The expanded graph contains 247 closed polyline
edges; a closed edge is valid when its polyline has nonzero length.

[coverage.json](coverage.json) records the exact counts, raw GNSS archive hash,
file sizes, source hashes and graph hash. Its endpoint checks verify that every
successor exists, shares the same original OSM node and has identical connected
coordinates. They do not qualify road-map completeness or legal routing.

## Compile and reproduce

From the repository root, compile the frozen source without network access:

```sh
python3 integration/current_fusion/prepare_map.py --output /tmp/road-graph.json
cmp integration/current_fusion/maps/road-graph.json /tmp/road-graph.json
python3 -m unittest discover -s integration/current_fusion/tests -p test_prepare_map.py -v
```

The compiler verifies the uncompressed response SHA-256 before building the
graph. Node/way input order does not affect the output. The graph also records
the compiler source hash. Compact serialization is deterministic, and any source
gzip written by the downloader has an explicit zero timestamp.

The old source can be compiled through this same implementation for matched
comparisons, without loading the old bridge:

```sh
python3 integration/current_fusion/prepare_map.py \
  --source integration/imu_gnss/map_cache/osm-roads.json.gz \
  --provenance integration/imu_gnss/map_cache/provenance.json \
  --output /tmp/historical-road-graph.json
```

For raw GNSS query-extent diagnostics, append `--gnss PATH_TO_GNSS_CSV_GZ`.
That option prints coverage statistics and never changes the compiled graph.
Reference CSV files are not inputs to map preparation.

To acquire a separate replacement snapshot deliberately, use new output paths:

```sh
python3 integration/current_fusion/prepare_map.py --fetch \
  --endpoint https://ovp.dresel.systems/api-na/interpreter \
  --source /tmp/osm-roads.json.gz \
  --provenance /tmp/osm-provenance.json \
  --output /tmp/refreshed-road-graph.json
```

A new download is a new experiment input, not a reproduction of this snapshot.
Playback and CI use the frozen files and never depend on an Overpass service.

## Graph contract

The top-level `schema` is `road-graph-enu-v1`, with `schema_version: 1`.
`origin_lla_deg_m` is `[43.474, -79.710, 0]`, retaining the historical fixed
east/north/up frame. WGS84 latitude/longitude are in degrees; the origin height
is ellipsoid height in metres. `points_enu_m` stores east/north pairs obtained
from WGS84 ECEF differences, rounded to one millionth of a metre. Map vertices
use height zero for this horizontal projection; they provide no height
observation. All nonduplicate polyline vertices remain in order.

Each edge has an ID, source way ID, full polyline, successor IDs, half width,
width source, highway class, optional layer, normalized source-way direction,
travel direction, start/end node IDs and selected original road tags. The
identifier `way:start_index:end_index:direction` keeps the historical naming.
`oneway` is `yes`, `-1` or `no`, relative to the original way; `direction` is
`1` or `-1` for that directed edge. An untagged or unparseable `layer` is `null`,
not a claimed ground level. The raw archive preserves all original tags.

Connectivity follows **shared OSM node IDs**. A geometric crossing, including
two distinct nodes at the same coordinates, never creates a connection. A
shared-node transition between a bridge and an approach remains connected even
if its layer changes. The tests cover both cases.

## Explicit assumptions and unsupported behavior

- **Width:** all accepted ways in both snapshots lack `width`. Every current
  half width is therefore the explicit historical fallback of **6 m**, not a
  surveyed road boundary. Lane tags are retained for inspection and do not
  silently become widths. A valid future metric width tag is used with its
  source marked as unsurveyed; an unknown unit falls back explicitly.
- **Map uncertainty:** `map_horizontal_sigma_m: 1.5` is the historical research
  prior. It is not an OSM accuracy guarantee or a separately validated bound.
  The same map error cannot be counted as independent evidence on every update.
- **Direction:** explicit one-way and reverse one-way tags are honored.
  Roundabouts and motorways default to one way unless an explicit tag says
  otherwise. Unknown and conditional directions are withheld. Immediate reversal
  of the same piece is also withheld, matching the historical continuation
  policy; this graph does not model every possible parking or U-turn maneuver.
- **Access:** the most specific present tag in `motorcar`, `motor_vehicle`,
  `vehicle`, `access` controls explicit `no` exclusion. Eleven ways in the new
  source are excluded on that basis. Private and destination roads retain their
  geometry because the vehicle may have access; this does not assert legal
  permission. Conditional access, point barriers and vehicle-specific limits
  are not interpreted.
- **Turn restrictions:** the query now downloads them. The 132 relations remain
  in the raw source, and affected edges list `restriction_relation_ids`.
  **They are not enforced.** Successors describe physical continuations with the
  reversal exception above; they do not promise that a particular turn is legal.
- **Height and parking:** layer/bridge/tunnel/covered tags are retained, but
  stacking order is not altitude. There are no lane connections, surveyed
  elevation constraints, or guarantees of road coverage inside parking
  structures. Missing, ambiguous or unsupported map evidence must be visible
  to evaluation and must permit abstention.
- **Date:** the map snapshot is later than the recording. Changed geometry,
  restrictions or access must not be mistaken for a filter error or silently
  corrected using the reference trajectory.

## Attribution and data license

The raw OSM snapshot and derived road graph are data under
[ODbL 1.0](https://www.openstreetmap.org/copyright):
**© OpenStreetMap contributors**. Preserve that attribution and the data license
when displaying or distributing the fixture. Compiler and test code use the
repository's code license; the data license is recorded separately here and in
the source metadata.

The source model is documented in [OSM Highways](https://wiki.openstreetmap.org/wiki/Highways),
the distinction between stacking order and height in
[OSM layer](https://wiki.openstreetmap.org/wiki/Key:layer), and public endpoints
in the [Overpass instance list](https://wiki.openstreetmap.org/wiki/Overpass_API).
