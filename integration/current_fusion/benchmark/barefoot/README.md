# Barefoot on the eight labeled road traces

Can Barefoot reduce wrong road associations without accepting unsupported roads? This follow-up runs the actual [Barefoot 0.1.5 library](https://github.com/bmwcarit/barefoot/tree/97f1c03e5df96ef2571f8af443fc6dc39e8b217d) on the original eight authored fixtures. It compares its live endpoint estimates and batch paths with the retained native and Leuven 1.1.4 results from the [causal benchmark](../REPORT.md#2-actual-online-and-offline-matcher-comparison).

The [sensor-fusion follow-up](fusion/README.md) executes the Barefoot-assisted navigation filter on the four recorded GNSS outage masks.
The tentative research choice from the subsequent full-drive experiments is [continuous road-profile aiding](fusion/trajectory_profile/DESIGN.md), which retains Barefoot association and tracks the displacement inferred from connected road geometry.

The fixtures have 1,841 labeled epochs and 119 explicitly unsupported epochs. They characterize association behavior on constructed road worlds, with no IMU dynamics or real-world road-label validation. The native and Leuven rows are the original executed runs, rescored against the same retained labels.

## Results

Each cell contains **wrong / withheld** over labeled epochs. Correct = labeled − wrong − withheld.

| Fixture | Labeled | Native | Leuven online | Leuven offline | Barefoot online | Barefoot offline | Barefoot 40 m online | Barefoot 40 m offline |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Straight | 240 | 0 / 5 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| Turn | 240 | 0 / 5 | 1 / 0 | 0 / 0 | 16 / 0 | 3 / 0 | 8 / 0 | 3 / 0 |
| Fork | 200 | 0 / 3 | 0 / 0 | 0 / 0 | 5 / 0 | 0 / 0 | 1 / 0 | 0 / 0 |
| Parallel | 240 | 60 / 2 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| Disconnected crossing | 240 | 0 / 5 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| Missing road (supported portion) | 81 | 0 / 1 | 0 / 0 | 0 / 0 | 0 / 1 | 0 / 1 | 0 / 1 | 0 / 1 |
| Revisit | 480 | 0 / 19 | 8 / 5 | 12 / 0 | 22 / 0 | 16 / 0 | 20 / 0 | 16 / 0 |
| Curve | 120 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| **Total** | **1,841** | **60 / 40** | **9 / 5** | **12 / 0** | **43 / 1** | **19 / 1** | **29 / 1** | **19 / 1** |

| Matcher | Correct / labeled | Unsupported picks / 119 | Unsupported abstentions / 119 |
|---|---:|---:|---:|
| Native | 1,741 (94.57%) | 0 | 119 |
| Leuven online | 1,827 (99.24%) | 13 | 106 |
| Leuven offline | 1,829 (99.35%) | 13 | 106 |
| Barefoot online (defaults) | 1,797 (97.61%) | 0 | 119 |
| Barefoot offline (defaults) | 1,821 (98.91%) | 0 | 119 |
| Barefoot online (40 m) | 1,811 (98.37%) | 0 | 119 |
| Barefoot offline (40 m) | 1,821 (98.91%) | 0 | 119 |

- **Parallel roads.** Both Barefoot modes and Leuven keep the occupied road through the drift. Native switches to the parallel road for 60 epochs and abstains for two.
- **Junctions.** Barefoot's default online selection remains on the previous road for 3.5 and 4.5 s after the two turns. The 40 m configuration cuts both runs to 2 s. Batch matching reduces the turn errors to three epochs. Most remaining Barefoot mistakes cluster around junctions, including the revisit loop.
- **Missing road.** Both Barefoot settings abstain at all 119 unsupported epochs, as does native. Leuven selects a mapped road at 13. The one supported Barefoot abstention is at 40 s, just before the road label becomes null. For the default online run, 69 of the 120 empty updates had a spatial candidate that Barefoot's `Minset` removed, including 68 unsupported epochs. The corresponding 40 m count is 14, including 13 unsupported epochs. In this fixture the candidate is the projected end of a road with no successors. That endpoint rule explains much of the result and does not establish reliable off-road detection on continuous or connected networks.

Barefoot provides a useful additional causal HMM comparator. Its road-selection accuracy exceeds native on the parallel-road case, and it retains the native matcher's absence of false picks on this particular missing-road fixture. The default and 40 m settings both produce more wrong labeled picks than Leuven online. These counts do not establish that Barefoot's estimates are suitable for direct navigation-filter feedback.

## Configuration and validation

- The original compressed fixture archive provides the exact stored observations, graph, and labels. The adapter passes only graph and observations to Java. No traces are regenerated or resampled. Each directed source edge becomes one Barefoot road with the original polyline and endpoint node IDs. WGS84 geodesic conversion uses the fixture origin and preserves each road's length within 1 mm. The adapter checks every directed successor set against the source graph, including the disconnected crossing.
- Both Barefoot settings consume position and acquisition timestamp only, like Leuven for the position input. Barefoot also uses time-priority routing with upstream residential defaults (50 km/h speed, priority 2.5) because the authored graphs contain no speed limits or priorities. No heading, covariance, or IMU input is used. The default library settings are sigma 10 m, radius 200 m, adaptive lambda 0, max route distance 15 km, and shortened turns enabled. The fixed Leuven-window comparison uses sigma 5 m and radius 40 m, matching Leuven's observation noise and candidate distance configuration while retaining Barefoot's transition model. Neither set was chosen from measured results.
- Online uses `Matcher.execute`, `MatcherKState.update`, and the current filtered `estimate` at every 0.5 s epoch, never revising earlier publications. `KState` ignores empty vectors and preserves its earlier estimate, so an empty current vector is scored as an abstention rather than republishing a stale match. Offline uses the upstream `Matcher.mmatch(samples, 0, 0)` and `KState.sequence()` backtracking API, which starts from the final filtered estimate. Zero distance and interval thresholds keep all input samples eligible. Empty updates omitted by Barefoot are restored as abstentions at the original epochs; all batch rows are published only at complete-input availability.
- The score routine is the original `fixtures.association_score`. Each Barefoot online arm passed exact half-trace prefix and changed-future-suffix checks on all eight cases; the changed suffix used the same out-of-map positions as the original benchmark. Every changed-suffix epoch withheld. Two independent complete Barefoot executions returned identical retained evidence, including all decisions, candidate counts, and scores. The retained native and Leuven counts were checked against the original summary. The publication delays represent input availability, and no CPU latency or memory footprint is measured.

## Reproduce

Build the pinned unmodified library with Maven and a JDK (the executed build used Maven 3.9.12 and OpenJDK 17.0.21):

```sh
git clone https://github.com/bmwcarit/barefoot.git /tmp/barefoot-source
git -C /tmp/barefoot-source checkout 97f1c03e5df96ef2571f8af443fc6dc39e8b217d
mvn -f /tmp/barefoot-source/pom.xml -DskipTests package
python3 integration/current_fusion/benchmark/barefoot/run.py \
  /tmp/barefoot-source/target/barefoot-0.1.5-matcher-jar-with-dependencies.jar \
  /tmp/barefoot-results.json.gz
```

[Retained results](evidence.json.gz) include every Barefoot row, comparison scores, source/version and input/code hashes, settings and prefix-check outcomes. [Java adapter](BarefootProbe.java) and [Python runner](run.py) reproduce the comparison without PostGIS or a map server. Upstream unit tests were skipped for the build. No navigation estimator or original benchmark evidence was modified.
