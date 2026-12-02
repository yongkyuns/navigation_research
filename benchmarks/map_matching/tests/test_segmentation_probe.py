"""Characterize the preserved tracker without changing its reference sources."""
from copy import deepcopy
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from probe_segmentation import (ORIGINAL_GRAPH, compare_pair, merge_straight_case,
                                simulate, tile_groups)
from routefusion.tiles import Edge


@pytest.mark.parametrize("name", ["parallel_bias", "map_offset"])
def test_probe_preserves_complete_physical_map_and_input_graph(name):
    source = ORIGINAL_GRAPH(simulate.Case(name))
    snapshot = deepcopy({key: edge.to_dict() for key, edge in source.edges.items()})
    result = merge_straight_case(source)
    assert len(source.edges) == 4 and len(result.edges) == 2
    assert len(source.loaded) == 56 and result.loaded == source.loaded
    assert result.version == source.version and result.origin_wgs84 == source.origin_wgs84
    assert tile_groups(result) == tile_groups(source)
    assert snapshot == {key: edge.to_dict() for key, edge in source.edges.items()}
    for edge in result.edges.values():
        originals = [e for e in source.edges.values() if e.group == edge.group]
        for x in [0., 31., 511., 512., 513., 1000., 1400.]:
            point = np.array([x, edge.points[0, 1] + 3.])
            before = min((e.project(point) for e in originals), key=lambda p: p.distance)
            after = edge.project(point)
            np.testing.assert_allclose(before.point, after.point, atol=1e-12)
            np.testing.assert_array_equal(before.tangent, after.tangent)


@pytest.mark.parametrize("change", ["fork", "gap", "width", "layer", "group", "bend", "reverse", "coverage"])
def test_probe_refuses_non_equivalent_graph_changes(change):
    source = ORIGINAL_GRAPH(simulate.Case("parallel_bias"))
    if change == "fork":
        source.edges["main_0"].successors = ("main_1", "parallel_1")
    elif change == "gap":
        source.edges["main_1"] = Edge("main_1", [[512., 1e-9], [1400., 0]], group="main")
    elif change == "width":
        source.edges["main_1"].half_width += 1
    elif change == "layer":
        source.edges["main_1"].layer = 1
    elif change == "group":
        source.edges["main_1"].group = "different"
    elif change == "bend":
        source.edges["main_1"] = Edge("main_1", [[512., 0], [1400., .1]], group="main")
    elif change == "reverse":
        source.edges["main_1"] = Edge("main_1", [[512., 0], [0., 0]], group="main")
    elif change == "coverage":
        source.loaded.remove((0, 0))
    with pytest.raises(ValueError):
        merge_straight_case(source)


def test_diagnostic_exposes_reference_segmentation_sensitivity():
    result = compare_pair("parallel_bias", 100)
    assert result["map_free_states_bit_identical"]
    assert result["map_free_covariances_bit_identical"]
    baseline = {r["t"]: r for r in result["baseline_records"]}
    merged = {r["t"]: r for r in result["merged_records"]}
    assert baseline[65.]["status"] == "AMBIGUOUS"
    assert baseline[65.]["pruned_mass"] > .05
    assert merged[65.]["status"] == "LATCHED"
    assert result["merged_metrics"]["output_rmse_m"] < result["baseline_metrics"]["output_rmse_m"]
    assert result["merged_max_correction_change_m"] < .5 * result["baseline_max_correction_change_m"]
