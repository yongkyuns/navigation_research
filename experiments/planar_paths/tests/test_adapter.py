"""Acceptance tests for physical path identity and conservative map suspension."""
import numpy as np
import pytest

from experiments.planar_paths.adapter import PathMap, PlanarPathTracker
from routefusion.filter import N, PXY, VXY, PVT, PlanarFilter
from routefusion.tiles import Edge, TileStore
from routefusion.tracker import TrackerConfig


def road(name, points, successors=(), **attributes):
    return Edge(name, np.asarray(points, dtype=float), tuple(successors),
                **{'group': 'main', **attributes})


def store(*edges):
    result = TileStore()
    for edge in edges:
        result.add(edge)
    return result


def split_road(split=512., end=1400., names=('first', 'last')):
    return store(road(names[0], [[0., 0.], [split, 0.]], (names[1],)),
                 road(names[1], [[split, 0.], [end, 0.]]))


def navigation(position=(50., 4.), velocity=(0., 0.)):
    x = np.zeros(N)
    x[PXY], x[VXY] = position, velocity
    return PlanarFilter(x, np.eye(N))


def assert_state_equal(actual, expected):
    np.testing.assert_array_equal(actual.x, expected.x)
    np.testing.assert_array_equal(actual.P, expected.P)


def assert_raw_output(output, tracker):
    assert output.status == 'MAP_UNAVAILABLE'
    assert output.route_group is None
    np.testing.assert_array_equal(output.position, tracker.base.x[PXY])
    np.testing.assert_array_equal(output.covariance, tracker.base.P[PXY, PXY])


def test_path_identity_ignores_source_names_partition_and_collinear_vertices():
    a = PathMap(split_road(40., 100., ('western', 'eastern')))
    b_source = store(
        road('renamed_end', [[70., 0.], [85., 0.], [100., 0.]]),
        road('renamed_start', [[0., 0.], [15., 0.], [70., 0.]], ('renamed_end',)))
    b = PathMap(b_source)
    c = PathMap(store(road('one_piece', [[0., 0.], [100., 0.]])))
    assert set(a.edges) == set(b.edges) == set(c.edges)
    assert len(a.edges) == 1
    identity = next(iter(a.edges))
    assert a.source_edges[identity] == ('western', 'eastern')
    assert b.source_edges[identity] == ('renamed_start', 'renamed_end')
    assert a.source_to_path == {'western': identity, 'eastern': identity}
    for graph in (a, b, c):
        np.testing.assert_array_equal(graph.edges[identity].points, [[0., 0.], [100., 0.]])
        assert graph.edges[identity].successors == ()


@pytest.mark.parametrize('change', ['bend', 'gap', 'reverse', 'width', 'layer', 'group', 'unlinked'])
def test_real_boundaries_are_not_collapsed(change):
    end_points = [[50., 0.], [100., 0.]]
    attributes = {}
    if change == 'bend': end_points = [[50., 0.], [100., 20.]]
    if change == 'gap': end_points = [[51., 0.], [100., 0.]]
    if change == 'reverse': end_points = [[50., 0.], [0., 0.]]
    if change == 'width': attributes['half_width'] = 4.
    if change == 'layer': attributes['layer'] = 1
    if change == 'group': attributes['group'] = 'service'
    successors = () if change == 'unlinked' else ('b',)
    graph = PathMap(store(road('a', [[0., 0.], [50., 0.]], successors),
                          road('b', end_points, **attributes)))
    a, b = (graph.source_to_path[k] for k in ('a', 'b'))
    assert a != b
    assert len(graph.edges) == 2
    assert graph.edges[a].successors == (() if change == 'unlinked' else (b,))
    assert graph.edges[b].successors == ()


def test_fork_and_merge_connectivity_are_preserved():
    fork = PathMap(store(
        road('approach', [[0., 0.], [50., 0.]], ('straight', 'exit')),
        road('straight', [[50., 0.], [100., 0.]]),
        road('exit', [[50., 0.], [100., 20.]])))
    assert len(fork.edges) == 3
    assert set(fork.edges[fork.source_to_path['approach']].successors) == {
        fork.source_to_path['straight'], fork.source_to_path['exit']}
    merge = PathMap(store(
        road('straight', [[-50., 0.], [0., 0.]], ('departure',)),
        road('joining', [[-50., 20.], [0., 0.]], ('departure',)),
        road('departure', [[0., 0.], [100., 0.]])))
    assert len(merge.edges) == 3
    departure = merge.source_to_path['departure']
    assert merge.edges[merge.source_to_path['straight']].successors == (departure,)
    assert merge.edges[merge.source_to_path['joining']].successors == (departure,)


def test_unknown_successor_is_retained_as_unavailable():
    graph = PathMap(store(road('known', [[0., 0.], [100., 0.]], ('not_loaded',))))
    edge = graph.edges[graph.source_to_path['known']]
    assert len(edge.successors) == 1
    assert edge.successors[0] not in graph.edges
    assert not graph.available(edge.successors[0])


def test_source_cycle_remains_a_closed_cycle():
    graph = PathMap(store(
        road('a', [[0., 0.], [50., 0.]], ('b',)),
        road('b', [[50., 0.], [100., 0.]], ('c',)),
        road('c', [[100., 0.], [100., 100.]], ('d',)),
        road('d', [[100., 100.], [0., 100.]], ('e',)),
        road('e', [[0., 100.], [0., 0.]], ('a',))))
    assert set(graph.source_to_path) == {'a', 'b', 'c', 'd', 'e'}
    start = graph.source_to_path['a']
    current, seen = start, set()
    while current not in seen:
        seen.add(current)
        successors = graph.edges[current].successors
        assert len(successors) == 1
        current = successors[0]
    assert current == start
    assert seen == set(graph.edges)
    assert len(seen) == 5  # No source member of a directed cycle is joined.


def test_duplicate_physical_identity_is_rejected():
    source = store(road('independent_a', [[0., 0.], [100., 0.]]),
                   road('independent_b', [[0., 0.], [100., 0.]]))
    with pytest.raises(ValueError):
        PathMap(source)


def test_partition_changes_do_not_change_filter_outputs_or_cell_ownership():
    trackers = [PlanarPathTracker(navigation((15., 4.), (8., 0.)), source)
                for source in (split_road(40., 200.), split_road(70., 200., ('x', 'y')))]
    controls = [tracker.base.clone() for tracker in trackers]
    for t in range(1, 11):
        z = PVT(t, t, np.array([15.+8*t, 4.]), np.array([8., 0.]), np.eye(4))
        for tracker, control in zip(trackers, controls):
            for _ in range(5):
                tracker.predict(np.zeros(2), 0., .2)
                control.predict(np.zeros(2), 0., .2)
            control.nhc(); control.update_pvt(z)
        a, b = [tracker.step(t, z) for tracker in trackers]
        assert a.status == b.status
        assert a.route_group == b.route_group
        np.testing.assert_array_equal(a.position, b.position)
        np.testing.assert_array_equal(a.covariance, b.covariance)
        for tracker, control in zip(trackers, controls):
            assert_state_equal(tracker.base, control)
        assert len(trackers[0].branches) == len(trackers[1].branches) == 1
        left, right = (tracker.branches[0] for tracker in trackers)
        assert left.edge_id == right.edge_id
        assert left.used_cells == right.used_cells
        assert_state_equal(left.nav, right.nav)


@pytest.mark.parametrize('position,missing', [((100., 4.), (5, 0)), ((700., 4.), (0, 0))])
def test_partial_path_coverage_abstains_on_either_side_of_source_seam(position, missing):
    source = split_road()
    tracker = PlanarPathTracker(navigation(position), source)
    path = next(iter(tracker.tiles.edges))
    assert tracker.tiles.available(path)
    assert source.key(np.asarray(position)) != missing
    source.loaded.remove(missing)
    assert not tracker.tiles.available(path)
    output = tracker.step(1.)
    assert_raw_output(output, tracker)
    assert tracker.branches == []


def test_lost_source_ownership_makes_a_path_unavailable():
    source = split_road()
    graph = PathMap(source)
    path = graph.source_to_path['first']
    assert graph.available(path)
    source.tile_edges[(5, 0)].remove('last')
    assert any('last' in owners for owners in source.tile_edges.values())
    assert not graph.available(path)


def test_missing_nearby_alternative_does_not_create_a_confident_single_road():
    source = store(road('main', [[0., 0.], [1400., 0.]]),
                   road('alternative', [[0., 26.], [1400., 26.]], group='parallel'))
    tracker = PlanarPathTracker(navigation((50., 4.)), source)
    source.tile_edges[(5, 0)].remove('alternative')
    assert tracker.tiles.available(tracker.tiles.source_to_path['main'])
    assert not tracker.tiles.available(tracker.tiles.source_to_path['alternative'])
    assert_raw_output(tracker.step(1.), tracker)


def test_coverage_suspension_keeps_sensor_updates_and_used_cells_without_refusion():
    source = split_road()
    tracker = PlanarPathTracker(navigation(), source, TrackerConfig(latch_dwell_epochs=2))
    tracker.step(1.)
    assert tracker.step(2.).status == 'LATCHED'
    assert len(tracker.branches) == 1
    cells = tracker.branches[0].used_cells
    assert cells
    branch_control, raw_control = tracker.branches[0].nav.clone(), tracker.base.clone()
    expected_log_weight = tracker.branches[0].log_weight
    source.loaded.remove((5, 0))
    for _ in range(5):
        tracker.predict(np.zeros(2), 0., .2)
        branch_control.predict(np.zeros(2), 0., .2)
        raw_control.predict(np.zeros(2), 0., .2)
    z = PVT(3., 3, np.array([50., 4.]), np.zeros(2), np.eye(4)*4)
    branch_control.nhc()
    expected_log_weight += branch_control.update_pvt(z)
    raw_control.nhc(); raw_control.update_pvt(z)
    assert_raw_output(tracker.step(3., z), tracker)
    assert len(tracker.branches) == 1
    assert tracker.branches[0].used_cells == cells
    assert tracker.branches[0].log_weight == expected_log_weight
    assert_state_equal(tracker.branches[0].nav, branch_control)
    assert_state_equal(tracker.base, raw_control)
    source.loaded.add((5, 0))
    branch_control.nhc()
    restored = tracker.step(4.)
    assert restored.status == 'AMBIGUOUS'  # Ordinary latch dwell restarts.
    assert tracker.branches[0].used_cells == cells
    assert_state_equal(tracker.branches[0].nav, branch_control)
    assert tracker.branches[0].log_weight == 0.  # One retained hypothesis is normalized.
    assert tracker.step(5.).status == 'LATCHED'
    assert tracker.branches[0].used_cells == cells
    assert tracker.branches[0].log_weight == 0.
    # A second loss/restore at the same physical cell must not manufacture a factor.
    source.loaded.remove((5, 0))
    branch_control = tracker.branches[0].nav.clone()
    branch_control.nhc()
    assert_raw_output(tracker.step(6.), tracker)
    assert_state_equal(tracker.branches[0].nav, branch_control)
    assert tracker.branches[0].used_cells == cells
    assert tracker.branches[0].log_weight == 0.
    source.loaded.add((5, 0))
    branch_control.nhc()
    assert tracker.step(7.).status == 'AMBIGUOUS'
    assert_state_equal(tracker.branches[0].nav, branch_control)
    assert tracker.branches[0].log_weight == 0.
    assert tracker.step(8.).status == 'LATCHED'
    assert tracker.branches[0].used_cells == cells
    assert tracker.branches[0].log_weight == 0.


def test_crossing_source_split_inside_one_cell_does_not_apply_another_factor():
    tracker = PlanarPathTracker(navigation((25., 4.), (4., 0.)), split_road(28., 200.))
    tracker.step(1.)
    assert len(tracker.branches) == 1
    cells = tracker.branches[0].used_cells
    assert len(cells) == 1 and cells[0][2] == 3  # The existing 8 m cell is [24,32).
    sensor_only = tracker.branches[0].nav.clone()
    for _ in range(5):
        tracker.predict(np.zeros(2), 0., .2)
        sensor_only.predict(np.zeros(2), 0., .2)
    sensor_only.nhc()
    tracker.step(2.)
    assert 28. < tracker.base.x[0] < 32.
    assert tracker.branches[0].used_cells == cells
    assert_state_equal(tracker.branches[0].nav, sensor_only)


def test_coverage_failure_discards_children_with_partially_applied_factors(monkeypatch):
    def two_roads():
        return store(road('a', [[0., 0.], [1400., 0.]]),
                     road('b', [[0., 8.], [1400., 8.]], group='parallel'))

    late_source, early_source = two_roads(), two_roads()
    late = PlanarPathTracker(navigation((50., 4.), (8., 0.)), late_source)
    early = PlanarPathTracker(navigation((50., 4.), (8., 0.)), early_source)
    for tracker in (late, early):
        tracker.step(1.)
        assert len(tracker.branches) == 2
        for _ in range(5):
            tracker.predict(np.zeros(2), 0., .2)
    old_cells = {b.edge_id: b.used_cells for b in late.branches}
    updated_children = []
    original_update = late._map_update

    def lose_coverage_after_first_factor(child):
        value = original_update(child)
        updated_children.append(child)
        late_source.loaded.remove((5, 0))
        return value

    monkeypatch.setattr(late, '_map_update', lose_coverage_after_first_factor)
    early_source.loaded.remove((5, 0))
    z = PVT(2., 2, np.array([58., 4.]), np.array([8., 0.]), np.eye(4))
    sensor_log_weights = {}
    for branch in early.branches:
        sensor_only = branch.nav.clone()
        sensor_only.nhc()
        sensor_log_weights[branch.edge_id] = branch.log_weight + sensor_only.update_pvt(z)
    assert_raw_output(early.step(2., z), early)
    assert_raw_output(late.step(2., z), late)
    assert len(updated_children) == 1
    child = updated_children[0]
    assert len(child.used_cells) == len(old_cells[child.edge_id]) + 1
    assert all(b is not child for b in late.branches)
    assert len(late.branches) == len(early.branches) == 2
    for actual, control in zip(late.branches, early.branches):
        assert actual.edge_id == control.edge_id
        assert actual.used_cells == control.used_cells == old_cells[actual.edge_id]
        assert actual.log_weight == control.log_weight == sensor_log_weights[actual.edge_id]
        assert_state_equal(actual.nav, control.nav)
    assert_state_equal(late.base, early.base)
    monkeypatch.setattr(late, '_map_update', original_update)
    for source in (late_source, early_source):
        source.loaded.add((5, 0))
    late.step(3.); early.step(3.)
    for actual, control in zip(late.branches, early.branches):
        assert actual.used_cells == control.used_cells
        assert actual.log_weight == control.log_weight
        assert len(actual.used_cells) == len(old_cells[actual.edge_id]) + 1
        assert_state_equal(actual.nav, control.nav)


@pytest.mark.parametrize('attribute,replacement', [('version','new-version'),
    ('tile_size',128.), ('origin_wgs84',[43.,-79.,0.])])
def test_observed_map_identity_change_is_sticky_even_after_aba_restore(attribute, replacement):
    source = split_road()
    tracker = PlanarPathTracker(navigation(), source)
    tracker.step(1.)
    assert tracker.branches
    original = getattr(source, attribute)
    setattr(source, attribute, replacement)
    assert_raw_output(tracker.step(2.), tracker)
    assert tracker.branches == []
    setattr(source, attribute, original)
    assert_raw_output(tracker.step(3.), tracker)
    assert tracker.branches == []


def test_duplicate_epoch_during_suspension_is_rejected_before_sensor_mutation():
    source = split_road()
    tracker = PlanarPathTracker(navigation(), source)
    tracker.step(1.)
    source.loaded.remove((5, 0))
    z = PVT(2., 2, np.array([50., 4.]), np.zeros(2), np.eye(4))
    tracker.step(2., z)
    raw = tracker.base.clone()
    branch = tracker.branches[0].nav.clone()
    with pytest.raises(ValueError):
        tracker.step(2., z)
    assert_state_equal(tracker.base, raw)
    assert_state_equal(tracker.branches[0].nav, branch)
