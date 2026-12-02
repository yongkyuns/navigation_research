"""Independent acceptance tests for the explicit bounded-curve option."""
import numpy as np
import pytest

from experiments.planar_paths.adapter import PathMap, PlanarPathTracker
from routefusion.filter import N, PXY, VXY, PVT, PlanarFilter
from routefusion.tiles import Edge, TileStore
from routefusion.tracker import TrackerConfig


CURVE = np.array([[0., 0.], [20., 0.], [40., 5.], [60., 15.],
                  [75., 30.], [85., 50.], [90., 70.], [90., 90.]]) * 10
RETURN = np.vstack([np.zeros(2), np.cumsum(np.array([
    [20., 0.], [20., 5.], [20., 10.], [15., 15.], [10., 20.],
    [5., 20.], [0., 20.], [-5., 20.], [-10., 20.], [-15., 15.],
    [-20., 10.], [-20., 5.], [-20., 0.]]), axis=0)])


def graph(points=CURVE, cuts=(), names=None, *, reverse_insertion=False):
    cuts = (0, *cuts, len(points)-1)
    names = names or tuple(f'piece_{i}' for i in range(len(cuts)-1))
    edges = [Edge(name, np.array(points[left:right+1]),
                  (names[i+1],) if i+1 < len(names) else (), group='main')
             for i, (name, left, right) in enumerate(zip(names, cuts, cuts[1:]))]
    source = TileStore()
    for edge in reversed(edges) if reverse_insertion else edges:
        source.add(edge)
    # Every representation has the same explicitly loaded background coverage.
    source.cover(points.min(axis=0)-256, points.max(axis=0)+256)
    return source


def curve_location():
    geometry = Edge('fixture', CURVE, group='main')
    index = 3
    distance = 8*np.floor((geometry.cumulative[index]+geometry.lengths[index]/2)/8)+4
    tangent = geometry.delta[index]/geometry.lengths[index]
    on_curve = CURVE[index]+tangent*(distance-geometry.cumulative[index])
    return on_curve + 4*np.array([-tangent[1], tangent[0]])


def navigation(position=None, velocity=(0., 0.)):
    x = np.zeros(N)
    x[PXY] = curve_location() if position is None else position
    x[VXY] = velocity
    return PlanarFilter(x, np.eye(N))


def assert_state_equal(actual, expected):
    np.testing.assert_array_equal(actual.x, expected.x)
    np.testing.assert_array_equal(actual.P, expected.P)


def assert_raw(output, tracker):
    assert output.status == 'MAP_UNAVAILABLE'
    assert output.route_group is None
    np.testing.assert_array_equal(output.position, tracker.base.x[PXY])
    np.testing.assert_array_equal(output.covariance, tracker.base.P[PXY, PXY])


def test_curve_vertices_and_identity_are_independent_of_seams_names_and_order():
    representations = [
        graph(names=('whole',)),
        graph(cuts=(2, 4), names=('entry', 'middle', 'exit')),
        graph(cuts=(1, 3, 6), names=('z', 'y', 'x', 'w'), reverse_insertion=True)]
    paths = [PathMap(source, join_curves=True) for source in representations]
    assert set(paths[0].edges) == set(paths[1].edges) == set(paths[2].edges)
    assert len(paths[0].edges) == 1
    pid = next(iter(paths[0].edges))
    for path in paths:
        np.testing.assert_array_equal(path.edges[pid].points, CURVE)
        assert path.edges[pid].successors == ()
        assert path.available(pid)
    assert paths[0].source_edges[pid] == ('whole',)
    assert paths[1].source_edges[pid] == ('entry', 'middle', 'exit')
    assert paths[2].source_edges[pid] == ('z', 'y', 'x', 'w')
    for path, source in zip(paths, representations):
        assert path.source_to_path == {eid: pid for eid in source.edges}


def test_curve_joining_requires_explicit_opt_in():
    source = graph(cuts=(2, 4))
    default = PathMap(source)
    assert len(default.edges) == len(source.edges) == 3
    assert len(PathMap(source, join_curves=True).edges) == 1


def test_roundoff_fixture_preserves_default_endpoints_and_simplifies_opt_in_once():
    points = np.array([
        [-0.030799605580990465, 0.014615062171077773],
        [-325.66274048701683, 420.49328682913955],
        [-651.2946813684528, 840.971958596108],
        [-976.9266222498886, 1261.4506303630765]])
    default = PathMap(graph(points, cuts=(1, 2)))
    endpoints = PathMap(graph(points[[0, -1]]))
    assert len(default.edges) == 1
    assert set(default.edges) == set(endpoints.edges)
    np.testing.assert_array_equal(next(iter(default.edges.values())).points, points[[0, -1]])
    # Per-source simplification is non-associative for these exact floats.
    # The opted-in policy must concatenate raw vertices and simplify only once.
    representations = [PathMap(graph(points, cuts=cuts), join_curves=True)
                       for cuts in ((), (1,), (1, 2))]
    reference = representations[0]
    assert len(reference.edges) == 1
    pid = next(iter(reference.edges))
    for path in representations[1:]:
        assert set(path.edges) == {pid}
        np.testing.assert_array_equal(path.edges[pid].points, reference.edges[pid].points)


@pytest.mark.parametrize('points', [
    np.array([[0., 0.], [100., 0.], [100., 100.]]),
    RETURN,
    np.array([[0., 0.], [100., 100.], [0., 100.], [100., 0.]])],
    ids=['sharp-turn', 'gradual-return', 'crossing'])
@pytest.mark.parametrize('partitioned', [False, True])
def test_unsupported_whole_geometry_cannot_be_hidden_in_source_partitions(points, partitioned):
    cuts = tuple(range(1, len(points)-1)) if partitioned else ()
    with pytest.raises(ValueError):
        PathMap(graph(points, cuts=cuts), join_curves=True)


def test_heading_limits_use_unwrapped_angles_across_the_atan2_branch_cut():
    westward = np.array([[0., 0.], [-20., 5.], [-40., 5.], [-60., 0.]])
    one = PathMap(graph(westward), join_curves=True)
    pieces = PathMap(graph(westward, cuts=(1, 2)), join_curves=True)
    assert set(one.edges) == set(pieces.edges)
    np.testing.assert_array_equal(next(iter(one.edges.values())).points, westward)


@pytest.mark.parametrize('headings,accepted', [
    ([0., 29.], True), ([0., 31.], False),
    ([0., 18., 36., 54., 72., 89.], True),
    ([0., 18., 36., 54., 72., 91.], False)],
    ids=['step-under30', 'step-over30', 'sweep-under90', 'sweep-over90'])
def test_adjacent_and_whole_path_heading_limits_apply_across_partitions(headings, accepted):
    radians = np.deg2rad(headings)
    delta = 100*np.column_stack([np.cos(radians), np.sin(radians)])
    points = np.vstack([np.zeros(2), np.cumsum(delta, axis=0)])
    for cuts in ((), tuple(range(1, len(points)-1))):
        source = graph(points, cuts=cuts)
        if accepted:
            assert len(PathMap(source, join_curves=True).edges) == 1
        else:
            with pytest.raises(ValueError):
                PathMap(source, join_curves=True)


def test_even_one_ulp_endpoint_gap_is_not_repaired_by_the_compiler():
    source = graph(cuts=(2,), names=('before', 'after'))
    old = source.edges['after']
    changed = old.points.copy()
    changed[0, 1] = np.nextafter(changed[0, 1], np.inf)
    source.edges['after'] = Edge('after', changed, old.successors, group='main')
    paths = PathMap(source, join_curves=True)
    before, after = (paths.source_to_path[name] for name in ('before', 'after'))
    assert before != after
    assert len(paths.edges) == 2
    assert paths.edges[before].successors == (after,)


def test_curved_tracker_moments_and_cells_are_invariant_across_source_seams():
    trackers = [PlanarPathTracker(navigation(), source, join_curves=True)
                for source in (graph(), graph(cuts=(2, 4), names=('a', 'b', 'c')))]
    for t in range(1, 5):
        z = PVT(float(t), t, curve_location(), np.zeros(2), np.eye(4)*4)
        outputs = [tracker.step(float(t), z) for tracker in trackers]
        assert outputs[0].status == outputs[1].status
        np.testing.assert_array_equal(outputs[0].position, outputs[1].position)
        np.testing.assert_array_equal(outputs[0].covariance, outputs[1].covariance)
        a, b = (tracker.branches[0] for tracker in trackers)
        assert a.edge_id == b.edge_id
        assert a.used_cells == b.used_cells
        assert a.log_weight == b.log_weight
        assert_state_equal(a.nav, b.nav)
        assert_state_equal(trackers[0].base, trackers[1].base)


def test_curved_path_requires_each_source_tile_owner():
    source = graph(cuts=(2, 4), names=('entry', 'middle', 'exit'))
    paths = PathMap(source, join_curves=True)
    pid = paths.source_to_path['middle']
    assert paths.available(pid)
    owner_tiles = [key for key, owners in source.tile_edges.items() if 'middle' in owners]
    assert len(owner_tiles) > 1
    source.tile_edges[owner_tiles[-1]].remove('middle')
    assert not paths.available(pid)
    assert any('middle' in owners for owners in source.tile_edges.values())


def test_curved_coverage_suspension_preserves_exact_sensor_moments_weights_and_cells():
    source = graph(cuts=(2, 4))
    tracker = PlanarPathTracker(navigation(), source,
                               TrackerConfig(latch_dwell_epochs=2), join_curves=True)
    tracker.step(1.)
    assert tracker.step(2.).status == 'LATCHED'
    cells = tracker.branches[0].used_cells
    before_weight = tracker.branches[0].log_weight
    branch_control, raw_control = tracker.branches[0].nav.clone(), tracker.base.clone()
    source.loaded.remove((3, 3))
    for _ in range(5):
        tracker.predict(np.zeros(2), 0., .2)
        branch_control.predict(np.zeros(2), 0., .2)
        raw_control.predict(np.zeros(2), 0., .2)
    z = PVT(3., 3, curve_location(), np.zeros(2), np.eye(4)*4)
    branch_control.nhc()
    expected_weight = before_weight + branch_control.update_pvt(z)
    raw_control.nhc(); raw_control.update_pvt(z)
    assert_raw(tracker.step(3., z), tracker)
    assert len(tracker.branches) == 1
    assert tracker.branches[0].used_cells == cells
    assert tracker.branches[0].log_weight == expected_weight
    assert_state_equal(tracker.branches[0].nav, branch_control)
    assert_state_equal(tracker.base, raw_control)
    source.loaded.add((3, 3))
    branch_control.nhc()
    assert tracker.step(4.).status == 'AMBIGUOUS'
    assert tracker.branches[0].used_cells == cells
    assert tracker.branches[0].log_weight == 0.
    assert_state_equal(tracker.branches[0].nav, branch_control)
    assert tracker.step(5.).status == 'LATCHED'
    assert tracker.branches[0].used_cells == cells


@pytest.mark.parametrize('attribute,replacement', [('version', 'changed'),
    ('tile_size', 128.), ('origin_wgs84', [43., -79., 0.])])
def test_curved_map_identity_invalidation_remains_sticky(attribute, replacement):
    source = graph(cuts=(2, 4))
    tracker = PlanarPathTracker(navigation(), source, join_curves=True)
    tracker.step(1.)
    assert tracker.branches
    original = getattr(source, attribute)
    setattr(source, attribute, replacement)
    assert_raw(tracker.step(2.), tracker)
    assert tracker.branches == []
    setattr(source, attribute, original)
    assert_raw(tracker.step(3.), tracker)
    assert tracker.branches == []


def test_real_fork_remains_explicit_without_a_premature_curved_exit():
    source = TileStore()
    source.add(Edge('approach', np.array([[-100., 0.], [0., 0.]]),
                    ('straight', 'curve_entry'), group='approach'))
    source.add(Edge('straight', np.array([[0., 0.], [300., 0.]]), group='straight'))
    small_curve = CURVE/10
    source.add(Edge('curve_entry', small_curve[:3], ('curve_exit',), group='left'))
    source.add(Edge('curve_exit', small_curve[2:], group='left'))
    source.cover([-256., -256.], [512., 512.])
    tracker = PlanarPathTracker(navigation((-40., 0.), (4., 0.)), source, join_curves=True)
    paths = tracker.tiles
    approach, straight, left = (paths.source_to_path[name]
                               for name in ('approach', 'straight', 'curve_entry'))
    assert len(paths.edges) == 3
    assert set(paths.edges[approach].successors) == {straight, left}
    for t in range(1, 10):
        for _ in range(5): tracker.predict(np.zeros(2), 0., .2)
        z = PVT(float(t), t, np.array([-40.+4*t, 0.]), np.array([4., 0.]), np.eye(4))
        output = tracker.step(float(t), z)
        assert tracker.base.x[0] < 0.
        assert output.route_edge != left
