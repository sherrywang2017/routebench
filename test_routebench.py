from math import dist
import pytest
import routebench as rb


def test_scenarios_repeat_and_balance():
    batch = list(rb.scenes(200, 8241))
    assert batch == list(rb.scenes(200, 8241))
    assert len(set(s.id for s in batch)) == 200
    assert sum(s.kind == 'Crossing' for s in batch) == 100


def test_astar_detour():
    center = (6., 3.)
    route = rb.astar(rb.START, (center, center), 6)
    assert route[-1] == rb.GOAL
    assert min(dist(p, center) for p in route) >= rb.INFLATE
    assert max(dist(a, b) for a, b in zip([rb.START]+route, route)) <= 2**.5/6+1e-9


def test_straight_line_and_blocked_goal():
    assert len(rb.astar(rb.START, ((9., 0.),)*2, 4)) == 40
    assert rb.astar(rb.START, (rb.GOAL,)*2, 4) == []


def test_swept_contact_between_frames():
    assert rb.separation((0,0),(2,0),(1,-1),(1,1)) == 0
    assert rb.separation((0,0),(2,0),(0,1),(2,1)) == 1


def test_stop_overrides_approach_but_allows_escape():
    obstacle = (.68, 0)
    assert rb.guard((0,0),(.05,0),obstacle,obstacle) == ((0,0),True)
    assert rb.guard((0,0),(-.05,0),obstacle,obstacle) == ((-.05,0),False)


@pytest.mark.parametrize('delay', [0, 37, 50, 770])
def test_plan_release_and_world_clock(delay):
    # Deterministic clock doubles only in tests. Production uses perf_counter_ns.
    s = rb.Scene(1, 'Crossing', 6., 5., 0., 1.)
    row, calls, trace = rb.simulate(s, 'Snapshot', 4, lambda *_: ([rb.GOAL], delay*10**6))
    assert calls[0]['applied_s'] == pytest.approx(delay/1000)
    assert all(c['applied_s'] is None or c['applied_s'] >= c['ready_s'] for c in calls)
    assert all(x == 1 and y == pytest.approx(5+t) for t,x,_,_,y,_ in trace if t <= delay/1000)
    assert row['duration_s'] == pytest.approx(10+delay/1000)


def test_contact_while_waiting():
    scene = rb.Scene(1, 'Head-on', 2., 3., -1., 0.)
    row, _, _ = rb.simulate(scene, 'Corridor', 4, lambda *_: ([], 0))
    assert row['outcome'] == 'contact' and row['distance_m'] == 0


def test_timeout_no_path():
    scene = rb.Scene(1, 'Crossing', 4., 3., 0., 1.)
    row, _, _ = rb.simulate(scene, 'Forecast', 4, lambda *_: ([], 0))
    assert row['outcome'] == 'timeout' and row['duration_s'] == rb.LIMIT


@pytest.mark.parametrize('policy', rb.POLICIES)
def test_real_planner(policy):
    s = rb.Scene(1, 'Crossing', 5., 4., 0., 1.)
    row, calls, trace = rb.simulate(s, policy, 4)
    assert row['outcome'] == 'goal'
    assert all(c['elapsed_ns'] > 0 for c in calls)
    assert all(a[0] < b[0] for a,b in zip(trace, trace[1:]))
    assert all(dist(a[1:3],b[1:3]) <= b[0]-a[0]+1e-10 for a,b in zip(trace, trace[1:]))
