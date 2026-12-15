"""RouteBench: matched encounters with a wall-clock A* planner and a virtual clock."""
from dataclasses import dataclass, asdict
from heapq import heappush, heappop
from math import hypot, sqrt, dist
from time import perf_counter_ns
from statistics import median
from pathlib import Path
import argparse
import csv
import json
import platform
import random

import numpy as np

START, GOAL = (1., 3.), (11., 3.)
SPEED = 1.0
DT, PERIOD, LIMIT = 0.05, 0.5, 16.
CONTACT, STOP, INFLATE = 0.50, 0.67, 1.04
POLICIES = ('Snapshot', 'Forecast', 'Corridor')
ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'results'


@dataclass(frozen=True)
class Scene:
    id: int
    kind: str
    x: float
    y: float
    vx: float
    vy: float

    def at(self, t):
        return self.x + self.vx*t, self.y + self.vy*t


def scenes(n, seed):
    rng = random.Random(seed)
    for i in range(n):
        v = rng.uniform(.48, 1.28)
        if i % 2 == 0:
            yield Scene(i+1, 'Head-on', rng.uniform(8.8, 10.7),
                        3+rng.uniform(-.75, .75), -v, 0.)
        else:
            x = rng.uniform(4., 8.)
            vy = rng.choice([-v, v])
            yield Scene(i+1, 'Crossing', x, 3-vy*(x-1+rng.uniform(-1.4, 1.4)), 0., vy)


def separation(p, q, a, b):
    """Minimum centre distance over simultaneous linear segments."""
    x, y = p[0]-a[0], p[1]-a[1]
    dx, dy = q[0]-b[0]-x, q[1]-b[1]-y
    u = max(0., min(1., -(x*dx+y*dy)/(dx*dx+dy*dy or 1.)))
    return hypot(x+u*dx, y+u*dy)


def occupied(scene, t, mode):
    now = scene.at(t)
    if mode == 'Snapshot':
        return now, now
    if mode == 'Forecast':
        future = scene.at(t+1.0)
        return future, future
    if mode == 'Corridor':
        return now, scene.at(t+1.6)
    raise ValueError(mode)


def astar(p, segment, scale):
    """Eight-connected A* with octile heuristic and no diagonal corner cutting."""
    a, b = segment
    start = tuple(round(v*scale) for v in p)
    goal = tuple(round(v*scale) for v in GOAL)
    blocked = {}
    radius = min(INFLATE, max(0., separation(p, p, a, b)-.75/scale))

    def free(x, y):
        if (x, y) not in blocked:
            q = (x/scale, y/scale)
            blocked[x, y] = (.25 <= q[0] <= 11.75 and .25 <= q[1] <= 5.75
                             and separation(q, q, a, b) >= radius)
        return blocked[x, y]

    frontier = [(0., 0., start)]
    costs, parent = {start: 0.}, {}
    while frontier:
        _, neg, node = heappop(frontier)
        if -neg > costs[node]:
            continue
        if node == goal:
            route = []
            while node != start:
                route.append((node[0]/scale, node[1]/scale))
                node = parent[node]
            return route[::-1] or [GOAL]
        x, y = node
        for dx, dy in ((1,0),(1,1),(1,-1),(0,1),(0,-1),(-1,0),(-1,1),(-1,-1)):
            nx, ny = x+dx, y+dy
            g = -neg + (sqrt(2) if dx and dy else 1)
            if g >= costs.get((nx, ny), float('inf')) or not free(nx, ny):
                continue
            if dx and dy and not (free(nx, y) and free(x, ny)):
                continue
            u, v = abs(nx-goal[0]), abs(ny-goal[1])
            h = max(u,v)+(sqrt(2)-1)*min(u,v)
            costs[nx, ny], parent[nx, ny] = g, node
            heappush(frontier, (g+h, -g, (nx, ny)))
    return []


def timed_plan(p, segment, scale):
    start = perf_counter_ns()
    route = astar(p, segment, scale)
    return route, perf_counter_ns()-start


def calibrate():
    # A single shared grid, selected before any trials on a neutral blocked lane.
    times = {}
    for scale in (4, 6, 8):
        sample = [timed_plan(START, ((6., 3.),)*2, scale)[1]/1e6 for _ in range(9)]
        times[scale] = median(sample[1:])
    return min(times, key=lambda k: abs(times[k]-3.)), times


def guard(p, proposed, a, b):
    """Override any command that enters the stop envelope and worsens clearance."""
    moving = separation(p, proposed, a, b)
    if moving < STOP and moving < separation(p, p, a, b)-1e-10:
        return p, True
    return proposed, False


def simulate(scene, policy, scale, planner=timed_plan):
    t, p, route, pending = 0., START, [], None
    calls, trace = [], [[0., *START, *scene.at(0), False]]
    outcome, length, closest, stopped = 'timeout', 0., float('inf'), 0.
    for tick in range(round(LIMIT/DT)):
        if tick % round(PERIOD/DT) == 0 and pending is None:
            path, ns = planner(p, occupied(scene, t, policy), scale)
            calls.append(dict(id=scene.id, policy=policy, requested_s=t, elapsed_ns=ns,
                              ready_s=t+ns/1e9, applied_s=None, nodes=len(path)))
            pending = path
        end = (tick+1)*DT
        while t < end:
            if pending is not None and t >= calls[-1]['ready_s']:
                route, pending = pending, None
                calls[-1]['applied_s'] = t
            until = min(end, calls[-1]['ready_s']) if pending is not None else end
            while route and dist(p, route[0]) < 1e-10:
                route.pop(0)
            q = p
            if route:
                d = dist(p, route[0])
                until = min(until, t+d/SPEED)
                f = min(1., SPEED*(until-t)/d)
                q = tuple(x+(y-x)*f for x, y in zip(p, route[0]))
            a, b = scene.at(t), scene.at(until)
            q, held = guard(p, q, a, b)
            closest = min(closest, separation(p, q, a, b)-CONTACT)
            stopped += (until-t) if held else 0.
            length += dist(p, q)
            t, p = until, q
            trace.append([t, *p, *b, held])
            if closest <= 0 or dist(p, GOAL) < 1e-8:
                outcome = 'contact' if closest <= 0 else 'goal'
                break
        if outcome != 'timeout':
            break
    row = dict(id=scene.id, kind=scene.kind, policy=policy, outcome=outcome,
               duration_s=t, distance_m=length, min_gap_m=closest, held_s=stopped,
               plans=len(calls))
    return row, calls, trace


def write_csv(name, rows):
    with (OUT/name).open('w', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def summarize(rows, calls):
    for kind in ('All', 'Head-on', 'Crossing'):
        for policy in POLICIES:
            group = [r for r in rows if r['policy'] == policy and kind in ('All', r['kind'])]
            successes = [r for r in group if r['outcome'] == 'goal']
            ids = {r['id'] for r in group}
            times = [c['elapsed_ns']/1e6 for c in calls if c['policy']==policy and c['id'] in ids]
            yield dict(kind=kind, policy=policy, runs=len(group), goals=len(successes),
                       contacts=sum(r['outcome']=='contact' for r in group),
                       timeouts=sum(r['outcome']=='timeout' for r in group),
                       median_goal_s=median(r['duration_s'] for r in successes) if successes else None,
                       median_gap_m=median(r['min_gap_m'] for r in group),
                       stops=sum(r['held_s']>0 for r in group),
                       plan_p50_ms=median(times), plan_p95_ms=float(np.percentile(times, 95)))


def main(n, seed, scale):
    OUT.mkdir(exist_ok=True)
    grid, calibration = (scale, {}) if scale else calibrate()
    world = list(scenes(n, seed))
    write_csv('scenarios.csv', [asdict(s) for s in world])
    rows, calls, samples = [], [], {}
    for i, scene in enumerate(world):
        # Rotate execution order to distribute warm-cache and background-load effects.
        for mode in POLICIES[i%3:]+POLICIES[:i%3]:
            row, log, trace = simulate(scene, mode, grid)
            rows.append(row)
            calls.extend(log)
            if i < 24:
                samples.setdefault(scene.id, {})[mode] = trace
    summary = list(summarize(rows, calls))
    write_csv('runs.csv', rows)
    write_csv('planning.csv', calls)
    write_csv('summary.csv', summary)
    info = dict(seed=seed, scenes=n, cells_per_m=grid, calibration_ms=calibration,
                system=platform.system(), machine=platform.machine(), python=platform.python_version(),
                numpy=np.__version__)
    for name, data in [('samples', samples), ('experiment', info)]:
        (OUT/(name+'.json')).write_text(json.dumps(data, ensure_ascii=True), encoding='utf-8')
    print(info)
    for r in summary:
        print(r['kind'], r['policy'], r['goals'], r['contacts'], r['timeouts'], r['stops'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--scenes', type=int, default=200)
    parser.add_argument('--seed', type=int, default=8241)
    parser.add_argument('--grid', type=int, choices=(4, 6, 8))
    args = parser.parse_args()
    if args.scenes < 2:
        parser.error('At least two scenes required')
    main(args.scenes, args.seed, args.grid)
