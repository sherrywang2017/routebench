# RouteBench · Robot obstacle avoidance in Python

How much does looking ahead help a robot avoid a moving obstacle? I tested three ways of representing obstacles in a shared A* planner across **200 matched scenarios and 600 runs**. Each new path takes effect only after its measured computation time has elapsed.

![Scene 004 in 3D. The robot takes a detour around a moving cart and reaches the goal.](media/warehouse-preview.gif)

The animation follows a recorded simulation. All scenes are synthetic. No physical robot was tested.

## Watch the experiment

[3D warehouse animation](media/RouteBench-3D.mp4) · [Three synchronized runs](media/RouteBench.mp4) · [Recorded results](results/summary.csv)

For an interactive comparison, [download the standalone replay](media/RouteBench.html?raw=true) and open the saved HTML file in a browser. It runs offline. Press **Restart** and **Play** or scrub to 5.75 s in scene 004. The Snapshot robot has made contact. The Forecast robot makes contact at 6.70 s. The Corridor robot reaches its goal in 12.92 s. The dropdown contains the first 24 scenarios.

![The three recorded trajectories in crossing 004](media/01-RouteBench.png)

## What changed?

A 1 m/s disc robot travels from (1, 3) to (11, 3) in a 12 × 6 m arena. One disc moves at constant velocity across or against its route. Both discs have radius 0.25 m. The experiments use identical start conditions across policies and rotate execution order. Each planning tick changes just the occupied region supplied to the same eight-connected A* planner.

| Policy | Region used by A* | Head-on arrivals | Crossing arrivals | Median successful crossing |
| --- | --- | ---: | ---: | ---: |
| Snapshot | Current obstacle position | 100/100 | 50/100 | 10.81 s |
| Forecast | Position 1 second ahead | 98/100 | 74/100 | 10.39 s |
| Corridor | Segment swept over the next 1.6 seconds | 100/100 | 92/100 | 11.76 s |

These numbers describe the included run. Corridor reached 42 more crossing goals than Snapshot. The successful subsets differ, so the two median durations cannot establish a per-encounter cost. Corridor still had eight contacts. There were no timeouts. This result depends on a particular traffic distribution, perfect obstacle state estimates and a simple point-following controller. The model has no acceleration or steering constraints. The 3D body orientation is smoothed for display. The warehouse markings and shelves are scenery.

## Clocks and collision checks

- Before the benchmark, a blocked straight lane is solved at 4, 6 and 8 cells/m. At each scale the first call warms up the planner. The median of eight further calls closest to 3 ms determines one grid for every trial. The included run used 6 cells/m.
- A plan uses a nominal 1.04 m exclusion radius around the obstacle model. If the start lies too close, this shrinks to leave the rounded start traversable. The independent stop rule still applies.
- The loop requests a plan every 0.5 s when idle. Python measures the A* call with perf_counter_ns(). The simulation follows its previous command and splits the 50 ms step at the precise release time. The first command is stationary. Only the A* call is timed. CSV export, display and calibration are excluded.
- For each motion segment, the guard compares the closest approach during movement with that during a hold. It overrides motion below 0.67 m centre separation when holding improves clearance. An approaching obstacle may still hit a stopped robot. Continuous relative-segment distance detects contact at 0.50 m or less. The trial ends at the end of the detecting segment, at the goal or at 16 s.
- See [scenario inputs](results/scenarios.csv), [600 outcomes](results/runs.csv), [12,479 measured calls](results/planning.csv) and [machine and calibration information](results/experiment.json). A blank applied_s means the simulation ended before release. Timing varies with CPU load. The seed reproduces the inputs, while measured latencies and outcomes can vary.

## Reproduce on Windows

From a copy of the project folder with Python 3.13 installed, open PowerShell and run the following. The benchmark replaces CSVs and traces in results, so keep the original copy for comparison.

```powershell
python -m venv .venv
.venv/Scripts/python.exe -m pip install -r requirements.txt
.venv/Scripts/python.exe -m pytest -q
.venv/Scripts/python.exe routebench.py --scenes 200 --seed 8241 --grid 6
.venv/Scripts/python.exe showcase.py --video
.venv/Scripts/python.exe viewer.py
```

Omit --grid 6 to recalibrate. The simulation itself requires only Python and NumPy. Pillow, Matplotlib font discovery and imageio-ffmpeg support the media export. The supplied 3D animation is optional. To rebuild it from the default batch with Blender 4.3, run the following commands. The script selects OptiX when available and otherwise uses the CPU.

```powershell
& 'C:/Program Files/Blender Foundation/Blender 4.3/blender.exe' --background --factory-startup --python-exit-code 1 --python warehouse.py
.venv/Scripts/python.exe encode.py
```

The warehouse scene and the print imagery are composed for the supplied crossing 004. If you change the scene generator or seed, revisit the camera, markings, labels and captions before reuse.
