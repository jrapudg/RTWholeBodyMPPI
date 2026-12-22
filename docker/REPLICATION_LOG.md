---
venue: ICRA
year: 2025
repo: jrapudg__RTWholeBodyMPPI
url: https://github.com/jrapudg/RTWholeBodyMPPI
commit: 55e6dc3
paper: Real-Time Whole-Body Control of Legged Robots with Model-Predictive Path Integral Control
languages: Python (MuJoCo, NumPy), C++ (ROS 1, Gazebo and hardware interface)
ros: ROS 1 Noetic (Gazebo part only; the MuJoCo part needs no ROS)
upstream_docker: "prebuilt image jrapudg/whole_body_mppi:v1.0 works (11.1 GB); Dockerfile_go1 is its recipe and was not rebuilt"
replication_files: docker/Dockerfile.demo, docker/run_demo.py, docker/run_ablation.py, docker/Dockerfile.gazebo, docker/Dockerfile.gazebo.dockerignore, docker/run_gazebo.py
base_image: "python:3.9-slim-bookworm (MuJoCo); jrapudg/whole_body_mppi:v1.0 (Gazebo)"
gpu_required: "no"
data: none (robot models, gaits and scenes are bundled)
demo: "MuJoCo: walk_straight, walk_octagon, big_box and stairs with the paper's parameters, direct vs cubic sampling, box pushing, Fig. 7 sweeps; Gazebo: walk_straight and walk_octagon through the authors' ROS stack"
run_command: docker build -f docker/Dockerfile.demo -t osrr/jrapudg__rtwholebodymppi:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/jrapudg__rtwholebodymppi:demo
result: partial
result_detail: "Simulation agrees with the paper, hardware not run. MuJoCo: 4/4 README tasks succeed with the default seed; over other seeds walking 10/10, big_box 3/5, stairs 2/6. Fig. 6 direct/cubic cost ratio 3.9 for the box climb (paper about 3.7) and 13 for walking (paper about 6), but the walking ratio depends on the cost definition (152 with the planned-trajectory cost) and is not reproduced. Fig. 7 trends all as in the paper, e.g. lambda 0.3 costs 1.62x the default (paper about 1.66x) and 50 Hz 1.70x (about 1.48x). Gazebo at 0.1x real time: walk_straight and walk_octagon succeed, final error 0.03-0.07 m. MPPI update rate on 3 CPUs 59-64 Hz walking, 32 Hz stairs (paper 100 Hz). Partial: no Go1 hardware, and the plotted cost is not defined in the paper, so only ratios are compared."
fixes: "pyyaml not listed in requirements.txt (it arrives through mujoco-python-viewer); numpy<2 pinned for MuJoCo 3.1.6; package run from the source tree because a non-editable install has no controllers, models, configs or gaits; MuJoCo viewer switched off; Gazebo physics slowed to 0.1x real time so that 3 CPUs keep up with 100 Hz"
image_size: 0.7 GB (demo), 11.5 GB (gazebo)
build_minutes: 5
work_minutes: 140
date: "2026-12-21"
---

## Summary

Partial. The paper's MPPI controller plans whole-body motion for a Unitree Go1 by sampling
joint-target splines and rolling them out in MuJoCo. The simulation experiments ran on CPU and
agree with the paper in the main points: the four README tasks finish, cubic sampling costs less than
direct sampling (Fig. 6), the trends of Fig. 7 (MuJoCo) agree, and the controller also walks in Gazebo
through the authors' ROS stack.

It is partial for three reasons:

- The hardware experiments, which are the paper's main claim, need a Unitree Go1.
- The paper does not define the cost plotted in Fig. 6 and 7. We used our own reading of it, so
  ratios are comparable and absolute values are not.
- 100 Hz was not reached in real time on 3 CPUs (59 to 64 Hz when walking, 32 Hz on the stairs).

One finding matters to anyone running the code: the `stairs` task succeeds with the seed in the
configuration file (42), but only with 2 of 6 other seeds. `big_box` succeeds with 3 of 5 other seeds.

## Repository

- `legged_mppi/` is the method: Python on MuJoCo 3.1.6, with task definitions, gaits and models.
- The other packages are a ROS Noetic workspace (based on `legged_control` and ocs2) with the
  Gazebo simulation, the EKF and the Go1 hardware interface.
- `Dockerfile_go1` is the recipe of the development image; `.devcontainer/devcontainer.json` names
  the prebuilt one, `jrapudg/whole_body_mppi:v1.0`.
- The released code has direct and cubic sampling only. The zeroth-order and linear variants of
  Fig. 6 and the scripts for Fig. 6 and 7 are not included.

## Steps

1. Read arXiv v1 of the paper. Its simulation results are plots (Fig. 6 and 7), with no tables.
2. Wrote `docker/Dockerfile.demo` and `docker/run_demo.py`. Pass criterion, fixed before the first
   run: all four tasks report success with the default parameters, and cubic sampling costs less
   than direct sampling on `walk_straight` and `big_box`.
   - `pyyaml` is imported but not listed in `requirements.txt`; it is installed only as a dependency
     of `mujoco-python-viewer`. `numpy<2` is pinned.
   - The editable install of the README (`pip install -e .`) works from the source tree. A regular
     (non-editable) install lacks the models, configurations and gaits, because `setup.py` declares no
     package data, and also the controllers and the gait scheduler, whose folders have no
     `__init__.py`. The image uses the source tree through `PYTHONPATH`.
   - `simulate_mppi.py` always opens a viewer and stops at 20 s. The demo uses the same `Simulator`
     class without the viewer. `walk_octagon` gets 40 s, because it needs 38 to 40 s.
3. Ran the demo twice. Task and ablation metrics are identical in both runs; only times differ.
4. Wrote `docker/run_ablation.py` for Fig. 6 and Fig. 7, with 5 seeds per setting (paper: 10) and
   10 s of walking. The cost is the upstream stage cost of the visited states and applied actions,
   summed over the run. The upstream log sums the cost of each planned trajectory instead, which
   grows with the horizon and so cannot be the quantity in Fig. 7. The criteria for Fig. 7 were
   written down before that run, after a short test of the script.
5. Built the Gazebo part on the authors' image (`docker/Dockerfile.gazebo`). The first build failed
   because `catkin build --mem-limit` needs `psutil`; the option was ours and was removed. The
   upstream launch file and controller script run unchanged and without a display. Criterion, fixed
   before the first run: success is reported within 30 s (straight) or 60 s (octagon) of simulated
   time and the final error is under 0.2 m.
6. Ran further seeds of `stairs` and `walk_octagon`, because one seed says little about a sampling
   controller. This check was added after the demo had passed and does not change its verdict.

All containers ran with `--cpus=3` and without the GPU, and builds used at most 3 jobs. The CPU is
an Intel i7-11700KF; the paper used an i9-12900KS.

## Result

Second full run of the demo:

```
[demo] task=walk_straight success=True goals=2/2 final_err=0.008 m ... update=16.9 ms (p95 26.9 ms, 59 Hz)
[demo] task=walk_octagon success=True goals=9/9 final_err=0.032 m ... update=16.3 ms (p95 27.0 ms, 61 Hz)
[demo] task=big_box success=True goals=4/4 final_err=0.008 m ... update=15.6 ms (p95 29.8 ms, 64 Hz)
[demo] task=stairs success=True goals=5/5 final_err=0.043 m ... update=31.6 ms (p95 54.2 ms, 32 Hz)
[demo] push front: 5/5 in sim (paper hardware: 9/10); reported only
[demo] push front-right: 5/5 in sim (paper hardware: 6/10); reported only
[demo] RESULT: PASS (tasks succeeded 4/4; ablation cubic<direct: True)
```

**Fig. 6, sampling representation** (closed-loop cost, mean ± standard deviation; paper values are
read from the plot and approximate):

| Task | Direct, paper | Direct, ours | Cubic, paper | Cubic, ours | Direct/cubic, paper | Direct/cubic, ours |
| --- | --- | --- | --- | --- | --- | --- |
| Walking | 6.3e6 | 3.5e6 ± 0.6e6 | 1.0e6 | 0.27e6 ± 0.01e6 | 6 | 13 |
| Box climb | 44e6 | 33e6 ± 8e6 | 12e6 | 8.5e6 ± 6.8e6 | 3.7 | 3.9 |

**Fig. 7, MuJoCo curves** (walking, mean cost divided by the cost at the default setting: 100 Hz,
λ = 0.1, 40 steps, 30 samples; paper values read from the plot). All pre-set criteria were met.

| Setting | Paper | Ours | Criterion |
| --- | --- | --- | --- |
| λ = 0.02 | 1.05 | 1.16 | none |
| λ = 0.2 | 1.25 | 1.19 | none |
| λ = 0.3 | 1.66 | 1.62 | above 1: met |
| Horizon 20 | 1.05 | 1.32 | none |
| Horizon 60 | 1.02 | 1.39 | none |
| Horizon 100 | 1.37 | 2.00 | above 1: met |
| 20 samples | 1.07 | 1.08 | above 1: met |
| 60 samples | 0.97 | 0.95 | within 10%: met |
| 100 samples | 0.96 | 0.94 | within 10%: met |
| 50 Hz | 1.48 | 1.70 | above 1: met |

The default costs 0.27e6 in our runs and about 0.94e6 in the paper. The paper does not state the
length of its runs. The horizon matters more in our runs than in the paper; with 100 steps, none of
the 5 seeds finished within 10 s.

**Success over seeds** (default parameters):

| Task | Seed 42 (configuration file) | Seeds 0 to 4 |
| --- | --- | --- |
| walk_straight | yes | 5/5 |
| walk_octagon | yes | 5/5 |
| big_box | yes | 3/5 |
| stairs | yes | 1/5 (seed 5 also succeeded) |

The failed `stairs` runs stop partway up with the body upright: after 15 s the robot is between
x = 1.3 m and 2.6 m, and the last waypoint is at 3.3 m. The same seeds also fail with 20 s.

**Gazebo** (authors' ROS stack; the paper's red curves, not swept here):

| Physics rate | State source | Task | Success at (simulated) | Final error | Commands (simulated time) |
| --- | --- | --- | --- | --- | --- |
| 0.1x | ground truth | walk_straight | 7.2 s, 7.9 s (two runs) | 0.036 m, 0.032 m | 100 Hz |
| 0.1x | ground truth | walk_octagon | 42.0 s | 0.068 m | 100 Hz |
| 0.1x | EKF | walk_straight | 7.7 s | 0.075 m | 100 Hz |
| 0.1x | EKF | walk_octagon | 45.4 s | 0.182 m | 100 Hz |
| 0.4x (upstream world) | ground truth | walk_straight | 9.1 s | 0.169 m | 73 Hz |
| 0.4x (upstream world) | ground truth | walk_octagon | 46.8 s | 0.037 m | 83 Hz |

**Control rate on 3 CPUs** (MPPI update alone, walking, 30 samples and 40 steps): 21 Hz with 1
rollout thread, 38 Hz with 2, 53 Hz with 3 and 59 Hz with the default 5. The paper runs at 100 Hz.
This does not affect the MuJoCo results, because the simulation waits for the controller, as in the
paper's ablations.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/jrapudg__RTWholeBodyMPPI.git
cd jrapudg__RTWholeBodyMPPI

# MuJoCo tasks, sampling comparison and box pushing (about 25 min on 3 CPUs)
docker build -f docker/Dockerfile.demo -t osrr/jrapudg__rtwholebodymppi:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/jrapudg__rtwholebodymppi:demo

# Fig. 6 and Fig. 7 (about 30 min)
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e DEMO_SEEDS=0,1,2,3,4 \
  osrr/jrapudg__rtwholebodymppi:demo python3 docker/run_ablation.py

# Gazebo (pulls the authors' image, 3.1 GB compressed; about 10 min to run)
docker build -f docker/Dockerfile.gazebo -t osrr/jrapudg__rtwholebodymppi:gazebo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/jrapudg__rtwholebodymppi:gazebo
```

Add `-e GZ_RATE=400` for the upstream physics rate and `-e GZ_POSE=ekf` for the EKF state.

## Limitations / notes

- Not run: all hardware experiments, the Gazebo curves of Fig. 7, the box climb and box pushing in
  Gazebo, and the zeroth-order and linear sampling of Fig. 6 (not in the released code).
- The box-pushing trials are in MuJoCo with the same model for planning and simulation. The paper's
  9/10 and 6/10 are hardware results, so the two are not a like-for-like comparison. The loop follows
  the upstream notebook with the goal switching of the hardware script.
- The box in the `big_box` scene is 0.35 m high; the hardware box in the paper is up to 0.24 m.
- `run_demo.py` also prints `cost_sum`, the upstream planned-trajectory cost. It is on another scale
  than the closed-loop cost in the tables.
- `Dockerfile_go1` was not rebuilt, since the authors' prebuilt image works.

## Reviewer note (2026-12-21)

Checked: the second demo run ends with `RESULT: PASS (tasks succeeded 4/4; ablation cubic<direct: True)`, all four Gazebo runs with `RESULT: PASS`, and the Fig. 6 and Fig. 7 tables and success counts recompute from the 70 rows of the ablation CSV (e.g. walking 3.47e6 / 2.67e5 = 13, box climb 3.32e7 / 8.47e6 = 3.9, λ 0.3 1.62, 50 Hz 1.70). The end poses of the failed `stairs` seeds are as described.

The direct/cubic ratio depends strongly on how the cost is defined, which the paper does not say. With the upstream planned-trajectory cost that `run_demo.py` sums (3 seeds, 20 s), the ratios are 152 for walking and 4.2 for the box climb, against 13 and 3.9 with the closed-loop cost of `run_ablation.py` and about 6 and 3.7 in the paper. The closed-loop cost was chosen after the first demo run, for the reason given in step 4. Only the direction (cubic is cheaper than direct) and the box-climb ratio hold under both definitions; the walking ratio is not reproduced.

The result stays `partial`: the simulated tasks work and the Fig. 7 trends agree, but the comparison rests on our own cost definition and on values read from plots, `stairs` succeeds with only 2 of 6 seeds besides the shipped one, the control rate was 32-64 Hz instead of 100 Hz on 3 CPUs, and the hardware experiments and the Gazebo curves of Fig. 7 were not run.
