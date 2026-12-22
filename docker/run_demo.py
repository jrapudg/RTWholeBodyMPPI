#!/usr/bin/env python3
"""Headless demo of Whole-Body MPPI (ICRA 2025) in MuJoCo.

Part 1 (tasks): runs the paper's MuJoCo simulation tasks (walk_straight,
walk_octagon, big_box, stairs) with the upstream Simulator class (viewer off)
and the paper's default hyperparameters (100 Hz, H=40, N=30, lambda=0.1,
cubic splines with 4 knots). The simulator waits for the controller, as in the
paper's ablations, so outcomes do not depend on CPU speed. A task passes when
the upstream controller prints "Task succeeded." (all waypoints reached).

Part 2 (ablation, Fig. 6): runs walk_straight ("trotting forward") and big_box
("box climb") with direct sampling (sample_type "normal") and cubic-spline
sampling over several seeds and compares the summed best-trajectory cost.

Part 3 (box pushing, reported only): the paper's box-pushing protocol (Sec. IV-D, run on
hardware in the paper) in MuJoCo: box 1 m in front of the robot, goals 1 m forward and 1 m
forward + 0.75 m right of the box; success if the box centre comes within 0.3 m of the goal
at any time within 26 s (upstream notebook duration). Paper (hardware): 9/10 and 6/10.

Also reports the wall-clock time of each MPPI update (paper: 100 Hz on an
Intel i9-12900KS).

Environment variables:
  DEMO_TASKS     comma list of tasks (default: walk_straight,walk_octagon,big_box,stairs)
  DEMO_ABLATION  1 to run the sampling ablation (default 1)
  DEMO_SEEDS     comma list of seeds for the ablation (default 0,1,2)
  DEMO_PUSH      1 to run the box-pushing trials (default 1)
  DEMO_PUSH_SEEDS comma list of seeds for the box-pushing trials (default 0,1,2,3,4)
  DEMO_OUT       output directory for the CSV summaries (default: a new temp dir)
"""
import csv
import os
import sys
import tempfile
import time

import numpy as np

import mujoco

from whole_body_mppi.control.controllers.mppi_locomanipulation import MPPI_box_push
from whole_body_mppi.control.controllers.mppi_locomotion import MPPI
from whole_body_mppi.interface.simulator import Simulator
from whole_body_mppi.utils.tasks import get_task

import whole_body_mppi

PKG_DIR = os.path.dirname(whole_body_mppi.__file__)

# Simulated duration per task (steps of 0.01 s). Upstream simulate_mppi.py uses
# 2000 steps; the upstream notebook uses 30 s for walk_octagon.
TASK_STEPS = {
    "walk_straight": 2000,
    "walk_octagon": 4000,
    "big_box": 2000,
    "stairs": 2000,
}


def run_task(task, seed=None, sample_type=None, steps=None, quiet=True):
    """Run one closed-loop MuJoCo simulation; return a dict of metrics."""
    task_data = get_task(task)
    sim_path = os.path.join(PKG_DIR, task_data["sim_path"])
    stdout = sys.stdout
    if quiet:
        sys.stdout = open(os.devnull, "w")
    agent = MPPI(task=task)
    if seed is not None:
        agent.random_generator = np.random.default_rng(seed)
    if sample_type is not None:
        agent.sample_type = sample_type
    steps = steps or TASK_STEPS.get(task, 2000)

    durations = []
    update = agent.update

    def timed_update(obs):
        t0 = time.perf_counter()
        out = update(obs)
        durations.append(time.perf_counter() - t0)
        return out

    agent.update = timed_update
    sim = Simulator(agent=agent, viewer=False, T=steps, dt=0.01, timeconst=0.02,
                    dampingratio=1.0, model_path=sim_path, ctrl_rate=100)
    t0 = time.perf_counter()
    try:
        sim.run()
    finally:
        if quiet:
            sys.stdout.close()
            sys.stdout = stdout
    wall = time.perf_counter() - t0

    # Step at which the last goal was reached is not stored upstream; use the
    # final state instead.
    final_pos = sim.qpos[:3, -1]
    goal = np.array(task_data["goal_pos"][-1])
    cost = sim.cost[0, 1:]  # first entry is None (no observation yet)
    dur = np.array(durations) * 1000.0
    agent.shutdown()
    return {
        "task": task,
        "seed": seed if seed is not None else 42,
        "sample_type": agent.sample_type,
        "steps": steps,
        "success": bool(agent.task_success),
        "goals_reached": int(agent.goal_index),
        "n_goals": len(task_data["goal_pos"]),
        "final_err_m": float(np.linalg.norm(final_pos - goal)),
        "min_base_z": float(np.min(sim.qpos[2, :])),
        "cost_sum": float(np.sum(cost)),
        "cost_mean": float(np.mean(cost)),
        "update_ms_mean": float(np.mean(dur)),
        "update_ms_p95": float(np.percentile(dur, 95)),
        "wall_s": wall,
    }


def run_push(goal_xy, seed, steps=2600):
    """Box pushing in MuJoCo, following the loop of the upstream notebook
    MPPI_tasks_push.ipynb and the goal switching of run_mppi_locomanipulation.py."""
    task_data = get_task("push_box")
    model = mujoco.MjModel.from_xml_path(os.path.join(PKG_DIR, task_data["sim_path"]))
    model.opt.timestep = 0.01
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)
    stdout = sys.stdout
    sys.stdout = open(os.devnull, "w")
    try:
        ctrl = MPPI_box_push(task="push_box")
        ctrl.random_generator = np.random.default_rng(seed)
        ctrl.internal_ref = True
        ctrl.reset_planner()
        ctrl.x_box_ref[0] = goal_xy[0]
        ctrl.x_box_ref[1] = goal_xy[1]
        min_dist = np.inf
        t_success = None
        durations = []
        for k in range(steps):
            x = np.concatenate([data.qpos, data.qvel])
            t0 = time.perf_counter()
            u = ctrl.update(x)
            durations.append(time.perf_counter() - t0)
            data.ctrl[:] = u
            mujoco.mj_step(model, data)
            box_err = np.linalg.norm(data.qpos[:2] - np.array(goal_xy))
            if box_err < min_dist:
                min_dist = box_err
            if t_success is None and box_err < 0.3:
                t_success = (k + 1) * 0.01
            err = np.linalg.norm(ctrl.body_ref[:3] - data.qpos[7:10])
            if err < 0.2 or np.linalg.norm(ctrl.box_state[:2] - ctrl.x_box_ref[:2]) < 0.4:
                ctrl.next_goal()
        ctrl.shutdown()
    finally:
        sys.stdout.close()
        sys.stdout = stdout
    return {
        "goal_x": goal_xy[0], "goal_y": goal_xy[1], "seed": seed,
        "success": t_success is not None, "t_success_s": t_success,
        "min_box_goal_dist_m": float(min_dist),
        "final_box_x": float(data.qpos[0]), "final_box_y": float(data.qpos[1]),
        "update_ms_mean": float(np.mean(durations) * 1000.0),
    }


def main():
    out_dir = os.environ.get("DEMO_OUT") or tempfile.mkdtemp(prefix="wbmppi_demo_")
    os.makedirs(out_dir, exist_ok=True)
    tasks = [t for t in os.environ.get(
        "DEMO_TASKS", "walk_straight,walk_octagon,big_box,stairs").split(",") if t]
    do_ablation = os.environ.get("DEMO_ABLATION", "1") == "1"
    seeds = [int(s) for s in os.environ.get("DEMO_SEEDS", "0,1,2").split(",") if s]

    print(f"[demo] output dir: {out_dir}")
    print(f"[demo] CPUs visible: {os.cpu_count()}, sched affinity: {len(os.sched_getaffinity(0))}")
    rows = []
    for task in tasks:
        r = run_task(task)
        rows.append(r)
        print("[demo] task={task} success={success} goals={goals_reached}/{n_goals_m1} "
              "final_err={final_err_m:.3f} m min_z={min_base_z:.3f} m cost_sum={cost_sum:.3e} "
              "update={update_ms_mean:.1f} ms (p95 {update_ms_p95:.1f} ms, "
              "{rate:.0f} Hz) wall={wall_s:.0f} s".format(
                  n_goals_m1=r["n_goals"] - 1, rate=1000.0 / r["update_ms_mean"], **r),
              flush=True)
    if rows:
        with open(os.path.join(out_dir, "tasks.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
    tasks_ok = all(r["success"] for r in rows)

    abl_ok = True
    if do_ablation:
        abl = []
        for task in ["walk_straight", "big_box"]:
            means = {}
            for st in ["normal", "cubic"]:
                vals = []
                for s in seeds:
                    r = run_task(task, seed=s, sample_type=st)
                    abl.append(r)
                    vals.append(r["cost_sum"])
                    print("[demo] ablation task={task} sampling={sample_type} seed={seed} "
                          "success={success} cost_sum={cost_sum:.3e}".format(**r), flush=True)
                means[st] = (float(np.mean(vals)), float(np.std(vals)))
            ok = means["cubic"][0] < means["normal"][0]
            abl_ok = abl_ok and ok
            print("[demo] ablation {}: direct {:.2e} +- {:.1e}, cubic {:.2e} +- {:.1e}, "
                  "ratio {:.1f}x -> {}".format(
                      task, means["normal"][0], means["normal"][1], means["cubic"][0],
                      means["cubic"][1], means["normal"][0] / means["cubic"][0],
                      "cubic lower" if ok else "cubic NOT lower"), flush=True)
        with open(os.path.join(out_dir, "ablation.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(abl[0].keys()))
            w.writeheader()
            w.writerows(abl)

    if os.environ.get("DEMO_PUSH", "1") == "1":
        push_seeds = [int(x) for x in os.environ.get("DEMO_PUSH_SEEDS", "0,1,2,3,4").split(",") if x]
        push = []
        for name, goal, paper in [("front", (2.0, 0.0), "9/10"), ("front-right", (2.0, -0.75), "6/10")]:
            for s in push_seeds:
                r = run_push(goal, s)
                push.append(r)
                print("[demo] push {} seed={} success={} t={} min_dist={:.2f} m final_box=({:.2f}, {:.2f})".format(
                    name, s, r["success"], r["t_success_s"], r["min_box_goal_dist_m"],
                    r["final_box_x"], r["final_box_y"]), flush=True)
            n = sum(p["success"] for p in push if p["goal_y"] == goal[1])
            print(f"[demo] push {name}: {n}/{len(push_seeds)} in sim (paper hardware: {paper}); reported only")
        with open(os.path.join(out_dir, "push_box.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(push[0].keys()))
            w.writeheader()
            w.writerows(push)

    n_ok = sum(r["success"] for r in rows)
    verdict = "PASS" if (tasks_ok and abl_ok) else "FAIL"
    print(f"[demo] RESULT: {verdict} (tasks succeeded {n_ok}/{len(rows)}; "
          f"ablation cubic<direct: {abl_ok if do_ablation else 'skipped'})")
    return 0 if verdict == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
