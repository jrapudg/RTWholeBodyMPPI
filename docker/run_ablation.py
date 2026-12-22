#!/usr/bin/env python3
"""Ablations of the Whole-Body MPPI paper (ICRA 2025) in MuJoCo: Fig. 6 and Fig. 7.

Fig. 6: direct vs cubic-spline sampling on walk_straight and big_box (the released code has
no zeroth-order or linear interpolation). Fig. 7 (MuJoCo curves): temperature, horizon,
number of samples and control frequency on walk_straight, each varied around the defaults
(100 Hz, lambda 0.1, H 40, N 30). Also the update time against the number of rollout threads.

The paper does not define the plotted cost. This script reports the closed-loop cost: the
upstream stage cost of every visited state and applied action, summed over the run. Unlike
the upstream "best trajectory" cost, it does not grow with the horizon.

Simulations run in parallel processes with one rollout thread each; the result of a run does
not depend on the number of threads, only on the seed.

Environment variables: DEMO_PROCS (3), DEMO_SEEDS (0,...,9), DEMO_STEPS (1000 for
walk_straight), DEMO_OUT (output directory, default: a new temp dir).
"""
import contextlib
import csv
import io
import multiprocessing
import os
import sys
import tempfile
import time

import numpy as np

import whole_body_mppi
from whole_body_mppi.control.controllers.mppi_locomotion import MPPI
from whole_body_mppi.interface.simulator import Simulator
from whole_body_mppi.utils.tasks import get_task

PKG_DIR = os.path.dirname(whole_body_mppi.__file__)
STEPS = int(os.environ.get("DEMO_STEPS", "1000"))
DEFAULTS = {"task": "walk_straight", "sampling": "cubic", "lam": 0.1, "H": 40, "N": 30,
            "rate": 100, "steps": STEPS}


def simulate(cfg, workers=1):
    """Run one closed-loop simulation and return cfg plus its metrics."""
    with contextlib.redirect_stdout(io.StringIO()):
        agent = MPPI(task=cfg["task"])
        agent.set_params(horizon=cfg["H"], lambda_=cfg["lam"], N=cfg["N"])
        agent.sample_type = cfg["sampling"]
        agent.num_workers = workers
        agent.random_generator = np.random.default_rng(cfg["seed"])
        # Logging only upstream: one extra rollout per step, not used by the controller.
        agent.eval_best_trajectory = lambda: 0.0
        costs, times, done = [], [], []
        update = agent.update

        def wrapped(obs):
            t0 = time.perf_counter()
            action = update(obs)
            times.append(time.perf_counter() - t0)
            costs.append(agent.calculate_total_cost(
                obs[None, None, :].copy(), action[None, None, :].copy(),
                agent.joints_ref[:, :1], agent.body_ref)[0])
            done.append(agent.task_success)
            return action

        agent.update = wrapped
        sim = Simulator(agent=agent, viewer=False, T=cfg["steps"], dt=0.01, timeconst=0.02,
                        dampingratio=1.0, ctrl_rate=cfg["rate"],
                        model_path=os.path.join(PKG_DIR, get_task(cfg["task"])["sim_path"]))
        sim.run()
        agent.shutdown()
    hold = 100.0 / cfg["rate"]  # simulation steps per controller update
    return dict(cfg, cost=float(np.sum(costs) * hold), success=bool(agent.task_success),
                t_success=float(done.index(True) * hold * 0.01) if True in done else "",
                update_ms=float(np.mean(times) * 1e3))


def settings():
    """Yield (group, label, overrides) for every setting."""
    for task, steps in (("walk_straight", STEPS), ("big_box", 2000)):
        for sampling in ("normal", "cubic"):
            yield "fig6", f"{task}/{sampling}", {"task": task, "sampling": sampling, "steps": steps}
    for lam in (0.02, 0.2, 0.3):
        yield "fig7", f"lambda={lam}", {"lam": lam}
    for hor in (20, 60, 100):
        yield "fig7", f"H={hor}", {"H": hor}
    for num in (20, 60, 100):
        yield "fig7", f"N={num}", {"N": num}
    yield "fig7", "rate=50", {"rate": 50}


def main():
    out_dir = os.environ.get("DEMO_OUT") or tempfile.mkdtemp(prefix="wbmppi_ablation_")
    seeds = [int(s) for s in os.environ.get("DEMO_SEEDS", "0,1,2,3,4,5,6,7,8,9").split(",")]
    for workers in (1, 2, 3, 5):
        row = simulate(dict(DEFAULTS, seed=0, steps=500), workers)
        print(f"[ablation] timing, alone, {workers} rollout threads: "
              f"{row['update_ms']:.1f} ms = {1000 / row['update_ms']:.0f} Hz", flush=True)

    groups = list(settings())
    jobs = [dict(DEFAULTS, **over, seed=s) for _, _, over in groups for s in seeds]
    with multiprocessing.get_context("spawn").Pool(int(os.environ.get("DEMO_PROCS", "3"))) as pool:
        rows = []
        for row in pool.imap(simulate, jobs):
            rows.append(row)
            if len(rows) % len(seeds) == 0:
                chunk = rows[-len(seeds):]
                group, label, _ = groups[len(rows) // len(seeds) - 1]
                cost = np.array([r["cost"] for r in chunk])
                print(f"[ablation] {group} {label}: cost {cost.mean():.3e} +- {cost.std():.1e} "
                      f"(median {np.median(cost):.3e}), success "
                      f"{sum(r['success'] for r in chunk)}/{len(chunk)}", flush=True)
    with open(os.path.join(out_dir, "ablation_all.csv"), "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(f"[ablation] {len(rows)} runs written to {out_dir}/ablation_all.csv")
    return 0


if __name__ == "__main__":
    sys.exit(main())
