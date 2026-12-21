#!/usr/bin/env python3
"""Headless Gazebo (sim-to-sim) demo of Whole-Body MPPI for the Unitree Go1.

For every task: starts the upstream bringup_empty_world.launch (no display, so the Gazebo
client simply does not open), slows the physics down so that the 100 Hz controller keeps up,
starts the upstream run_mppi_locomotion.py, and follows /ground_truth/state until the
controller reports "Task succeeded." or the simulated time runs out.

Environment variables: GZ_TASKS (walk_straight,walk_octagon), GZ_POSE (gazebo or ekf),
GZ_RATE (physics updates per second, 100 = 0.1x real time), GZ_OUT (output directory).
"""
import math
import os
import signal
import subprocess
import sys
import tempfile
import time

import rospy
from controller_manager_msgs.srv import ListControllers
from nav_msgs.msg import Odometry
from unitree_legged_msgs.msg import MotorCmd

from whole_body_mppi.utils.tasks import get_task

SIM_LIMIT = {"walk_straight": 30.0, "walk_octagon": 60.0}


class Monitor:
    """Stores ground-truth poses and the stamps of the joint commands (simulated time)."""

    def __init__(self):
        self.poses = []
        self.cmds = []
        self.subs = [
            rospy.Subscriber("/ground_truth/state", Odometry, self.on_pose, queue_size=100),
            rospy.Subscriber("/joint_controller_FL_calf/cmd", MotorCmd, self.on_cmd, queue_size=100)]

    def on_pose(self, msg):
        pos = msg.pose.pose.position
        self.poses.append((msg.header.stamp.to_sec(), pos.x, pos.y, pos.z))

    def on_cmd(self, _msg):
        self.cmds.append(rospy.get_time())


def stop(proc):
    """Stop a process group started by this script."""
    if proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(30)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()


def controller_running():
    """True when the upstream legged_controller is running."""
    try:
        listing = rospy.ServiceProxy("/controller_manager/list_controllers", ListControllers)()
    except rospy.ServiceException:
        return False
    return any(c.name == "controllers/legged_controller" and c.state == "running"
               for c in listing.controller)


def wait_for(condition, seconds):
    """Wait until condition() holds, at most the given wall time."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(1)
    return False


def run(task, pose, rate, out):
    """Run one task; return True if the controller reports success at the last goal."""
    mon_node = [sys.executable, os.path.abspath(__file__), "--monitor", task, pose, str(rate), out]
    with open(os.path.join(out, f"launch_{task}_{pose}.log"), "w", encoding="utf-8") as log:
        launch = subprocess.Popen(["roslaunch", "legged_controllers", "bringup_empty_world.launch"],
                                  stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            return subprocess.run(mon_node, check=False).returncode == 0
        finally:
            stop(launch)


def monitor(task, pose, rate, out):
    """Second half of run(), in its own process because rospy allows one node per process."""
    if not wait_for(lambda: subprocess.run(["rosservice", "list"], check=False, capture_output=True
                                           ).stdout.count(b"/controller_manager/list_controllers"), 180):
        print("[gazebo] controller manager did not start")
        return 1
    rospy.init_node("gazebo_demo_monitor")
    if not wait_for(controller_running, 600):
        print("[gazebo] legged_controller did not start")
        return 1
    subprocess.run(["gz", "physics", "-u", str(rate)], check=True)
    mon = Monitor()
    log_path = os.path.join(out, f"mppi_{task}_{pose}.log")
    t_done = None
    with open(log_path, "w", encoding="utf-8") as log:
        ctrl = subprocess.Popen(["rosrun", "legged_mppi", "run_mppi_locomotion.py", "--task", task,
                                 "--pose_source", pose], stdout=log, stderr=subprocess.STDOUT,
                                env=dict(os.environ, PYTHONUNBUFFERED="1"), start_new_session=True)
        try:
            wall0 = time.monotonic()
            t_start = rospy.get_time()
            while ctrl.poll() is None and rospy.get_time() - t_start < SIM_LIMIT.get(task, 30.0):
                time.sleep(0.5)
                with open(log_path, encoding="utf-8") as text:
                    if t_done is None and "Task succeeded." in text.read():
                        t_done = rospy.get_time()
                if t_done is not None and rospy.get_time() - t_done > 2.0:
                    break
            sim = rospy.get_time() - t_start
            rtf = sim / (time.monotonic() - wall0)
        finally:
            stop(ctrl)
    goal = get_task(task)["goal_pos"][-1]
    if not mon.poses:
        print("[gazebo] no ground-truth poses received")
        return 1
    last = mon.poses[-1]
    err = math.dist(last[1:4], goal)
    hertz = ((len(mon.cmds) - 1) / (mon.cmds[-1] - mon.cmds[0])
             if len(mon.cmds) > 1 and mon.cmds[-1] > mon.cmds[0] else 0.0)
    with open(os.path.join(out, f"pose_{task}_{pose}.csv"), "w", encoding="utf-8") as csv_file:
        csv_file.write("t,x,y,z\n")
        csv_file.writelines(",".join(f"{v:.4f}" for v in row) + "\n" for row in mon.poses)
    ok = t_done is not None and err < get_task(task)["goal_thresh"][-1]
    when = f"{t_done - t_start:.1f} s" if t_done is not None else "never"
    print(f"[gazebo] task={task} pose={pose}: succeeded at {when} (simulated), final error to the "
          f"last goal {err:.3f} m, commands {hertz:.0f} Hz in simulated time, "
          f"real-time factor {rtf:.2f}, {'ok' if ok else 'NOT ok'}", flush=True)
    return 0 if ok else 1


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "--monitor":
        return monitor(sys.argv[2], sys.argv[3], int(sys.argv[4]), sys.argv[5])
    out = os.environ.get("GZ_OUT") or tempfile.mkdtemp(prefix="wbmppi_gazebo_")
    print(f"[gazebo] logs in {out}", flush=True)
    results = [run(task, os.environ.get("GZ_POSE", "gazebo"), int(os.environ.get("GZ_RATE", "100")), out)
               for task in os.environ.get("GZ_TASKS", "walk_straight,walk_octagon").split(",")]
    verdict = "PASS" if all(results) else "FAIL"
    print(f"[gazebo] RESULT: {verdict} ({sum(results)}/{len(results)} tasks)")
    return 0 if verdict == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
