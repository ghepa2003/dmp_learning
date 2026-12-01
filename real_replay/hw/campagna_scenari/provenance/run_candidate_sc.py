#!/usr/bin/env python3
"""Runner offline per candidati con centro o asse variato.

Riusa le funzioni di conversione/validazione di _scan_scenari_20261201/src/tools/make_hw_grasp_command.py
senza modificarlo, generalizzando solo i 2 campioni sintetici di /free_target_object/odometry leggendo
satellite_rotation_center, satellite_rotation_axis e satellite_q_ref dal file --params YAML.
"""
import argparse
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path
import yaml

SRC_TOOLS = Path("/root/thesis_ws/_scan_scenari_20261201/src/tools")
sys.path.insert(0, str(SRC_TOOLS))
import make_hw_grasp_command as mh  # noqa: E402


def quat_mul_xyzw(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def quat_axis_angle_xyzw(axis, angle_rad):
    ax, ay, az = axis
    n = math.sqrt(ax * ax + ay * ay + az * az)
    ax, ay, az = ax / n, ay / n, az / n
    s, c = math.sin(angle_rad / 2.0), math.cos(angle_rad / 2.0)
    return (ax * s, ay * s, az * s, c)


def read_scene_from_params(params_path):
    d = yaml.safe_load(Path(params_path).read_text())
    p = d["/**"]["ros__parameters"]
    center = [float(v) for v in p["satellite_rotation_center"]]
    axis = [float(v) for v in p["satellite_rotation_axis"]]
    q_ref = [float(v) for v in p["satellite_q_ref"]]
    n = math.sqrt(sum(v * v for v in axis))
    axis = [v / n for v in axis]
    nq = math.sqrt(sum(v * v for v in q_ref))
    q_ref = [v / nq for v in q_ref]
    return center, axis, q_ref


def run_planner(a, center, axis, q_ref):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
    from rosgraph_msgs.msg import Clock
    from nav_msgs.msg import Odometry
    from satellite_grasp_msgs.msg import GraspCommand

    omega = math.radians(a.omega_deg_s)
    params = [("use_sim_time", "true"), ("satellite_rotation_angular_velocity_deg_s", repr(a.omega_deg_s)),
              ("demo_params_path", str(a.weights_dir / "weights_demo_params.yaml"))]
    cmd = ["ros2", "run", "satellite_grasp_planner", "grasp_planner_node", "--ros-args", "--params-file", str(a.params)]
    for k, v in params:
        cmd += ["-p", "%s:=%s" % (k, v), "-p", "grasp_planner_node:%s:=%s" % (k, v)]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, preexec_fn=os.setsid)
    rclpy.init()
    node = Node("make_hw_grasp_command", parameter_overrides=[])
    got = {}
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST)
    node.create_subscription(GraspCommand, "/grasp_command", lambda m: got.setdefault("msg", m), qos)
    clk = node.create_publisher(Clock, "/clock", 10)
    odo = node.create_publisher(Odometry, "/free_target_object/odometry", QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
    th0 = math.radians(a.theta0_deg)
    t0 = 100.0
    samples = [(t0, th0), (t0 + 0.1, th0 + omega * 0.1)]

    def odom(t, th):
        m = Odometry()
        m.header.stamp.sec, m.header.stamp.nanosec = int(t), int(round((t - int(t)) * 1e9))
        m.header.frame_id = "world"; m.child_frame_id = "satellite"
        m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = center
        qx, qy, qz, qw = quat_mul_xyzw(quat_axis_angle_xyzw(axis, th), q_ref)
        m.pose.pose.orientation.x = qx
        m.pose.pose.orientation.y = qy
        m.pose.pose.orientation.z = qz
        m.pose.pose.orientation.w = qw
        m.twist.twist.angular.x = omega * axis[0]
        m.twist.twist.angular.y = omega * axis[1]
        m.twist.twist.angular.z = omega * axis[2]
        return m

    def tick(t):
        c = Clock(); c.clock.sec, c.clock.nanosec = int(t), int(round((t - int(t)) * 1e9)); clk.publish(c)

    t_begin = time.time(); t_end = t_begin + a.timeout
    sim = t0 - 1.0
    err = None
    try:
        while (not (clk.get_subscription_count() and odo.get_subscription_count()) or time.time() - t_begin < 3.0) \
                and time.time() < t_end and proc.poll() is None:
            tick(sim); rclpy.spin_once(node, timeout_sec=0.05)
        for t, th in samples:
            sim = t; tick(sim); rclpy.spin_once(node, timeout_sec=0.05)
            odo.publish(odom(t, th))
            for _ in range(5):
                rclpy.spin_once(node, timeout_sec=0.02)
            tick(sim)
        while time.time() < t_end and "msg" not in got and proc.poll() is None:
            sim += 0.02; tick(sim); rclpy.spin_once(node, timeout_sec=0.02)
        if "msg" not in got:
            err = "nessun /grasp_command entro %.0f s (nodo %s)" % (a.timeout, "terminato rc=%s" % proc.returncode if proc.poll() is not None else "vivo")
    finally:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        except ProcessLookupError:
            pass
        try:
            log = proc.communicate(timeout=15)[0]
        except subprocess.TimeoutExpired:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL); log = proc.communicate()[0]
        node.destroy_node(); rclpy.shutdown()
    if err:
        if a.log:
            a.log.write_text(log)
        sys.stderr.write(log[-3000:] + "\n"); raise SystemExit(err)
    return got["msg"], log


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--theta0-deg", type=float, default=-10.0)
    ap.add_argument("--omega-deg-s", type=float, default=-2.0)
    ap.add_argument("--out", required=True)
    ap.add_argument("--weights-dir", type=Path, required=True)
    ap.add_argument("--params", type=Path, required=True)
    ap.add_argument("--timeout", type=float, default=300.0)
    ap.add_argument("--log", type=Path, default=None)
    a = ap.parse_args(argv)
    sha = mh.sha256_file(a.weights_dir / "weights.yaml")
    if sha != mh.EXPECTED_SHA:
        raise SystemExit("sha256(weights.yaml) = %s != atteso %s" % (sha, mh.EXPECTED_SHA))
    center, axis, q_ref = read_scene_from_params(a.params)
    msg, log = run_planner(a, center, axis, q_ref)
    if a.log:
        a.log.write_text(log)
    q_wxyz, _p_fk = mh.fk_start_quat_wxyz(str(mh.WS / "fer_flat_effort.urdf"), mh.Q_MEAS)
    d = {"status": msg.status, "theta_star_rad": msg.theta_star_rad, "contact_time_s": msg.contact_time_s,
         "omega_rad_s": msg.omega_rad_s, "weights_sha256": msg.weights_sha256, "k": msg.k, "wrist_flip": msg.wrist_flip,
         "start_position": [msg.start_position.x, msg.start_position.y, msg.start_position.z],
         "start_quat_wxyz": q_wxyz,
         "goal_position": [msg.goal_pose.position.x, msg.goal_pose.position.y, msg.goal_pose.position.z],
         "goal_quat_xyzw": [msg.goal_pose.orientation.x, msg.goal_pose.orientation.y, msg.goal_pose.orientation.z, msg.goal_pose.orientation.w]}
    cmd = mh.convert_command(d)
    dq = max(abs(x - y) for x, y in zip(q_wxyz, mh.Q_START_REF_WXYZ))
    dq_neg = max(abs(x + y) for x, y in zip(q_wxyz, mh.Q_START_REF_WXYZ))
    diag = {"cost": msg.cost, "d_pos_m": msg.d_pos_m, "w_hat": msg.w_hat, "min_joint_margin_rad": msg.min_joint_margin_rad,
            "posthoc_dv_m_s": msg.posthoc_dv_m_s, "evaluations": msg.evaluations, "selection_elapsed_s": msg.selection_elapsed_s,
            "provisional_delay_s": msg.provisional_delay_s, "snapshot_theta_deg": math.degrees(msg.snapshot_theta_rad),
            "start_quat_vs_ref_max_abs": min(dq, dq_neg), "theta0_deg": a.theta0_deg}
    out = Path(a.out); out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(mh.dump_yaml(cmd, diag, "# GraspCommand hardware (grasp_command_v2) generato da _scan_scenari_20261201/run_candidate.py\n"
                                           "# params: %s  weights: %s" % (a.params, a.weights_dir)))
    print(out)
    print("status=%s k=%d theta*=%.4f deg wrist_flip=%s goal=%s cost=%.6f" % (
        cmd["status"], cmd["k"], cmd["theta_star_deg"], cmd["wrist_flip"], cmd["goal_pose"]["position_m"], msg.cost))
    return 0


if __name__ == "__main__":
    sys.exit(main())
