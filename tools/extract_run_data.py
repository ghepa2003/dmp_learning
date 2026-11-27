#!/usr/bin/env python3
import sys
import os
import re
import math
import sqlite3
import csv
import numpy as np
from pathlib import Path

WS_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(WS_DIR))

import pinocchio as pin
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

URDF_PATH = WS_DIR / "fer_flat_effort.urdf"
JOINT_NAMES = [f"fer_joint{i}" for i in range(1, 8)]

def parse_executor_log(log_path):
    txt = Path(log_path).read_text()
    m_trig = re.search(r"continuous TRIGGER at node clock t=([0-9.]+)\s*s", txt)
    m_end = re.search(r"continuous AT_END at node clock t=([0-9.]+)\s*s", txt)
    t_trig = float(m_trig.group(1)) if m_trig else None
    t_end = float(m_end.group(1)) if m_end else None
    return t_trig, t_end

def quat_to_matrix(q):
    x, y, z, w = q
    n = math.sqrt(x*x + y*y + z*z + w*w)
    x, y, z, w = x/n, y/n, z/n, w/n
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w),     2*(x*z + y*w)],
        [2*(x*y + z*w),     1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x*x + y*y)],
    ])

def rot_matrix_to_quat(R):
    tr = R[0,0] + R[1,1] + R[2,2]
    if tr > 0:
        S = math.sqrt(tr + 1.0) * 2
        w = 0.25 * S
        x = (R[2,1] - R[1,2]) / S
        y = (R[0,2] - R[2,0]) / S
        z = (R[1,0] - R[0,1]) / S
    elif (R[0,0] > R[1,1]) and (R[0,0] > R[2,2]):
        S = math.sqrt(1.0 + R[0,0] - R[1,1] - R[2,2]) * 2
        w = (R[2,1] - R[1,2]) / S
        x = 0.25 * S
        y = (R[0,1] + R[1,0]) / S
        z = (R[0,2] + R[2,0]) / S
    elif R[1,1] > R[2,2]:
        S = math.sqrt(1.0 + R[1,1] - R[0,0] - R[2,2]) * 2
        w = (R[0,2] - R[2,0]) / S
        x = (R[0,1] + R[1,0]) / S
        y = 0.25 * S
        z = (R[1,2] + R[2,1]) / S
    else:
        S = math.sqrt(1.0 + R[2,2] - R[0,0] - R[1,1]) * 2
        w = (R[1,0] - R[0,1]) / S
        x = (R[0,2] + R[2,0]) / S
        y = (R[1,2] + R[2,1]) / S
        z = 0.25 * S
    n = math.sqrt(x*x + y*y + z*z + w*w)
    return np.array([x/n, y/n, z/n, w/n])

def quat_angle_deg(q1, q2):
    dot = abs(float(np.dot(q1, q2)))
    dot = max(-1.0, min(1.0, dot))
    return 2.0 * math.acos(dot) * 180.0 / math.pi

def main():
    if len(sys.argv) < 2:
        print("Usage: extract_run_data.py <run_dir>")
        sys.exit(1)

    run_dir = Path(sys.argv[1]).resolve()
    bag_dir = run_dir / "bag"
    db_files = list(bag_dir.glob("*.db3"))
    if not db_files:
        print(f"Error: no .db3 in {bag_dir}")
        sys.exit(1)
    db_file = db_files[0]

    t_trig, t_end = parse_executor_log(run_dir / "executor.log")
    print(f"Log timestamps: t_trig={t_trig:.4f} s, t_end={t_end:.4f} s")

    model = pin.buildModelFromUrdf(str(URDF_PATH))
    data = model.createData()
    tcp_id = model.getFrameId("fer_hand_tcp")
    print(f"TCP frame ID: {tcp_id}")

    q_lower = model.lowerPositionLimit[:7]
    q_upper = model.upperPositionLimit[:7]
    print("Joint lower limits (deg):", np.round(np.degrees(q_lower), 2).tolist())
    print("Joint upper limits (deg):", np.round(np.degrees(q_upper), 2).tolist())

    conn = sqlite3.connect(str(db_file))
    cur = conn.cursor()
    cur.execute("SELECT id, name FROM topics")
    topic_id = {name: tid for tid, name in cur.fetchall()}

    def rows(topic):
        if topic not in topic_id:
            return []
        cur.execute("SELECT timestamp, data FROM messages WHERE topic_id = ? ORDER BY timestamp ASC",
                    (topic_id[topic],))
        return cur.fetchall()

    def stamp(h):
        return h.stamp.sec + h.stamp.nanosec * 1e-9

    PoseStamped = get_message("geometry_msgs/msg/PoseStamped")
    tgt_t, tgt_pos, tgt_quat = [], [], []
    for _, raw in rows("/target_pose"):
        m = deserialize_message(raw, PoseStamped)
        t = stamp(m.header)
        tgt_t.append(t)
        p = m.pose.position
        o = m.pose.orientation
        tgt_pos.append([p.x, p.y, p.z])
        tgt_quat.append([o.x, o.y, o.z, o.w])

    tgt_t = np.array(tgt_t)
    tgt_pos = np.array(tgt_pos)
    tgt_quat = np.array(tgt_quat)

    JointState = get_message("sensor_msgs/msg/JointState")
    js_t, js_q, js_dq, js_tau = [], [], [], []
    for _, raw in rows("/joint_states"):
        m = deserialize_message(raw, JointState)
        t = stamp(m.header)
        d_pos = dict(zip(m.name, m.position))
        d_vel = dict(zip(m.name, m.velocity))
        d_eff = dict(zip(m.name, m.effort)) if len(m.effort) > 0 else {}
        if all(j in d_pos for j in JOINT_NAMES):
            js_t.append(t)
            js_q.append([d_pos[j] for j in JOINT_NAMES])
            js_dq.append([d_vel.get(j, 0.0) for j in JOINT_NAMES])
            js_tau.append([d_eff.get(j, np.nan) for j in JOINT_NAMES])

    js_t = np.array(js_t)
    js_q = np.array(js_q)
    js_dq = np.array(js_dq)
    js_tau = np.array(js_tau)
    conn.close()

    print(f"Extracted {len(js_t)} joint state samples, {len(tgt_t)} target pose samples.")

    # Filter for approach + follow/hold: t >= t_trig
    mask = js_t >= t_trig
    t_sub = js_t[mask]
    q_sub = js_q[mask]
    dq_sub = js_dq[mask]
    tau_sub = js_tau[mask]

    t_rel = t_sub - t_trig

    # Compute FK and errors
    tcp_pos = []
    tcp_quat = []
    err_pos_xyz = []
    err_pos_norm = []
    err_rot_deg = []

    for i in range(len(t_sub)):
        t_now = t_sub[i]
        q_now = q_sub[i]
        q_full = np.zeros(model.nq)
        q_full[:7] = q_now
        pin.forwardKinematics(model, data, q_full)
        pin.updateFramePlacements(model, data)
        p_act = data.oMf[tcp_id].translation.copy()
        R_act = data.oMf[tcp_id].rotation.copy()
        q_act = rot_matrix_to_quat(R_act)
        tcp_pos.append(p_act)
        tcp_quat.append(q_act)

        idx_tgt = int(np.searchsorted(tgt_t, t_now))
        idx_tgt = min(idx_tgt, len(tgt_t) - 1)
        p_des = tgt_pos[idx_tgt]
        q_des = tgt_quat[idx_tgt]

        dp = p_act - p_des
        err_pos_xyz.append(dp)
        err_pos_norm.append(np.linalg.norm(dp))
        err_rot_deg.append(quat_angle_deg(q_act, q_des))

    tcp_pos = np.array(tcp_pos)
    tcp_quat = np.array(tcp_quat)
    err_pos_xyz = np.array(err_pos_xyz)
    err_pos_norm = np.array(err_pos_norm)
    err_rot_deg = np.array(err_rot_deg)

    has_tau = not np.isnan(tau_sub).all()
    print("Tau command available in joint_states:", has_tau)

    # Write CSV
    csv_path = run_dir / "approach_and_follow_timeseries.csv"
    fieldnames = [
        "t_sim", "t_rel",
        "q1", "q2", "q3", "q4", "q5", "q6", "q7",
        "dq1", "dq2", "dq3", "dq4", "dq5", "dq6", "dq7",
        "tcp_x", "tcp_y", "tcp_z",
        "tcp_qx", "tcp_qy", "tcp_qz", "tcp_qw",
        "err_pos_x", "err_pos_y", "err_pos_z", "err_pos_norm_m",
        "err_rot_deg"
    ]
    if has_tau:
        fieldnames += [f"tau_cmd_{j+1}" for j in range(7)]

    with open(csv_path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(fieldnames)
        for i in range(len(t_sub)):
            row = [
                f"{t_sub[i]:.6f}", f"{t_rel[i]:.6f}",
                *[f"{q_sub[i, j]:.6f}" for j in range(7)],
                *[f"{dq_sub[i, j]:.6f}" for j in range(7)],
                f"{tcp_pos[i, 0]:.6f}", f"{tcp_pos[i, 1]:.6f}", f"{tcp_pos[i, 2]:.6f}",
                f"{tcp_quat[i, 0]:.6f}", f"{tcp_quat[i, 1]:.6f}", f"{tcp_quat[i, 2]:.6f}", f"{tcp_quat[i, 3]:.6f}",
                f"{err_pos_xyz[i, 0]:.6f}", f"{err_pos_xyz[i, 1]:.6f}", f"{err_pos_xyz[i, 2]:.6f}",
                f"{err_pos_norm[i]:.6f}", f"{err_rot_deg[i]:.6f}"
            ]
            if has_tau:
                row += [f"{tau_sub[i, j]:.6f}" for j in range(7)]
            writer.writerow(row)

    print(f"Saved CSV with {len(t_sub)} rows to {csv_path}")

    # Point 4: Table at specific t_rel
    targets = [0.0, 5.0, 10.0, 15.0, 18.0, 20.0, 21.0, 21.4]
    print("\n--- TABELLA PUNTO 4 ---")
    header_str = f"{'t_rel target':>12} | {'t_rel act':>10} | {'q1 (deg)':>10} | {'q3 (deg)':>10} | {'q5 (deg)':>10} | {'q7 (deg)':>10} | {'(q5+q7)':>10} | {'(q7-q5)':>10}"
    print(header_str)
    print("-" * len(header_str))

    for tgt in targets:
        idx = int(np.argmin(np.abs(t_rel - tgt)))
        row_t = t_rel[idx]
        q_row = q_sub[idx]
        q_deg = np.degrees(q_row)
        q1, q3, q5, q7 = q_deg[0], q_deg[2], q_deg[4], q_deg[6]
        q5_plus_q7 = q5 + q7
        q7_minus_q5 = q7 - q5
        print(f"{tgt:12.1f} | {row_t:10.4f} | {q1:10.3f} | {q3:10.3f} | {q5:10.3f} | {q7:10.3f} | {q5_plus_q7:10.3f} | {q7_minus_q5:10.3f}")

    # Margins and min/max
    margins = np.minimum(q_sub - q_lower, q_upper - q_sub)
    margins_deg = np.degrees(margins)
    min_margin_per_joint = np.min(margins_deg, axis=0)
    overall_min_idx = np.unravel_index(np.argmin(margins_deg), margins_deg.shape)
    min_margin_joint = overall_min_idx[1] + 1
    min_margin_val = margins_deg[overall_min_idx]
    min_margin_t_rel = t_rel[overall_min_idx[0]]

    q5_deg_all = np.degrees(q_sub[:, 4])
    q7_deg_all = np.degrees(q_sub[:, 6])

    print("\n--- STATISTICHE Q5 / Q7 E MARGINI ---")
    print(f"q5 min: {np.min(q5_deg_all):.3f} deg, max: {np.max(q5_deg_all):.3f} deg, delta: {np.ptp(q5_deg_all):.3f} deg")
    print(f"q7 min: {np.min(q7_deg_all):.3f} deg, max: {np.max(q7_deg_all):.3f} deg, delta: {np.ptp(q7_deg_all):.3f} deg")
    print(f"q5+q7 min: {np.min(q5_deg_all + q7_deg_all):.3f} deg, max: {np.max(q5_deg_all + q7_deg_all):.3f} deg")
    print(f"q7-q5 min: {np.min(q7_deg_all - q5_deg_all):.3f} deg, max: {np.max(q7_deg_all - q5_deg_all):.3f} deg")
    print(f"Minimo margine assoluto ai limiti: {min_margin_val:.3f} deg su fer_joint{min_margin_joint} a t_rel={min_margin_t_rel:.4f} s (t_sim={t_sub[overall_min_idx[0]]:.4f} s)")
    print("Margine minimo per giunto (deg):")
    for i in range(7):
        print(f"  fer_joint{i+1}: {min_margin_per_joint[i]:.3f} deg")

    # Save summary table as well
    out_tab_path = run_dir / "table_punto_4.csv"
    with open(out_tab_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["target_t_rel_s", "actual_t_rel_s", "q1_deg", "q3_deg", "q5_deg", "q7_deg", "q5_plus_q7_deg", "q7_minus_q5_deg"])
        for tgt in targets:
            idx = int(np.argmin(np.abs(t_rel - tgt)))
            q_deg = np.degrees(q_sub[idx])
            w.writerow([tgt, f"{t_rel[idx]:.4f}", f"{q_deg[0]:.4f}", f"{q_deg[2]:.4f}", f"{q_deg[4]:.4f}", f"{q_deg[6]:.4f}", f"{q_deg[4]+q_deg[6]:.4f}", f"{q_deg[6]-q_deg[4]:.4f}"])

if __name__ == "__main__":
    main()
