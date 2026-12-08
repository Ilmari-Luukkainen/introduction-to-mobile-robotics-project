import csv
import os
import time
import numpy as np

from forward_kinematics import fk_pose
from inverse_kinematics import Q_MIN, Q_MAX
from robot_control import run_square_demo
from so101_utils import load_calibration, setup_motors, move, hold

PORT_ID = "COM11"
ROBOT_NAME = "so101_arm"
GRIPPER_POS = 30

JOINT_NAMES = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
]

SIGNS = np.array([1.0, 1.0, 1.0, 1.0, 1.0], dtype=float)
OFFSETS_DEG = np.array([0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)

CENTER_POS = (0.24, 0.0, 0.16)
SIDE_LENGTH = 0.06
STEPS_PER_EDGE = 15
DT = 0.08
TOL = 0.02

LOG_PATH = os.path.join("results", "data", "hardware_log.csv")


def q_rad_to_hw_dict(q_rad):
    q_safe = np.clip(np.array(q_rad, dtype=float), Q_MIN, Q_MAX)
    q_deg = SIGNS * np.rad2deg(q_safe) + OFFSETS_DEG

    pos_dict = {name: float(val) for name, val in zip(JOINT_NAMES, q_deg)}
    pos_dict["gripper"] = GRIPPER_POS
    return pos_dict


def hw_dict_to_q_rad(pos_dict):
    q_deg = np.array([pos_dict[name] for name in JOINT_NAMES], dtype=float)
    q_model_deg = (q_deg - OFFSETS_DEG) / SIGNS
    return np.deg2rad(q_model_deg)


def save_log_csv(filepath, rows):
    if not rows:
        return
    os.makedirs(os.path.dirname(filepath), exist_ok=True)
    header = [
        "time_s",
        "q_cmd_1_rad", "q_cmd_2_rad", "q_cmd_3_rad", "q_cmd_4_rad", "q_cmd_5_rad",
        "q_act_1_rad", "q_act_2_rad", "q_act_3_rad", "q_act_4_rad", "q_act_5_rad",
        "x_cmd_m", "y_cmd_m", "z_cmd_m",
        "x_act_m", "y_act_m", "z_act_m",
        "pos_error_mm",
    ]
    with open(filepath, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(header)
        writer.writerows(rows)
    print(f"Log data saved to: {filepath} ({len(rows)} rows)")


def main():
    print("Initializing calibration and motors")
    calibration = load_calibration(ROBOT_NAME)
    bus = setup_motors(calibration, PORT_ID)

    log_rows = []
    t0 = None

    def read_joints():
        present = bus.sync_read("Present_Position")
        return hw_dict_to_q_rad(present)

    def send_joints(q_rad):
        nonlocal t0
        if t0 is None:
            t0 = time.time()

        q_safe = np.clip(np.array(q_rad, dtype=float), Q_MIN, Q_MAX)
        target_dict = q_rad_to_hw_dict(q_safe)
        bus.sync_write("Goal_Position", target_dict, normalize=True)

        q_act = read_joints()
        p_cmd, _ = fk_pose(q_safe)
        p_act, _ = fk_pose(q_act)
        err_mm = float(np.linalg.norm(p_cmd - p_act) * 1000.0)

        log_rows.append([
            round(time.time() - t0, 4),
            *[round(float(v), 5) for v in q_safe],
            *[round(float(v), 5) for v in q_act],
            *[round(float(v), 5) for v in p_cmd],
            *[round(float(v), 5) for v in p_act],
            round(err_mm, 3),
        ])

    home_dict = q_rad_to_hw_dict(np.zeros(5))

    try:
        print("Moving to safe home position")
        move(bus, home_dict, 4.0)
        hold(1.5)

        print("Starting square demo")
        q_start = read_joints()
        result = run_square_demo(
            q_current=q_start,
            send_joints_fn=send_joints,
            read_joints_fn=read_joints,
            center_pos=CENTER_POS,
            side_length=SIDE_LENGTH,
            steps_per_edge=STEPS_PER_EDGE,
            dt=DT,
            tol=TOL,
        )

        print("\nDEMO COMPLETE")
        print(f"IK converged       : {result['converged']}")
        print(f"Start corner error : {result['start_error'] * 1000:.2f} mm")
        print(f"End point error    : {result['end_error'] * 1000:.2f} mm")
        if log_rows:
            errors = [row[-1] for row in log_rows]
            print(f"Mean path error    : {np.mean(errors):.2f} mm")
            print(f"Max path error     : {np.max(errors):.2f} mm")

        hold(1.5)
        print("Returning to home position")
        move(bus, home_dict, 4.0)
        hold(1.0)

    except KeyboardInterrupt:
        print("\nExecution interrupted by user (Ctrl+C).")

    finally:
        save_log_csv(LOG_PATH, log_rows)


if __name__ == "__main__":
    main()