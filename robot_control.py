import time
import numpy as np
from forward_kinematics import fk_pose
from inverse_kinematics import Q_MIN, Q_MAX, inverse_kinematics_position
from trajectory import generate_linear_trajectory, generate_square_trajectory


def is_target_reached(q_current, target_pos, tol=1e-3):
    # Check if robot reached the target point
    goal = np.array(target_pos, dtype=float)
    pos, _ = fk_pose(q_current)
    error = np.linalg.norm(goal - pos)
    return error <= tol, error


def plan_cartesian_trajectory(q_current, cart_traj, tol=1e-3, return_info=False):
    # Solve IK for each point in the path
    q_prev = np.clip(np.array(q_current, dtype=float), Q_MIN, Q_MAX)
    q_traj = []
    all_conv = True

    for pt in cart_traj:
        q_sol, conv, _ = inverse_kinematics_position(pt, q_prev, return_info=True)
        q_sol = np.clip(q_sol, Q_MIN, Q_MAX)
        if not conv:
            all_conv = False
        q_traj.append(q_sol)
        q_prev = q_sol

    q_traj = np.array(q_traj)
    reached, error = is_target_reached(q_traj[-1], cart_traj[-1], tol=tol)

    if return_info:
        return q_traj, reached, error, all_conv
    return q_traj


def plan_cartesian_move(q_current, target_pos, steps=25, tol=1e-3, return_info=False):
    # Plan straight move to target
    q_prev = np.clip(np.array(q_current, dtype=float), Q_MIN, Q_MAX)
    start_pos, _ = fk_pose(q_prev)
    cart_traj = generate_linear_trajectory(start_pos, target_pos, steps=steps)
    return plan_cartesian_trajectory(q_prev, cart_traj, tol=tol, return_info=return_info)


def execute_joint_trajectory(q_traj, send_joints_fn, dt=0.02):
    # Send joint angles step by step
    for q in q_traj:
        send_joints_fn(np.array(q, dtype=float))
        if dt > 0:
            time.sleep(dt)


def run_square_demo(q_current, send_joints_fn, read_joints_fn, center_pos=(0.24, 0.0, 0.16), side_length=0.06, steps_per_edge=15, dt=0.02, tol=1e-3):
    # Move to the first corner of the square
    sq_pts = generate_square_trajectory(center_pos, side_length, steps_per_edge=steps_per_edge)
    q_app, _, _, conv_start = plan_cartesian_move(q_current, sq_pts[0], steps=25, tol=tol, return_info=True)
    if not conv_start:
        raise RuntimeError("IK failed on approach")
    execute_joint_trajectory(q_app, send_joints_fn, dt=dt)

    # Check if robot is at the start corner
    q_now = np.array(read_joints_fn(), dtype=float)
    reached_start, start_err = is_target_reached(q_now, sq_pts[0], tol=tol)
    if not reached_start:
        raise RuntimeError(f"Robot did not reach square start corner (error: {start_err * 1000:.3f} mm)")

    # Move along the square and check the end point
    q_sq, _, _, conv_sq = plan_cartesian_trajectory(q_now, sq_pts, tol=tol, return_info=True)
    if not conv_sq:
        raise RuntimeError("IK failed on square")
    execute_joint_trajectory(q_sq, send_joints_fn, dt=dt)

    q_final = np.array(read_joints_fn(), dtype=float)
    reached_end, final_err = is_target_reached(q_final, sq_pts[-1], tol=tol)
    return {
        "q_approach": q_app,
        "q_square": q_sq,
        "reached_start": reached_start,
        "start_error": start_err,
        "reached_end": reached_end,
        "end_error": final_err,
        "converged": conv_start and conv_sq,
    }


if __name__ == "__main__":
    q0 = np.zeros(5)
    sq_pts = generate_square_trajectory([0.24, 0.0, 0.16], 0.06, steps_per_edge=15)

    q_app, reached_start, _, conv_start = plan_cartesian_move(q0, sq_pts[0], steps=25, return_info=True)
    q_sq, reached_end, err_end, conv_sq = plan_cartesian_trajectory(q_app[-1], sq_pts, return_info=True)

    print("Approach converged:", conv_start, "| Reached start:", reached_start)
    print("Square converged  :", conv_sq, "| Reached end:", reached_end, "| Error (mm):", round(err_end * 1000, 4))