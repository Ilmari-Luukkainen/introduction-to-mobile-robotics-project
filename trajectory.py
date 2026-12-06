import numpy as np


def generate_linear_trajectory(start_pos, end_pos, steps=25):
    # Make smooth points from start_pos to end_pos
    p0 = np.array(start_pos, dtype=float)
    p1 = np.array(end_pos, dtype=float)
    t = np.linspace(0.0, 1.0, steps)
    traj = []
    for u in t:
        alpha = 3.0 * u**2 - 2.0 * u**3
        pt = (1.0 - alpha) * p0 + alpha * p1
        traj.append(pt)
    return np.array(traj)


def generate_waypoint_trajectory(waypoints, steps_per_segment=20, closed=False):
    # Make path through all waypoints
    pts = [np.array(p, dtype=float) for p in waypoints]
    if closed:
        pts.append(pts[0].copy())

    all_pts = []
    for i in range(len(pts) - 1):
        seg = generate_linear_trajectory(pts[i], pts[i + 1], steps=steps_per_segment)
        if i > 0:
            seg = seg[1:]
        for p in seg:
            all_pts.append(p)

    return np.array(all_pts)


def generate_square_trajectory(center_pos, side_length, steps_per_edge=20):
    # Make closed square in XY plane
    cx, cy, cz = center_pos
    h = side_length / 2.0
    corners = [
        [cx - h, cy - h, cz],
        [cx + h, cy - h, cz],
        [cx + h, cy + h, cz],
        [cx - h, cy + h, cz],
    ]
    return generate_waypoint_trajectory(corners, steps_per_segment=steps_per_edge, closed=True)


if __name__ == "__main__":
    sq = generate_square_trajectory([0.24, 0.0, 0.16], 0.06, steps_per_edge=15)
    print("Square points:", len(sq))
    print("Start:", np.round(sq[0], 4), "End:", np.round(sq[-1], 4))