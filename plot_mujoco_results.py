
import csv
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt


# --------------------------------------------------
# File locations
# --------------------------------------------------

PROJECT_ROOT = Path(__file__).resolve().parent

CSV_FILE = (
    PROJECT_ROOT
    / "results"
    / "data"
    / "mujoco_square_tracking.csv"
)

FIGURE_DIR = (
    PROJECT_ROOT
    / "results"
    / "figures"
)

FIGURE_DIR.mkdir(parents=True, exist_ok=True)


# --------------------------------------------------
# Load recorded simulation data
# --------------------------------------------------

if not CSV_FILE.exists():
    raise FileNotFoundError(
        f"CSV file not found: {CSV_FILE}"
    )

with CSV_FILE.open("r", newline="", encoding="utf-8") as file:
    reader = csv.DictReader(file)
    rows = list(reader)

if not rows:
    raise ValueError("The CSV file contains no data.")

samples = np.array(
    [int(row["sample"]) for row in rows]
)

desired = np.array([
    [
        float(row["desired_x_m"]),
        float(row["desired_y_m"]),
        float(row["desired_z_m"]),
    ]
    for row in rows
])

actual = np.array([
    [
        float(row["actual_x_m"]),
        float(row["actual_y_m"]),
        float(row["actual_z_m"]),
    ]
    for row in rows
])

errors_mm = np.array([
    float(row["tracking_error_mm"])
    for row in rows
])


# --------------------------------------------------
# Calculate summary statistics
# --------------------------------------------------

mean_error = np.mean(errors_mm)
max_error = np.max(errors_mm)
rmse = np.sqrt(np.mean(errors_mm ** 2))

print("\nMuJoCo Tracking Summary")
print("-" * 40)
print(f"Samples: {len(samples)}")
print(f"Mean error: {mean_error:.6f} mm")
print(f"Maximum error: {max_error:.6f} mm")
print(f"RMSE: {rmse:.6f} mm")


# --------------------------------------------------
# Figure 1: Desired vs actual Cartesian positions
# --------------------------------------------------

fig, axes = plt.subplots(
    3, 1,
    figsize=(10, 9),
    sharex=True
)

coordinates = ["X", "Y", "Z"]

for i, axis in enumerate(axes):

    axis.plot(
        samples,
        desired[:, i],
        label=f"Desired {coordinates[i]}",
        linestyle="--",
        linewidth=2
    )

    axis.plot(
        samples,
        actual[:, i],
        label=f"MuJoCo {coordinates[i]}",
        linewidth=1.5
    )

    axis.set_ylabel(f"{coordinates[i]} position (m)")
    axis.grid(True, alpha=0.3)
    axis.legend()

axes[-1].set_xlabel("Trajectory sample")

fig.suptitle(
    "Desired vs MuJoCo End-Effector Position",
    fontsize=14
)

fig.tight_layout()

position_path = (
    FIGURE_DIR / "mujoco_position_comparison.png"
)

fig.savefig(position_path, dpi=300, bbox_inches="tight")
plt.show()
plt.close(fig)


# --------------------------------------------------
# Figure 2: Cartesian tracking error
# --------------------------------------------------

fig, axis = plt.subplots(figsize=(10, 5))

axis.plot(
    samples,
    errors_mm,
    linewidth=1.8,
    label="Cartesian tracking error"
)

axis.axhline(
    mean_error,
    linestyle="--",
    linewidth=1.5,
    label=f"Mean error = {mean_error:.6f} mm"
)

axis.set_title("MuJoCo Cartesian Tracking Error")
axis.set_xlabel("Trajectory sample")
axis.set_ylabel("Position error (mm)")

axis.grid(True, alpha=0.3)
axis.legend()

error_path = (
    FIGURE_DIR / "mujoco_tracking_error.png"
)

fig.tight_layout()
fig.savefig(error_path, dpi=300, bbox_inches="tight")
plt.show()
plt.close(fig)


# --------------------------------------------------
# Completion
# --------------------------------------------------

print("\nFigures saved successfully:")
print(position_path)
print(error_path)
