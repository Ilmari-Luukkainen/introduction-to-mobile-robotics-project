
# SO-101 Robotic Manipulation Project

## 1. Project Overview

This project implements an inverse-kinematics-based Cartesian
control system for the LeRobot SO-101 robotic arm.

The system integrates forward kinematics, Jacobian-based
inverse kinematics, Cartesian trajectory generation, and
robot control. The implementation is evaluated in a MuJoCo
simulation environment before physical robot deployment.

The main objective is to enable the robot's end-effector
to follow predefined Cartesian paths, including a square
trajectory.

## 2. Project Structure

```text
introduction-to-mobile-robotics-project-main/
│
├── forward_kinematics.py
├── jacobian.py
├── inverse_kinematics.py
├── trajectory.py
├── robot_control.py
├── so101_mujoco_utils.py
├── so101_mujoco_utils.py
├── so101_utils.py
├── lerobot_demo.py
├── hardware_log.csv
│
├── test_fk.py
├── test_ik.py
├── plot_mujoco_results.py
│
├── simulation/
│   └── mujoco_demo.py
│
├── results/
│   ├── data/
│   │   └── mujoco_square_tracking.csv
│   │
│   └── figures/
│       ├── mujoco_desired_vs_actual_position.png
│       └── mujoco_tracking_error.png
│
├── requirements.txt
├── README.md
└── .gitignore
```

## 3. Requirements

The project uses Python and the following main libraries:

- NumPy
- SciPy
- Modern Robotics
- MuJoCo
- Matplotlib
- Pytest
- LeRobot

Python 3.12 was used for the development and testing
environment.

## 4. Installation

Clone the repository or open the project directory.

Create and activate a virtual environment:

### Windows PowerShell

```powershell
py -3.12 -m venv .venv
.venv\Scripts\Activate.ps1
```

Install the project dependencies:

```powershell
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

## 5. Running the Tests

Run the existing forward-kinematics and inverse-kinematics
tests using:

```powershell
python -m pytest -v
```

The tests verify the forward-kinematics implementation
and inverse-kinematics solver.

## 6. Running the Cartesian Controller

Run the robot control demonstration:

```powershell
python robot_control.py
```

The demonstration plans an approach movement and a
Cartesian square trajectory using inverse kinematics.

## 7. Running the MuJoCo Simulation

Run the Cartesian simulation:

```powershell
python -m simulation.mujoco_demo
```

The simulation evaluates the controller's ability to
execute the planned Cartesian square trajectory.

It records the desired and actual end-effector positions
and calculates tracking performance metrics.

## 8. Generating the Results Figures

After generating the simulation CSV data, run:

```powershell
python plot_mujoco_results.py
```

The plotting script generates visualizations comparing
the desired and actual end-effector positions and showing
the Cartesian tracking error.

The generated figures are stored in:

```text
results/figures/
```

The recorded simulation data is stored in:

```text
results/data/
```

## 9. Simulation Performance

The MuJoCo Cartesian square trajectory experiment
produced the following results:

| Metric | Result |
|---|---:|
| Number of samples | 82 |
| Mean tracking error | 0.026568 mm |
| Maximum tracking error | 0.095031 mm |
| Tracking RMSE | 0.041361 mm |

The results indicate very accurate Cartesian tracking
in the tested simulation environment.

These values represent simulation performance and
should not be interpreted as physical hardware results.

## 10. Physical Robot Demonstration

The Cartesian controller was deployed on the physical
LeRobot SO-101 arm using `lerobot_demo.py` and 
`so101_utils.py`. The robot traces a 6 × 6 cm horizontal
square trajectory and saves the logged data to `hardware_log.csv`.

Running on Hardware

1. Connect the SO-101 arm (USB and power) and ensure the calibration file is available.
2. Update `PORT_ID` (e.g., `COM11`) in `lerobot_demo.py` to match your COM port.
3. Run the demonstration in an environment with `lerobot` installed.

## 11. Project Contributors

This project was developed collaboratively as part of
the Introduction to Robotic Manipulation course.

Each team member contributed to the kinematic modelling,
control implementation, simulation validation, and
physical robot demonstration.

Contributors: 
Riina Nyrkkö (2316080)
Ilmari Luukkainen (2304786)
Ayesha Saleem (2510210)