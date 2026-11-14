# Dead-Simple Denavit-Hartenberg (DH) Robot Arm Visualizer

An interactive 3D forward kinematics visualizer for serial robotic arms using **Standard Denavit-Hartenberg (DH) parameters**. Adjust joint angles and link offsets in real-time with responsive sliders, inspect coordinate frames, and view the end-effector pose.

![Robot Visualizer](https://img.shields.io/badge/Python-3.10+-blue.svg)
![Zero Bloat](https://img.shields.io/badge/Dependencies-Minimal-green.svg)

---

## Features

- **Intuitive 3D Viewport**: Orbit with left-click drag, zoom with scroll/right-click, and pan effortlessly.
- **Real-Time Sliders**: Smooth 60 FPS updates while adjusting joint angles ($\theta_i$) or linear extensions ($d_i$).
- **RGB Coordinate Frames**: Red = $X$, Green = $Y$, Blue = $Z$ rendered at every joint origin (toggleable with the `Frames` button).
- **Built-in Robot Presets**: Includes classic manipulators:
  - `2dof_planar`: 2-link planar arm
  - `3dof_spatial`: 3-DOF anthropomorphic arm (Waist, Shoulder, Elbow)
  - `scara`: 4-DOF SCARA robot with a prismatic linear axis
  - `puma560`: Unimation PUMA 560 (classic 6-DOF industrial robot)
  - `ur5`: Universal Robots UR5 (6-DOF collaborative arm)
  - `stanford`: Stanford 6-DOF Arm (RRPRRR spherical wrist)
- **Custom Arm Support**: Define arms directly in Python or load from a JSON file.

---

## Denavit-Hartenberg (DH) Parameter Convention

This program uses the **Standard Denavit-Hartenberg convention**. Each link $i$ is described by four parameters:

| Parameter | Symbol | Description | Joint Type |
|-----------|--------|-------------|------------|
| **Joint Angle** | $\theta_i$ | Rotation about $z_{i-1}$ from $x_{i-1}$ to $x_i$ (degrees) | **Revolute** (Variable) |
| **Link Offset** | $d_i$ | Translation along $z_{i-1}$ from $x_{i-1}$ to $x_i$ (meters) | **Prismatic** (Variable) |
| **Link Length** | $a_i$ | Translation along $x_i$ from $z_{i-1}$ to $z_i$ (meters) | Constant |
| **Link Twist** | $\alpha_i$ | Rotation about $x_i$ from $z_{i-1}$ to $z_i$ (degrees) | Constant |

### Homogeneous Transformation Matrix
$$T_{i-1}^i = \begin{bmatrix}
\cos\theta_i & -\sin\theta_i \cos\alpha_i & \sin\theta_i \sin\alpha_i & a_i \cos\theta_i \\
\sin\theta_i & \cos\theta_i \cos\alpha_i & -\cos\theta_i \sin\alpha_i & a_i \sin\theta_i \\
0 & \sin\alpha_i & \cos\alpha_i & d_i \\
0 & 0 & 0 & 1
\end{bmatrix}$$

---

## Quickstart

### 1. Requirements & Setup
The project only requires `numpy` and `matplotlib`:

```bash
# Optional: create and activate virtual environment
python3 -m venv .venv
source .venv/bin/activate

# Install requirements
pip install -r requirements.txt
```

### 2. Launching Built-In Robots
```bash
# Launch default 3-DOF spatial arm
python main.py

# Launch classic 6-DOF PUMA 560
python main.py --preset puma560

# Launch SCARA robot (with prismatic slider)
python main.py --preset scara

# List all available presets
python main.py --list-presets
```

### 3. Loading a Custom JSON File
```bash
python main.py --json sample_robot.json
```

Format of a custom JSON file:
```json
{
  "description": "My 3-DOF Arm",
  "params": [
    {"name": "Base", "theta": 0, "d": 0.5, "a": 0.0, "alpha": 90, "joint_type": "revolute"},
    {"name": "Arm 1", "theta": 0, "d": 0.0, "a": 1.0, "alpha": 0, "joint_type": "revolute"},
    {"name": "Arm 2", "theta": 0, "d": 0.0, "a": 0.8, "alpha": 0, "joint_type": "revolute"}
  ]
}
```

---

## Using in Python (3 Lines of Code!)

You can import and visualize any serial manipulator directly in Python:

```python
from visualizer import visualize_robot

# Define robot as a list of DH parameter dicts or tuples
my_arm = [
    {"theta": 0, "d": 0.4, "a": 0.0, "alpha": 90,  "name": "Base Yaw"},
    {"theta": 0, "d": 0.0, "a": 0.8, "alpha": 0,   "name": "Shoulder"},
    {"theta": 0, "d": 0.0, "a": 0.6, "alpha": 0,   "name": "Elbow"},
]

# Open interactive window
visualize_robot(my_arm, title="My Custom Arm")
```

Or run the bundled demo:
```bash
python example.py
```

---

## Running Unit Tests

The test suite covers analytical forward kinematics, presets, and visualizer updates:

```bash
python -m unittest discover tests
```
