#!/usr/bin/env python3
"""
Dead Simple Example: Define a custom robot arm with DH parameters in Python.

Run with:
    python example.py
"""

from visualizer import visualize_robot

# Define your robotic arm as a list of DH parameters:
# [theta (deg), d (m), a (m), alpha (deg)]
my_robot = [
    {"theta": 0.0, "d": 0.4, "a": 0.0, "alpha": 90.0,  "name": "Base Yaw"},
    {"theta": 0.0, "d": 0.0, "a": 0.8, "alpha": 0.0,   "name": "Shoulder Pitch"},
    {"theta": 0.0, "d": 0.0, "a": 0.6, "alpha": 0.0,   "name": "Elbow Pitch"},
    {"theta": 0.0, "d": 0.2, "a": 0.0, "alpha": 0.0,   "joint_type": "prismatic", "name": "Extender (Linear)", "min_val": 0.0, "max_val": 0.5},
]

if __name__ == "__main__":
    # Launch interactive 3D visualizer with sliders
    visualize_robot(my_robot, title="My Custom 4-DOF Robot")
