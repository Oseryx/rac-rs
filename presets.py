"""
Robot Arm Presets and Input Formats for Denavit-Hartenberg (DH) Visualizer.

Provides standard robot arm parameter configurations and utilities to import/export
custom robot definitions to/from JSON.
"""

from dataclasses import asdict
import json
import os
from typing import Dict, List, Union

from dh_kinematics import DHParam

# Standard DH Parameters (theta, d, a, alpha) in degrees and meters
PRESETS: Dict[str, Dict[str, object]] = {
    "2dof_planar": {
        "description": "2-DOF Planar Robot Arm (Revolute-Revolute)",
        "params": [
            DHParam(theta=0.0, d=0.0, a=1.0, alpha=0.0, joint_type="revolute", name="Joint 1 (Base)"),
            DHParam(theta=0.0, d=0.0, a=0.8, alpha=0.0, joint_type="revolute", name="Joint 2 (Elbow)"),
        ],
    },
    "3dof_spatial": {
        "description": "3-DOF Anthropomorphic Spatial Arm (Waist, Shoulder, Elbow)",
        "params": [
            DHParam(theta=0.0, d=0.5, a=0.0, alpha=90.0, joint_type="revolute", name="Joint 1 (Waist)"),
            DHParam(theta=0.0, d=0.0, a=1.0, alpha=0.0, joint_type="revolute", name="Joint 2 (Shoulder)"),
            DHParam(theta=0.0, d=0.0, a=0.8, alpha=0.0, joint_type="revolute", name="Joint 3 (Elbow)"),
        ],
    },
    "scara": {
        "description": "4-DOF SCARA Robot (Revolute, Revolute, Prismatic, Revolute)",
        "params": [
            DHParam(theta=0.0, d=0.4, a=0.5, alpha=0.0, joint_type="revolute", name="Joint 1 (Shoulder)"),
            DHParam(theta=0.0, d=0.0, a=0.4, alpha=180.0, joint_type="revolute", name="Joint 2 (Elbow)"),
            DHParam(theta=0.0, d=0.1, a=0.0, alpha=0.0, joint_type="prismatic", name="Joint 3 (Linear Z)", min_val=0.0, max_val=0.35),
            DHParam(theta=0.0, d=0.0, a=0.0, alpha=0.0, joint_type="revolute", name="Joint 4 (Wrist Roll)"),
        ],
    },
    "puma560": {
        "description": "Unimation PUMA 560 (Classic 6-DOF Industrial Manipulator)",
        "params": [
            DHParam(theta=0.0, d=0.6718, a=0.0, alpha=90.0, joint_type="revolute", name="Joint 1 (Waist)"),
            DHParam(theta=0.0, d=0.0, a=0.4318, alpha=0.0, joint_type="revolute", name="Joint 2 (Shoulder)"),
            DHParam(theta=0.0, d=0.15005, a=0.0203, alpha=-90.0, joint_type="revolute", name="Joint 3 (Elbow)"),
            DHParam(theta=0.0, d=0.4318, a=0.0, alpha=90.0, joint_type="revolute", name="Joint 4 (Wrist 1)"),
            DHParam(theta=0.0, d=0.0, a=0.0, alpha=-90.0, joint_type="revolute", name="Joint 5 (Wrist 2)"),
            DHParam(theta=0.0, d=0.0565, a=0.0, alpha=0.0, joint_type="revolute", name="Joint 6 (Tool Flange)"),
        ],
    },
    "ur5": {
        "description": "Universal Robots UR5 (6-DOF Collaborative Robot)",
        "params": [
            DHParam(theta=0.0, d=0.089159, a=0.0, alpha=90.0, joint_type="revolute", name="Joint 1 (Base)"),
            DHParam(theta=0.0, d=0.0, a=-0.425, alpha=0.0, joint_type="revolute", name="Joint 2 (Shoulder)"),
            DHParam(theta=0.0, d=0.0, a=-0.39225, alpha=0.0, joint_type="revolute", name="Joint 3 (Elbow)"),
            DHParam(theta=0.0, d=0.10915, a=0.0, alpha=90.0, joint_type="revolute", name="Joint 4 (Wrist 1)"),
            DHParam(theta=0.0, d=0.09465, a=0.0, alpha=-90.0, joint_type="revolute", name="Joint 5 (Wrist 2)"),
            DHParam(theta=0.0, d=0.0823, a=0.0, alpha=0.0, joint_type="revolute", name="Joint 6 (Wrist 3)"),
        ],
    },
    "stanford": {
        "description": "Stanford Arm (6-DOF RRPRRR Spherical Wrist Robot)",
        "params": [
            DHParam(theta=0.0, d=0.412, a=0.0, alpha=-90.0, joint_type="revolute", name="Joint 1 (Waist)"),
            DHParam(theta=0.0, d=0.154, a=0.0, alpha=90.0, joint_type="revolute", name="Joint 2 (Shoulder)"),
            DHParam(theta=0.0, d=0.3, a=0.0, alpha=0.0, joint_type="prismatic", name="Joint 3 (Prismatic Boom)", min_val=0.1, max_val=0.8),
            DHParam(theta=0.0, d=0.0, a=0.0, alpha=-90.0, joint_type="revolute", name="Joint 4 (Wrist Pitch)"),
            DHParam(theta=0.0, d=0.0, a=0.0, alpha=90.0, joint_type="revolute", name="Joint 5 (Wrist Yaw)"),
            DHParam(theta=0.0, d=0.1, a=0.0, alpha=0.0, joint_type="revolute", name="Joint 6 (Wrist Roll)"),
        ],
    },
}


def list_presets() -> List[str]:
    """Return names of all available robot presets."""
    return list(PRESETS.keys())


def get_preset_description(name: str) -> str:
    """Return the description of a preset."""
    name_clean = name.lower().strip()
    if name_clean in PRESETS:
        return str(PRESETS[name_clean]["description"])
    return "Custom Robot Arm"


def get_preset(name: str) -> List[DHParam]:
    """Retrieve the DHParam list for a given preset robot name."""
    name_clean = name.lower().strip()
    if name_clean not in PRESETS:
        available = ", ".join(PRESETS.keys())
        raise KeyError(f"Preset '{name}' not found. Available presets: {available}")
    # Return deep copies so callers don't mutate the preset definition
    params = PRESETS[name_clean]["params"]  # type: ignore
    return [DHParam(**asdict(p)) for p in params]


def load_from_json(path_or_json: str) -> List[DHParam]:
    """Load DH parameters from a JSON file path or a raw JSON string."""
    if os.path.exists(path_or_json):
        with open(path_or_json, "r", encoding="utf-8") as f:
            data = json.load(f)
    else:
        data = json.loads(path_or_json)

    # Could be a list directly, or a dict containing a 'params' or 'dh_params' key
    if isinstance(data, dict):
        if "params" in data:
            items = data["params"]
        elif "dh_params" in data:
            items = data["dh_params"]
        else:
            raise ValueError("JSON object must contain 'params' or 'dh_params' key or be an array of link parameters.")
    elif isinstance(data, list):
        items = data
    else:
        raise ValueError(f"Invalid JSON format for DH parameters: {type(data)}")

    return [DHParam.from_item(item) for item in items]


def save_to_json(dh_params: List[DHParam], path: str, description: str = "Robot Arm Definition") -> None:
    """Export a list of DHParam objects to a formatted JSON file."""
    data = {
        "description": description,
        "dh_params": [asdict(p) for p in dh_params],
    }
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)
