#!/usr/bin/env python3
"""
Denavit-Hartenberg (DH) Robot Arm Visualizer - Main Entrypoint.

Usage:
    python main.py                        # Launch default 3-DOF robot visualizer
    python main.py --preset puma560       # Launch PUMA 560 6-DOF manipulator
    python main.py --preset ur5           # Launch UR5 collaborative robot
    python main.py --preset scara         # Launch SCARA robot (with prismatic axis)
    python main.py --preset 2dof_planar   # Launch 2-DOF planar arm
    python main.py --list-presets         # List all available robot presets
    python main.py --json arm.json        # Load custom DH parameters from a JSON file
    python main.py --light                # Launch with light color scheme
"""

import argparse
import os
import sys
from typing import List

# Ensure a writable cache directory for Matplotlib if running in sandboxed/restricted environments
if "MPLCONFIGDIR" not in os.environ:
    workspace_cache = os.path.join(os.path.dirname(os.path.abspath(__file__)), ".cache")
    try:
        os.makedirs(workspace_cache, exist_ok=True)
        os.environ["MPLCONFIGDIR"] = workspace_cache
    except OSError:
        pass

from dh_kinematics import DHParam
from presets import get_preset, get_preset_description, list_presets, load_from_json


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Dead-Simple Interactive 3D Denavit-Hartenberg (DH) Robot Arm Visualizer",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  python main.py
  python main.py --preset puma560
  python main.py --preset scara
  python main.py --json path/to/robot.json
        """,
    )

    parser.add_argument(
        "--preset",
        type=str,
        default="3dof_spatial",
        help="Name of robot preset to visualize (default: '3dof_spatial')",
    )

    parser.add_argument(
        "--list-presets",
        action="store_true",
        help="Print all built-in robot presets and exit",
    )

    parser.add_argument(
        "--json",
        type=str,
        help="Path to custom JSON file containing DH parameters",
    )

    parser.add_argument(
        "--light",
        action="store_true",
        help="Use light background theme instead of dark mode",
    )

    return parser.parse_args()


def main() -> None:
    args = parse_args()

    if args.list_presets:
        print("\nAvailable Robot Presets:")
        print("=" * 60)
        for name in list_presets():
            desc = get_preset_description(name)
            print(f"  • {name:<14} : {desc}")
        print("=" * 60)
        print("Run with: python main.py --preset <name>\n")
        sys.exit(0)

    # Determine DH parameters to load
    active_preset = None
    if args.json:
        try:
            dh_params: List[DHParam] = load_from_json(args.json)
            title = f"DH Visualizer: Custom ({args.json})"
        except Exception as e:
            print(f"Error loading JSON file '{args.json}': {e}", file=sys.stderr)
            sys.exit(1)
    else:
        preset_name = args.preset.lower().strip()
        try:
            dh_params = get_preset(preset_name)
            desc = get_preset_description(preset_name)
            title = f"DH Visualizer: {desc}"
            active_preset = preset_name
        except KeyError as e:
            print(f"Error: {e}", file=sys.stderr)
            print(f"Available presets: {', '.join(list_presets())}")
            sys.exit(1)

    print("\n" + "=" * 60)
    print(f"  Launching {title}")
    print(f"  Number of Joints: {len(dh_params)}")
    print("=" * 60)
    print("  Controls:")
    print("  - Left click & drag: Rotate 3D view")
    print("  - Right click & drag / Scroll: Zoom in/out")
    print("  - Joint sliders: Adjust theta (revolute) or d (prismatic)")
    print("  - 'Reset' button: Restore initial pose")
    print("  - 'Frames' button: Toggle RGB coordinate frames")
    print("=" * 60 + "\n")

    # Lazy import to ensure instant CLI response
    from visualizer import RobotVisualizer

    viz = RobotVisualizer(
        dh_params=dh_params,
        title=title,
        dark_mode=not args.light,
        preset_name=active_preset,
    )
    viz.show(block=True)


if __name__ == "__main__":
    main()
