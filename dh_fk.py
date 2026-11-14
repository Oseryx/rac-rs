#!/usr/bin/env python3
import numpy as np
from rich.console import Console
from rich.panel import Panel
from rich.table import Table

DH_PARAMETERS = [
    {"name": "Joint 1 (Waist)",    "theta": 30.0,  "d": 0.5, "a": 0.0, "alpha": 90.0},
    {"name": "Joint 2 (Shoulder)", "theta": 45.0,  "d": 0.0, "a": 1.0, "alpha": 0.0},
    {"name": "Joint 3 (Elbow)",    "theta": -30.0, "d": 0.0, "a": 0.8, "alpha": 0.0},
]


def dh_transform(theta_deg: float, d: float, a: float, alpha_deg: float) -> np.ndarray:
    th = np.radians(theta_deg)
    al = np.radians(alpha_deg)
    ct, st = np.cos(th), np.sin(th)
    ca, sa = np.cos(al), np.sin(al)

    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0.0,      sa,       ca,      d],
        [0.0,     0.0,      0.0,    1.0],
    ])


def rotation_to_rpy(R: np.ndarray) -> np.ndarray:
    pitch = np.arctan2(-R[2, 0], np.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2))
    if abs(np.cos(pitch)) > 1e-6:
        roll = np.arctan2(R[2, 1], R[2, 2])
        yaw = np.arctan2(R[1, 0], R[0, 0])
    else:
        roll = 0.0
        yaw = np.arctan2(-R[0, 1], R[1, 1])
    return np.degrees([roll, pitch, yaw])


def forward_kinematics(dh_list):
    T_curr = np.eye(4)
    results = [{
        "frame": 0,
        "name": "Base (Frame 0)",
        "pos": T_curr[:3, 3],
        "rpy": rotation_to_rpy(T_curr[:3, :3]),
        "T": T_curr,
    }]

    for i, link in enumerate(dh_list, start=1):
        T_link = dh_transform(link["theta"], link["d"], link["a"], link["alpha"])
        T_curr = T_curr @ T_link
        results.append({
            "frame": i,
            "name": link.get("name", f"Joint {i}"),
            "pos": T_curr[:3, 3],
            "rpy": rotation_to_rpy(T_curr[:3, :3]),
            "T": T_curr,
        })

    return results


def main():
    console = Console()
    np.set_printoptions(precision=4, suppress=True)

    # Input Table
    t_input = Table(title="DH Parameters", header_style="bold cyan")
    t_input.add_column("#", justify="right", style="dim")
    t_input.add_column("Joint", style="bold")
    t_input.add_column("θ (deg)", justify="right")
    t_input.add_column("d", justify="right")
    t_input.add_column("a", justify="right")
    t_input.add_column("α (deg)", justify="right")

    for i, p in enumerate(DH_PARAMETERS, start=1):
        t_input.add_row(
            str(i),
            p.get("name", f"Joint {i}"),
            f"{p['theta']:+.2f}",
            f"{p['d']:.3f}",
            f"{p['a']:.3f}",
            f"{p['alpha']:+.2f}",
        )
    console.print(t_input)

    # Forward Kinematics
    results = forward_kinematics(DH_PARAMETERS)

    # Results Table
    t_res = Table(title="Forward Kinematics Results", header_style="bold green")
    t_res.add_column("Frame", justify="right", style="dim")
    t_res.add_column("Name", style="bold")
    t_res.add_column("X", justify="right")
    t_res.add_column("Y", justify="right")
    t_res.add_column("Z", justify="right")
    t_res.add_column("Roll (°)", justify="right")
    t_res.add_column("Pitch (°)", justify="right")
    t_res.add_column("Yaw (°)", justify="right")

    for r in results:
        x, y, z = r["pos"]
        roll, pitch, yaw = r["rpy"]
        t_res.add_row(
            str(r["frame"]),
            r["name"],
            f"{x:+.4f}",
            f"{y:+.4f}",
            f"{z:+.4f}",
            f"{roll:+.2f}",
            f"{pitch:+.2f}",
            f"{yaw:+.2f}",
        )
    console.print(t_res)

    # End-Effector Matrix
    ee = results[-1]
    ee_matrix_str = "\n".join("  " + " ".join(f"{v:+8.4f}" for v in row) for row in ee["T"])
    console.print(Panel(
        f"[bold]Position:[/bold] ({ee['pos'][0]:+.4f}, {ee['pos'][1]:+.4f}, {ee['pos'][2]:+.4f})\n"
        f"[bold]RPY Angles:[/bold] Roll={ee['rpy'][0]:+.2f}°, Pitch={ee['rpy'][1]:+.2f}°, Yaw={ee['rpy'][2]:+.2f}°\n"
        f"[bold]Reach:[/bold] {np.linalg.norm(ee['pos']):.4f}\n\n"
        f"[bold]Homogeneous Transformation Matrix (T_0^EE):[/bold]\n{ee_matrix_str}",
        title="End-Effector Summary",
        border_style="cyan",
    ))


if __name__ == "__main__":
    main()
