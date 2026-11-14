"""
Interactive 3D Visualizer for Denavit-Hartenberg (DH) Robot Arms.

Provides an interactive 3D window using Matplotlib with real-time sliders to
dynamically manipulate joint angles (theta) and link extensions (d), displaying
joint coordinate frames and the end-effector trajectory.
"""

import math
from typing import Any, List, Optional, Sequence, Union

import matplotlib.pyplot as plt
from matplotlib.widgets import Button, Slider

from dh_kinematics import DHParam, KinematicsResult, forward_kinematics


class RobotVisualizer:
    """Interactive 3D visualizer for serial robotic manipulators specified by DH parameters."""

    def __init__(
        self,
        dh_params: Sequence[Union[DHParam, dict, Sequence[float]]],
        title: str = "Robot Arm DH Visualizer",
        frame_scale: Optional[float] = None,
        dark_mode: bool = True,
    ):
        self.dh_params = [DHParam.from_item(p) for p in dh_params]
        self.title = title
        self.dark_mode = dark_mode
        self.num_joints = len(self.dh_params)

        # Initial joint values (revolute = theta in deg, prismatic = d in meters)
        self.initial_values = [
            p.d if p.joint_type == "prismatic" else p.theta
            for p in self.dh_params
        ]

        # Calculate bounding scale
        total_length = sum(abs(p.a) + abs(p.d) for p in self.dh_params)
        self.reach = max(total_length, 0.5)
        self.frame_scale = frame_scale if frame_scale is not None else max(self.reach * 0.12, 0.1)

        # Setup figure and layout
        self._setup_figure()
        self._setup_axes()
        self._create_graphical_elements()
        self._create_sliders_and_controls()

        # Initial forward kinematics computation & render
        self.update_pose()

    def _setup_figure(self) -> None:
        """Initialize figure with appropriate window size and theme."""
        # 12x8 inch window for plenty of room for 3D plot and slider panel
        self.fig = plt.figure(figsize=(12, 8))
        self.fig.canvas.manager.set_window_title(self.title) if hasattr(self.fig.canvas, "manager") and self.fig.canvas.manager else None

        if self.dark_mode:
            self.bg_color = "#12151e"
            self.card_color = "#1a1f2c"
            self.text_color = "#f1f5f9"
            self.grid_color = "#334155"
            self.button_hover_color = "#334155"
            self.link_color = "#38bdf8"       # vibrant sky blue
            self.joint_color = "#f59e0b"      # warm amber
            self.base_color = "#94a3b8"       # slate
        else:
            self.bg_color = "#ffffff"
            self.card_color = "#f8fafc"
            self.text_color = "#0f172a"
            self.grid_color = "#cbd5e1"
            self.button_hover_color = "#cbd5e1"
            self.link_color = "#0284c7"
            self.joint_color = "#d97706"
            self.base_color = "#475569"

        self.fig.patch.set_facecolor(self.bg_color)

    def _setup_axes(self) -> None:
        """Create 3D plot axes on the left / center."""
        # Main 3D viewport occupying the left 68% of the window
        self.ax = self.fig.add_axes([0.05, 0.08, 0.62, 0.84], projection="3d")
        self.ax.set_facecolor(self.bg_color)

        limit = self.reach * 1.15
        z_min = -limit * 0.6
        z_max = limit * 1.1
        self.ax.set_xlim(-limit, limit)
        self.ax.set_ylim(-limit, limit)
        self.ax.set_zlim(z_min, z_max)

        # Match box aspect to actual X:Y:Z axis spans so 3D geometry is undistorted
        self.ax.set_box_aspect([2.0 * limit, 2.0 * limit, z_max - z_min])

        # Style grid, axis lines, and panes
        for axis in [self.ax.xaxis, self.ax.yaxis, self.ax.zaxis]:
            axis.pane.set_facecolor(self.bg_color)
            axis.pane.set_edgecolor(self.grid_color)
            axis.pane.set_alpha(0.0)
            axis.line.set_color(self.grid_color)
            axis._axinfo["grid"]["color"] = self.grid_color
            axis._axinfo["grid"]["linewidth"] = 0.6

        self.ax.tick_params(colors=self.text_color, labelsize=9)
        self.ax.set_xlabel("X (m)", color=self.text_color, labelpad=8, fontweight="bold")
        self.ax.set_ylabel("Y (m)", color=self.text_color, labelpad=8, fontweight="bold")
        self.ax.set_zlabel("Z (m)", color=self.text_color, labelpad=8, fontweight="bold")

        # Initial camera viewpoint
        self.ax.view_init(elev=25, azim=45)

        # Title and header
        self.title_text = self.ax.text2D(
            0.02, 0.96,
            self.title,
            transform=self.ax.transAxes,
            color=self.text_color,
            fontsize=13,
            fontweight="bold",
        )

        # Info readout for End-Effector coordinates
        self.info_text = self.ax.text2D(
            0.02, 0.90,
            "",
            transform=self.ax.transAxes,
            color="#38bdf8" if self.dark_mode else "#0284c7",
            fontsize=10,
            fontfamily="monospace",
        )

    def _create_graphical_elements(self) -> None:
        """Create 3D Line and Scatter objects to be dynamically updated."""
        # Ground base marker
        self.base_marker, = self.ax.plot(
            [0], [0], [0],
            marker="s", markersize=12,
            color=self.base_color,
            alpha=0.8,
            label="Base Origin",
        )

        # Robot arm links (solid line connecting all joint origins)
        self.link_line, = self.ax.plot(
            [], [], [],
            color=self.link_color,
            linewidth=4,
            marker="o",
            markersize=8,
            markerfacecolor=self.joint_color,
            markeredgecolor=self.text_color,
            markeredgewidth=1.2,
            label="Arm Links & Joints",
        )

        # End effector highlight marker
        self.ee_marker, = self.ax.plot(
            [], [], [],
            marker="*", markersize=14,
            color="#ef4444",  # vibrant red
            label="End Effector",
        )

        # Coordinate frame axes for each joint (RGB lines: Red=X, Green=Y, Blue=Z)
        self.frame_lines_x = []
        self.frame_lines_y = []
        self.frame_lines_z = []

        for _ in range(self.num_joints + 1):
            lx, = self.ax.plot([], [], [], color="#ef4444", linewidth=2.0)  # X = Red
            ly, = self.ax.plot([], [], [], color="#22c55e", linewidth=2.0)  # Y = Green
            lz, = self.ax.plot([], [], [], color="#3b82f6", linewidth=2.0)  # Z = Blue
            self.frame_lines_x.append(lx)
            self.frame_lines_y.append(ly)
            self.frame_lines_z.append(lz)

        self.show_frames = True

        legend = self.ax.legend(
            loc="upper right",
            facecolor=self.card_color,
            edgecolor=self.grid_color,
            fontsize=8,
            framealpha=0.85,
        )
        for text in legend.get_texts():
            text.set_color(self.text_color)

    def _create_sliders_and_controls(self) -> None:
        """Create interactive sliders on the right panel for each joint."""
        self.sliders: List[Slider] = []
        panel_left = 0.71
        panel_width = 0.22

        slider_count = max(self.num_joints, 1)
        # Allocate vertical space for sliders with room above each track for its label
        top = 0.86
        bottom = 0.20
        available_height = top - bottom
        spacing = available_height / slider_count
        slider_height = min(spacing * 0.35, 0.028)

        # Panel header label
        self.fig.text(
            panel_left, 0.91,
            "Joint Parameters",
            color=self.text_color,
            fontsize=12,
            fontweight="bold",
        )

        slider_color = "#38bdf8" if self.dark_mode else "#0284c7"
        track_color = "#334155" if self.dark_mode else "#e2e8f0"

        for i, p in enumerate(self.dh_params):
            y_pos = top - (i + 1) * spacing
            ax_slider = self.fig.add_axes([panel_left, y_pos, panel_width, slider_height])
            ax_slider.set_facecolor(track_color)

            if p.joint_type == "prismatic":
                label = p.name if p.name else f"Joint {i+1} (d{i+1})"
                valfmt = "%0.2f m"
            else:
                label = p.name if p.name else f"Joint {i+1} (θ{i+1})"
                valfmt = "%0.1f°"

            ax_slider.set_title(label, loc="left", fontsize=9, color=self.text_color, pad=4)

            s = Slider(
                ax=ax_slider,
                label="",
                valmin=p.min_val,
                valmax=p.max_val,
                valinit=self.initial_values[i],
                valfmt=valfmt,
                color=slider_color,
            )
            s.valtext.set_color(self.text_color)
            s.valtext.set_fontsize(9)
            s.on_changed(self.on_slider_change)
            self.sliders.append(s)

        # Control Buttons at bottom of right panel
        btn_y = 0.10
        btn_w = panel_width * 0.46
        btn_h = 0.04

        # Reset button
        ax_reset = self.fig.add_axes([panel_left, btn_y, btn_w, btn_h])
        ax_reset.set_facecolor(track_color)
        self.btn_reset = Button(
            ax_reset,
            "Reset",
            color=track_color,
            hovercolor=self.button_hover_color,
        )
        self.btn_reset.label.set_color(self.text_color)
        self.btn_reset.label.set_fontsize(9)
        self.btn_reset.on_clicked(self.reset)

        # Toggle Frames button
        ax_frames = self.fig.add_axes([panel_left + btn_w + 0.02, btn_y, btn_w, btn_h])
        ax_frames.set_facecolor(track_color)
        self.btn_frames = Button(
            ax_frames,
            "Frames: ON",
            color=track_color,
            hovercolor=self.button_hover_color,
        )
        self.btn_frames.label.set_color(self.text_color)
        self.btn_frames.label.set_fontsize(9)
        self.btn_frames.on_clicked(self.toggle_frames)

    def on_slider_change(self, _val: Any) -> None:
        """Callback invoked when any slider is moved."""
        self.update_pose()

    def get_current_joint_values(self) -> List[float]:
        """Extract the current numeric values from all sliders."""
        return [s.val for s in self.sliders]

    def update_pose(self) -> None:
        """Recalculate forward kinematics and update 3D plot lines."""
        joint_vals = self.get_current_joint_values() if self.sliders else self.initial_values
        self.current_result: KinematicsResult = forward_kinematics(
            self.dh_params,
            joint_values=joint_vals,
            degrees=True,
        )

        xs = [p[0] for p in self.current_result.positions]
        ys = [p[1] for p in self.current_result.positions]
        zs = [p[2] for p in self.current_result.positions]

        # Update robot link and joints line
        self.link_line.set_data(xs, ys)
        self.link_line.set_3d_properties(zs)

        # Update end-effector marker
        if xs:
            self.ee_marker.set_data([xs[-1]], [ys[-1]])
            self.ee_marker.set_3d_properties([zs[-1]])

        # Update coordinate frames
        scale = self.frame_scale
        for i, frame in enumerate(self.current_result.frames):
            if i >= len(self.frame_lines_x):
                break
            ox, oy, oz = frame.origin

            if self.show_frames:
                # X axis line (Red)
                self.frame_lines_x[i].set_data([ox, ox + scale * frame.x_axis[0]], [oy, oy + scale * frame.x_axis[1]])
                self.frame_lines_x[i].set_3d_properties([oz, oz + scale * frame.x_axis[2]])
                # Y axis line (Green)
                self.frame_lines_y[i].set_data([ox, ox + scale * frame.y_axis[0]], [oy, oy + scale * frame.y_axis[1]])
                self.frame_lines_y[i].set_3d_properties([oz, oz + scale * frame.y_axis[2]])
                # Z axis line (Blue)
                self.frame_lines_z[i].set_data([ox, ox + scale * frame.z_axis[0]], [oy, oy + scale * frame.z_axis[1]])
                self.frame_lines_z[i].set_3d_properties([oz, oz + scale * frame.z_axis[2]])
            else:
                self.frame_lines_x[i].set_data([], [])
                self.frame_lines_x[i].set_3d_properties([])
                self.frame_lines_y[i].set_data([], [])
                self.frame_lines_y[i].set_3d_properties([])
                self.frame_lines_z[i].set_data([], [])
                self.frame_lines_z[i].set_3d_properties([])

        # Update info readout text
        ee = self.current_result.end_effector_pos
        dist = math.hypot(*ee)
        info = (
            f"End-Effector: X={ee[0]:+0.3f} m | Y={ee[1]:+0.3f} m | Z={ee[2]:+0.3f} m\n"
            f"Reach Dist:   {dist:0.3f} m  | DOF: {self.num_joints}"
        )
        self.info_text.set_text(info)

        # Trigger redraw
        if hasattr(self.fig.canvas, "draw_idle"):
            self.fig.canvas.draw_idle()

    def reset(self, _event: Any) -> None:
        """Reset all sliders to their initial configuration."""
        # Suppress per-slider callbacks so kinematics and canvas redraw once.
        for s in self.sliders:
            prev = s.eventson
            s.eventson = False
            try:
                s.reset()
            finally:
                s.eventson = prev
        self.update_pose()

    def toggle_frames(self, _event: Any) -> None:
        """Toggle visibility of joint coordinate frames."""
        self.show_frames = not self.show_frames
        if hasattr(self, "btn_frames"):
            self.btn_frames.label.set_text("Frames: ON" if self.show_frames else "Frames: OFF")
        self.update_pose()

    def show(self, block: bool = True) -> None:
        """Display the interactive visualizer window."""
        plt.show(block=block)


def visualize_robot(
    dh_params: Sequence[Union[DHParam, dict, Sequence[float]]],
    title: str = "Robot Arm DH Visualizer",
    block: bool = True,
) -> RobotVisualizer:
    """Convenience function to create and show the robot arm visualizer.

    Args:
        dh_params: List of DHParam objects, dicts, or tuples.
        title: Window and plot title.
        block: If True, blocks execution until window is closed.

    Returns:
        RobotVisualizer instance.
    """
    viz = RobotVisualizer(dh_params, title=title)
    viz.show(block=block)
    return viz
