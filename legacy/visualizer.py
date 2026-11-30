"""
Interactive 3D Visualizer for Denavit-Hartenberg (DH) Robot Arms.

Provides an interactive 3D Matplotlib window with real-time joint sliders,
in-window preset switching, DH dog-leg link rendering, XY ground shadow,
end-effector trail, camera quick-views, and RGB coordinate frames.
"""

from collections import deque
import math
from typing import Any, Deque, Dict, List, Optional, Sequence, Tuple, Union

import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.widgets import Button, Slider

from dh_kinematics import DHParam, KinematicsResult, forward_kinematics, matrix_to_rpy
from presets import get_preset, get_preset_description, list_presets

CAMERA_VIEWS: List[Tuple[str, float, float]] = [
    ("Iso", 25.0, 45.0),
    ("Top", 90.0, -90.0),
    ("Front", 0.0, 0.0),
    ("Side", 0.0, 90.0),
]


class RobotVisualizer:
    """Interactive 3D visualizer for serial robotic manipulators specified by DH parameters."""

    def __init__(
        self,
        dh_params: Sequence[Union[DHParam, dict, Sequence[float]]],
        title: str = "Robot Arm DH Visualizer",
        frame_scale: Optional[float] = None,
        dark_mode: bool = True,
        preset_name: Optional[str] = None,
    ):
        self.dark_mode = dark_mode
        self._explicit_frame_scale = frame_scale

        # Feature toggles
        self.show_frames = True
        self.show_trail = True
        self.dog_leg_mode = True
        self.trail_points: Deque[Tuple[float, float, float]] = deque(maxlen=200)

        # Dynamic artist & widget registries (rebuilt when switching presets)
        self.sliders: List[Slider] = []
        self.slider_axes: List[Any] = []
        self.d_offset_lines: List[Line2D] = []
        self.a_link_lines: List[Line2D] = []
        self.frame_lines_x: List[Line2D] = []
        self.frame_lines_y: List[Line2D] = []
        self.frame_lines_z: List[Line2D] = []
        self.preset_buttons: Dict[str, Button] = {}
        self.camera_buttons: List[Button] = []

        self._configure_robot_params(dh_params, title=title, preset_name=preset_name)

        self._setup_figure()
        self._setup_axes()
        self._create_static_elements()
        self._create_dynamic_arm_artists()
        self._configure_axes_bounds()
        self._create_controls()

        self.update_pose()

    def _configure_robot_params(
        self,
        dh_params: Sequence[Union[DHParam, dict, Sequence[float]]],
        title: str,
        preset_name: Optional[str],
    ) -> None:
        """Store DH parameters and compute viewport reach/frame scale."""
        self.dh_params = [DHParam.from_item(p) for p in dh_params]
        self.title = title
        self.active_preset = preset_name
        self.num_joints = len(self.dh_params)
        self.initial_values = [
            p.d if p.joint_type == "prismatic" else p.theta
            for p in self.dh_params
        ]
        total_length = sum(abs(p.a) + abs(p.d) for p in self.dh_params)
        self.reach = max(total_length, 0.5)
        self.frame_scale = (
            self._explicit_frame_scale
            if self._explicit_frame_scale is not None
            else max(self.reach * 0.12, 0.1)
        )

    def _setup_figure(self) -> None:
        """Initialize figure with window size and color palette."""
        self.fig = plt.figure(figsize=(13, 8.5))
        if hasattr(self.fig.canvas, "manager") and self.fig.canvas.manager:
            self.fig.canvas.manager.set_window_title(self.title)

        if self.dark_mode:
            self.bg_color = "#12151e"
            self.card_color = "#1a1f2c"
            self.text_color = "#f1f5f9"
            self.muted_color = "#64748b"
            self.grid_color = "#334155"
            self.track_color = "#334155"
            self.button_hover_color = "#475569"
            self.accent_color = "#38bdf8"
            self.link_color = "#38bdf8"
            self.offset_color = "#94a3b8"
            self.joint_color = "#f59e0b"
            self.prismatic_color = "#a855f7"
            self.base_color = "#94a3b8"
            self.trail_color = "#22d3ee"
        else:
            self.bg_color = "#ffffff"
            self.card_color = "#f8fafc"
            self.text_color = "#0f172a"
            self.muted_color = "#94a3b8"
            self.grid_color = "#cbd5e1"
            self.track_color = "#e2e8f0"
            self.button_hover_color = "#cbd5e1"
            self.accent_color = "#0284c7"
            self.link_color = "#0284c7"
            self.offset_color = "#64748b"
            self.joint_color = "#d97706"
            self.prismatic_color = "#9333ea"
            self.base_color = "#475569"
            self.trail_color = "#0891b2"

        self.fig.patch.set_facecolor(self.bg_color)

    def _setup_axes(self) -> None:
        """Create the main 3D viewport axes and HUD overlays."""
        self.ax = self.fig.add_axes([0.04, 0.11, 0.62, 0.82], projection="3d")
        self.ax.set_facecolor(self.bg_color)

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
        self.ax.view_init(elev=25.0, azim=45.0)

        self.title_text = self.ax.text2D(
            0.02, 0.96,
            self.title,
            transform=self.ax.transAxes,
            color=self.text_color,
            fontsize=13,
            fontweight="bold",
        )
        self.info_text = self.ax.text2D(
            0.02, 0.86,
            "",
            transform=self.ax.transAxes,
            color=self.accent_color,
            fontsize=9.5,
            fontfamily="monospace",
        )

    def _create_static_elements(self) -> None:
        """Create persistent 3D artists (ground plane, shadows, trail, markers)."""
        # Ground reference ring & crosshairs at Z = 0
        self.ground_ring, = self.ax.plot(
            [], [], [],
            color=self.grid_color,
            linestyle="--",
            linewidth=1.0,
            alpha=0.55,
        )
        self.ground_cross_x, = self.ax.plot(
            [], [], [],
            color=self.grid_color,
            linestyle=":",
            linewidth=0.9,
            alpha=0.5,
        )
        self.ground_cross_y, = self.ax.plot(
            [], [], [],
            color=self.grid_color,
            linestyle=":",
            linewidth=0.9,
            alpha=0.5,
        )

        # XY ground shadow & vertical end-effector drop line
        self.shadow_line, = self.ax.plot(
            [], [], [],
            color=self.muted_color,
            linewidth=2.5,
            alpha=0.28,
        )
        self.drop_line, = self.ax.plot(
            [], [], [],
            color=self.muted_color,
            linestyle="--",
            linewidth=1.1,
            alpha=0.45,
        )

        # End-effector trajectory trail
        self.trail_line, = self.ax.plot(
            [], [], [],
            color=self.trail_color,
            linewidth=1.8,
            alpha=0.75,
            label="EE Trail",
        )

        # Base origin marker
        self.base_marker, = self.ax.plot(
            [0], [0], [0],
            marker="s",
            markersize=11,
            color=self.base_color,
            alpha=0.85,
            label="Base Origin",
        )

        # Direct-mode link chord (hidden when dog_leg_mode is True)
        self.direct_link_line, = self.ax.plot(
            [], [], [],
            color=self.link_color,
            linewidth=4.0,
        )

        # Joint markers split by joint type
        self.revolute_markers, = self.ax.plot(
            [], [], [],
            linestyle="None",
            marker="o",
            markersize=8,
            markerfacecolor=self.joint_color,
            markeredgecolor=self.text_color,
            markeredgewidth=1.2,
            label="Revolute Joint",
        )
        self.prismatic_markers, = self.ax.plot(
            [], [], [],
            linestyle="None",
            marker="D",
            markersize=8,
            markerfacecolor=self.prismatic_color,
            markeredgecolor=self.text_color,
            markeredgewidth=1.2,
            label="Prismatic Joint",
        )

        # End-effector marker
        self.ee_marker, = self.ax.plot(
            [], [], [],
            linestyle="None",
            marker="*",
            markersize=14,
            color="#ef4444",
            label="End Effector",
        )

        # Tip labels for the end-effector RGB frame
        self.ee_axis_labels = [
            self.ax.text(0, 0, 0, "X", color="#ef4444", fontsize=8, fontweight="bold"),
            self.ax.text(0, 0, 0, "Y", color="#22c55e", fontsize=8, fontweight="bold"),
            self.ax.text(0, 0, 0, "Z", color="#3b82f6", fontsize=8, fontweight="bold"),
        ]

        legend = self.ax.legend(
            loc="upper right",
            facecolor=self.card_color,
            edgecolor=self.grid_color,
            fontsize=8,
            framealpha=0.85,
        )
        for text in legend.get_texts():
            text.set_color(self.text_color)

    def _clear_dynamic_arm_artists(self) -> None:
        """Remove per-link and per-frame Line3D objects before rebuilding."""
        for artist_list in (
            self.d_offset_lines,
            self.a_link_lines,
            self.frame_lines_x,
            self.frame_lines_y,
            self.frame_lines_z,
        ):
            for line in artist_list:
                line.remove()
            artist_list.clear()

    def _create_dynamic_arm_artists(self) -> None:
        """Create per-link DH dog-leg lines and per-frame RGB triad lines."""
        self._clear_dynamic_arm_artists()

        for p in self.dh_params:
            if p.joint_type == "prismatic":
                d_line, = self.ax.plot(
                    [], [], [],
                    color=self.prismatic_color,
                    linewidth=3.2,
                    linestyle="-",
                )
            else:
                d_line, = self.ax.plot(
                    [], [], [],
                    color=self.offset_color,
                    linewidth=2.6,
                    linestyle="--",
                )
            a_line, = self.ax.plot(
                [], [], [],
                color=self.link_color,
                linewidth=4.0,
                linestyle="-",
            )
            self.d_offset_lines.append(d_line)
            self.a_link_lines.append(a_line)

        for _ in range(self.num_joints + 1):
            lx, = self.ax.plot([], [], [], color="#ef4444", linewidth=2.0, marker=".", markersize=4, markevery=[1])
            ly, = self.ax.plot([], [], [], color="#22c55e", linewidth=2.0, marker=".", markersize=4, markevery=[1])
            lz, = self.ax.plot([], [], [], color="#3b82f6", linewidth=2.0, marker=".", markersize=4, markevery=[1])
            self.frame_lines_x.append(lx)
            self.frame_lines_y.append(ly)
            self.frame_lines_z.append(lz)

    def _configure_axes_bounds(self) -> None:
        """Set 3D bounds, aspect ratio, and ground reference ring from current reach."""
        limit = self.reach * 1.15
        z_min = -limit * 0.6
        z_max = limit * 1.1
        self.ax.set_xlim(-limit, limit)
        self.ax.set_ylim(-limit, limit)
        self.ax.set_zlim(z_min, z_max)
        self.ax.set_box_aspect([2.0 * limit, 2.0 * limit, z_max - z_min])

        angles = [2.0 * math.pi * k / 64 for k in range(65)]
        ring_x = [self.reach * math.cos(a) for a in angles]
        ring_y = [self.reach * math.sin(a) for a in angles]
        ring_z = [0.0] * len(angles)
        self.ground_ring.set_data(ring_x, ring_y)
        self.ground_ring.set_3d_properties(ring_z)

        self.ground_cross_x.set_data([-limit, limit], [0.0, 0.0])
        self.ground_cross_x.set_3d_properties([0.0, 0.0])
        self.ground_cross_y.set_data([0.0, 0.0], [-limit, limit])
        self.ground_cross_y.set_3d_properties([0.0, 0.0])

    def _create_controls(self) -> None:
        """Build preset switcher, joint sliders, action buttons, and camera buttons."""
        self._build_preset_buttons()
        self._build_sliders()
        self._build_action_buttons()
        self._build_camera_buttons()

    def _build_preset_buttons(self) -> None:
        """Create a 2x3 grid of in-window robot preset buttons."""
        panel_left = 0.70
        panel_width = 0.25

        self.fig.text(
            panel_left, 0.925,
            "Robot Preset",
            color=self.text_color,
            fontsize=11,
            fontweight="bold",
        )

        presets = list_presets()
        cols = 2
        gap_x = 0.01
        gap_y = 0.008
        btn_w = (panel_width - gap_x * (cols - 1)) / cols
        btn_h = 0.036
        top_y = 0.875

        for idx, name in enumerate(presets):
            row = idx // cols
            col = idx % cols
            bx = panel_left + col * (btn_w + gap_x)
            by = top_y - row * (btn_h + gap_y)
            ax_btn = self.fig.add_axes([bx, by, btn_w, btn_h])
            btn = Button(
                ax_btn,
                name,
                color=self.track_color,
                hovercolor=self.button_hover_color,
            )
            btn.label.set_fontsize(8.5)
            btn.on_clicked(lambda _ev, preset=name: self.load_preset(preset))
            self.preset_buttons[name] = btn

        self._refresh_preset_button_styles()

    def _refresh_preset_button_styles(self) -> None:
        """Highlight the currently active preset button."""
        for name, btn in self.preset_buttons.items():
            is_active = name == self.active_preset
            bg = self.accent_color if is_active else self.track_color
            fg = "#0f172a" if (is_active and self.dark_mode) else (
                "#ffffff" if is_active else self.text_color
            )
            btn.color = bg
            btn.ax.set_facecolor(bg)
            btn.label.set_color(fg)
            btn.label.set_fontweight("bold" if is_active else "normal")

    def _clear_sliders(self) -> None:
        """Remove existing slider axes when switching robots."""
        for ax_s in self.slider_axes:
            ax_s.remove()
        self.slider_axes.clear()
        self.sliders.clear()

    def _build_sliders(self) -> None:
        """Create one labeled slider per joint in the middle-right panel."""
        self._clear_sliders()

        panel_left = 0.70
        panel_width = 0.25

        if not hasattr(self, "sliders_header"):
            self.sliders_header = self.fig.text(
                panel_left, 0.71,
                "Joint Parameters",
                color=self.text_color,
                fontsize=11,
                fontweight="bold",
            )

        slider_count = max(self.num_joints, 1)
        top = 0.685
        bottom = 0.165
        spacing = (top - bottom) / slider_count
        slider_height = min(spacing * 0.34, 0.024)

        for i, p in enumerate(self.dh_params):
            y_pos = top - (i + 1) * spacing
            ax_slider = self.fig.add_axes([panel_left, y_pos, panel_width, slider_height])
            ax_slider.set_facecolor(self.track_color)

            if p.joint_type == "prismatic":
                label = p.name if p.name else f"Joint {i + 1} (d{i + 1})"
                valfmt = "%0.2f m"
                s_color = self.prismatic_color
            else:
                label = p.name if p.name else f"Joint {i + 1} (θ{i + 1})"
                valfmt = "%0.1f°"
                s_color = self.accent_color

            ax_slider.set_title(label, loc="left", fontsize=8.5, color=self.text_color, pad=3)

            s = Slider(
                ax=ax_slider,
                label="",
                valmin=p.min_val,
                valmax=p.max_val,
                valinit=self.initial_values[i],
                valfmt=valfmt,
                color=s_color,
            )
            s.valtext.set_color(self.text_color)
            s.valtext.set_fontsize(8.5)
            s.on_changed(self.on_slider_change)
            self.sliders.append(s)
            self.slider_axes.append(ax_slider)

    def _make_action_button(
        self,
        rect: List[float],
        label: str,
        callback: Any,
    ) -> Button:
        """Create a consistently styled control button."""
        ax_btn = self.fig.add_axes(rect)
        ax_btn.set_facecolor(self.track_color)
        btn = Button(
            ax_btn,
            label,
            color=self.track_color,
            hovercolor=self.button_hover_color,
        )
        btn.label.set_color(self.text_color)
        btn.label.set_fontsize(8.5)
        btn.on_clicked(callback)
        return btn

    def _build_action_buttons(self) -> None:
        """Create Reset, Frames, Trail, and DH-View buttons at bottom-right."""
        panel_left = 0.70
        panel_width = 0.25
        gap = 0.012
        btn_w = (panel_width - gap) / 2.0
        btn_h = 0.038

        row1_y = 0.095
        row2_y = 0.042

        self.btn_reset = self._make_action_button(
            [panel_left, row1_y, btn_w, btn_h],
            "Reset",
            self.reset,
        )
        self.btn_frames = self._make_action_button(
            [panel_left + btn_w + gap, row1_y, btn_w, btn_h],
            "Frames: ON",
            self.toggle_frames,
        )
        self.btn_trail = self._make_action_button(
            [panel_left, row2_y, btn_w, btn_h],
            "Trail: ON",
            self.toggle_trail,
        )
        self.btn_dh_mode = self._make_action_button(
            [panel_left + btn_w + gap, row2_y, btn_w, btn_h],
            "DH: Dog-Leg",
            self.toggle_dog_leg,
        )

    def _build_camera_buttons(self) -> None:
        """Create Iso / Top / Front / Side view buttons below the 3D viewport."""
        start_x = 0.14
        btn_y = 0.035
        btn_w = 0.09
        btn_h = 0.036
        gap = 0.015

        for idx, (label, elev, azim) in enumerate(CAMERA_VIEWS):
            bx = start_x + idx * (btn_w + gap)
            btn = self._make_action_button(
                [bx, btn_y, btn_w, btn_h],
                label,
                lambda _ev, el=elev, az=azim: self.set_view(el, az),
            )
            self.camera_buttons.append(btn)

    def load_preset(self, preset_name: str) -> None:
        """Switch the active robot arm to a built-in preset and rebuild controls."""
        dh_params = get_preset(preset_name)
        title = f"DH Visualizer: {get_preset_description(preset_name)}"
        self._configure_robot_params(dh_params, title=title, preset_name=preset_name)

        self.trail_points.clear()
        self.title_text.set_text(self.title)
        if hasattr(self.fig.canvas, "manager") and self.fig.canvas.manager:
            self.fig.canvas.manager.set_window_title(self.title)

        self._create_dynamic_arm_artists()
        self._configure_axes_bounds()
        self._build_sliders()
        self._refresh_preset_button_styles()
        self.update_pose()

    def set_view(self, elev: float, azim: float) -> None:
        """Snap the 3D camera to a preset elevation and azimuth angle."""
        self.ax.view_init(elev=elev, azim=azim)
        if hasattr(self.fig.canvas, "draw_idle"):
            self.fig.canvas.draw_idle()

    def on_slider_change(self, _val: Any) -> None:
        """Callback invoked when any slider is moved."""
        self.update_pose()

    def get_current_joint_values(self) -> List[float]:
        """Extract the current numeric values from all sliders."""
        return [s.val for s in self.sliders]

    def _update_links(self, result: KinematicsResult) -> None:
        """Render DH dog-leg segments or direct chords plus XY ground shadow."""
        positions = result.positions
        mids = result.intermediate_positions

        if self.dog_leg_mode:
            self.direct_link_line.set_data([], [])
            self.direct_link_line.set_3d_properties([])

            shadow_pts: List[Tuple[float, float, float]] = [positions[0]] if positions else []
            for i in range(len(self.d_offset_lines)):
                p_start = positions[i]
                p_mid = mids[i]
                p_end = positions[i + 1]

                self.d_offset_lines[i].set_data([p_start[0], p_mid[0]], [p_start[1], p_mid[1]])
                self.d_offset_lines[i].set_3d_properties([p_start[2], p_mid[2]])

                self.a_link_lines[i].set_data([p_mid[0], p_end[0]], [p_mid[1], p_end[1]])
                self.a_link_lines[i].set_3d_properties([p_mid[2], p_end[2]])

                shadow_pts.extend([p_mid, p_end])
        else:
            for line in self.d_offset_lines + self.a_link_lines:
                line.set_data([], [])
                line.set_3d_properties([])

            xs = [p[0] for p in positions]
            ys = [p[1] for p in positions]
            zs = [p[2] for p in positions]
            self.direct_link_line.set_data(xs, ys)
            self.direct_link_line.set_3d_properties(zs)
            shadow_pts = list(positions)

        self.shadow_line.set_data(
            [p[0] for p in shadow_pts],
            [p[1] for p in shadow_pts],
        )
        self.shadow_line.set_3d_properties([0.0] * len(shadow_pts))

    def _update_joint_and_ee_markers(self, result: KinematicsResult) -> None:
        """Update revolute/prismatic joint markers, end-effector star, and drop-line."""
        positions = result.positions
        rev_pts: List[Tuple[float, float, float]] = []
        pris_pts: List[Tuple[float, float, float]] = []

        for idx, param in enumerate(self.dh_params):
            pos = positions[idx]
            if param.joint_type == "prismatic":
                pris_pts.append(pos)
            else:
                rev_pts.append(pos)

        self.revolute_markers.set_data([p[0] for p in rev_pts], [p[1] for p in rev_pts])
        self.revolute_markers.set_3d_properties([p[2] for p in rev_pts])

        self.prismatic_markers.set_data([p[0] for p in pris_pts], [p[1] for p in pris_pts])
        self.prismatic_markers.set_3d_properties([p[2] for p in pris_pts])

        if positions:
            ee = positions[-1]
            self.ee_marker.set_data([ee[0]], [ee[1]])
            self.ee_marker.set_3d_properties([ee[2]])
            self.drop_line.set_data([ee[0], ee[0]], [ee[1], ee[1]])
            self.drop_line.set_3d_properties([ee[2], 0.0])

    def _update_trail(self, ee: Tuple[float, float, float]) -> None:
        """Append the current end-effector position and update the trail artist."""
        if self.show_trail:
            if not self.trail_points or math.dist(self.trail_points[-1], ee) > 1e-4:
                self.trail_points.append(ee)
            self.trail_line.set_data(
                [p[0] for p in self.trail_points],
                [p[1] for p in self.trail_points],
            )
            self.trail_line.set_3d_properties([p[2] for p in self.trail_points])
        else:
            self.trail_line.set_data([], [])
            self.trail_line.set_3d_properties([])

    def _update_frames(self, result: KinematicsResult) -> None:
        """Update RGB coordinate triad lines and end-effector X/Y/Z tip labels."""
        scale = self.frame_scale
        for i, frame in enumerate(result.frames):
            if i >= len(self.frame_lines_x):
                break
            ox, oy, oz = frame.origin

            if self.show_frames:
                self.frame_lines_x[i].set_data([ox, ox + scale * frame.x_axis[0]], [oy, oy + scale * frame.x_axis[1]])
                self.frame_lines_x[i].set_3d_properties([oz, oz + scale * frame.x_axis[2]])
                self.frame_lines_y[i].set_data([ox, ox + scale * frame.y_axis[0]], [oy, oy + scale * frame.y_axis[1]])
                self.frame_lines_y[i].set_3d_properties([oz, oz + scale * frame.y_axis[2]])
                self.frame_lines_z[i].set_data([ox, ox + scale * frame.z_axis[0]], [oy, oy + scale * frame.z_axis[1]])
                self.frame_lines_z[i].set_3d_properties([oz, oz + scale * frame.z_axis[2]])
            else:
                self.frame_lines_x[i].set_data([], [])
                self.frame_lines_x[i].set_3d_properties([])
                self.frame_lines_y[i].set_data([], [])
                self.frame_lines_y[i].set_3d_properties([])
                self.frame_lines_z[i].set_data([], [])
                self.frame_lines_z[i].set_3d_properties([])

        if result.frames:
            ee_frame = result.frames[-1]
            ox, oy, oz = ee_frame.origin
            tip_scale = scale * 1.18
            axes = (ee_frame.x_axis, ee_frame.y_axis, ee_frame.z_axis)
            for label_artist, axis_vec in zip(self.ee_axis_labels, axes):
                label_artist.set_visible(self.show_frames)
                if self.show_frames:
                    label_artist.set_position_3d((
                        ox + tip_scale * axis_vec[0],
                        oy + tip_scale * axis_vec[1],
                        oz + tip_scale * axis_vec[2],
                    ))

    def update_pose(self) -> None:
        """Recalculate forward kinematics and update all 3D visual elements."""
        joint_vals = self.get_current_joint_values() if self.sliders else self.initial_values
        self.current_result: KinematicsResult = forward_kinematics(
            self.dh_params,
            joint_values=joint_vals,
            degrees=True,
        )

        self._update_links(self.current_result)
        self._update_joint_and_ee_markers(self.current_result)
        self._update_trail(self.current_result.end_effector_pos)
        self._update_frames(self.current_result)

        ee = self.current_result.end_effector_pos
        roll, pitch, yaw = matrix_to_rpy(self.current_result.transforms[-1], degrees=True)
        dist = math.hypot(*ee)
        info = (
            f"End-Effector: X={ee[0]:+0.3f} m | Y={ee[1]:+0.3f} m | Z={ee[2]:+0.3f} m\n"
            f"Orientation:  R={roll:+0.1f}° | P={pitch:+0.1f}° | Y={yaw:+0.1f}°\n"
            f"Reach Dist:   {dist:0.3f} m  | DOF: {self.num_joints}"
        )
        self.info_text.set_text(info)

        if hasattr(self.fig.canvas, "draw_idle"):
            self.fig.canvas.draw_idle()

    def reset(self, _event: Any) -> None:
        """Reset all sliders to initial values and clear the end-effector trail."""
        self.trail_points.clear()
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

    def toggle_trail(self, _event: Any) -> None:
        """Toggle visibility and recording of the end-effector trajectory trail."""
        self.show_trail = not self.show_trail
        if not self.show_trail:
            self.trail_points.clear()
        if hasattr(self, "btn_trail"):
            self.btn_trail.label.set_text("Trail: ON" if self.show_trail else "Trail: OFF")
        self.update_pose()

    def toggle_dog_leg(self, _event: Any) -> None:
        """Toggle between DH dog-leg (d then a) and direct link chord rendering."""
        self.dog_leg_mode = not self.dog_leg_mode
        if hasattr(self, "btn_dh_mode"):
            self.btn_dh_mode.label.set_text(
                "DH: Dog-Leg" if self.dog_leg_mode else "DH: Direct"
            )
        self.update_pose()

    def show(self, block: bool = True) -> None:
        """Display the interactive visualizer window."""
        plt.show(block=block)


def visualize_robot(
    dh_params: Sequence[Union[DHParam, dict, Sequence[float]]],
    title: str = "Robot Arm DH Visualizer",
    block: bool = True,
    dark_mode: bool = True,
) -> RobotVisualizer:
    """Convenience function to create and show the robot arm visualizer.

    Args:
        dh_params: List of DHParam objects, dicts, or tuples.
        title: Window and plot title.
        block: If True, blocks execution until window is closed.
        dark_mode: If True, uses dark theme; otherwise light theme.

    Returns:
        RobotVisualizer instance.
    """
    viz = RobotVisualizer(dh_params, title=title, dark_mode=dark_mode)
    viz.show(block=block)
    return viz
