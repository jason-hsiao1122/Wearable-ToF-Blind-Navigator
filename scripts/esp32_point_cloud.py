"""View a GY-521-following TF-Luna depth image and use the ESP32 terminal."""

import argparse
import math
import os
import queue
import shutil
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path


FIELDS = (
    "scan_id", "sample_id", "time_us", "time_kind", "theta_deg", "phi_deg",
    "r_m", "x_m", "y_m", "z_m", "strength", "valid", "reason",
)
LABEL_FIELDS = FIELDS + ("surface", "risk")
POINT_COLOR = "#c5e9ff"
SURFACE_COLORS = {
    "ground": "#55c4a9", "wall": "#81aaf2", "ceiling": "#bf9df6", "obstacle": "#ffab6a",
    "unknown": "#929ea8",
    # v3 pipeline labels (arduino/tf/scene_v3.h)
    "drop": "#ff5f6d", "void": "#ff8fa3", "overhead": "#d6c27a",
}
MAP_SURFACES = {
    "u": "unknown", "g": "ground", "w": "wall", "c": "ceiling",
    "b": "obstacle", "o": "overhead", "d": "drop", "v": "void",
}
MAP_SURFACE_IDS = {code: index for index, code in enumerate(MAP_SURFACES)}
SPATIAL_CUES = {"warning": "Obstacle", "urgent": "Urgent obstacle",
                "drop": "Drop", "void": "Possible floor gap"}
CUE_COLOR = "#fff176"
REFRESH_INTERVAL = 1 / 30  # Render in batches independent of the 100 Hz sample stream.
POINTS_PER_SCAN = 1200  # Bound display memory across firmware versions and frame rates.
RETAINED_SCANS = 7  # Keep a full six-pass dual-axis cycle while the next pass arrives.
MAX_LINE_BYTES = 256
MAX_COMMAND_BYTES = 31  # The firmware reserves one byte for the line terminator.
CAMERA_HALF_WIDTH = math.tan(math.radians(35))
CAMERA_HALF_HEIGHT = CAMERA_HALF_WIDTH * 9 / 16
CAMERA_DISTANCE_M = 10
CAMERA_TARGET_X_M = 2.5
CAMERA_AZIMUTH_DEG = 35
CAMERA_ELEVATION_DEG = 30
NEAR_CLIP_M = 0.02
DEPTH_SIZE = (160, 90)
DEPTH_RANGE_M = (0.2, 8.0)
POSE_TIMEOUT_S = 0.5
MAP_VOXEL_M = 0.05
MAP_MAX_VOXELS = 20000
GRID_LINES = (
    [((x, -7, 0), (x, 7, 0)) for x in range(9)]
    + [((0, y, 0), (8, y, 0)) for y in range(-7, 8)]
)
SCAN_LABELS = {
    "foot": "Foot sweep",
    "nod": "Nod scan (v3: tilt nods, pan sweeps)",
    "forward": "Forward sweep",
    "upper": "Upper sweep",
    "sweep_fixed": "Continuous sweep, fixed tilt",
    "rosette": "Rosette petal",
    "foot_fixed": "Foot sweep, fixed tilt",
    "rosette_fixed": "Rosette azimuth, fixed tilt",
}


class CaptureCancelled(Exception):
    pass


def camera_basis(yaw_deg, pitch_deg, roll_deg):
    # BodyPose uses Rz(yaw) Ry(-pitch) Rx(roll); columns are forward, left and up.
    yaw, pitch, roll = map(math.radians, (yaw_deg, pitch_deg, roll_deg))
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    return (
        (cy * cp, -sy * cr - cy * sp * sr, sy * sr - cy * sp * cr),
        (sy * cp, cy * cr - sy * sp * sr, -cy * sr - sy * sp * cr),
        (sp, cp * sr, cp * cr),
    )


def depth_coordinates(depth, left, up):
    return (0.5 - left / (depth * 2 * CAMERA_HALF_WIDTH),
            0.5 - up / (depth * 2 * CAMERA_HALF_HEIGHT))


def render_depth(np, points, position, basis, surfaces=()):
    width, height = DEPTH_SIZE
    depth_image = np.full((height, width), np.inf)
    surface_image = np.zeros((height, width), dtype=int)
    if len(points):
        camera = (points - position) @ basis
        in_range = (camera[:, 0] >= DEPTH_RANGE_M[0]) & (camera[:, 0] <= DEPTH_RANGE_M[1])
        depth, left, up = camera[in_range].T
        x, y = depth_coordinates(depth, left, up)
        visible = (x >= 0) & (x < 1) & (y >= 0) & (y < 1)
        col = (x[visible] * width).astype(int)
        row = (y[visible] * height).astype(int)
        # Draw a small footprint for each sample and keep the nearest sample at overlaps.
        hits = []
        for dy, dx in ((0, 0), (0, 1), (0, -1), (1, 0), (-1, 0)):
            fits = (row + dy >= 0) & (row + dy < height) & (col + dx >= 0) & (col + dx < width)
            hits.append(((row[fits] + dy) * width + col[fits] + dx, np.flatnonzero(fits)))
        pixels = np.concatenate([pixel for pixel, _ in hits])
        samples = np.concatenate([sample for _, sample in hits])
        # Sort by pixel, nearest depth, then newest sample for an equal-depth tie.
        order = np.lexsort((-samples, depth[visible][samples], pixels))
        _, first = np.unique(pixels[order], return_index=True)
        winners = order[first]
        depth_image.flat[pixels[winners]] = depth[visible][samples[winners]]
        if len(surfaces):
            surface_image.flat[pixels[winners]] = np.asarray(surfaces)[in_range][visible][samples[winners]]
    unknown = ~np.isfinite(depth_image)
    depth_image[unknown] = 0
    return np.ma.array(depth_image, mask=unknown), surface_image


class LiveDepthView:
    def __init__(self, pyplot, source):
        import numpy as np
        from matplotlib.colors import LinearSegmentedColormap, to_rgb
        from matplotlib.lines import Line2D

        self.np = np
        self.source = source
        self.figure, (self.depth_axis, self.map_axis) = pyplot.subplots(
            1, 2, figsize=(12, 5.8), gridspec_kw={"width_ratios": (2.2, 1)}, facecolor="#111924"
        )
        self.figure.subplots_adjust(left=0.045, right=0.96, top=0.84, bottom=0.22, wspace=0.18)
        self.figure.suptitle("TF-Luna  /  GY-521", color="#e9f1fa", fontsize=17)
        self.depth_axis.set_title("Gimbal view", color="#e9f1fa")
        self.depth_axis.set_axis_off()
        depth_colors = LinearSegmentedColormap.from_list("depth_gray", ["#f8f8f8", "#303030"])
        depth_colors.set_bad("#0a1019")
        self.empty_depth, _ = render_depth(np, (), (), ())
        self.image = self.depth_axis.imshow(
            self.empty_depth, cmap=depth_colors, interpolation="nearest",
            vmin=DEPTH_RANGE_M[0], vmax=DEPTH_RANGE_M[1],
        )
        self.empty_overlay = np.zeros((*DEPTH_SIZE[::-1], 4))
        self.overlay = self.depth_axis.imshow(self.empty_overlay, interpolation="nearest")
        self.depth_axis.set_autoscale_on(False)
        legend_colors = ["#c6c6c6" if surface == "unknown" else SURFACE_COLORS[surface]
                         for surface in MAP_SURFACES.values()]
        self.surface_palette = np.array([to_rgb(color) for color in legend_colors])
        names = ["Unclassified", "Floor", "Wall", "Ceiling", "Obstacle", "Overhead", "Drop", "Void"]
        legend = [Line2D([], [], color=color, marker="s", linestyle="none", label=name)
                  for color, name in zip(legend_colors, names)]
        self.figure.legend(handles=legend, loc="upper center", bbox_to_anchor=(0.5, 0.922),
                           ncol=len(legend), frameon=False, labelcolor="#cdd9e6", fontsize=9)
        colorbar = self.figure.colorbar(
            self.image, ax=self.depth_axis, orientation="horizontal", fraction=0.08, pad=0.06,
            ticks=[0.2, 2, 4, 6, 8], label="Forward depth (m)",
        )
        colorbar.ax.tick_params(colors="#cdd9e6")
        colorbar.ax.xaxis.label.set_color("#cdd9e6")
        self.map_axis.set(title="Overhead map", xlabel="Right (m)", ylabel="Forward (m)")
        self.map_axis.set_facecolor("#0a1019")
        self.map_axis.set_aspect("equal", adjustable="box")
        self.map_axis.set_navigate(False)
        self.map_axis.grid(color="#354254", alpha=0.65)
        self.map_axis.tick_params(colors="#cdd9e6")
        for artist in (self.map_axis.title, self.map_axis.xaxis.label, self.map_axis.yaxis.label):
            artist.set_color("#cdd9e6")
        self.map_points = self.map_axis.scatter([], [], s=7, linewidths=0)
        self.trail_line, = self.map_axis.plot([], [], color="#eead55", alpha=0.7)
        self.gimbal, = self.map_axis.plot([], [], "-o", markevery=[0], color="#ffc470")
        cue_style = dict(marker="o", linestyle="none", markerfacecolor="none",
                         markeredgecolor=CUE_COLOR, markeredgewidth=2, markersize=13, zorder=5)
        self.depth_cue, = self.depth_axis.plot([], [], **cue_style)
        self.map_cue, = self.map_axis.plot([], [], **cue_style)
        self.pose_status = self.figure.text(0.045, 0.12, "", color="#e9f1fa")
        self.link_status = self.figure.text(0.045, 0.075, source, color="#cdd9e6")
        self.cue_status = self.figure.text(0.045, 0.035, "", color=CUE_COLOR)
        self.figure.canvas.mpl_connect("close_event", self.window_closed)
        self.points = {}
        self.trail = deque(maxlen=600)
        self.pose = None
        self.cue_type = ""
        self.cue_target = None
        self.pose_received = -math.inf
        self.pose_stale = False
        self.map_center = (0, 0)
        self.closed = False
        self.dirty = True
        self.next_refresh = 0

    def window_closed(self, _event):
        self.closed = True

    def enable_commands(self, commands):
        from matplotlib.widgets import TextBox

        self.figure.subplots_adjust(bottom=0.29)
        self.pose_status.set_y(0.19)
        self.link_status.set_y(0.145)
        self.cue_status.set_y(0.105)
        axis = self.figure.add_axes((0.19, 0.027, 0.46, 0.052))
        self.command_box = TextBox(axis, "ESP32 command  ", color="#e4edf5")
        self.command_box.label.set_color("#e9f1fa")
        self.command_status = self.figure.text(0.67, 0.053, "Press Enter to send", color="#cdd9e6", va="center")

        def send(event):
            # TextBox.on_submit also fires when clicking away from the input.
            if event.key not in ("enter", "return") or not self.command_box.capturekeystrokes:
                return
            command = self.command_box.text.strip()
            if not command:
                return
            if len(command) > MAX_COMMAND_BYTES or not all(" " <= c <= "~" for c in command):
                self.command_status.set_text(f"Use 1–{MAX_COMMAND_BYTES} ASCII characters")
            else:
                try:
                    commands.put_nowait(command.encode("ascii") + b"\n")
                except queue.Full:
                    self.command_status.set_text("Command queue full. Try again.")
                else:
                    self.command_box.set_val("")
                    self.command_status.set_text(f"Queued: {command}")
            self.figure.canvas.draw_idle()

        self.figure.canvas.mpl_connect("key_press_event", send)

    def reset_reference(self):
        self.points.clear()
        self.trail.clear()
        self.pose = None
        self.cue_type = ""
        self.cue_target = None
        self.map_center = (0, 0)
        self.dirty = True

    def set_status(self, message):
        self.link_status.set_text(f"{self.source}  |  {message}")
        self.dirty = True

    def ingest(self, fields):
        kind = fields[0]
        if kind in ("RESET", "ZERO", "READY") or fields[:2] == ["MAP", "off"]:
            self.reset_reference()
        elif kind == "P" and len(fields) >= 8:
            if fields[11:12] == ["imu"]:
                self.pose = None
                self.dirty = True
                return
            try:
                pose = tuple(map(float, fields[2:8]))
            except ValueError:
                return
            if not all(map(math.isfinite, pose)):
                self.pose = None
                self.dirty = True
                return
            self.pose = pose
            self.pose_received = time.monotonic()
            self.cue_type = fields[10] if len(fields) > 10 else ""
            self.cue_target = None
            if self.cue_type in SPATIAL_CUES and len(fields) in (20, 24):
                try:
                    target = tuple(map(float, fields[17:20]))
                except ValueError:
                    pass
                else:
                    if all(map(math.isfinite, target[:2])):
                        self.cue_target = target
            xy = pose[:2]
            if not self.trail or math.dist(xy, self.trail[-1]) >= 0.03:
                self.trail.append(xy)
            self.dirty = True
        elif kind == "M" and len(fields) == 6:
            try:
                point = tuple(map(float, fields[2:5]))
            except ValueError:
                return
            if all(map(math.isfinite, point)):
                voxel = tuple(math.floor(value / MAP_VOXEL_M) for value in point)
                self.points.pop(voxel, None)
                self.points[voxel] = (*point, MAP_SURFACE_IDS.get(fields[5], 0))
                if len(self.points) > MAP_MAX_VOXELS:
                    del self.points[next(iter(self.points))]
                self.dirty = True

    def draw_cue(self, position, basis):
        self.depth_cue.set_data([], [])
        self.map_cue.set_data([], [])
        label = SPATIAL_CUES.get(self.cue_type)
        if position is None or not self.cue_type:
            return ""
        if label is None:
            return f"Audio cue: {self.cue_type.capitalize()}"
        if self.cue_target is None:
            return f"Audio cue: {label}  |  Target coordinates unavailable"

        x, y, z = self.cue_target
        self.map_cue.set_data([-y], [x])
        if not math.isfinite(z):
            return f"Audio cue: {label}  |  Height unavailable"
        depth, left, up = (self.np.asarray(self.cue_target) - position) @ basis
        if DEPTH_RANGE_M[0] <= depth <= DEPTH_RANGE_M[1]:
            u, v = depth_coordinates(depth, left, up)
            if 0 <= u < 1 and 0 <= v < 1:
                width, height = DEPTH_SIZE
                self.depth_cue.set_data([u * width - 0.5], [v * height - 0.5])
                return f"Audio cue: {label}"
        return f"Audio cue: {label}  |  Outside depth view"

    def refresh(self, now):
        np = self.np
        samples = np.asarray(list(self.points.values())).reshape(-1, 4)
        points = samples[:, :3]
        classes = samples[:, 3].astype(int)
        if self.trail:
            tx, ty = np.asarray(self.trail).T
            self.trail_line.set_data(-ty, tx)
        else:
            self.trail_line.set_data([], [])

        self.pose_stale = self.pose is not None and now - self.pose_received > POSE_TIMEOUT_S
        if self.pose is None or self.pose_stale:
            cue_message = self.draw_cue(None, None)
            self.image.set_data(self.empty_depth)
            self.overlay.set_data(self.empty_overlay)
            self.gimbal.set_data([], [])
            message = ("Waiting for a valid pose and floor lock" if self.pose is None
                       else "Pose stream timed out")
            center_x, center_y = self.trail[-1] if self.trail else (0, 0)
        else:
            x, y, z, yaw, pitch, roll = self.pose
            center_x, center_y = x, y
            basis = np.asarray(camera_basis(yaw, pitch, roll))
            cue_message = self.draw_cue((x, y, z), basis)
            depth, surfaces = render_depth(np, points, (x, y, z), basis, classes)
            self.image.set_data(depth)
            known = surfaces > 0
            overlay = self.empty_overlay.copy()
            brightness = self.image.cmap(self.image.norm(depth))[known, :1]
            overlay[known, :3] = self.surface_palette[surfaces[known]] * brightness
            overlay[known, 3] = 1
            self.overlay.set_data(overlay)
            self.gimbal.set_data([-y, -(y + 0.8 * basis[1, 0])], [x, x + 0.8 * basis[0, 0]])
            message = (f"Estimated XYZ  {x:+.2f}, {y:+.2f}, {z:.2f} m    |    "
                       f"Yaw {yaw:+.1f}°    Pitch {pitch:+.1f}°    Roll {roll:+.1f}°")
            if not len(points):
                message += "    |    Waiting for scan points"
        map_x, map_y = self.map_center
        if abs(center_y - map_y) > 3 or not map_x - 1 <= center_x <= map_x + 5:
            self.map_center = map_x, map_y = center_x, center_y
        xlim, ylim = (-map_y - 4, -map_y + 4), (map_x - 2, map_x + 6)
        map_right, map_forward = -points[:, 1], points[:, 0]
        visible = ((xlim[0] <= map_right) & (map_right <= xlim[1])
                   & (ylim[0] <= map_forward) & (map_forward <= ylim[1]))
        self.map_points.set_offsets(np.column_stack((map_right[visible], map_forward[visible])))
        self.map_points.set_facecolors(self.surface_palette[classes[visible]])
        self.map_axis.set(xlim=xlim, ylim=ylim)
        self.pose_status.set_text(message)
        self.cue_status.set_text(cue_message)
        self.figure.canvas.draw_idle()
        self.dirty = False

    def pump(self):
        self.figure.canvas.flush_events()
        if self.closed:
            raise CaptureCancelled
        now = time.monotonic()
        pose_expired = (self.pose is not None and not self.pose_stale
                        and now - self.pose_received > POSE_TIMEOUT_S)
        if now >= self.next_refresh and (self.dirty or pose_expired):
            self.refresh(now)
            self.next_refresh = now + REFRESH_INTERVAL


def perspective_camera(zoom, azimuth_deg, elevation_deg):
    azimuth, elevation = map(math.radians, (azimuth_deg, elevation_deg))
    cos_az, sin_az = math.cos(azimuth), math.sin(azimuth)
    cos_el, sin_el = math.cos(elevation), math.sin(elevation)

    def project(point):
        x, y, z = point
        x -= CAMERA_TARGET_X_M
        forward = x * cos_az + y * sin_az
        depth = CAMERA_DISTANCE_M + forward * cos_el - z * sin_el
        if depth <= NEAR_CLIP_M:
            return None
        scale = zoom / depth
        right = (x * sin_az - y * cos_az) * scale
        up = (forward * sin_el + z * cos_el) * scale
        return depth, right, up

    return project


class LivePointCloud:
    def __init__(self, pyplot, labels=False):
        from matplotlib.collections import LineCollection

        self.figure = pyplot.figure(figsize=(10, 7), facecolor="#111924")
        self.figure.subplots_adjust(left=0.06, right=0.94, bottom=0.17, top=0.87)
        self.figure.suptitle("TF-Luna | 3D point cloud", color="#e9f1fa")
        self.axis = self.figure.add_subplot(facecolor="#0a1019")
        self.axis.set(xlim=(-CAMERA_HALF_WIDTH, CAMERA_HALF_WIDTH),
                      ylim=(-CAMERA_HALF_HEIGHT, CAMERA_HALF_HEIGHT), xticks=[], yticks=[])
        self.axis.set_aspect("equal", adjustable="box")
        self.axis.set_navigate(False)
        self.grid = LineCollection([], colors="#354254", linewidths=0.65, zorder=1)
        self.axis.add_collection(self.grid)
        self.origin, = self.axis.plot([], [], marker="+", color="#f4bd76", markersize=11, zorder=2)
        self.scatter = self.axis.scatter([], [], color=POINT_COLOR, linewidths=0, zorder=3)
        self.plane_status = None
        if labels:
            for index, (name, color) in enumerate(SURFACE_COLORS.items()):
                self.figure.text(0.06 + 0.12 * index, 0.91, f"● {name.title()}", color=color)
            self.plane_status = self.figure.text(0.06, 0.945, "", color="#a8b7c8")
            self.set_planes("unknown", "unknown")
        self.view_status = self.axis.set_title("", color="#cdd9e6")
        self.rate_status = self.figure.text(0.06, 0.135, "Waiting for TF-Luna frames", color="#e9f1fa")
        self.status = self.figure.text(0.06, 0.095, "Opening the serial port...", color="#cdd9e6")
        self.figure.text(0.06, 0.055, "1 m grid at sensor height (z = 0)   ·   + marks the sensor",
                         color="#a8b7c8")
        self.figure.text(0.06, 0.025, "Left-drag to rotate   ·   Scroll to zoom   ·   Home to reset view",
                         color="#a8b7c8")
        self.dynamic_artists = (self.grid, self.origin, self.scatter, self.view_status,
                                self.rate_status, self.status)
        if self.plane_status is not None:
            self.dynamic_artists += (self.plane_status,)
        self.background = None
        if self.figure.canvas.supports_blit:
            for artist in self.dynamic_artists:
                artist.set_animated(True)
            self.figure.canvas.mpl_connect("draw_event", self.cache_background)
        self.figure.canvas.mpl_connect("close_event", self.window_closed)
        for event_name in ("scroll_event", "key_press_event", "button_press_event",
                           "button_release_event", "motion_notify_event"):
            self.figure.canvas.mpl_connect(event_name, self.move_camera)
        self.azimuth_deg = CAMERA_AZIMUTH_DEG
        self.elevation_deg = CAMERA_ELEVATION_DEG
        self.zoom = 1
        self.drag_start = None
        self.camera_changed = True
        self.scan_id = None
        self.recent_scans = deque(maxlen=RETAINED_SCANS)
        self.dirty = True
        self.next_refresh = 0
        self.rate_since = time.monotonic()
        self.received_frames = 0
        self.valid_points = 0
        self.closed = False

    def window_closed(self, _event):
        self.closed = True

    def set_status(self, message):
        self.status.set_text(message)
        self.dirty = True

    def set_planes(self, ground_z, ceiling_z):
        if self.plane_status is not None:
            ground = "pending" if ground_z == "unknown" else f"z = {ground_z} m"
            ceiling = "pending" if ceiling_z == "unknown" else f"z = {ceiling_z} m"
            self.plane_status.set_text(f"Ground {ground}   ·   Ceiling {ceiling}")
            self.dirty = True

    def move_camera(self, event):
        if event.name == "button_press_event" and event.button == 1 and event.inaxes == self.axis:
            self.drag_start = event.x, event.y
            return
        if event.name == "button_release_event" and event.button == 1:
            self.drag_start = None
            return
        if event.name == "motion_notify_event" and self.drag_start is not None:
            start_x, start_y = self.drag_start
            self.azimuth_deg = (self.azimuth_deg + (event.x - start_x) * 0.35 + 180) % 360 - 180
            self.elevation_deg = max(-85, min(85, self.elevation_deg - (event.y - start_y) * 0.35))
            self.drag_start = event.x, event.y
        elif event.name == "scroll_event" and event.inaxes == self.axis:
            self.zoom = max(0.45, min(5, self.zoom * 1.15 ** event.step))
        elif event.name == "key_press_event" and event.key == "home":
            self.azimuth_deg = CAMERA_AZIMUTH_DEG
            self.elevation_deg = CAMERA_ELEVATION_DEG
            self.zoom = 1
        else:
            return
        self.camera_changed = True
        self.dirty = True

    def reset_reference(self):
        self.set_planes("unknown", "unknown")
        self.scan_id = None
        self.recent_scans.clear()
        self.dirty = True

    def begin_scan(self, scan_id):
        if self.scan_id == scan_id:
            return False
        self.scan_id = scan_id
        self.recent_scans.append(deque(maxlen=POINTS_PER_SCAN))
        self.dirty = True
        return True

    def add_point(self, row):
        try:
            x, y, z, distance = (float(row[name]) for name in ("x_m", "y_m", "z_m", "r_m"))
        except ValueError:
            return False
        if not all(math.isfinite(value) for value in (x, y, z, distance)):
            return False
        color = SURFACE_COLORS.get(row.get("surface"))
        self.recent_scans[-1].append((x, y, z, color) if color else (x, y, z))
        self.valid_points += 1
        self.dirty = True
        return True

    def cache_background(self, event):
        # A full draw after resizing refreshes the background and renders the live artists once.
        self.background = event.canvas.copy_from_bbox(self.figure.bbox)
        for artist in self.dynamic_artists:
            self.figure.draw_artist(artist)

    def refresh(self):
        project = perspective_camera(self.zoom, self.azimuth_deg, self.elevation_deg)
        if self.camera_changed:
            # All grid endpoints stay in front of the camera at the fixed orbit radius.
            self.grid.set_segments([[project(start)[1:], project(end)[1:]] for start, end in GRID_LINES])
            _, right, up = project((0, 0, 0))
            self.origin.set_data([right], [up])
            self.camera_changed = False

        points = []
        for scan in self.recent_scans:
            for point in scan:
                projected = project(point[:3])
                if projected is not None:
                    depth, right, up = projected
                    if abs(right) <= CAMERA_HALF_WIDTH and abs(up) <= CAMERA_HALF_HEIGHT:
                        color = point[3] if len(point) == 4 else POINT_COLOR
                        points.append((depth, right, up, color))
        points.sort(reverse=True)
        self.scatter.set_visible(bool(points))
        if points:
            depths, right, up, colors = zip(*points)
            self.scatter.set_offsets(list(zip(right, up)))
            self.scatter.set_facecolors(colors[0] if len(set(colors)) == 1 else list(colors))
            self.scatter.set_sizes([max(3, min(32, 9 * (self.zoom * CAMERA_DISTANCE_M / depth) ** 2))
                                    for depth in depths])
        retained = sum(map(len, self.recent_scans))
        self.view_status.set_text(f"{len(points)} / {retained} points in view  |  Zoom {self.zoom:.1f}×")
        canvas = self.figure.canvas
        if self.background is None:
            canvas.draw_idle()
        else:
            canvas.restore_region(self.background)
            for artist in self.dynamic_artists:
                self.figure.draw_artist(artist)
            canvas.blit(self.figure.bbox)
        self.dirty = False

    def pump(self):
        self.figure.canvas.flush_events()
        if self.closed:
            raise CaptureCancelled
        now = time.monotonic()
        elapsed = now - self.rate_since
        if elapsed >= 1:
            self.rate_status.set_text(f"{self.received_frames / elapsed:.0f} frames/s received"
                                      f"   ·   {self.valid_points / elapsed:.0f} valid points/s")
            self.received_frames = self.valid_points = 0
            self.rate_since = now
            self.dirty = True
        if self.dirty and now >= self.next_refresh:
            self.next_refresh = now + REFRESH_INTERVAL
            self.refresh()


def read_terminal(lines, commands):
    for line in lines:
        command = line.strip()
        if not command:
            continue
        if len(command) > MAX_COMMAND_BYTES or not all(32 <= byte <= 126 for byte in command):
            print(f"Command must contain 1–{MAX_COMMAND_BYTES} printable ASCII characters.", file=sys.stderr)
            continue
        commands.put(command + b"\n")


def receive_lines(port, view, commands=None):
    pending = b""
    discarding = False
    while True:
        view.pump()
        if commands is not None:
            try:
                command = commands.get_nowait()
            except queue.Empty:
                pass
            else:
                port.write(command)
        chunk = port.read(min(max(port.in_waiting, 1), 4096))
        if not chunk:
            continue
        lines = (pending + chunk).split(b"\n")
        pending = lines.pop()
        for line in lines:
            if not discarding and 0 < len(line) <= MAX_LINE_BYTES:
                yield line.decode("ascii", errors="replace").strip().split(",")
            discarding = False
        discarding = discarding or len(pending) > MAX_LINE_BYTES
        if discarding:
            pending = b""


def capture(args, serial, view, commands=None):
    with serial.Serial(args.port, 115200, timeout=0.01, write_timeout=0.25) as port:
        if args.labels:
            port.write(b"labels on\n")
        view.set_status(f"{args.port} connected. Enter commands in the terminal.")
        received = 0
        valid = 0
        for fields in receive_lines(port, view, commands):
            if fields[0] != "POINT":
                print(",".join(fields), flush=True)
            if fields[0] in ("ZERO", "READY"):
                view.reset_reference()
                if args.labels and fields[0] == "READY":
                    port.write(b"labels on\n")
            elif fields[0] == "PLANES" and len(fields) == 3:
                view.set_planes(fields[1], fields[2])
            elif fields[0] == "BEGIN" and len(fields) in (3, 4):
                if view.begin_scan(fields[1]):
                    received = valid = 0
                label = SCAN_LABELS.get(fields[2], f"theta = {fields[2]}°")
                if len(fields) == 4:
                    label += f" (theta = {fields[3]}°)"
                view.set_status(f"Receiving scan {fields[1]}  |  {label}")
            elif fields[0] == "POINT" and len(fields) in (len(FIELDS) + 1, len(LABEL_FIELDS) + 1):
                row = dict(zip(LABEL_FIELDS, fields[1:]))
                if view.begin_scan(row["scan_id"]):
                    received = valid = 0
                    view.set_status(f"Receiving scan {row['scan_id']}  |  theta = {row['theta_deg']}°")
                received += 1
                if row["time_kind"] == "rx":
                    view.received_frames += 1
                if row["valid"] == "1" and view.add_point(row):
                    valid += 1
            elif fields[0] == "END" and len(fields) == 3 and fields[1] == view.scan_id:
                status = f"Scan {fields[1]} complete  |  {received}/{fields[2]} received  |  {valid} valid"
                view.set_status(status)
            elif fields[0] == "DONE":
                view.set_status("Scan complete. Waiting for the ESP32.")
            elif fields[0] == "STOPPED":
                view.set_planes("unknown", "unknown")
                view.set_status("Scan stopped. Waiting for the ESP32.")
            elif fields[0] == "ERROR":
                view.set_status(f"ESP32: {', '.join(fields[1:])}")


def capture_depth(args, serial, view, commands):
    with serial.Serial(args.port, 115200, timeout=0.01, write_timeout=0.25) as port:
        port.write(b"map on\n")
        view.set_status("Align forward, then send zero and auto")
        try:
            for fields in receive_lines(port, view, commands):
                view.ingest(fields)
                if fields[0] in ("M", "P", "W", "Q", "WEND"):
                    continue
                print(",".join(fields), flush=True)
                if fields[0] in ("PONG", "ZERO", "BEGIN", "HOME", "STOPPED", "ERROR"):
                    view.command_status.set_text(",".join(fields))
                    view.figure.canvas.draw_idle()
                if fields[0] == "READY":
                    port.write(b"map on\n")
                elif fields[:2] == ["ERROR", "unknown_command"] and view.pose is None:
                    view.set_status("Check that arduino/tf v3 supports map on")
                elif fields[0] in ("ERROR", "CUE", "FLOOR", "STOPPED", "MAP", "IMU"):
                    view.set_status(" · ".join(fields[:3]))
        except (CaptureCancelled, KeyboardInterrupt):
            port.write(b"map off\n")
            raise


def simulate_depth(view):
    node = shutil.which("node")
    if node is None:
        raise RuntimeError("Install Node.js to use --sim.")
    script = Path(__file__).with_name("demo_sim_stream.js")
    incoming = queue.Queue(maxsize=4096)

    def read_simulation(stream):
        for line in stream:
            incoming.put(line.strip().split(","))
        incoming.put(None)

    with subprocess.Popen([node, str(script), "l_turn"], stdout=subprocess.PIPE,
                          text=True, encoding="utf-8") as process:
        try:
            threading.Thread(target=read_simulation, args=(process.stdout,), daemon=True).start()
            while True:
                view.pump()
                try:
                    fields = incoming.get(timeout=0.01)
                except queue.Empty:
                    continue
                if fields is None:
                    raise RuntimeError("Simulation stream ended.")
                view.ingest(fields)
                if fields[0] == "RESET":
                    view.set_status(fields[1])
        finally:
            process.terminate()


def live(args):
    try:
        from matplotlib import pyplot as plt
        if args.port:
            import serial
    except ImportError as exc:
        raise RuntimeError("Install dependencies with: python -m pip install pyserial matplotlib") from exc

    local = args.local or args.labels
    source = "Simulation" if args.sim else args.port
    commands = queue.Queue(maxsize=32)
    with plt.rc_context({"toolbar": "None"}):
        view = LivePointCloud(plt, labels=args.labels) if local else LiveDepthView(plt, source)
        if args.port and not local:
            view.enable_commands(commands)
    try:
        if view.figure.canvas.manager is None or view.figure.canvas.required_interactive_framework is None:
            raise RuntimeError("Matplotlib needs a desktop GUI backend. Run this from Windows PowerShell.")
        view.figure.canvas.manager.set_window_title("TF-Luna | Point cloud" if local else "TF-Luna | Gimbal view")
        plt.show(block=False)
        view.pump()
        try:
            if args.sim:
                simulate_depth(view)
                return
            if sys.stdin is not None:
                try:
                    # An unbuffered console reader can stay blocked when the plot closes.
                    terminal = os.fdopen(os.dup(sys.stdin.fileno()), "rb", buffering=0)
                except (OSError, ValueError):
                    print("Terminal input unavailable.", file=sys.stderr)
                else:
                    threading.Thread(target=read_terminal, args=(terminal, commands), daemon=True).start()
            capture_view = capture if local else capture_depth
            capture_view(args, serial, view, commands)
        except CaptureCancelled:
            pass
    finally:
        plt.close(view.figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--port", help="Bluetooth outgoing COM port, or USB COM port")
    source.add_argument("--sim", action="store_true", help="Simulate a corridor turn with Node.js")
    parser.add_argument("--local", action="store_true", help="Use the original sensor-local POINT viewer")
    parser.add_argument("--labels", action="store_true", help="Use the local viewer with ESP32 surface labels")
    args = parser.parse_args()
    if args.sim and (args.local or args.labels):
        parser.error("--sim uses the GY-521 map viewer.")

    try:
        live(args)
    except (CaptureCancelled, KeyboardInterrupt):
        print("Viewer closed.", file=sys.stderr)
        return 130
    except (OSError, RuntimeError, ValueError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
