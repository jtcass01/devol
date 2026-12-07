#!/usr/bin/env python3

import math
import os
import signal
from datetime import datetime
from typing import Callable, List, Optional
from threading import Lock, Thread
from numpy import array, asarray, ndarray, int8 as np_int8, full, cos, sin, uint8 as np_uint8
import cv2
from zlib import crc32
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.gridspec import GridSpec
from matplotlib.patches import Polygon
from dataclasses import dataclass
from message_filters import ApproximateTimeSynchronizer, Subscriber

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor, ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

# ROS 2 Messages
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseArray
from visualization_msgs.msg import MarkerArray

from devol_localization.utils import odom_to_planar, pose_to_planar


__author__ = 'Jacob Taylor Cassady'
__email__ = 'jcassad1@jh.edu'


@dataclass
class BodyBox:
    """Axis-aligned box of the robot body in base_footprint (z = 0 on the ground)."""

    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_min: float
    z_max: float


# Clearpath A200 + stowed UR5e + Robotiq gripper, from TF at spawn in Gazebo
DEFAULT_BODY = [
    BodyBox(-0.495, 0.495, -0.335, 0.335, 0.05, 0.45),  # chassis, wheels, top plate
    BodyBox(-0.10, 0.10, -0.30, 0.30, 0.45, 0.82),  # 300 mm sensor arch + VLP-16
    BodyBox(0.08, 0.35, -0.10, 0.42, 0.45, 1.55),  # stowed UR5e + Robotiq, offset to +y
]


# Apply JHU Theme Styles to Matplotlib
plt.rcParams['figure.facecolor'] = '#F4F4F4'
plt.rcParams['axes.facecolor'] = '#FFFFFF'
plt.rcParams['axes.edgecolor'] = '#002D72'  # JHU Heritage Blue
plt.rcParams['text.color'] = '#000000'
plt.rcParams['font.family'] = 'sans-serif'
plt.rcParams['font.sans-serif'] = ['Helvetica', 'Arial', 'DejaVu Sans']
plt.rcParams['axes.labelcolor'] = '#002D72'
plt.rcParams['axes.titlecolor'] = '#002D72'
plt.rcParams['xtick.color'] = '#002D72'
plt.rcParams['ytick.color'] = '#002D72'


class ErrorTracker:
    """Tracks position and yaw errors, calculating RMSE and integral error over time."""

    def __init__(self, name: str, color: str):
        self.name = name
        self.color = color

        self.count = 0
        self.times = []
        self.err_pos = []
        self.rmse_pos = []
        self.err_yaw = []
        self.rmse_yaw = []

        self.sum_sq_pos = 0.0
        self.sum_sq_yaw = 0.0
        self.integral_pos = 0.0
        self.integral_yaw = 0.0
        self.last_time = None

    def update(self, sim_time: float, pose: tuple, gt_pose: tuple):
        if pose is None or gt_pose is None:
            return

        x, y, yaw = pose
        gt_x, gt_y, gt_yaw = gt_pose

        # Calculate Euclidean position error
        dx = x - gt_x
        dy = y - gt_y
        e_pos = math.sqrt(dx * dx + dy * dy)

        # Calculate shortest path yaw error normalized to [-pi, pi]
        dyaw = yaw - gt_yaw
        dyaw = math.atan2(math.sin(dyaw), math.cos(dyaw))
        e_yaw = abs(dyaw)

        # Update numerical integration (rectangular rule)
        if self.last_time is not None:
            dt = sim_time - self.last_time
            if dt > 0:
                self.integral_pos += e_pos * dt
                self.integral_yaw += e_yaw * dt

        self.last_time = sim_time

        # Update sum of squares for RMSE
        self.sum_sq_pos += e_pos * e_pos
        self.sum_sq_yaw += e_yaw * e_yaw
        self.count += 1

        # Store historical arrays for plotting
        self.times.append(sim_time)
        self.err_pos.append(e_pos)
        self.err_yaw.append(e_yaw)
        self.rmse_pos.append(math.sqrt(self.sum_sq_pos / self.count))
        self.rmse_yaw.append(math.sqrt(self.sum_sq_yaw / self.count))


class VideoRecorder:
    def __init__(
        self,
        path: str,
        clock_fn: Callable[[], float],
        start_time_fn: Callable[[], Optional[float]],
        speed: float,
        fps: float,
        axes=None,
        fourcc: str = 'mp4v',
        logger=None,
    ):
        self.path = path
        self.clock_fn = clock_fn
        self.start_time_fn = start_time_fn
        self.fps = fps
        self.frame_dt = speed / fps  # sim seconds between video frames
        self.axes = axes  # None -> whole figure
        self.fourcc = fourcc
        self.logger = logger

        self.fig = None
        self.next_frame_t = None
        self.crop = None  # (row0, row1, col0, col1) in the Agg buffer, fixed at first frame
        self.size = None  # (width, height) of every video frame
        self.writer = None
        self.closed = False
        self.frames_written = 0

    def attach(self, fig):
        self.fig = fig
        fig.canvas.mpl_connect('draw_event', self._on_draw)
        fig.canvas.mpl_connect('close_event', lambda _evt: self.close())

    def _compute_crop(self, height_px: int, width_px: int):
        if self.axes is None:
            r0, r1, c0, c1 = 0, height_px, 0, width_px
        else:
            # Display coords have the origin bottom-left; the Agg buffer has it top-left.
            bb = self.axes.get_tightbbox(self.fig.canvas.get_renderer())
            c0 = max(0, int(math.floor(bb.x0)))
            c1 = min(width_px, int(math.ceil(bb.x1)))
            r0 = max(0, height_px - int(math.ceil(bb.y1)))
            r1 = min(height_px, height_px - int(math.floor(bb.y0)))
        # Many codecs and players need even frame sizes.
        r1 -= (r1 - r0) % 2
        c1 -= (c1 - c0) % 2
        self.crop = (r0, r1, c0, c1)
        self.size = (c1 - c0, r1 - r0)

    def _grab(self) -> ndarray:
        buf = asarray(self.fig.canvas.buffer_rgba())  # (H, W, 4) RGBA
        if self.writer is None:
            self._compute_crop(buf.shape[0], buf.shape[1])
            self.writer = cv2.VideoWriter(
                self.path, cv2.VideoWriter_fourcc(*self.fourcc), self.fps, self.size
            )
            if not self.writer.isOpened():
                raise RuntimeError(f'Could not open video file {self.path}')
            if self.logger:
                self.logger.info(
                    f'Recording {self.size[0]}x{self.size[1]} video to {self.path} '
                    f'({self.frame_dt * self.fps:.1f}x, {self.fps:.0f} fps)'
                )
        r0, r1, c0, c1 = self.crop
        frame = cv2.cvtColor(buf[r0:r1, c0:c1], cv2.COLOR_RGBA2BGR)
        if (frame.shape[1], frame.shape[0]) != self.size:  # window was resized
            frame = cv2.resize(frame, self.size)
        return frame

    def _on_draw(self, _event):
        if self.closed:
            return
        if self.next_frame_t is None:
            start = self.start_time_fn()
            if start is None:
                return  # nothing to record yet
            self.next_frame_t = start
        t = self.clock_fn()
        if t < self.next_frame_t:
            return  # this redraw falls between two video frames
        frame = self._grab()
        while self.next_frame_t <= t:
            self.writer.write(frame)
            self.frames_written += 1
            self.next_frame_t += self.frame_dt

    def close(self):
        """Finish the file. Safe to call more than once; an unclosed .mp4 will not play."""
        if self.closed:
            return
        self.closed = True
        if self.writer is not None:
            self.writer.release()
            if self.logger:
                self.logger.info(
                    f'Saved {self.frames_written} frames '
                    f'({self.frames_written / self.fps:.1f} s) to {self.path}'
                )


class LocalizationVisNode(Node):
    def __init__(self):
        super().__init__('localization_combined_vis_node')

        self.declare_parameter('rate_hz', 5.0)
        self.rate_hz = self.get_parameter('rate_hz').value

        self.declare_parameter('record_video', False)
        self.declare_parameter('video_path', '')  # '' -> localization_<timestamp>.mp4 in cwd
        self.declare_parameter('video_speed', 10.0)  # sim seconds per video second
        self.declare_parameter('video_fps', 30.0)
        self.declare_parameter('video_region', 'map')  # 'map' | 'figure'
        self.record_video = bool(self.get_parameter('record_video').value)
        self.video_speed = float(self.get_parameter('video_speed').value)
        self.video_fps = float(self.get_parameter('video_fps').value)
        self.video_region = str(self.get_parameter('video_region').value)
        video_path = str(self.get_parameter('video_path').value)
        if not video_path:
            video_path = f'localization_{datetime.now():%Y%m%d_%H%M%S}.mp4'
        self.video_path = os.path.abspath(os.path.expanduser(video_path))
        if self.video_speed <= 0.0 or self.video_fps <= 0.0:
            raise ValueError('video_speed and video_fps must be positive')
        if self.video_region not in ('map', 'figure'):
            raise ValueError("video_region must be 'map' or 'figure'")
        self.path_found_time = None  # raw sim time (s) of the first non-empty RRT path

        # State Variables
        self.data_lock = Lock()  # Protects data arrays across threads
        self.map_grid = None
        self.map_extent = None  # [xmin, xmax, ymin, ymax] in meters
        self.map_updated = False
        self.last_map_crc = None

        self.recording_started = False
        self.t0 = None  # Start time for x-axis zeroing

        self.gt_pose = None
        self.ekf_pose = None
        self.pf_pose = None
        self.pf_particles = None
        self.pf_num_particles = 0
        self.dr_pose = None

        self.rrt_path = None  # ndarray (N, 2) of x, y
        self.goals = []  # list of (name, x, y, yaw)
        self.goals_updated = False

        # Initialize Trackers with JHU Theme Colors
        # EKF: Heritage Blue, PF: Spirit Blue, DR: Black
        self.ekf = ErrorTracker('EKF', '#002D72')
        self.pf = ErrorTracker('PF', '#68ACE5')
        self.dr = ErrorTracker('DR', '#000000')
        self.trackers = [self.ekf, self.pf, self.dr]

        # Subscribers
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            OccupancyGrid, '/devol_drive/localization/projected_map', self.map_callback, map_qos
        )
        self.gt_sub: Subscriber = Subscriber(self, Odometry, '/devol_drive/ground_truth/odom')
        self.ekf_sub: Subscriber = Subscriber(
            self, PoseWithCovarianceStamped, '/devol_drive/ekf_pose'
        )
        self.pf_sub: Subscriber = Subscriber(
            self, PoseWithCovarianceStamped, '/devol_drive/pf_pose'
        )
        self.pf_cloud_sub: Subscriber = Subscriber(self, PoseArray, '/devol_drive/pf_pose_cloud')
        self.dr_sub: Subscriber = Subscriber(
            self, PoseWithCovarianceStamped, '/devol_drive/dr_pose'
        )
        self.create_subscription(Path, '/devol_drive/rrt_path', self.rrt_path_callback, 10)
        self.create_subscription(
            MarkerArray, '/devol_drive/goal_points', self.goal_points_callback, 10
        )

        # Synchronize Subs
        self.ts = ApproximateTimeSynchronizer(
            [
                self.gt_sub,
                self.ekf_sub,
                self.pf_sub,
                self.pf_cloud_sub,
                self.dr_sub,
            ],
            queue_size=50,
            slop=0.5,
        )
        self.ts.registerCallback(self.sync_callback)

        # Plotting objects (assigned in main)
        self.fig = None
        self.ax_map = None
        self.axs = None
        self.lines = {}

        # Artist References for Map
        self.map_img = None
        self.pf_scatter = None
        self.gt_artists = None
        self.ekf_artists = None
        self.pf_artists = None
        self.dr_artists = None
        self.rrt_line = None
        self.goal_points = None
        self.goal_headings = []
        self.goal_labels = []

        self.get_logger().info(f'Combined Visualization Node Started at {self.rate_hz} Hz')

    def get_sim_time(self):
        """Returns time in seconds. Initializes t0 on first call."""
        t = self.get_clock().now().nanoseconds / 1e9
        if self.t0 is None:
            self.t0 = t
        return t - self.t0

    @property
    def all_algorithms_ready(self):
        return (
            self.gt_pose is not None
            and self.ekf_pose is not None
            and self.pf_pose is not None
            and self.dr_pose is not None
        )

    def is_map_new(self, msg: OccupancyGrid) -> bool:
        """Computes a CRC32 hash of the map data.
        Returns True if the map is new/changed, False if it is identical."""
        current_crc = crc32(bytes(msg.data))

        if self.last_map_crc == current_crc:
            return False

        self.last_map_crc = current_crc
        return True

    def sync_callback(
        self,
        gt_msg: Odometry,
        ekf_msg: PoseWithCovarianceStamped,
        pf_msg: PoseWithCovarianceStamped,
        pf_cloud_msg: PoseArray,
        dr_msg: PoseWithCovarianceStamped,
    ):
        """This callback ONLY triggers when a matched set of timestamps arrives."""
        with self.data_lock:
            self.gt_pose = odom_to_planar(gt_msg)
            self.ekf_pose = pose_to_planar(ekf_msg)
            self.pf_particles = array([pose_to_planar(p) for p in pf_cloud_msg.poses])
            self.pf_num_particles = len(pf_cloud_msg.poses)
            self.pf_pose = pose_to_planar(pf_msg)
            self.dr_pose = pose_to_planar(dr_msg)

            if not self.recording_started and self.all_algorithms_ready:
                self.t0 = self.get_clock().now().nanoseconds / 1e9
                self.recording_started = True

            if self.recording_started:
                sim_time = self.get_sim_time()

                # Update trackers
                self.ekf.update(sim_time, self.ekf_pose, self.gt_pose)
                self.pf.update(sim_time, self.pf_pose, self.gt_pose)
                self.dr.update(sim_time, self.dr_pose, self.gt_pose)

    def map_callback(self, msg: OccupancyGrid):
        if not self.is_map_new(msg):
            return

        # Convert to visual grayscale
        grid: ndarray = array(msg.data, dtype=np_int8).reshape((msg.info.height, msg.info.width))
        vis_map: ndarray = full(grid.shape, 200, dtype=np_uint8)  # Unknown = Gray
        vis_map[grid == 0] = 255  # Free = White
        vis_map[grid > 50] = 0  # Obstacle = Black

        # Calculate physical boundaries of the map in meters
        xmin: float = msg.info.origin.position.x
        ymin: float = msg.info.origin.position.y
        xmax: float = xmin + (msg.info.width * msg.info.resolution)
        ymax: float = ymin + (msg.info.height * msg.info.resolution)

        with self.data_lock:
            self.map_grid = vis_map
            self.map_extent: List[float] = [xmin, xmax, ymin, ymax]
            self.map_updated = True

    def rrt_path_callback(self, msg: Path):
        pts = array([[p.pose.position.x, p.pose.position.y] for p in msg.poses])
        with self.data_lock:
            self.rrt_path = pts if len(pts) > 0 else None
            if self.rrt_path is not None and self.path_found_time is None:
                self.path_found_time = self.get_clock().now().nanoseconds / 1e9
                self.get_logger().info(f'First path found at sim t={self.path_found_time:.2f} s')

    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def goal_points_callback(self, msg: MarkerArray):
        goals = []
        for m in msg.markers:
            q = m.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            goals.append((m.text, m.pose.position.x, m.pose.position.y, yaw))
        goals.sort(key=lambda g: g[0])  # Goal 1, Goal 2, Goal 3

        with self.data_lock:
            if goals != self.goals:
                self.goals = goals
                self.goals_updated = True

    def init_map_artists(self, ax_map):
        self.ax_map = ax_map
        self.ax_map.set_title('Live Localization')
        self.ax_map.set_xlabel('Meters (X)')
        self.ax_map.set_ylabel('Meters (Y)')

        # Image for the map (start with empty grid)
        self.map_img = self.ax_map.imshow([[0]], cmap='gray', origin='lower', vmin=0, vmax=255)

        # Scatter for PF Particles
        (self.pf_scatter,) = self.ax_map.plot(
            [], [], '.', color='gray', markersize=2, alpha=0.5, label='PF Particles'
        )

        # RRT path
        (self.rrt_line,) = self.ax_map.plot(
            [], [], '-', color='#CF4520', linewidth=2, alpha=0.9, zorder=4, label='RRT Path'
        )

        # Goals
        (self.goal_points,) = self.ax_map.plot(
            [],
            [],
            '*',
            color='#FFB81C',
            markersize=16,
            markeredgecolor='black',
            zorder=7,
            label='Goals',
        )

        # Helper to setup a robot tracker
        def _setup_robot(color, label):
            patches = []
            for _ in DEFAULT_BODY:
                poly = Polygon(
                    [[0, 0], [0, 1], [1, 1], [1, 0]],
                    closed=True,
                    facecolor=color,
                    edgecolor='black',
                    alpha=0.6,
                    zorder=5,
                )
                poly.set_visible(False)
                self.ax_map.add_patch(poly)
                patches.append(poly)
            # Heading line
            (line,) = self.ax_map.plot([], [], color='black', linewidth=1.5, zorder=6)
            # Dummy line just for the legend
            self.ax_map.plot([], [], color=color, linewidth=4, alpha=0.6, label=label)
            return (patches, line)

        self.gt_artists = _setup_robot('#4A4A4A', 'Ground Truth')
        self.ekf_artists = _setup_robot('#002D72', 'EKF')
        self.pf_artists = _setup_robot('#68ACE5', 'PF')
        self.dr_artists = _setup_robot('#000000', 'Dead Reckoning')

        self.ax_map.legend(loc='upper right')

    def update_robot(self, pose, artists):
        """Update artist coordinates in place."""
        patches, line = artists
        if pose is None:
            for p in patches:
                p.set_visible(False)
            line.set_visible(False)
            return

        x, y, yaw = pose
        cos_yaw, sin_yaw = cos(yaw), sin(yaw)

        # Update Polygon vertices
        for i, box in enumerate(DEFAULT_BODY):
            corners_local = [
                (box.x_min, box.y_min),
                (box.x_max, box.y_min),
                (box.x_max, box.y_max),
                (box.x_min, box.y_max),
            ]
            corners_global = []
            for lx, ly in corners_local:
                gx = x + lx * cos_yaw - ly * sin_yaw
                gy = y + lx * sin_yaw + ly * cos_yaw
                corners_global.append((gx, gy))

            patches[i].set_xy(corners_global)
            patches[i].set_visible(True)

        # Update Heading Line
        front_x = x + 0.6 * cos_yaw
        front_y = y + 0.6 * sin_yaw
        line.set_data([x, front_x], [y, front_y])
        line.set_visible(True)

    def render(self, frame):
        if not self.recording_started:
            return

        with self.data_lock:
            if self.map_grid is not None and self.map_updated:
                self.map_img.set_data(self.map_grid)
                self.map_img.set_extent(self.map_extent)
                self.ax_map.set_xlim(self.map_extent[0], self.map_extent[1])
                self.ax_map.set_ylim(self.map_extent[2], self.map_extent[3])
                self.map_updated = False

            if self.pf_particles is not None and len(self.pf_particles) > 0:
                self.pf_scatter.set_data(self.pf_particles[:, 0], self.pf_particles[:, 1])

            if self.rrt_path is not None:
                self.rrt_line.set_data(self.rrt_path[:, 0], self.rrt_path[:, 1])

            if self.goals_updated:
                for artist in self.goal_labels + self.goal_headings:
                    artist.remove()
                self.goal_labels, self.goal_headings = [], []

                self.goal_points.set_data([g[1] for g in self.goals], [g[2] for g in self.goals])
                for name, gx, gy, gyaw in self.goals:
                    self.goal_labels.append(
                        self.ax_map.annotate(
                            name,
                            (gx, gy),
                            xytext=(8, 8),
                            textcoords='offset points',
                            fontsize=9,
                            fontweight='bold',
                            color='#002D72',
                            zorder=8,
                        )
                    )
                    # Short line showing the goal yaw (the planner uses require_goal_yaw)
                    (heading,) = self.ax_map.plot(
                        [gx, gx + 0.5 * cos(gyaw)],
                        [gy, gy + 0.5 * sin(gyaw)],
                        color='black',
                        linewidth=1.5,
                        zorder=7,
                    )
                    self.goal_headings.append(heading)
                self.goals_updated = False

            self.update_robot(self.gt_pose, self.gt_artists)
            self.update_robot(self.ekf_pose, self.ekf_artists)
            self.update_robot(self.pf_pose, self.pf_artists)
            self.update_robot(self.dr_pose, self.dr_artists)

            if frame % 5 == 0:
                for i, tracker in enumerate(self.trackers):
                    if tracker.count == 0:
                        continue

                    l_err_p, l_rm_p, l_err_y, l_rm_y = self.lines[tracker.name]

                    # Position Data
                    l_err_p.set_data(tracker.times, tracker.err_pos)
                    l_rm_p.set_data(tracker.times, tracker.rmse_pos)

                    # Yaw Data
                    l_err_y.set_data(tracker.times, tracker.err_yaw)
                    l_rm_y.set_data(tracker.times, tracker.rmse_yaw)

                    # Rescale axes bounds around new data bounds
                    self.axs[i][0].relim()
                    self.axs[i][0].autoscale_view(True, True, True)
                    self.axs[i][1].relim()
                    self.axs[i][1].autoscale_view(True, True, True)

                    # Dynamic titles
                    if tracker.name == 'PF':
                        self.axs[i][0].set_title(
                            f'{tracker.name} Pos Err (m) | Int: {tracker.integral_pos:.2f} | Parts: {self.pf_num_particles}'
                        )
                    else:
                        self.axs[i][0].set_title(
                            f'{tracker.name} Pos Err (m) | Int: {tracker.integral_pos:.2f}'
                        )

                    self.axs[i][1].set_title(
                        f'{tracker.name} Head Err (rad) | Int: {tracker.integral_yaw:.2f}'
                    )


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationVisNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    executor_thread = Thread(target=executor.spin, daemon=True)
    executor_thread.start()

    fig = plt.figure(figsize=(16, 8), dpi=100)
    fig.canvas.manager.set_window_title('Devol Localization Overview')

    # Configured for 3 columns to match the JHU metric layouts
    gs = GridSpec(3, 3, width_ratios=[1.3, 1, 1], figure=fig)
    ax_map = fig.add_subplot(gs[:, 0])
    node.init_map_artists(ax_map)

    # Right Side: 3x2 Grid for Metrics (Pos Err & Yaw Err)
    axs_plots = [
        [fig.add_subplot(gs[0, 1]), fig.add_subplot(gs[0, 2])],
        [fig.add_subplot(gs[1, 1]), fig.add_subplot(gs[1, 2])],
        [fig.add_subplot(gs[2, 1]), fig.add_subplot(gs[2, 2])],
    ]

    for i, tracker in enumerate(node.trackers):
        (l_err_p,) = axs_plots[i][0].plot(
            [], [], color=tracker.color, alpha=0.3, label='Inst Error'
        )
        (l_rm_p,) = axs_plots[i][0].plot([], [], color=tracker.color, linewidth=2, label='RMSE')
        axs_plots[i][0].grid(True, linestyle='--', alpha=0.6)
        axs_plots[i][0].legend(loc='upper left')

        (l_err_y,) = axs_plots[i][1].plot(
            [], [], color=tracker.color, alpha=0.3, label='Inst Error'
        )
        (l_rm_y,) = axs_plots[i][1].plot([], [], color=tracker.color, linewidth=2, label='RMSE')
        axs_plots[i][1].grid(True, linestyle='--', alpha=0.6)
        axs_plots[i][1].legend(loc='upper left')

        node.lines[tracker.name] = (l_err_p, l_rm_p, l_err_y, l_rm_y)

    axs_plots[2][0].set_xlabel('Time (s)')
    axs_plots[2][1].set_xlabel('Time (s)')
    plt.tight_layout(rect=[0, 0, 1, 0.98])
    node.axs = axs_plots

    update_interval_ms = int(1000.0 / max(node.rate_hz, 0.1))
    ani = FuncAnimation(
        fig, node.render, interval=update_interval_ms, blit=False, cache_frame_data=False
    )

    recorder = None
    if node.record_video:
        recorder = VideoRecorder(
            node.video_path,
            clock_fn=node.now_sec,
            start_time_fn=lambda: node.path_found_time,
            speed=node.video_speed,
            fps=node.video_fps,
            axes=ax_map if node.video_region == 'map' else None,
            logger=node.get_logger(),
        )
        recorder.attach(fig)

        # ros2 launch shuts nodes down with SIGINT, then SIGTERM after a timeout. SIGTERM
        # skips `finally`, so finish the file here and close the window so plt.show() returns.
        def on_sigterm(_signum, _frame):
            recorder.close()
            plt.close('all')

        signal.signal(signal.SIGTERM, on_sigterm)

        # If rclpy is shut down (e.g. by SIGINT) while the window stays open, finish the file.
        def check_shutdown():
            if not rclpy.ok():
                recorder.close()

        shutdown_timer = fig.canvas.new_timer(interval=500)
        shutdown_timer.add_callback(check_shutdown)
        shutdown_timer.start()

    try:
        plt.show()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if recorder is not None:
            recorder.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
