"""RViz scene for the synchronized Lab 2 samples."""

from contextlib import contextmanager
from math import cos, sin
from pathlib import Path
from shutil import which
import subprocess

import numpy as np
from geometry_msgs.msg import Point, TransformStamped
from std_msgs.msg import ColorRGBA
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from .model import DT, TRACK_WIDTH
from .simulation import LANDMARKS, LOOP_LANDMARK, RETURN_STEP, SENSOR_PERIOD, SENSOR_RANGE, visible

COLORS = {
    "ground_truth": (0.32, 0.66, 1.0, 1.0),
    "wheel_odometry": (1.0, 0.61, 0.26, 1.0),
    "reference": (0.24, 0.9, 0.65, 1.0),
}
WHITE = (0.95, 0.96, 1.0, 1.0)
ANGLES = np.linspace(0, 2 * np.pi, 49)
CIRCLE = np.array([np.cos(ANGLES), np.sin(ANGLES)])


def point(x, y, z=0.0):
    return Point(x=float(x), y=float(y), z=float(z))


def marker(group, marker_id, kind, color, scale):
    item = Marker(ns=group, id=marker_id, type=kind)
    item.header.frame_id = "map"
    item.pose.orientation.w = 1.0
    item.color = ColorRGBA(r=color[0], g=color[1], b=color[2], a=color[3])
    item.scale.x, item.scale.y, item.scale.z = scale
    return item


def text_marker(group, marker_id, text, position, size):
    item = marker(group, marker_id, Marker.TEXT_VIEW_FACING, WHITE, (0.0, 0.0, size))
    item.pose.position = position
    item.text = text
    return item


def robot_markers(pose):
    x, y, yaw = pose
    body = marker("robot", 0, Marker.CUBE, COLORS["ground_truth"], (0.28, 0.21, 0.08))
    wheels = [
        marker("robot", index, Marker.CUBE, (0.55, 0.59, 0.66, 1.0), (0.15, 0.055, 0.11))
        for index in (1, 2)
    ]
    items = [body, *wheels]
    for item, offset in zip(items, (0.0, -TRACK_WIDTH / 2, TRACK_WIDTH / 2)):
        item.pose.position = point(x - offset * sin(yaw), y + offset * cos(yaw), 0.07)
        item.pose.orientation.z = sin(yaw / 2)
        item.pose.orientation.w = cos(yaw / 2)
    return items


def reference_uncertainty(estimate):
    covariance = np.asarray(estimate.covariance).reshape(len(estimate.state), -1)[:2, :2]
    variance, axes = np.linalg.eigh(covariance)
    ellipse = axes @ (2.45 * np.sqrt(np.maximum(variance, 0))[:, None] * CIRCLE)
    center = np.array(estimate.state[:2])[:, None]
    outline = marker("reference", 3, Marker.LINE_STRIP, (0.24, 0.9, 0.65, 0.45), (0.02, 0.0, 0.0))
    outline.points = [point(x, y, 0.04) for x, y in (center + ellipse).T]
    return outline


class Scene:
    def __init__(self, node, scenario):
        self.scenario = scenario
        self.publisher = node.create_publisher(MarkerArray, "scene", 1)
        self.transforms = StaticTransformBroadcaster(node)
        origin = TransformStamped()
        origin.header.frame_id = "map"
        origin.child_frame_id = "lab_origin"
        origin.transform.rotation.w = 1.0
        self.transforms.sendTransform(origin)
        self.paths = {key: [] for key in COLORS}
        self.observed = []
        self.last_observation = -1.0
        self.return_status = "Return pending"

    def update(self, time, row):
        truth = row["ground_truth"]
        if row["observed_ids"]:
            self.observed = row["observed_ids"]
            self.last_observation = time
        if self.return_status == "Return pending" and time >= RETURN_STEP * DT and visible(truth, LOOP_LANDMARK):
            # Wait for the next scheduled measurement before labeling the return.
            if round(time / DT) % SENSOR_PERIOD == 0:
                observed = LOOP_LANDMARK in row["observed_ids"]
                self.return_status = "L1 observed again" if observed else "L1 observation withheld"

        items = [*robot_markers(truth), reference_uncertainty(row["reference"])]
        for index, (topic, color) in enumerate(COLORS.items()):
            estimate = row[topic]
            pose = estimate if index < 2 else estimate.state[:3]
            x, y, yaw = pose
            height = index * 0.015
            self.paths[topic].append(point(x, y, height))
            trail = marker(topic, 0, Marker.LINE_STRIP, color, (0.025, 0.0, 0.0))
            trail.points = self.paths[topic]
            arrow = marker(topic, 1, Marker.ARROW, color, (0.06, 0.12, 0.09))
            arrow.points = [point(x, y, height + 0.14),
                            point(x + 0.28 * cos(yaw), y + 0.28 * sin(yaw), height + 0.14)]
            items.extend((trail, arrow))
            if index >= 2:
                mapped = marker(topic, 2, Marker.SPHERE_LIST, color, (0.09, 0.09, 0.09))
                mapped.points = [point(*estimate.state[i:i + 2], 0.08)
                                 for i in range(3, len(estimate.state), 2)]
                items.append(mapped)

        mapped = marker("ground_truth", 2, Marker.CUBE_LIST, COLORS["ground_truth"], (0.12, 0.12, 0.12))
        mapped.points = [point(x, y, 0.06) for x, y in LANDMARKS.values()]
        items.append(mapped)
        for landmark_id, (x, y) in LANDMARKS.items():
            items.append(text_marker("labels", landmark_id, f"L{landmark_id}",
                                     point(x + 0.18, y + 0.18, 0.18), 0.15))

        sensor = marker("sensor", 0, Marker.LINE_STRIP, (0.4, 0.7, 0.95, 0.3), (0.015, 0.0, 0.0))
        sensor.points = [point(x, y) for x, y in (truth[:2, None] + SENSOR_RANGE * CIRCLE).T]
        rays = marker("sensor", 1, Marker.LINE_LIST, (0.45, 0.9, 1.0, 0.85), (0.025, 0.0, 0.0))
        if time - self.last_observation < 0.65:
            for landmark_id in self.observed:
                rays.points.extend((point(*truth[:2], 0.02), point(*LANDMARKS[landmark_id], 0.02)))
        items.extend((sensor, rays))
        for index, (label, color) in enumerate(zip(
            ("Ground truth", "Wheel odometry", "Reference EKF"), COLORS.values()
        )):
            legend = text_marker("status", index, label, point(2.7, 7.34 - 0.26 * index, 0.1), 0.17)
            legend.color = ColorRGBA(r=color[0], g=color[1], b=color[2], a=color[3])
            items.append(legend)
        items.append(text_marker("status", 4, f"{time:04.1f} s | {self.scenario} | {self.return_status}",
                                 point(2.7, -1.7, 0.1), 0.20))
        self.publisher.publish(MarkerArray(markers=items))


@contextmanager
def run_rviz(namespace):
    if not which("rviz2"):
        raise RuntimeError("RViz2 is missing. Install ros-jazzy-rviz2 or rebuild with --docker --rviz.")
    config = Path(__file__).resolve().parent.parent / "lab2.rviz"
    topic = f"{namespace.rstrip('/')}/scene"
    process = subprocess.Popen(["rviz2", "-d", str(config), "--ros-args", "-r", f"/lab2/scene:={topic}"])
    try:
        yield process
    finally:
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
