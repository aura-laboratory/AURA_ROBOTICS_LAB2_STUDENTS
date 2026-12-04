"""ROS 2 replay, landmark EKF-SLAM, and independent evaluation."""

import argparse
from contextlib import nullcontext
from math import atan2, cos, sin
from time import monotonic

import numpy as np
import rclpy
from aura_lab2_msgs.msg import LandmarkObservation, SensorFrame, SlamEstimate
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node

from .filters import Localizer
from .model import DT, STEPS
from .simulation import LOOP_LANDMARK, MEASUREMENT_COVARIANCE, simulate
from .report import write_report

POSE_TOPICS = ("ground_truth", "wheel_odometry")
REFERENCE_TOPIC = "reference"
FRAME = "map"
STEP_NS = round(DT * 1_000_000_000)
TOPIC_SNAPSHOT_NS = 55 * 1_000_000_000


def put_pose(msg, state):
    msg.position.x, msg.position.y = map(float, state[:2])
    msg.orientation.z = sin(state[2] / 2)
    msg.orientation.w = cos(state[2] / 2)


def get_pose(msg):
    yaw = 2 * atan2(msg.orientation.z, msg.orientation.w)
    return np.array([msg.position.x, msg.position.y, yaw])


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def print_topic_snapshot(args, namespace, sensor, row):
    prefix = namespace.rstrip("/")
    time = stamp_ns(sensor.header.stamp) / 1e9
    print(f"\nROS 2 topic snapshot | seed {args.seed} | {args.scenario} | t = {time:.1f} s")
    print(f"{prefix}/sensors: left = {sensor.left_delta_rad:+.6f} rad, "
          f"right = {sensor.right_delta_rad:+.6f} rad")
    for obs in sensor.landmarks:
        print(f"  L{obs.id}: range = {obs.range_m:.6f} m, bearing = {obs.bearing_rad:+.6f} rad")
    if not sensor.landmarks:
        print("  No landmark observations")
    for topic in (*POSE_TOPICS, REFERENCE_TOPIC):
        value = row[topic]
        x, y, yaw = value if topic in POSE_TOPICS else value.state[:3]
        print(f"{prefix}/{topic}: x = {x:.6f} m, y = {y:.6f} m, yaw = {yaw:+.6f} rad")
        if topic == REFERENCE_TOPIC and LOOP_LANDMARK in value.landmark_ids:
            offset = 3 + 2 * value.landmark_ids.index(LOOP_LANDMARK)
            lx, ly = value.state[offset:offset + 2]
            print(f"  L{LOOP_LANDMARK} in map: x = {lx:.6f} m, y = {ly:.6f} m")
    print(flush=True)


class Simulator(Node):
    def __init__(self, args, ready):
        super().__init__("simulator", namespace=args.namespace)
        self.data = iter(simulate(args.seed, args.scenario))
        self.ready = ready
        self.step = 0
        self.sensors = self.create_publisher(SensorFrame, "sensors", 10)
        self.truth = self.create_publisher(PoseStamped, "ground_truth", 10)
        self.timer = self.create_timer(DT if args.realtime else 0.005, self.tick)

    def tick(self):
        # Backpressure keeps playback reliable even on a slow laptop.
        if not self.ready(self.step):
            return
        sample = next(self.data)
        self.step += 1
        sensor = SensorFrame()
        sensor.header.frame_id = "base_link"
        sensor.header.stamp.sec, sensor.header.stamp.nanosec = divmod(
            self.step * STEP_NS, 1_000_000_000,
        )
        sensor.left_delta_rad = float(sample.left)
        sensor.right_delta_rad = float(sample.right)
        sensor.landmarks = [
            LandmarkObservation(id=landmark_id, range_m=float(z[0]), bearing_rad=float(z[1]),
                                covariance=MEASUREMENT_COVARIANCE.ravel().tolist())
            for landmark_id, z in sample.observations
        ]
        truth = PoseStamped()
        truth.header.stamp = sensor.header.stamp
        truth.header.frame_id = FRAME
        put_pose(truth.pose, sample.truth)
        self.truth.publish(truth)
        self.sensors.publish(sensor)
        if self.step == STEPS:
            self.timer.cancel()


class Estimator(Node):
    def __init__(self, args):
        super().__init__("localizer", namespace=args.namespace)
        self.filter = Localizer(args.odometry, args.measurement_scale)
        self.wheel = self.create_publisher(PoseStamped, "wheel_odometry", 10)
        self.reference = self.create_publisher(SlamEstimate, REFERENCE_TOPIC, 10)
        self.outputs = (self.wheel, self.reference)
        self.create_subscription(SensorFrame, "sensors", self.update, 10)

    def update(self, msg):
        observations = [
            (obs.id, np.array([obs.range_m, obs.bearing_rad]), np.array(obs.covariance).reshape(2, 2))
            for obs in msg.landmarks
        ]
        self.filter.step(msg.left_delta_rad, msg.right_delta_rad, observations)
        wheel = PoseStamped()
        wheel.header.stamp = msg.header.stamp
        wheel.header.frame_id = FRAME
        put_pose(wheel.pose, self.filter.wheel)
        self.wheel.publish(wheel)
        estimate = self.filter.reference
        output = SlamEstimate(header=wheel.header, landmark_ids=estimate.landmark_ids,
                              state=estimate.state.tolist(),
                              covariance=estimate.covariance.ravel().tolist())
        self.reference.publish(output)


class Evaluator(Node):
    def __init__(self, args):
        super().__init__("evaluator", namespace=args.namespace)
        self.args = args
        self.pending = {}
        self.samples = []
        self.scene = None
        if args.rviz:
            from .rviz import Scene
            self.scene = Scene(self, args.scenario)
        for name in POSE_TOPICS:
            self.create_subscription(
                PoseStamped, name,
                lambda msg, topic=name: self.record(msg, topic, get_pose(msg.pose)), 10,
            )
        self.create_subscription(
            SlamEstimate, REFERENCE_TOPIC, lambda msg: self.record(msg, REFERENCE_TOPIC, msg), 10,
        )
        self.create_subscription(
            SensorFrame, "sensors", self.record_sensors, 10,
        )

    def record_sensors(self, msg):
        self.record(msg, "sensors", msg)

    def record(self, msg, topic, value):
        stamp = stamp_ns(msg.header.stamp)
        row = self.pending.setdefault(stamp, {})
        row[topic] = value
        if len(row) == len(POSE_TOPICS) + 2:
            time = stamp / 1e9
            sensor = row.pop("sensors")
            row["observed_ids"] = [obs.id for obs in sensor.landmarks]
            row["wheel_deltas"] = (sensor.left_delta_rad, sensor.right_delta_rad)
            self.samples.append((time, row))
            if self.scene is not None:
                self.scene.update(time, row)
            if self.args.inspect_topics and stamp == TOPIC_SNAPSHOT_NS:
                print_topic_snapshot(self.args, self.get_namespace(), sensor, row)
            del self.pending[stamp]


def run(args, viewer):
    rclpy.init(args=[])
    executor = SingleThreadedExecutor()
    nodes = []
    try:
        evaluator = Evaluator(args)
        nodes.append(evaluator)
        estimator = Estimator(args)
        nodes.append(estimator)

        def ready(step):
            return (
                len(evaluator.samples) == step
                and (evaluator.scene is None or step > 0
                     or evaluator.scene.publisher.get_subscription_count() > 0)
                and simulator.sensors.get_subscription_count() >= 2
                and simulator.truth.get_subscription_count() >= 1
                and all(output.get_subscription_count() >= 1 for output in estimator.outputs)
            )

        simulator = Simulator(args, ready)
        nodes.append(simulator)
        for node in nodes:
            executor.add_node(node)
        print(f"Running {args.scenario} on {simulator.get_namespace()} (seed {args.seed})", flush=True)
        last_progress = monotonic()
        while len(evaluator.samples) < STEPS:
            completed = len(evaluator.samples)
            if viewer is not None and not completed and viewer.poll() is not None:
                raise RuntimeError("RViz2 closed before playback. Check its display error above.")
            executor.spin_once(timeout_sec=0.1)
            if len(evaluator.samples) > completed:
                last_progress = monotonic()
            if monotonic() - last_progress > 15:
                raise RuntimeError(f"ROS 2 playback stalled after {completed}/{STEPS} samples")
        return evaluator.samples
    finally:
        executor.shutdown()
        for node in reversed(nodes):
            node.destroy_node()
        rclpy.try_shutdown()


def positive_scale(value):
    scale = float(value)
    if not np.isfinite(scale) or scale <= 0:
        raise argparse.ArgumentTypeError("expected a finite number greater than zero")
    return scale


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=("normal", "no-loop", "dropout"), default="normal")
    parser.add_argument("--seed", type=int, default=7, help="sensor noise seed (default: 7)")
    parser.add_argument("--odometry", choices=("euler", "midpoint"), default="euler")
    parser.add_argument("--measurement-scale", "--fix-scale", type=positive_scale, default=1.0,
                        help="multiply the assumed landmark measurement covariance by this factor")
    parser.add_argument("--namespace", default="/lab2", help="ROS namespace for this run")
    parser.add_argument("--realtime", action="store_true", help="play 60 s at wall-clock speed")
    parser.add_argument("--rviz", action="store_true", help="play in real time with a live RViz2 window")
    parser.add_argument("--inspect-topics", action="store_true",
                        help="print matching messages from the lab topics at simulation time 55 s")
    args = parser.parse_args()
    args.realtime = args.realtime or args.rviz
    if args.seed < 0:
        parser.error("--seed must be nonnegative")
    launch = nullcontext()
    if args.rviz:
        from .rviz import run_rviz
        launch = run_rviz(args.namespace)
    try:
        with launch as viewer:
            samples = run(args, viewer)
            write_report(args, samples)
            if viewer is not None and viewer.poll() is None:
                print("Close RViz2 to finish the session.", flush=True)
                viewer.wait()
    except (KeyboardInterrupt, ExternalShutdownException):
        return 130
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
