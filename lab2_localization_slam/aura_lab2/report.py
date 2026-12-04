"""Export trajectories, learned landmarks and joint covariance for the lab report."""

import csv
import json
from datetime import datetime, timezone
from pathlib import Path
from secrets import randbelow

import matplotlib
import numpy as np

from .model import wrap
from .simulation import LANDMARKS, LOOP_LANDMARK, RETURN_STEP, SENSOR_PERIOD, visible

matplotlib.use("Agg")
from matplotlib import pyplot as plt

SERIES = {
    "ground_truth": ("Ground truth", "-", "#1f77b4"),
    "wheel_odometry": ("Wheel odometry", "--", "#d55e00"),
    "reference": ("Reference EKF", "-", "#00866b"),
}


def covariance(estimate):
    size = len(estimate.state)
    return np.asarray(estimate.covariance).reshape(size, size)


def estimated_map(estimate):
    return {
        landmark_id: np.asarray(estimate.state[3 + 2 * index:5 + 2 * index])
        for index, landmark_id in enumerate(estimate.landmark_ids)
    }


def pose_metrics(estimate, truth):
    error = np.linalg.norm((estimate - truth)[:, :2], axis=1)
    yaw = np.rad2deg(wrap(estimate[:, 2] - truth[:, 2]))
    return error, {
        "position_rmse_m": float(np.sqrt(np.mean(error ** 2))),
        "yaw_rmse_deg": float(np.sqrt(np.mean(yaw ** 2))),
        "final_position_error_m": float(error[-1]),
    }


def landmark_metrics(landmarks):
    if not landmarks:
        return None
    squared_errors = [np.sum((position - LANDMARKS[i]) ** 2) for i, position in landmarks.items()]
    return float(np.sqrt(np.mean(squared_errors)))


def position_variances(estimate):
    diagonal = np.diag(covariance(estimate))
    return {
        "robot": float(sum(diagonal[:2])),
        **{f"L{landmark_id}": float(block.sum())
           for landmark_id, block in zip(estimate.landmark_ids, diagonal[3:].reshape(-1, 2))},
    }


def loop_stats(samples):
    for index, (time, row) in enumerate(samples, start=1):
        if index >= RETURN_STEP and index % SENSOR_PERIOD == 0 and visible(row["ground_truth"], LOOP_LANDMARK):
            before_time, before = samples[index - 2]
            return {
                "landmark_id": LOOP_LANDMARK,
                "time_s": time,
                "previous_time_s": before_time,
                "observation_present": LOOP_LANDMARK in row["observed_ids"],
                "reference": {
                    "previous_xy_variance_m2": position_variances(before["reference"]),
                    "current_xy_variance_m2": position_variances(row["reference"]),
                },
            }, before, row
    raise RuntimeError("The simulated route did not reach its loop closure point")


def plot_covariance(output, samples, variances, event, before, after):
    figure, axes = plt.subplots(1, 3, figsize=(15, 4.9), layout="constrained",
                              gridspec_kw={"width_ratios": [1.25, 1, 1]})
    times = [time for time, _ in samples]
    label, style, color = SERIES["reference"]
    axes[0].plot(times, np.sqrt(variances), style, color=color, label=label)
    axes[0].axvline(event["time_s"], color="grey", linestyle="--", label="Return to L1")
    axes[0].set(xlabel="Time (s)", ylabel="Position uncertainty (m)", title="√(var(x) + var(y))")
    axes[0].legend()
    axes[0].grid(alpha=0.2)

    snapshots = [before["reference"], after["reference"]]
    matrices = [covariance(estimate) for estimate in snapshots]
    limit = max(np.max(np.abs(matrix)) for matrix in matrices)
    event_label = "L1 observed" if event["observation_present"] else "L1 observation withheld"
    titles = [f"Before return · {event['previous_time_s']:g} s", f"{event_label} · {event['time_s']:g} s"]
    for axis, estimate, matrix, title in zip(axes[1:], snapshots, matrices, titles):
        labels = ["x", "y", "θ"] + [f"L{i}{d}" for i in estimate.landmark_ids for d in ("x", "y")]
        image = axis.imshow(matrix, cmap="RdBu_r", vmin=-limit, vmax=limit)
        axis.set_xticks(range(len(labels)), labels, rotation=90, fontsize=7)
        axis.set_yticks(range(len(labels)), labels, fontsize=7)
        axis.set_title(title)
    figure.colorbar(image, ax=axes[1:], shrink=0.7, label="Joint covariance")
    figure.savefig(output, dpi=150)
    plt.close(figure)


def create_results_folder(scenario):
    results = Path("results")
    results.mkdir(exist_ok=True)
    while True:
        timestamp = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H%M%S.%fZ")
        folder = results / f"{scenario}-{timestamp}-{randbelow(10_000):04d}"
        try:
            folder.mkdir(mode=0o700)
        except FileExistsError:
            continue
        return folder


def write_report(args, samples):
    folder = create_results_folder(args.scenario)
    times = [time for time, _ in samples]
    poses = {
        topic: np.asarray([row[topic].state[:3] if topic == "reference" else row[topic] for _, row in samples])
        for topic in SERIES
    }
    variances = [position_variances(row["reference"])["robot"] for _, row in samples]
    event, before, after = loop_stats(samples)
    landmarks = estimated_map(samples[-1][1]["reference"])

    with (folder / "trajectory.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["time_s", "observed_ids"] + [
            f"{topic}_{axis}" for topic in SERIES for axis in ("x_m", "y_m", "yaw_rad")
        ] + ["reference_xy_variance_m2", "left_delta_rad", "right_delta_rad"])
        for index, (time, row) in enumerate(samples):
            writer.writerow([time, " ".join(map(str, row["observed_ids"]))] + [
                value for topic in SERIES for value in poses[topic][index]
            ] + [variances[index], *row["wheel_deltas"]])

    with (folder / "landmarks.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["id", "true_x_m", "true_y_m", "reference_x_m", "reference_y_m"])
        for landmark_id, truth in LANDMARKS.items():
            writer.writerow([landmark_id, *truth, *landmarks.get(landmark_id, ("", ""))])

    metrics = {}
    figure, (trajectory, error) = plt.subplots(1, 2, figsize=(12, 5.5), layout="constrained")
    for topic, estimate in poses.items():
        label, style, color = SERIES[topic]
        trajectory.plot(*estimate[:, :2].T, style, label=label, color=color)
        if topic != "ground_truth":
            errors, metrics[topic] = pose_metrics(estimate, poses["ground_truth"])
            error.plot(times, errors, style, label=label, color=color)
    for topic, marker, points in (("ground_truth", "x", LANDMARKS),
                                  ("reference", "^", landmarks)):
        if points:
            trajectory.scatter(*zip(*points.values()), marker=marker, color=SERIES[topic][2],
                               label=f"{SERIES[topic][0]} landmarks", zorder=3)
    for landmark_id, (x, y) in LANDMARKS.items():
        trajectory.annotate(f"L{landmark_id}", (x, y), xytext=(5, 4), textcoords="offset points")
    error.axvline(event["time_s"], color="grey", linestyle="--", label="Return to L1")
    trajectory.set(xlabel="x (m)", ylabel="y (m)", title="Online trajectory and final map", aspect="equal")
    error.set(xlabel="Simulation time (s)", ylabel="Position error (m)", title="Localization error")
    for axis in (trajectory, error):
        axis.legend(loc="upper center", bbox_to_anchor=(0.5, -0.15), ncols=2, fontsize=8)
        axis.grid(alpha=0.2)
    figure.savefig(folder / "localization.png", dpi=150)
    plt.close(figure)
    plot_covariance(folder / "covariance.png", samples, variances, event, before, after)

    observations = sum(len(row["observed_ids"]) for _, row in samples)
    summary = {
        "scenario": args.scenario, "seed": args.seed, "odometry": args.odometry,
        "measurement_scale": args.measurement_scale, "samples": len(times),
        "landmark_observations": observations, "metrics": metrics,
        "map_metrics": {"reference": {"mapped_landmarks": len(landmarks),
                                      "position_rmse_m": landmark_metrics(landmarks)}},
        "loop_closure": event,
    }
    (folder / "metrics.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"Completed {len(times)} samples with {observations} landmark observations.")
    for topic, values in metrics.items():
        print(f"{SERIES[topic][0]:16s}  position RMSE {values['position_rmse_m']:.3f} m"
              f"  yaw RMSE {values['yaw_rmse_deg']:.2f}°")
    label = "observed" if event["observation_present"] else "withheld"
    print(f"Loop closure: L{event['landmark_id']} observation {label} at {event['time_s']:g} s.")
    print(f"Results: {folder}")
