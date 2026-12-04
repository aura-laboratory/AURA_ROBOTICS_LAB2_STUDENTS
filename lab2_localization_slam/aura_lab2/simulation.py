"""Ground truth and sensor data for a closed rectangular route."""

from dataclasses import dataclass
from math import pi

import numpy as np

from .model import DT, STEPS, TRACK_WIDTH, WHEEL_RADIUS, integrate, wrap

LANDMARKS = {
    1: (0.80, -0.65),
    2: (3.30, 0.60),
    3: (5.80, 1.30),
    4: (4.75, 5.75),
    5: (1.60, 5.90),
    6: (-0.60, 3.20),
}
SENSOR_RANGE = 2.0
SENSOR_PERIOD = 10
MEASUREMENT_STD = np.array([0.045, 0.025])
MEASUREMENT_COVARIANCE = np.diag(MEASUREMENT_STD ** 2)
LOOP_LANDMARK = 1
RETURN_STEP = 520


@dataclass
class Sample:
    left: float
    right: float
    observations: list[tuple[int, np.ndarray]]
    truth: np.ndarray


def visible(pose, landmark_id):
    return np.linalg.norm(LANDMARKS[landmark_id] - pose[:2]) <= SENSOR_RANGE


def simulate(seed, scenario):
    """Yield identical motion and sensor noise across scenario variants."""
    seeds = np.random.SeedSequence(seed).spawn(2)
    wheel_rng, sensor_rng = (np.random.default_rng(child) for child in seeds)
    truth = np.zeros(3)
    for step in range(1, STEPS + 1):
        # Each side is 12 s straight followed by a 3 s turn in place.
        straight = (step - 1) % 150 < 120
        distance = 0.45 * DT if straight else 0.0
        turn = 0.0 if straight else pi * DT / 6
        truth = integrate(truth, distance, turn)

        left = (distance - TRACK_WIDTH * turn / 2) / WHEEL_RADIUS
        right = (distance + TRACK_WIDTH * turn / 2) / WHEEL_RADIUS
        left = 0.9985 * left + wheel_rng.normal(0, 0.004)
        right = 1.0015 * right + wheel_rng.normal(0, 0.004)
        observations = []
        if step % SENSOR_PERIOD == 0:
            for landmark_id, location in LANDMARKS.items():
                if not visible(truth, landmark_id):
                    continue
                dx, dy = location - truth[:2]
                noise = sensor_rng.normal(0, MEASUREMENT_STD)
                z = np.array([np.hypot(dx, dy) + noise[0],
                              wrap(np.arctan2(dy, dx) - truth[2] + noise[1])])
                suppressed = (
                    (scenario == "no-loop" and landmark_id == LOOP_LANDMARK and step >= RETURN_STEP)
                    or (scenario == "dropout" and 200 <= step <= 380)
                )
                if not suppressed:
                    observations.append((landmark_id, z))
        yield Sample(left, right, observations, truth)
