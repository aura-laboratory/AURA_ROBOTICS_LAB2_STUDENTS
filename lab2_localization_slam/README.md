# Lab 2 — Differential-drive landmark EKF-SLAM with ROS 2

Estimate the planar pose and a map of unknown landmarks from noisy wheel encoders and robot-frame range and bearing. Compare wheel odometry and the reference EKF-SLAM estimate against ground truth. The experiments follow Lecture 10 on landmark SLAM, limited sensing, state correlations, and loop closure.

**Course handout** [Ρομποτική 2026–2027 — Lab 2](ASSIGNMENT_EL.md)

## Ubuntu 24.04 and WSL2

Use Ubuntu 24.04, either directly or under WSL2. The installer sets up ROS 2 Jazzy, builds one message package, and checks the Python imports. A fresh machine needs Internet access and permission to install Ubuntu packages. The simulation and plots run headless.

If you need to install Ubuntu for WSL2, run this in Windows PowerShell and then open Ubuntu from the Start menu.

```powershell
wsl --install -d Ubuntu-24.04
```

In Ubuntu, keep the repository in your Linux home directory. From the course repository:

```bash
cd lab2_localization_slam
./install_lab2.sh
./run_lab2.sh
```

The lab simulates 60 seconds of motion in a few seconds. A successful run prints **600 samples** and reports the return to landmark L1. Open the printed results folder for `localization.png` (trajectories and final map), `covariance.png` (uncertainty over time and joint covariance around the return), and the numeric results in `trajectory.csv`, `landmarks.csv`, and `metrics.json`. In `trajectory.csv`, `left_delta_rad` and `right_delta_rad` are the measured wheel rotations during the 0.1 s step ending at `time_s`. On WSL2, run `explorer.exe results` to open the results in Windows.

Each new results folder includes the scenario, the UTC export timestamp (marked with `Z`), and a four-digit run ID. For example, `normal-2026-12-03T141502.123456Z-0427`.

### Other Ubuntu releases

With a working Docker Engine or Docker Desktop with WSL2 integration, use the same two commands with `--docker`:

```bash
./install_lab2.sh --docker
./run_lab2.sh --docker
```

Docker builds the ROS message package once and runs the Python code directly from your checkout. Results still appear under `results/`. If your network uses a custom TLS CA, set `AURA_LAB2_CA_BUNDLE` to the path of your trusted CA bundle when building.

## Run the experiments

```bash
./run_lab2.sh --seed 7 --scenario normal
./run_lab2.sh --seed 7 --scenario no-loop
```

The robot follows a 60-second rectangular circuit. The sensor reports the range and bearing to all landmarks within 2 m once a second, including the ID used for data association. The `no-loop` scenario withholds only observations of L1 on the return. Both runs reuse the same route, encoder samples, and remaining landmark measurements. The optional `dropout` scenario additionally illustrates a sensor outage from 20.0 through 38.0 s. `--measurement-scale` scales the EKF's assumed measurement covariance and leaves the sensor data unchanged. Use `--odometry midpoint` to compare integration methods for the wheel-only baseline.

For Question B, run the lab with `--inspect-topics` to print the sensor readings, ground truth, wheel odometry, and reference EKF-SLAM estimate at the same simulation timestamp (55 s). The option works with both native and Docker runs. For Question C, compare the snapshots from `normal` and `no-loop` with the same seed.

If you installed the earlier pose-fix version, rerun the installer once to rebuild the updated ROS message types.

## Observe the ROS graph

The `simulator` publishes sensor readings and ground truth. The `localizer` reads the sensor topic and publishes the wheel odometry and reference EKF-SLAM estimate. The `evaluator` joins those messages by timestamp.

To see the full ROS messages on a native install, run `./run_lab2.sh --realtime` for a 60-second playback. In a second terminal, from the Lab 2 folder:

```bash
source /opt/ros/jazzy/setup.bash
source .aura_runtime/install/local_setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic list
ros2 topic echo --once /lab2/sensors
```

| Topic under `/lab2` | Contents |
|---|---|
| `sensors` | Timestamped left/right wheel increments in radians and the visible landmark IDs, ranges, bearings, and measurement covariance. Observations are relative to `base_link`. |
| `ground_truth` | True robot pose, consumed by the evaluator |
| `wheel_odometry` | Encoder-only baseline |
| `reference` | Reference EKF-SLAM joint state and covariance in `map` |

The known initial pose anchors the `map` frame. In each joint state, the robot pose comes first, followed by the x/y coordinates in the order given by `landmark_ids`. If you run concurrent experiments on a native install, give each one a distinct `--namespace`.

## Optional: watch the experiment in RViz2

RViz shows the same 60-second simulation live. Blue is the true pose and map,
orange is wheel odometry, and green is the reference EKF. The sensor circle shows its range. Short cyan lines identify the
landmarks measured at that time. The green ellipse shows the reference filter's
position uncertainty. The scene shows when the robot returns to L1.

On x86-64 graphical Linux (X11 or Wayland with XWayland) or WSL2 with WSLg, build the
optional Docker image once, then launch the experiment:

```bash
bash install_lab2.sh --docker --rviz
bash run_lab2.sh --docker --rviz --seed 7
```

The RViz image uses the ROS Jazzy Desktop base and is larger than the base lab
image. After playback, close the RViz window to return to the terminal and copy
the reports to `results/`. Use `--scenario no-loop` to see the alternative run.

On a native Ubuntu 24.04 installation with a graphical session:

```bash
sudo apt install ros-jazzy-rviz2
bash run_lab2.sh --rviz --seed 7
```

The marker array is also available as `/lab2/scene` while RViz mode is active.
