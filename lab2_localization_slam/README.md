# Lab 2 — Differential-drive landmark EKF-SLAM with ROS 2

Estimate the planar pose and a map of unknown landmarks from noisy wheel encoders and robot-frame range and bearing. Compare wheel odometry and the reference EKF-SLAM estimate against ground truth. The experiments follow Lecture 10 on landmark SLAM, limited sensing, state correlations, and loop closure.

**Course handout** [Ρομποτική 2026–2027 — Lab 2](ASSIGNMENT_EL.md) · [PDF](ASSIGNMENT_EL.pdf)

## Setup

### Windows with Docker Desktop and WSL2

Start Docker Desktop. In **Settings → Resources → WSL Integration**, enable your Ubuntu distribution and select **Apply & restart**. The Docker route works with Ubuntu 22.04 or 24.04 in WSL2 because ROS 2 Jazzy runs inside the container.

In **Windows Command Prompt**, list your distributions and open the one marked as version 2. Use its exact name in the second command.

```cmd
wsl --list --verbose
wsl -d Ubuntu-22.04
```

If you need to install an Ubuntu distribution, run `wsl --install -d Ubuntu-24.04` in an administrator terminal. Use `Ubuntu-24.04` in the launch command once it appears in the list.

Run the remaining commands **inside Ubuntu**. Check that `docker version` displays both **Client** and **Server**. To use RViz2 on Windows, WSLg must be available and `DISPLAY` must have a value such as `:0`.

```bash
docker version
echo "$DISPLAY"
```

### Get the lab files

In your Ubuntu or Linux shell, clone the student repository into your Linux home directory. You can also download the repository from GitHub using **Code → Download ZIP**, then extract it and open its `lab2_localization_slam` folder.

```bash
cd ~
git clone https://github.com/aura-laboratory/AURA_ROBOTICS_LAB2_STUDENTS.git
cd AURA_ROBOTICS_LAB2_STUDENTS/lab2_localization_slam
```

For a private repository, use a GitHub account that has access. See [GitHub sign-in](#github-sign-in-for-a-private-repository) if the clone prompts for a password.

### Build the Docker images

From `lab2_localization_slam`, build both images once. The second image adds RViz2 for Part A. On Linux, use the same commands with a running Docker Engine.

```bash
bash install_lab2.sh --docker
bash install_lab2.sh --docker --rviz
```

If a build fails while invoking `docker-credential-desktop.exe`, use the [Docker troubleshooting steps](#docker-troubleshooting).

### Native Ubuntu 24.04

On Ubuntu 24.04, you can install the lab directly. The installer sets up ROS 2 Jazzy, builds the custom message package, and checks the Python imports. Install RViz2 separately if you need the graphical view.

```bash
bash install_lab2.sh
sudo apt install ros-jazzy-rviz2
```

## Run the assignment

Replace `4` in the examples with the last digit of your student ID. Use the same seed throughout.

```bash
# Part A: watch the normal run in RViz2.
bash run_lab2.sh --docker --rviz --seed 4 --scenario normal

# Part B: print matching ROS 2 messages at 55 s.
bash run_lab2.sh --docker --seed 4 --scenario normal --inspect-topics

# Part C: compare the same timestamp with the return observation withheld.
bash run_lab2.sh --docker --seed 4 --scenario no-loop --inspect-topics
```

For a native installation, omit `--docker`. RViz2 plays the full 60-second run. Close the RViz2 window after playback so the Docker script can copy the results to `results/`. The headless runs for Parts B and C complete in a few seconds. A successful run prints **600 samples** and a `Results:` path.

The simulated sensor reports the range and bearing of landmarks within 2 m once a second. The `no-loop` scenario withholds the observations of L1 during the return. The route, encoder measurements, and other landmark observations are the same in both runs. The `dropout` scenario illustrates a sensor outage from 20.0 through 38.0 s. The `--measurement-scale` option scales the EKF's assumed measurement covariance. The `--odometry midpoint` option selects a different integration method for the wheel-only baseline.

### Find the results

The `Results:` folder contains `localization.png` for the trajectories and final map, `covariance.png` for uncertainty, and `trajectory.csv`, `landmarks.csv`, and `metrics.json` for the numeric results. In `trajectory.csv`, `left_delta_rad` and `right_delta_rad` give the measured wheel rotations for the 0.1 s step ending at `time_s`. From WSL, you can open the results folder in Windows with `explorer.exe results`.

Each run folder includes the scenario, the UTC export timestamp marked with `Z`, and a four-digit run ID, such as `normal-2026-12-03T141502.123456Z-0427`.

## Observe the ROS graph

The `simulator` publishes sensor readings and ground truth. The `localizer` reads the sensor topic and publishes the wheel odometry and reference EKF-SLAM estimate. The `evaluator` joins those messages by timestamp.

### Inside Docker

In one Ubuntu terminal, start a 60-second playback.

```bash
bash run_lab2.sh --docker --realtime --seed 4 --scenario normal --inspect-topics
```

When the run prints `Running normal`, open a second Ubuntu terminal. Replace `CONTAINER_ID` with the running container ID printed by `docker ps`.

```bash
docker ps --filter ancestor=aura-lab2:jazzy
docker exec -it CONTAINER_ID bash
```

Inside the container, list the lab topics and wait for one sensor message that contains a landmark.

```bash
source /opt/ros/jazzy/setup.bash
source /opt/aura-lab2/install/local_setup.bash
ros2 topic list -t | grep '^/lab2/'
ros2 topic echo /lab2/sensors --once --filter 'len(m.landmarks) > 0'
```

The live `echo` reads the next matching message while the simulator is running. Use the `--inspect-topics` output in the first terminal for the synchronized comparison at 55 s.

### On a native installation

Run `bash run_lab2.sh --realtime --seed 4` in the first terminal. From the lab folder in a second terminal:

```bash
source /opt/ros/jazzy/setup.bash
source .aura_runtime/install/local_setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic list -t | grep '^/lab2/'
ros2 topic echo /lab2/sensors --once
```

| Topic under `/lab2` | Contents |
|---|---|
| `sensors` | Timestamped left/right wheel increments in radians and the visible landmark IDs, ranges, bearings, and measurement covariance. Observations are relative to `base_link`. |
| `ground_truth` | True robot pose, consumed by the evaluator |
| `wheel_odometry` | Encoder-only baseline |
| `reference` | Reference EKF-SLAM joint state and covariance in `map` |

The known initial pose anchors the `map` frame. In each joint state, the robot pose comes first, followed by the x/y coordinates in the order given by `landmark_ids`. If you run concurrent experiments on a native install, give each one a distinct `--namespace`.

## Reading the RViz2 display

Blue is the true pose and map, orange is wheel odometry, and green is the reference EKF. The sensor circle shows its range. Short cyan lines identify landmarks measured at that time, and the green ellipse shows the filter's position uncertainty. The marker array is available on `/lab2/scene` during RViz2 playback.

For Docker, use a graphical x86-64 Linux session with X11 or XWayland, or WSL2 with WSLg.

## GitHub sign-in for a private repository

For the ZIP, sign in to GitHub in your browser with an account that can open the repository. For an HTTPS clone from Ubuntu, use the GitHub CLI browser sign-in. If `gh` is missing, install it with `sudo apt update` and `sudo apt install gh`.

```bash
gh auth login --hostname github.com --web
```

If the browser does not open automatically from WSL, open the URL printed by `gh` in Windows and enter the one-time code there. After the terminal confirms sign-in, reuse that credential for the clone.

```bash
cd ~
git -c credential.helper= -c 'credential.helper=!gh auth git-credential' \
  clone https://github.com/aura-laboratory/AURA_ROBOTICS_LAB2_STUDENTS.git
cd AURA_ROBOTICS_LAB2_STUDENTS/lab2_localization_slam
```

## Docker troubleshooting

- **`docker` is unavailable in WSL.** Start Docker Desktop and check **Settings → Resources → WSL Integration**. Enable the exact Ubuntu distribution you are using, select **Apply & restart**, and run `docker version` again inside Ubuntu.
- **The build fails with `docker-credential-desktop.exe: exec format error`.** The credential helper fails while Docker is looking up the public ROS image. Build the images with a temporary Docker configuration for these two commands.

  ```bash
  lab_docker_config=$(mktemp -d)
  DOCKER_CONFIG="$lab_docker_config" bash install_lab2.sh --docker
  DOCKER_CONFIG="$lab_docker_config" bash install_lab2.sh --docker --rviz
  ```

  After a successful build, use the regular `run_lab2.sh` command from Part A. If you also want to diagnose the Windows executable error, run `/mnt/c/Windows/System32/cmd.exe /c ver` inside Ubuntu. If it gives the same error, quit Docker Desktop, run `wsl --shutdown` from Windows Command Prompt, reopen Docker Desktop and Ubuntu, and try again. This restarts all running WSL distributions.
- **The build reports a certificate error on a managed network.** Set `AURA_LAB2_CA_BUNDLE` to the path of your trusted CA bundle when building.
