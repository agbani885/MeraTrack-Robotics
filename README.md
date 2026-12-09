# MeraTrack
## Sliding-Mode Trajectory Tracking for TurtleBot3 Burger

MeraTrack is a ROS 2 Humble implementation of a sliding-mode-based trajectory-tracking controller for a TurtleBot3 Burger differential-drive mobile robot. The implementation is based on the controller described by Mera et al. (2020), with an analytic reference generator, ROS 2 odometry/velocity interfaces, command constraints, safety-oriented startup and watchdog behavior, and CSV experiment logging.

> **Project scope:** This repository contains the controller package and recorded experiment artefacts. The tracking node does not launch Gazebo, create a world, or provide obstacle avoidance. Start a compatible TurtleBot3 simulation separately before launching the tracker.

## Project at a glance

- **Robot platform:** TurtleBot3 Burger
- **Middleware:** ROS 2 Humble
- **Language:** Python
- **Control approach:** Sliding-mode trajectory tracking
- **Reference paths:** Circular and lemniscate (figure-eight)
- **Input:** `nav_msgs/Odometry`
- **Output:** `geometry_msgs/Twist` by default, optionally `geometry_msgs/TwistStamped`
- **Logging:** CSV reference/robot states, tracking errors, sliding variables, commands, timestamps, and status
- **Test suite:** 18 tests; 15 passed and 3 ROS-launch-dependent tests were skipped in the inspection environment because ROS 2 launch libraries were unavailable.

## Repository structure

```text
meratrack-robotics/
├── config/
│   └── tracking.yaml
├── launch/
│   └── tracking.launch.py
├── mera_burger/
│   ├── __init__.py
│   ├── controller.py
│   ├── reference.py
│   └── tracking_node.py
├── resource/
│   └── mera_burger
├── result/
│   ├── mera_results_real/
│   ├── mera_results_real_ground/
│   ├── mera_results_real_fullcircle/
│   ├── mera_results_real_lemniscate/
│   └── mera_results_real_circle_disturbance/
├── test/
│   ├── test_controller.py
│   ├── test_launch_parameters.py
│   └── test_tracking_startup.py
├── package.xml
├── setup.cfg
├── setup.py
└── README.md
```

The ROS package is intentionally still named `mera_burger` internally. This preserves existing ROS package references, Python imports, launch configuration, and the executable name while the public project/repository identity is **MeraTrack**.

## How it works

At each control update, the node:

1. Receives the robot's odometry and extracts its planar pose \((x,y,\theta)\).
2. Checks that odometry is valid and sufficiently recent.
3. Waits for a compatible velocity-command subscriber before starting the reference clock.
4. Generates the desired reference pose and feed-forward velocities at the current elapsed ROS time.
5. Computes robot-frame position errors and a wrapped heading error.
6. Evaluates the sliding variables and sliding-mode feedback law.
7. Applies a proportional command limiter to respect angular-rate and equivalent wheel-speed limits while preserving command curvature.
8. Publishes the velocity command and records a CSV sample.

A separate steady-clock watchdog sends a zero-velocity command if odometry becomes stale, including when simulation time is paused. The node also handles ROS clock resets and sends a zero command when the experiment finishes or is stopped.

## Controller and reference model

### Robot-frame tracking errors

Let the reference position be \((x_r,y_r)\) and the measured robot pose be \((x,y,\theta)\). The implementation transforms position error into the robot frame:

\[
e_1 = \cos\theta(x_r-x)+\sin\theta(y_r-y)
\]

\[
e_2 = -\sin\theta(x_r-x)+\cos\theta(y_r-y)
\]

The heading error is wrapped to \([-\pi,\pi]\):

\[
e_3 = \operatorname{atan2}(\sin(\theta_r-\theta),\cos(\theta_r-\theta))
\]

The controller constructs the sliding variables and applies a smooth sign approximation. The code is the authoritative implementation; see `mera_burger/controller.py` for the exact equations and parameter validation.

### Reference trajectories

`mera_burger/reference.py` analytically generates reference position, heading, linear velocity, and angular velocity for:

- **Circle:** a circular path parameterised by radius and angular rate.
- **Lemniscate:** a figure-eight path parameterised by the same radius and angular-rate settings.

Both trajectories are defined so that the initial reference is anchored at the configured origin and tangent heading. With `relative_to_initial_pose: true`, the configured offset and heading are transformed relative to the first valid robot pose.

### Command constraints

The controller scales the raw linear and angular velocity commands together when necessary. This preserves the command curvature while enforcing the configured yaw-rate and equivalent wheel-speed bounds. This limiter is an engineering addition; the ideal continuous-time stability analysis in the referenced paper does not automatically establish stability for the saturated implementation.

## Requirements

- Ubuntu with ROS 2 Humble installed and sourced
- Python 3
- `colcon`
- TurtleBot3 ROS 2 packages, including the Gazebo simulation package, for the simulation workflow
- A TurtleBot3 Burger simulation publishing odometry and subscribing to velocity commands

The pure controller/reference tests use Python's standard library and can run without ROS 2. ROS launch parameter tests require the ROS 2 `launch` and `launch_ros` Python packages.

## Build and run

### 1. Start a TurtleBot3 Burger simulation

In terminal 1:

```bash
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo empty_world.launch.py
```

This command starts the TurtleBot3 Gazebo empty world. It is provided by the TurtleBot3 simulation installation, not by this repository.

### 2. Build MeraTrack

Place this repository inside the `src` directory of a ROS 2 workspace. For example:

```bash
mkdir -p ~/mera_ws/src
cd ~/mera_ws/src
git clone https://github.com/<YOUR-GITHUB-USERNAME>/meratrack-robotics.git
```

Build and source the workspace:

```bash
cd ~/mera_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select mera_burger
source install/setup.bash
```

### 3. Run circular trajectory tracking

In terminal 2, ensure keyboard teleoperation or any other competing velocity publisher is stopped, then run:

```bash
ros2 launch mera_burger tracking.launch.py output_dir:=$HOME/mera_results
```

The default configuration tracks a circle with a radius of 0.35 m for 120 seconds of ROS simulation time. The reference is anchored to the initial robot pose and heading. At completion, the node publishes zero velocity.

### 4. Run the lemniscate trajectory

```bash
ros2 launch mera_burger tracking.launch.py \
  trajectory:=lemniscate \
  output_dir:=$HOME/mera_results/lemniscate
```

### 5. Useful launch overrides

The launch file supports the following optional arguments:

| Argument | Purpose |
|---|---|
| `config_file` | Path to a ROS parameter YAML file |
| `use_sim_time` | Use the ROS simulation clock |
| `use_stamped_cmd_vel` | Publish `TwistStamped` instead of `Twist` |
| `output_dir` | Directory for CSV output |
| `output_csv` | CSV filename |
| `trajectory` | `circle` or `lemniscate` |
| `duration_s` | Experiment duration in ROS seconds |

The full controller, reference, topic, timing, and logging parameters are in `config/tracking.yaml`.

## Run the tests

From the repository root:

```bash
python3 -m unittest discover -s test -v
```

The included tests cover:

- Robot-frame error signs and heading-angle wrapping
- Feed-forward behavior at the exact reference pose
- Coupled velocity limiting and curvature preservation
- Invalid parameter and non-finite input rejection
- Analytic reference derivatives and initial tangent conditions
- ROS adapter startup behavior using message/transport stubs
- ROS launch parameter typing when ROS 2 launch libraries are installed

**Inspection result:** 18 tests were discovered; 15 passed and 3 were skipped because ROS 2 launch/launch_ros were unavailable in the inspection environment. The stub-based adapter tests do not replace a real ROS 2 middleware or Gazebo integration test.

## Recorded results and interpretation

The `result/` directory contains CSV logs and plotted artefacts for the supplied runs, including circular, full-circle, lemniscate, ground-labelled, and circle-disturbance-labelled result folders.

The CSV files include:

- Reference and measured pose
- Reference and published linear/angular velocities
- Robot-frame position and heading errors
- Sliding variables
- Raw and limited commands
- Saturation flag
- Odometry age, wall elapsed time, ROS timestamp, epoch, and controller status

For quantitative tracking analysis, use rows with `status=tracking`. The final `complete` row records termination and zero-command behavior; it is not a regular tracking sample.

**Evidence limitation:** The archive does not include a separate experiment protocol or provenance note defining the environment and disturbance-generation method for every folder named `real`, `ground`, or `disturbance`. Therefore, those folder names are retained as supplied, but should not by themselves be interpreted as proof of physical-robot testing or a particular disturbance model. Validate the run setup and provenance before making claims in a report or defence.

The original README also describes an independent numerical kinematic check. That description is not itself a ROS/Gazebo experiment record. Numerical checks, ROS adapter tests, Gazebo runs, and physical-robot experiments must be distinguished clearly.

## Limitations

- This package tracks a prescribed planar reference; it does not perform path planning or obstacle avoidance.
- It relies on odometry for the robot pose.
- The configured limits and controller gains are engineering parameters that require validation for the specific simulation or robot.
- Command saturation, sampling, smoothing, and state-estimation errors mean ideal continuous-time results from the source paper cannot be transferred to the complete software system without further analysis.
- A Gazebo or physical-robot validation should be reported only after it has actually been run and documented.

## Reference

Mera et al. (2020). *A sliding-mode based controller for trajectory tracking of perturbed Unicycle Mobile Robots*. **Control Engineering Practice**.

https://doi.org/10.1016/j.conengprac.2020.104548

## Project identity

**MeraTrack — Precision. Control. Motion.**

The project identity is MeraTrack. The ROS 2 package identifier remains `mera_burger` for compatibility with the current source code.
