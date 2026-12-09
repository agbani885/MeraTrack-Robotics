# MeraTrack — Project overview

## Objective
Implement and validate a sliding-mode trajectory-tracking controller for a TurtleBot3 Burger mobile robot using ROS 2.

## Main software components
- `mera_burger/controller.py`: controller parameter validation, robot-frame errors, sliding variables, feedback law, and curvature-preserving command limiting.
- `mera_burger/reference.py`: analytic circle and lemniscate reference states, including pose and velocity derivatives.
- `mera_burger/tracking_node.py`: ROS 2 adapter for odometry, command publishing, startup synchronisation, watchdog handling, clock resets, experiment lifecycle, and CSV logging.
- `config/tracking.yaml`: controller, reference, topic, timing, and output defaults.
- `launch/tracking.launch.py`: launch entry point and typed optional overrides.
- `test/`: pure Python controller/reference tests and ROS adapter/launch tests.

## Defence evidence checklist
Before presenting quantitative claims, document:
1. Exact ROS 2 and Gazebo versions and simulation world.
2. Robot model and relevant physical/simulation parameters.
3. Which CSV file belongs to which run and trajectory.
4. Whether a disturbance was injected; its mathematical model, magnitude, timing, and injection point.
5. Whether the run was numerical, Gazebo simulation, or physical-robot testing.
6. Evaluation metrics and how each metric was computed.

Do not infer physical-robot testing or disturbance conditions from directory names alone.
