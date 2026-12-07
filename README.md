# ROS 2 Robotics Internship Workspace

A ROS 2 workspace containing a simulated mobile robot, SLAM mapping launch files, and examples of custom ROS 2 messages, services, actions, and Quality of Service (QoS).

## Project Overview

This repository is organized as a ROS 2 workspace. Its packages demonstrate three main areas:

1. **Mobile robot simulation and mapping (`my_bot`)**
   - A differential-drive style robot description built with URDF/Xacro.
   - Robot meshes, a Gazebo Sim world, and an RViz configuration.
   - Gazebo-to-ROS topic bridges for robot commands, odometry, TF, and sensors.
   - SLAM Toolbox launch configurations for online synchronous, online asynchronous, and offline mapping.

2. **Custom transform message and QoS examples (`tf`)**
   - Defines a custom `Tf` message containing translation (`tx`, `ty`, `tz`) and orientation (`roll`, `pitch`, `yaw`).
   - Publishes and subscribes to the custom message on `my_transform`.
   - Includes a separate String-topic example demonstrating BEST_EFFORT and RELIABLE publisher settings and a BEST_EFFORT subscriber.

3. **Pose transformation service and action (`services` and `wheels`)**
   - `services` defines a `Values` service that calculates a new pose after applying a translation and rotation.
   - `wheels` defines a `CountUntil` action that performs the same kind of pose transformation while publishing intermediate feedback.
   - Both implementations use roll-pitch-yaw rotation matrices and homogeneous transformation matrices.

## Repository Structure

```text
ROS_INTERN_20-11-main/
└── src/
    ├── my_bot/
    │   ├── config/       # SLAM Toolbox parameter files
    │   ├── launch/       # Gazebo, robot spawn, and mapping launch files
    │   ├── meshes/       # Robot STL meshes
    │   ├── rviz/         # RViz configuration
    │   ├── urdf/         # Robot Xacro description
    │   └── worlds/       # Gazebo world (walled_garden.sdf)
    ├── services/
    │   ├── msgs/         # Values.srv
    │   └── src/          # Service server and client
    ├── tf/
    │   ├── msg/          # Tf.msg
    │   └── src/          # Message and QoS publishers/subscribers
    └── wheels/
        ├── action/       # CountUntil.action
        └── src/          # Action server and client
```

## Requirements

Install and source a ROS 2 distribution that is compatible with the Gazebo Sim / `ros_gz` packages available on your system.

The project uses these ROS 2 packages and tools:

- `ament_cmake` and `colcon`
- `rclpy` and `rclcpp`
- `rosidl_default_generators` and `rosidl_default_runtime`
- `geometry_msgs`, `std_msgs`, `sensor_msgs`, `nav_msgs`, `rosgraph_msgs`, and `tf2_msgs`
- `xacro`, `robot_state_publisher`, `tf2`, and `tf2_ros`
- `rviz2`
- `ros_gz_sim` and `ros_gz_bridge`
- `slam_toolbox`

Install any missing dependencies using the package manager for your ROS 2 distribution or `rosdep`.

## Build

Open a terminal, extract the repository, and enter the workspace root (the directory containing `src/`).

```bash
cd ROS_INTERN_20-11-main

# Source your installed ROS 2 distribution
source /opt/ros/<ros2_distro>/setup.bash

# Install package dependencies (run from the workspace root)
rosdep install --from-paths src --ignore-src -r -y

# Build all packages
colcon build

# Source the workspace overlay
source install/setup.bash
```

Replace `<ros2_distro>` with the name of the ROS 2 distribution installed on your computer (for example, the distribution directory under `/opt/ros/`).

If you open a new terminal, source both the ROS 2 installation and the workspace overlay again before running the nodes.

## Running the Examples

Run each command in a terminal after sourcing the ROS 2 installation and workspace overlay. For examples that require two nodes, use separate terminals.

### 1. Robot simulation

Launch the Gazebo world and ROS-Gazebo bridges:

```bash
ros2 launch my_bot world.launch.py
```

Launch the robot description, spawn the robot in Gazebo, and open RViz:

```bash
ros2 launch my_bot spawn.launch.py
```

### 2. SLAM mapping

Online asynchronous mapping:

```bash
ros2 launch my_bot online_async_mapping.launch.py
```

Online synchronous mapping:

```bash
ros2 launch my_bot online_sync_mapping.launch.py
```

Offline mapping:

```bash
ros2 launch my_bot offline_mapping.launch.py
```

The offline launch expects recorded sensor/odometry data to be available through ROS topics (typically by replaying a suitable rosbag with simulated time). Check the offline SLAM configuration and frame settings against the data being replayed.

### 3. Custom transform message

Start the publisher:

```bash
ros2 run tf publisher
```

Enter the translation and roll, pitch, and yaw values when prompted. The publisher converts the entered angles from degrees to radians and publishes once per second on `my_transform`.

In another terminal, start the subscriber:

```bash
ros2 run tf subscriber
```

The subscriber displays the received translation and orientation in radians and degrees.

### 4. QoS demonstration

Start the BEST_EFFORT subscriber:

```bash
ros2 run tf subscriber_QoS
```

Start the publisher using BEST_EFFORT reliability (the default):

```bash
ros2 run tf publisher_QoS
```

To use RELIABLE reliability, the publisher script accepts its own command-line options:

```bash
ros2 run tf publisher_QoS -- --reliable
```

Optional `--skip N` skips every Nth publication; `--skip 0` disables intentional skips. For example:

```bash
ros2 run tf publisher_QoS -- --reliable --skip 4
```

### 5. Pose transformation service

Start the service server:

```bash
ros2 run services server
```

In another terminal, run the client:

```bash
ros2 run services client
```

Enter the current position and orientation, followed by the translation and rotation to apply. Angles are entered in radians. Choose whether the action transform is expressed in the world frame or the object's local frame.

The service name is `transform_pose`.

### 6. Pose transformation action

Start the action server:

```bash
ros2 run wheels actionserver
```

In another terminal, run the action client:

```bash
ros2 run wheels actionclient
```

Enter the current pose, the transform to apply, the reference-frame choice, and the number of feedback steps. The client displays intermediate position feedback and the final transformed pose.

The action name is `count`.

## Transformation Convention

The service and action construct a 4 × 4 homogeneous transform from a translation vector and a roll-pitch-yaw rotation.

The rotation matrix follows:

```text
R = Rz(yaw) * Ry(pitch) * Rx(roll)
```

The transform composition depends on the selected reference frame:

- **World-frame action:** `T_new = T_action * T_point`
- **Object-local-frame action:** `T_new = T_point * T_action`

The service returns the final position and orientation. The action additionally publishes intermediate translation feedback and a progress value from 0 to 1.

## Useful ROS 2 Inspection Commands

```bash
# List active nodes
ros2 node list

# List topics
ros2 topic list

# Inspect a topic
ros2 topic info /my_transform

# Inspect the service
ros2 service list

# Inspect the action
ros2 action list

# Inspect available launch files for a package
ros2 pkg prefix my_bot
```

## Notes

- The repository contains source packages under `src/`; it does not include a prebuilt `install/` workspace. Build it locally with `colcon`.
- The ROS 2 distribution and Gazebo version are not specified in the repository. Use a compatible ROS 2 + Gazebo Sim installation and matching `ros_gz` packages.
- The robot simulation depends on the required Gazebo plugins, bridges, robot description resources, and sensor topics being available.
- If a launch or build command reports a missing dependency or resource, check the package dependencies and paths in the relevant package's `CMakeLists.txt`, `package.xml`, and launch files.
- The QoS example is intended to demonstrate publisher reliability settings and intentional message gaps; the subscriber in this repository is configured as BEST_EFFORT.

## License

No project license is specified in the package metadata. Add a license file and update the package metadata before redistributing the project.
