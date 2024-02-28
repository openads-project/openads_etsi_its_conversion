# ROS 2 Sample Package C++

This README was created using the README template from [docker-ros](https://github.com/ika-rwth-aachen/docker-ros/blob/main/templates/README.template.md)


The [`ad2etsi`](.) contains a sample C++ node [`SampleNode`](src/SampleNode.cpp) that supports the following ROS 2 functionality:
- [ROS 2 Sample Package C++](#ros-2-sample-package-c)
    - [sample\_package\_cpp/SampleNode](#ad2etsisamplenode)
      - [Subscribed Topics](#subscribed-topics)
      - [Published Topics](#published-topics)
      - [Services](#services)
      - [Actions](#actions)
      - [Parameters](#parameters)
  - [Usage of docker-ros Images](#usage-of-docker-ros-images)
    - [Available Images](#available-images)
    - [Default Command](#default-command)
    - [Environment Variables](#environment-variables)
    - [Launch Files](#launch-files)
    - [Configuration Files](#configuration-files)
    - [Additional Remarks](#additional-remarks)
  - [Lifecycle](#lifecycle)
  - [ROS 2 Common CLI Commands](#ros-2-common-cli-commands)
    - [Create a new package with a C++ node](#create-a-new-package-with-a-c-node)
    - [Create a new package with a Python node](#create-a-new-package-with-a-python-node)
    - [Build a selected package](#build-a-selected-package)
    - [Install all dependencies of a workspace](#install-all-dependencies-of-a-workspace)
    - [Run a node](#run-a-node)
    - [Launch a launch file](#launch-a-launch-file)
    - [Publish a message](#publish-a-message)
    - [Call a service](#call-a-service)
    - [Request an action goal](#request-an-action-goal)
  - [Functionality of launch.json and tasks.json](#functionality-of-launchjson-and-tasksjson)

### ad2etsi/SampleNode

#### Subscribed Topics

| Topic         | Type                                  | Description               |
| ------------- | ------------------------------------- | ------------------------- |
| `input_topic` | `sample_interfaces/msg/SampleMessage` | Echo the received message |

#### Published Topics

| Topic          | Type                                  | Description                                                              |
| -------------- | ------------------------------------- | ------------------------------------------------------------------------ |
| `output_topic` | `sample_interfaces/msg/SampleMessage` | Publish a `sample_interfaces::msg::SampleMessage` every `period` seconds |

#### Services

| Service   | Type                                  | Description     |
| --------- | ------------------------------------- | --------------- |
| `service` | `sample_interfaces/srv/SampleService` | Add two numbers |

#### Actions

| Action   | Type                                    | Description              |
| -------- | --------------------------------------- | ------------------------ |
| `action` | `sample_interfaces/action/SampleAction` | Compute Fibonnaci number |

#### Parameters

| Parameter       | Type     | Description                                                                           |
| --------------- | -------- | ------------------------------------------------------------------------------------- |
| `period`        | `double` | **[dynamic]** Period of publishing to `output_topic`                                  |
| `startup_state` | `int`    | State according to [lifecycle documentation](#lifecycle) in which the node is started |


## Usage of docker-ros Images

### Available Images

| Tag          | Description        |
| ------------ | ------------------ |
| `latest`     | latest version     |
| `latest-dev` | latest dev version |

### Default Command

```bash
ros2 launch ad2etsi sample_node_launch.py startup_state:=3
```

### Environment Variables

| Variable | Description |
| -------- | ----------- |

### Launch Files

| Package   | File                         | Path                                          | Description                                                                   |
| --------- | ---------------------------- | --------------------------------------------- | ----------------------------------------------------------------------------- |
| `ad2etsi` | `sample_node_launch.py`      | `/docker-ros/ws/install/share/ad2etsi/launch` | Default launch file starting a node                                           |
| `ad2etsi` | `sample_component_launch.py` | `/docker-ros/ws/install/share/ad2etsi/launch` | Default launch file starting a component in an internal or external container |

### Configuration Files

| Package   | File         | Path                                          | Description                 |
| --------- | ------------ | --------------------------------------------- | --------------------------- |
| `ad2etsi` | `params.yml` | `/docker-ros/ws/install/share/ad2etsi/config` | Parameters for launch files |

### Additional Remarks

- repeatedly publish a dynamic tranform using a `tf2_ros::TransformBroadcaster`;
- request and echo the dynamic transform in the subscriber callback using a `tf2_ros::TransformListener`;

## Lifecycle

ROS 2 lifecycle nodes introduce different states: 
  - unconfigured (1)
  - inactive (2)
  - active (3)
  - shutdown (4)

The `startup_state` parameter in python launch files defines the desired state at startup and can be set as launch argument as well. This automatically calls required transitions to reach the desired state.

In addition, manual triggering of a state transition is possible via ROS 2 service call or ROS 2 lifecycle CLI:
```
# configuring a ROS 2 lifecycle node
ros2 service call /ad2etsi_node/change_state lifecycle_msgs/srv/ChangeState "{transition: {id: 1}}"
# or
ros2 lifecycle set /ad2etsi_node configure
```

## ROS 2 Common CLI Commands

### Create a new package with a C++ node

```
ros2 pkg create --build-type ament_cmake --node-name sample_node ad2etsi
```

### Create a new package with a Python node

```
ros2 pkg create --build-type ament_python --node-name sample_node sample_python_pkg
```

### Build a selected package

```
colcon build --symlink-install --packages-up-to ad2etsi
```

### Install all dependencies of a workspace

```
rosdep install --ignore-src --from-paths src
```

### Run a node

```
ros2 run ad2etsi sample_node
```

### Launch a launch file

```
ros2 launch ad2etsi sample_node_launch.py
```

### Publish a message

```
ros2 topic pub ad2etsi_node/topic sample_interfaces/msg/SampleMessage "{s: 'Hello'}"
```

### Call a service

```
ros2 service call /service sample_interfaces/srv/SampleService "{a: 1, b: 2}"
```

### Request an action goal

```
ros2 action send_goal --feedback /action sample_interfaces/action/SampleAction "{n: 5}"
```

## Functionality of launch.json and tasks.json

The [`launch.json`](.vscode/launch.json) and [`tasks.json`](.vscode/tasks.json) files provide some useful commands:
- Build: Using the task `build` which automatically sets `--merge-install --symlink-install` and `RelWithDebInfo` build type
- Debug a C++ node: The `(gdb) Launch (merge-install)` starts a node and attaches to it. This functionality is provided by the VScode ROS extension, which is still quite buggy for ROS2.
- Debug a C++ node from a launch file: The `ROS: Launch File (merge-install)` starts a launch file and attaches to all nodes. This functionality is limited to relatively simple lauch files though, because the VScode ROS extension cannot handle complex ones yet.
- Debug a complex launch file: The `Debug launch file` task debugs a launch file itself without starting the nodes.
