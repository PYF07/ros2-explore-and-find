# ROS 2 Explore and Find: Autonomous Search in an Unknown Apartment

This project demonstrates a robot that explores unknown rooms, finds an object, marks it on the map, and drives back, using ROS 2 Humble, SLAM Toolbox, Nav2, YOLOX, TurtleBot3, Gazebo, and RViz2.

The robot starts without a map. It decides on its own where to drive next, builds the map while driving, and searches with its camera.

It combines three earlier projects: [SLAM mapping](https://github.com/PYF07/ros2-slam-mapping), [autonomous navigation](https://github.com/PYF07/ros2-nav2-autonomous-navigation), and the [person follower](https://github.com/PYF07/ros2-person-follower).

## Demo

![Explore and Find Demo](media/demo.gif)

## Screenshots

Exploring. Blue is the open edge of the map, orange is space the camera has not checked yet:

![Exploring](media/exploring.png)

Object found:

![Object found](media/found.png)

The map the robot saves at the end:

![Result map](media/result_map.png)

## Features

* Frontier exploration without a given map
* Remembers what the camera has already seen, and also checks unseen corners
* Object detection with YOLOX-Nano on the CPU
* Object position from camera direction and LiDAR distance
* Marks the object only after several sightings at the same place
* Drives back to the start when it is done
* Saves the map with path and object as PNG, and the results as CSV

## Results

Measured in Gazebo simulation in a 10 x 8 m apartment with a corridor and four rooms. The object was placed in a different room each time. The robot does not know where it is.

| Object in | Found after | Total time | Driven | Position error | Back at start |
| --- | --- | --- | --- | --- | --- |
| Room 1 | 33 s | 59 s | 8.3 m | 7 cm | yes |
| Room 2 | 213 s | 258 s | 37.1 m | 12 cm | yes |
| Room 3 | 268 s | 318 s | 47.4 m | 11 cm | yes |
| Room 4, corner behind the bed | 327 s | 382 s | 54.8 m | 10 cm | yes |
| Room 4, second run | 373 s | 418 s | 59.7 m | 14 cm | yes |

The error is the distance to the true position of the object in the simulation. Times are simulated seconds.

## Problems and Solutions

### 1. The Map That Jumped

![SLAM problem](media/slam_problem.png)

In one run the map suddenly jumped by 1.8 m, and the object was marked in the wrong place. SLAM had confused two places that look alike and closed a wrong loop. The solution was to accept a loop closure only with a very good match and to limit how far it can move the map. See `config/slam_params.yaml`.

### 2. The Object in Plain Sight

In another run the robot stood in front of the object and did not recognize it. Up close, the top of the object was outside the picture. The solution was to tilt the camera up by 15 degrees, and to count a place as checked only if the camera saw it from at least 0.9 m away.

| Distance | Score, level camera | Score, tilted camera |
| --- | --- | --- |
| 1.0 m | 0.00 | 0.57 |
| 1.3 m | 0.22 | 0.78 |
| 1.7 m | 0.85 | 0.91 |

A detection counts from a score of 0.5.

## System

Tested with:

* ROS 2 Humble
* Nav2 1.1.20 and SLAM Toolbox 2.6.10
* TurtleBot3 Waffle Pi (camera tilted up by 15 degrees)
* Gazebo Classic 11
* OpenCV 5.0
* RViz2

The commands below are for Ubuntu 22.04.

## Dependencies

```bash
sudo apt update
sudo apt install ros-humble-navigation2 ros-humble-slam-toolbox ros-humble-turtlebot3-gazebo ros-humble-gazebo-ros-pkgs ros-humble-vision-msgs ros-humble-cv-bridge python3-opencv
```

## Build

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/PYF07/ros2-explore-and-find.git
cd ~/ros2_ws
colcon build --packages-select explore_and_find
source install/setup.bash
```

## Run the Project

### Terminal 1: Start Gazebo, SLAM, Nav2, the Detector, and RViz2

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch explore_and_find simulation.launch.py
```

### Terminal 2: Start the Mission

Wait until the first part of the map is visible in RViz2, then run:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch explore_and_find mission.launch.py
```

### Options

Put the object somewhere else (terminal 1):

```bash
ros2 launch explore_and_find simulation.launch.py object_x:=-4.4 object_y:=3.3
```

| Room | `object_x` | `object_y` |
| --- | --- | --- |
| 1 | -4.4 | 3.3 |
| 2 | 4.3 | 3.0 |
| 3 (default) | 4.3 | -3.2 |
| 4 | -4.4 | -3.5 |

`gui:=false` starts without the Gazebo window.

## How It Works

```text
WAITING → EXPLORING → APPROACHING → RETURNING → FINISHED
```

**Where to drive next:** the robot looks for two kinds of places. *Open edges* are free cells next to unknown space. *Unseen spots* are mapped, but the camera has not looked at them yet. It picks the place with the best mix of short way and large size, and gives up on a place after two failed tries.

**Where the object is:** the camera gives the direction, the LiDAR gives the distance in that direction. With the robot position from SLAM this becomes a point on the map. After 8 sightings within 0.4 m the object counts as found.

## Nodes and Topics

| Node | Job |
| --- | --- |
| `slam_toolbox` | Builds the map |
| Nav2 | Plans paths and drives |
| `detector_node` | Finds the object in the camera image |
| `mission_node` | Chooses goals, locates the object, controls the mission |

| Topic | Type | Used for |
| --- | --- | --- |
| `/map` | `nav_msgs/OccupancyGrid` | Map from SLAM |
| `/object_detections` | `vision_msgs/Detection2DArray` | Boxes of the object |
| `/object_image` | `sensor_msgs/Image` | Camera view with box and state |
| `/mission_markers` | `visualization_msgs/MarkerArray` | Open edges, unseen spots, object |
| `/travelled_path` | `nav_msgs/Path` | Path the robot has driven |

## Project Structure

```text
ros2-explore-and-find/
├── config/              # Mission, Nav2, and SLAM parameters
├── explore_and_find/    # Exploration, mission, and detector
├── launch/              # Simulation and mission
├── media/               # Demo and screenshots
├── models/              # Robot and object
├── rviz/
├── test/
├── weights/             # YOLOX-Nano model
├── worlds/              # Apartment
├── package.xml
├── setup.py
└── README.md
```

## Limits

* Simulation only, not yet tested on a real robot
* The simulated wheel odometry is nearly perfect, a real robot drifts more
* The robot searches for one object of a known class
* Narrow gaps cost time, because the robot stops for safety

## Future Improvements

* Test on a real TurtleBot3
* Drive towards the object as soon as it is seen from far away
* Search for several objects
* Pick up the object with a robot arm

## License

This project is licensed under the MIT License.

Third-party parts: YOLOX-Nano weights from [Megvii YOLOX](https://github.com/Megvii-BaseDetection/YOLOX) and the robot model based on [ROBOTIS turtlebot3_simulations](https://github.com/ROBOTIS-GIT/turtlebot3_simulations), both Apache License 2.0. The fire hydrant is by Cole Biesemeyer and Nate Koenig from [gazebo_models](https://github.com/osrf/gazebo_models), Creative Commons Attribution 3.0.

## Author

Parsa Yadollahi
