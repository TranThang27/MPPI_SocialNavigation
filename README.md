# MPPI_SocialNavigation

A TurtleBot 4 navigating among people, in Gazebo Classic simulation and on the real robot. People
are detected with a 2D LiDAR, their motion is predicted with a constant-velocity model, and the
predictions become social costs for both global planning and the MPPI controller in Nav2.

![System architecture](assets/architecture.png)

## Where each block of the figure lives

| Block | Code |
|---|---|
| **TurtleBot 4** (2D LiDAR, Odometry) | Simulation: `src/simulation/tb4_classic_description`. Real robot: `robot/hri` (runs on the Pi) |
| **Leg Detection → Kalman Filter Tracking** | `src/common/people_tracker` (`leg_tracker_node.cpp`, `tracking.cpp`) → topic `/people` |
| **Constant-Velocity Prediction** + **Asymmetric Gaussian G_j** | `src/common/social_nav_plugins/include/social_nav_plugins/people_model.hpp` |
| **Localization & Map** | Real robot: AMCL / SLAM in `src/real_robot/social_nav_real`. Simulation: ground-truth odometry |
| **Global Costmap + Social Layer** | `src/common/social_nav_plugins/src/social_layer.cpp` (band along each person's predicted path) |
| **A\* Planner** | Nav2 NavFn (`use_astar: true`), replanning at 10 Hz |
| **Local Costmap** | Nav2, LiDAR obstacles only (people are removed from the scan) |
| **Time-Aligned MPPI: Social Critics** | `DynamicHumanCritic` (personal space at the predicted time) and `SocialSpeedCritic` (slows down when approaching people) in `src/common/social_nav_plugins/src` |
| **MPPI Controller** | Nav2 MPPI. All parameters: `src/common/social_nav_bringup/config/nav2_turtlebot4.yaml` |

Parameters shared by simulation and the real robot: `src/common/social_nav_bringup/social_nav_bringup/robot_profile.py`.

## Installation

Ubuntu 22.04, ROS 2 Humble, Gazebo Classic 11.

```bash
sudo apt install ros-humble-desktop ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-gazebo-ros-pkgs ros-humble-slam-toolbox ros-humble-behaviortree-cpp \
  ros-humble-turtlebot4-description ros-humble-irobot-create-description
pip install -r requirements.txt

bash scripts/build.bash
```

Without sudo: `python3 scripts/prepare_deps.py` downloads the missing ROS packages into `.deps/`.

## Simulation

```bash
bash scripts/sim/run.bash                       # level 1, opens Gazebo + RViz
bash scripts/sim/run.bash world:=level3         # level1 .. level5
```

The robot drives to the level's goal on its own. Common arguments: `people_source:=ground_truth`
(people from the simulator instead of the leg tracker), `max_speed:=0.5`, `gui:=false`, `rviz:=false`.

| Level | Scenario |
|---|---|
| 1 | Empty room, one person crossing |
| 2 | Corridor, one person walking towards the robot |
| 3 | L-shaped corridor, a person appearing from behind the corner |
| 4 | Room with furniture, a standing group and walking people |
| 5 | Hall with a narrow door, 6 people |
