# CS193-final-project
Creating a robot with a lidar and IMU that can pathfind through an area crowded with people behaving according to a social force model. It will be able to navigate through the crowds of moving people without hitting anyone, going from some starting location to some target location.

## Problem
ROS2 is the industry standard framework for deploying code for robotics system. It consists of a system to publish and subscribe to topics. Gazebo is a widely used simulation that simulates realistic collisions, physics, and sensors. Using ROS2 and Gazebo is a common practice to develop initial software for robotic systems to rapidly test the control systems first in simulation, then on the robot. There are many advantages to this, as you can reproduce many hard to create scenarios in real life very easily in simulation, and you can rapidly develop and debug the code. I want to go into robotics in the future, but the problem is I have never used ROS2 or Gazebo before. This project solves the problem because I will learn a lot more about the 2 systems and how to use them in an actual project.

## How it works
- Crowd simulation, math helpers, and robot code written in C++
- Robot model (wheels, chassis, lidar sensor, IMU sensor) and walls written in a SDF file
- Crowd geometry dynamically inserted into SDF file
- physics and sensor simulation done in Gazebo (lidar detects where the people are, IMU tracks where robot is)
- C++ code communicates with Gazebo simulation through ROS2-GAZEBO bridge (ROS2 library node)
- parameters I can tune (crowd sim parameters, pathfinding algorithm parameters) stored in .YAML files that the C++ files read
- dependencies and compilation done with XML and CmakeLists.txt files
- RViz (part of the ROS2 library) for visualizing debug information (estimated velocity of each person, for example)
- launch file (to launch ROS2 nodes, gazebo simulation, RViz, and ROS2-GAZEBO bridge) written in python
- bash scripts to simplify process of compiling and running everything

the system diagram is in docs/cs193 project flow diagram.png

## Tech stack
- **Language:** C++20, Python, CMake, bash
- **Libraries:** ROS 2 Jazzy, Gazebo Harmonic, Eigen3, and standard libraries C++ libraries like std

## Overview
The project has 5 main pieces:
 - **Simulation**: Gazebo Harmonic handles physics, collisions, robot model, lidar, odometry
 - **Crowd node**: ROS2 node that creates people and updates them with social force model to avoid each other while reaching their goal
 - **Controller node**: ROS2 node that takes in the gazebo lidar data and plans the path the robot should take
 - **Plot costs node**: ROS2 node (python) that subscribes to a cost grid topic (most recent cost grid of pathplanner published by the controller node) and draws it. Also reads the controller_params.yaml file and updates the controller parameters for live tuning
 - **Visualization**: gazebo is just a simulation. For proper visualization of what is going on, RViz2 is used. The ROS2 nodes send whatever data that needs to be displayed to RViz2

 ## MVP scope
 - a gazebo simulation sdf file with robot config that has lidar and IMU sensors
 - a social force model to determine how people move towards their goal and avoid each other 
 - a path planning algorithm so the robot can navigate to its goal while avoiding people

## Setup

This project runs on Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic. It has only been tested
on Windows through WSL2, but a native Ubuntu 24.04 machine should work the same way (skip step 1).

A few terms you will see below:
- **ROS 2** is the framework the robot code is written in. Programs ("nodes") talk to each other by publishing messages on named topics.
- **Gazebo** is the physics simulator. It renders the robot, walls, and people, and simulates the lidar and IMU.
- **RViz** is a debug viewer that draws what the robot thinks is happening (lidar hits, estimated people, planned path).
- **The bridge** (`ros_gz_bridge`) relays data between Gazebo and ROS 2 so the nodes can read sensors and move the robot.
- A **workspace** is a folder (here `~/ros2_ws`) with a `src/` directory that ROS 2 build tools look in for packages. The repo has to live inside it.

**1. Install WSL2 with Ubuntu 24.04 (Windows only)**

Open PowerShell as administrator and run:
```powershell
wsl --install -d Ubuntu-24.04
```
Reboot if asked, then open the "Ubuntu 24.04" app from the Start menu. Every command below
is typed into that Ubuntu terminal, not PowerShell

**2. Install ROS 2 Jazzy**

Follow the official [ROS 2 Jazzy install guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
for Ubuntu (the "deb packages" route). Install the `ros-jazzy-desktop` variant, which
includes RViz. This takes a while.

**3. Install Gazebo, the ROS-Gazebo bridge, and build tools**

```bash
sudo apt update
sudo apt install -y ros-jazzy-ros-gz python3-colcon-common-extensions python3-rosdep build-essential cmake git
sudo apt install -y python3-matplotlib python3-numpy python3-pyqt5
```

Then set up rosdep
```bash
sudo rosdep init
rosdep update
```

**4. Make ROS available in your terminal**

```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc
```
This makes the `ros2` command and the ROS libraries visible in every new terminal

**5. Create the workspace and clone the repo**

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone <repo-url> cs193project
```
The folder must be named `cs193project` and live directly under `~/ros2_ws/src`: the scripts
find the workspace relative to their own location, and the aliases below hardcode this path.

**6. Install the project's dependencies**

```bash
cd ~/ros2_ws
rosdep install --from-paths src -y --ignore-src
```
This reads the `package.xml` files and installs anything missing (Eigen, message packages, etc.).

**7. Build**

```bash
~/ros2_ws/src/cs193project/scripts/build_sim.sh
```

**8. Run**

```bash
~/ros2_ws/src/cs193project/scripts/run_sim.sh
```

### What you should see

Two windows open after 30 to 60 seconds
- **Gazebo**: a 3D view with the robot, walls, and a crowd of cylinder-shaped people walking
  around. Press the play button at the bottom left if the simulation is paused.
- **RViz**: a 2D top-down view with lidar points, markers for each detected person with their
  estimated velocity, and the robot's planned path.

The robot should drive from its start to its goal while steering around the moving people.
Type Ctrl+C in terminal to stop everything

### Troubleshooting

**`ros2: command not found`** – ROS is not sourced in this terminal. Run
`source /opt/ros/jazzy/setup.bash`, or do step 4 so it happens automatically.

## Usage
All helpers live in `scripts/`. They source ROS and the workspace themselves, so they can be
run from any directory and any terminal.

| script | what it does |
|---|---|
| `scripts/run_sim.sh` | kills any leftover sim processes, then `ros2 launch crowd_sim sim.launch.py` (Gazebo, bridge, nodes, RViz) |
| `scripts/build_sim.sh` | builds `crowd_interfaces` + `crowd_sim`; `--asan` enables sanitizers, other args are passed to `colcon build` |
| `scripts/build_debug_sim.sh` | same as `build_sim.sh --asan` (sanitizer build for debugging crashes) |
| `scripts/build_run_sim.sh` | build, then run |
| `scripts/kill_sim.sh` | stops Gazebo (including the server, which survives Ctrl-C), the bridge, the nodes and RViz |
| `scripts/plot_costs.sh` | snapshots the planner's cost grid to `crowd_sim/tuning/` as a PNG; also applies `controller_params.yaml` changes live |

Optional: add short aliases to `~/.bashrc` so you can type `sim` instead of the full path:
```bash
alias sim='~/ros2_ws/src/cs193project/scripts/build_run_sim.sh'
alias simrun='~/ros2_ws/src/cs193project/scripts/run_sim.sh'
alias simkill='~/ros2_ws/src/cs193project/scripts/kill_sim.sh'
```
Run `source ~/.bashrc` (or open a new terminal) for the aliases to take effect.

## Project Structure
### 2 ROS2 packages
crowd_interfaces is a package defining custom message types
 - storing agent data
 - storing cost grid data

Crowd_sim is the main package
 - config holds all the .yaml files storing the parameters regarding the world, crowd, and pathfinding algorithm
 - gazebo_sim holds files for creating the world
 - include/crowd_sim is where all the header files are stored (ros2 convention)
 - launch holds the launch file that starts gazebo, ros2 nodes, and RViz (simrun calls this)
 - rviz holds the .rviz file that configures the RViz display
 - src holds all the actual logic regarding the crowd and the controller
 - tuning is where all the saved pngs go of the cost grid (created from the Plot costs node)
 - CMakeLists.txt and package.xml declare what dependencies are needed, what files need them, and how executables are created
 - docs is where all project documents go
 - scripts is folder containing all the bash scripts (and Plot costs node b/c I used it as a bash script)

### Project features:
 - building the layout of the sim and the robot config (sim_world.sdf.template, build_sdf.py)
 - custom message types for storing agent and cost grid data so ros2 can send info to gazebo (crowd_interfaces)
 - spawning and visualizing agents in gazebo and RViz2 (agent.cpp/.hpp, build_sdf.py, crowd_params.yaml)
 - using a social force model to update agents (agent.cpp/.hpp, crowd_params.yaml)
 - turning raw lidar data into estimated agent positions (lidar.cpp/.hpp)
 - using hungarian algorithm to estimate velocities of the agents (hundarian.hpp, match.hpp, planning_math.cpp/.hpp)
 - creating a path planning algorithm (planning_math.cpp/.hpp, path_planning.cpp/.hpp)
 - creating bash scripts to easily build, run, and kill the sim
 - creating ros2 services for utilities like resetting robot position, updating parameters, etc


## Roadmap (from start of project)
1. build my robot SDF and make sure it drives in gazebo with proper inertia and collisions with basic terminal 2. command to set speed for testing
3. add a 2D lidar to the robot and build a world with walls and ground planes
4. create a ROS package with a launch file that starts the gazebo sim and opens RVis
5. create a pedestrian model and a node that controls the pedestrian to move in a straight line and avoid other pedestrians (social force model)
6. use lidar data to estimate the positions and velocities of people
6. write the algorithm for the robot to pathfind around the moving people assuming constant commanded output

## Future Plans:
 - use smoothing algorithms to improve lidar position accuracy
 - use lidar to correct IMU drift by localizing off of walls for a better estiated robot position
 - create a small neural network where inputs are estimated positions and velocities of people and outputs are commanded speed and angular velocity and train it with reinforcement learning

## Demo Video Link:
https://youtu.be/-PRM_sSbG3A

