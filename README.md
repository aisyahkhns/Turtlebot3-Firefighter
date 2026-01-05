# TurtleBot3 Fire Detection and Extinguishing System

An autonomous fire detection and extinguishing system using TurtleBot3 robot with computer vision and LiDAR in ROS Gazebo simulation.

## Overview

This system enables a TurtleBot3 to autonomously search, approach, and extinguish fires. It uses camera for fire detection and LiDAR for navigation and obstacle avoidance.

### How It Works

```
SEARCH → APPROACH → EXTINGUISH → ESCAPE → SEARCH (repeat)
```

1. **SEARCH**: Robot rotates in place to look for fire
2. **APPROACH**: Moves toward detected fire while avoiding obstacles
3. **EXTINGUISH**: Stops at safe distance and puts out the fire
4. **ESCAPE**: Backs away from extinguished fire
5. **Repeat**: Returns to search mode for next fire

## Requirements

- Ubuntu 20.04 + ROS Noetic
- TurtleBot3 packages
- Python 3.8+
- OpenCV

## Installation

### 1. Install Dependencies

```bash
sudo apt-get update
sudo apt-get install -y ros-noetic-turtlebot3-* \
    ros-noetic-cv-bridge ros-noetic-move-base
pip3 install opencv-python numpy
```

### 2. Setup Workspace

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone <your-repo-url> tb3_fire
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

### 3. Configure TurtleBot3

```bash
echo "export TURTLEBOT3_MODEL=burger" >> ~/.bashrc
source ~/.bashrc
```

### 4. Make Scripts Executable

```bash
chmod +x ~/catkin_ws/src/tb3_fire/scripts/*.py
```

## How to Run

Open 5 terminals and run these commands:

**Terminal 1 - Gazebo:**
```bash
source ~/catkin_ws/devel/setup.bash
roslaunch turtlebot3_gazebo turtlebot3_world.launch
```

**Terminal 2 - Fire Detection:**
```bash
source ~/catkin_ws/devel/setup.bash
rosrun tb3_fire fire_detector_u.py
```

**Terminal 3 - Robot Control:**
```bash
source ~/catkin_ws/devel/setup.bash
rosrun tb3_fire fire_servo.py
```

**Terminal 4 - Extinguish Service:**
```bash
source ~/catkin_ws/devel/setup.bash
rosrun tb3_fire extinguish_server.py
```

**Terminal 5 - Navigation (Optional):**
```bash
source ~/catkin_ws/devel/setup.bash
roslaunch tb3_fire nav_slam.launch
```

The robot will now automatically search for and extinguish fires!

## System Components

**1. Fire Detector** (`fire_detector_u.py`)
- Detects fire using camera and HSV color filtering
- Publishes fire location and detection status

**2. Fire Servo** (`fire_servo.py`)
- Controls robot movement toward fire
- Uses LiDAR for distance and obstacle avoidance
- Triggers extinguish when close enough

**3. Extinguish Server** (`extinguish_server.py`)
- Service to remove fire model from Gazebo

## Troubleshooting

**Robot not moving?**
- Check if all nodes are running
- Verify: `rostopic echo /cmd_vel`

**Fire not detected?**
- Check camera topic: `rostopic echo /camera/rgb/image_raw`
- Verify detection: `rostopic echo /fire/detected`

**Extinguish fails?**
- Make sure Gazebo is running
- Check fire model name matches (default: "fire")

## Package Structure

```
tb3_fire/
├── scripts/
│   ├── fire_detector_u.py      # Fire detection
│   ├── fire_servo.py            # Robot control
│   └── extinguish_server.py     # Extinguish service
└── launch/
    └── nav_slam.launch          # Navigation setup
```

---

**Note**: This is a simulation project for educational purposes.
