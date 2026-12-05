# FPV coursework: ArduPilot + ROS 2 + Gazebo

## Курсова робота: Програмно-апаратне забезпечення систем рухомих об’єктів
## Виконав: Шийка Андрій ІР-34 В-52

## Prerequisites

- Ubuntu 22.04
- Ardupilot
- Ardupilot SITL
- ROS2
- Gazebo


### Installs:
- https://ardupilot.org/dev/docs/SITL-setup-landingpage.html
- https://ardupilot.org/dev/docs/ros2-install.html
- https://ardupilot.org/dev/docs/ros2-gazebo.html

## Setup
`WORKSPACE_FOLDER` points to the folder that contains `fpv_coursework`. 

```bash
export WORKSPACE_FOLDER=$HOME/Labs
```

## Running

#### Terminal 1: the simulation:
```bash
source $WORKSPACE_FOLDER/fpv_coursework/src/fpv_coursework/setup.sh

ros2 launch ardupilot_gz_bringup iris_runway.launch.py
```


#### Terminal 2: the lab node:
```bash
source $WORKSPACE_FOLDER/fpv_coursework/src/fpv_coursework/setup.sh

ros2 run fpv_coursework flight_test
```
 
 
## Building
```bash
cd $WORKSPACE_FOLDER/fpv_coursework
colcon build --packages-select fpv_coursework --symlink-install
source install/setup.sh
```