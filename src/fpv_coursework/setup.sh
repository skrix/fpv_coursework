# Usage: source $WORKSPACE_FOLDER/fpv_coursework/src/fpv_coursework/setup.sh

if [ -z "$WORKSPACE_FOLDER" ]; then
    echo "WORKSPACE_FOLDER is not set. Example: export WORKSPACE_FOLDER=\$HOME/Labs"
    return 1
fi

if [ -n "$ZSH_VERSION" ]; then
    SHELL_EXT=zsh
else
    SHELL_EXT=bash
fi

ARDU_WS=${ARDU_WS:-$HOME/ardu_ws}
FPV_WS=$WORKSPACE_FOLDER/fpv_coursework

export GZ_VERSION=harmonic

source /opt/ros/humble/setup.$SHELL_EXT
source $ARDU_WS/install/setup.$SHELL_EXT

if [ -f $FPV_WS/install/setup.$SHELL_EXT ]; then
    source $FPV_WS/install/setup.$SHELL_EXT
else
    echo "fpv_coursework is not built: cd $FPV_WS && colcon build --symlink-install"
fi

export SDF_PATH=$ARDU_WS/install/ardupilot_gazebo/share:$SDF_PATH
export GZ_SIM_RESOURCE_PATH=$ARDU_WS/install/ardupilot_gazebo/share:$GZ_SIM_RESOURCE_PATH