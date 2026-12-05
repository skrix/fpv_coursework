# Usage: source $WORKSPACE_FOLDER/fpv_coursework/setup.sh

if [ -n "$ZSH_VERSION" ]; then
    SHELL_EXT=zsh
else
    SHELL_EXT=bash
fi

export GZ_VERSION=harmonic
export PATH=/usr/lib/ccache:$PATH
export PATH=$PATH:$HOME/ardu_ws/Micro-XRCE-DDS-Gen/scripts

source /opt/ros/humble/setup.$SHELL_EXT
source $HOME/ardu_ws/install/setup.$SHELL_EXT
source $WORKSPACE_FOLDER/fpv_coursework/install/setup.$SHELL_EXT

export SDF_PATH=$HOME/ardu_ws/install/ardupilot_gazebo/share:$SDF_PATH
export GZ_SIM_RESOURCE_PATH=$HOME/ardu_ws/install/ardupilot_gazebo/share:$GZ_SIM_RESOURCE_PATH