#!/bin/bash

if [[ -f /etc/bash.bashrc ]]; then
    source /etc/bash.bashrc
fi

cd /work/repo
source /opt/ros/humble/setup.bash
if [[ -f /work/repo/install/setup.bash ]]; then
    source /work/repo/install/setup.bash
fi

export PS1="(euro-sim) ${PS1:-\\u@\\h:\\w\\$ }"

sim_build() {
    colcon build --base-paths src --symlink-install --packages-select \
        ros_custom_messages ros_can_interface jack_signal lidar_scripts mecanisme \
        vision_color_mapper eurobot2026_bt simulation eurobot_description eurobot_gazebo
    source /work/repo/install/setup.bash
}

sim_build_select() {
    if [[ "$#" -eq 0 ]]; then
        echo "usage: sim_build_select <package> [package...]" >&2
        return 1
    fi
    colcon build --base-paths src --symlink-install --packages-select "$@"
    source /work/repo/install/setup.bash
}

sim_blue() {
    ros2 launch simulation eurobot_graphical.launch.py mode:=blue_bt use_rviz:=true headless:=false
}

sim_yellow() {
    ros2 launch simulation eurobot_graphical.launch.py mode:=yellow_bt use_rviz:=true headless:=false
}

sim_static() {
    ros2 launch simulation eurobot_graphical.launch.py mode:=static_nav use_rviz:=true headless:=false
}

sim_sw_blue() {
    ros2 launch simulation software_only.launch.py mode:=blue_bt
}

sim_sw_yellow() {
    ros2 launch simulation software_only.launch.py mode:=yellow_bt
}

sim_sw_static() {
    ros2 launch simulation software_only.launch.py mode:=static_nav
}

sim_topics() {
    ros2 topic list | sort
}

sim_nodes() {
    ros2 node list | sort
}

sim_controllers() {
    ros2 control list_controllers
}

echo "Eurobot sim shell ready."
echo "Helpers: sim_build, sim_build_select <pkg>, sim_blue, sim_yellow, sim_static, sim_sw_blue, sim_sw_yellow, sim_sw_static, sim_topics, sim_nodes, sim_controllers"
