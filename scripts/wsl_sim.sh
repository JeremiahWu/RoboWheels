#!/usr/bin/env bash
# Use one local physics server and gamepad for both independently closable viewers.
set -eo pipefail
cd "$(dirname "$0")/.."
state="$PWD/.local/sim"
mkdir -p "$state"
mode=${1:-both}

if [[ $mode == worker ]]; then
    source /opt/ros/humble/setup.bash
    source ros2_ws/install/local_setup.bash
    export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=43 QT_QPA_PLATFORM=xcb
    export IGN_IP=127.0.0.1 IGN_PARTITION=robowheels_wsl
    export IGN_GAZEBO_RESOURCE_PATH="$PWD/ros2_ws/install/robowheels_description/share"
    case "$2" in
        physics)
            exec ros2 launch robowheels_sim sim.launch.py gamepad:=true joy_dev:="$3" \
                world:="$state/world.sdf" web:=false foxglove:=false ;;
        rviz)
            echo "等待 Gazebo 关节状态..."
            timeout 45 ros2 topic echo /joint_states sensor_msgs/msg/JointState --once >/dev/null || {
                echo "未收到关节状态，请检查 journalctl --user -u robowheels-physics" >&2
                exit 1
            }
            exec rviz2 -d "$PWD/ros2_ws/install/robowheels_sim/share/robowheels_sim/config/control.rviz" \
                --ros-args -p use_sim_time:=true ;;
        gazebo)
            exec ign gazebo -g --gui-config "$state/closeup.config" ;;
    esac
    exit 2
fi

exec 9>"$state/start.lock"
flock 9
active() {
    systemctl --user is-active --quiet "robowheels-$1.service"
}
start_unit() {
    local name=$1
    if active "$name"; then return; fi
    systemd-run --user --collect --quiet --unit="robowheels-$name" \
        --working-directory="$PWD" --property=KillSignal=SIGINT --property=TimeoutStopSec=10 \
        --setenv="DISPLAY=$DISPLAY" --setenv="WAYLAND_DISPLAY=${WAYLAND_DISPLAY:-}" \
        /bin/bash "$PWD/scripts/wsl_sim.sh" worker "$name" "$device"
}
case "$mode" in
    stop)
        for name in gazebo rviz physics; do
            if active "$name"; then systemctl --user stop "robowheels-$name.service"; fi
        done
        echo "RoboWheels 已停止"
        exit 0 ;;
    rviz|gazebo|both) ;;
    *) echo "usage: $0 {rviz|gazebo|both|stop}" >&2; exit 2 ;;
esac

device=${JOY_DEV:-/dev/input/js0}
if [[ ! -r $device ]]; then
    echo "手柄 $device 尚未连接，连接后驱动会自动重试。" >&2
fi
if ! active physics; then
    source /opt/ros/humble/setup.bash
    (cd ros2_ws && colcon build --symlink-install --packages-select robowheels_description robowheels_sim)
    sed 's|<max_step_size>0.001</max_step_size>|<max_step_size>0.004</max_step_size>|' \
        ros2_ws/src/robowheels_sim/worlds/empty.sdf > "$state/world.sdf"
    start_unit physics
fi
if [[ $mode == gazebo || $mode == both ]]; then
    sed -e 's/show_again="true"/show_again="false"/' \
        -e 's|<camera_pose>.*</camera_pose>|<camera_pose>0.68 -0.76 0.68 0 0.36 2.297</camera_pose>|' \
        -e 's|<engine>ogre2</engine>|<engine>ogre</engine>|' \
        /usr/share/ignition/ignition-gazebo6/gui/gui.config > "$state/closeup.config"
    start_unit gazebo
fi
if [[ $mode == rviz || $mode == both ]]; then start_unit rviz; fi
echo "L1 左臂 | R1 右臂 | 左摇杆控制双肩轴，右摇杆控制肘和腕 | Start 双臂回零"
echo "R2 + 左摇杆开车 | ./stop_sim.sh 停止"
