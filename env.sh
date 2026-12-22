# Source this file from a fresh terminal or before launching Chapter 11.
if [ -r "$HOME/robot_ws/lab11-env.sh" ]; then
    source "$HOME/robot_ws/lab11-env.sh"
else
    source /opt/ros/humble/setup.bash
fi
for ch11_overlay in lab10 lab11; do
    ch11_root="$HOME/robot_ws/$ch11_overlay-dependencies/unpacked"
    ch11_prefix="$ch11_root/opt/ros/humble"
    if [ -d "$ch11_prefix/share" ]; then
        export CMAKE_PREFIX_PATH="$ch11_prefix:$ch11_root/usr${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
    fi
done
export ROS_DOMAIN_ID=41 IGN_PARTITION=ch11_41
export LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=xcb
ch11_workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ -r "$ch11_workspace/install/local_setup.bash" ]; then
    source "$ch11_workspace/install/local_setup.bash"
fi
