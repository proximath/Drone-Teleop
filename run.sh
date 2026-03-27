PKG="$1"
colcon build
source ./install/local_setup.sh
ros2 run $PKG $PKG
