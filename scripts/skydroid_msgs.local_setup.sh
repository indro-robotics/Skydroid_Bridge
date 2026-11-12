# Sets the environment of skydroid_msgs alone, for the profile entry and for overlays built on this prefix.
# shellcheck shell=sh disable=SC1091,SC2034
case $- in *u*) _skydroid_msgs_u=1; set +u ;; *) _skydroid_msgs_u= ;; esac
if [ -r "@PREFIX@/share/skydroid_msgs/package.sh" ] && [ -r "@PREFIX@/share/skydroid_msgs/local_setup.sh" ]; then
    # ROS leaves AMENT_CURRENT_PREFIX at /opt/ros/humble, and the package hooks read it.
    COLCON_CURRENT_PREFIX="@PREFIX@"
    AMENT_CURRENT_PREFIX="@PREFIX@"
    . "@PREFIX@/share/skydroid_msgs/package.sh"
    unset AMENT_CURRENT_PREFIX
else
    case $- in *i*) echo "skydroid_msgs  build files missing in @PREFIX@. Run install.sh of the skydroid_bridge workspace." >&2 ;; esac
fi
if [ -n "$_skydroid_msgs_u" ]; then set -u; fi
unset _skydroid_msgs_u
