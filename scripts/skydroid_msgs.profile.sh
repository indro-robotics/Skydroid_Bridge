# Adds skydroid_msgs, and no other skydroid_bridge package, to every non-root login shell.
# shellcheck shell=sh disable=SC1091
if [ "$(id -u)" != 0 ]; then
    _skydroid_msgs_have=
    _skydroid_msgs_ifs=$IFS
    IFS=:
    for _skydroid_msgs_p in ${AMENT_PREFIX_PATH:-}; do
        if [ -e "$_skydroid_msgs_p/share/ament_index/resource_index/packages/skydroid_msgs" ]; then
            _skydroid_msgs_have=1
        fi
    done
    IFS=$_skydroid_msgs_ifs
    if [ -z "$_skydroid_msgs_have" ] && [ -r "@PREFIX@/local_setup.sh" ]; then
        . "@PREFIX@/local_setup.sh"
    fi
    unset _skydroid_msgs_have _skydroid_msgs_ifs _skydroid_msgs_p
fi
