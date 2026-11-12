"""The skydroid_cam_bridge console script runs a service role, a config verb or the ROS node."""

import sys

USAGE = '''usage: skydroid_cam_bridge core [--config-dir <dir>] [--legacy <cameras.yaml>]
       skydroid_cam_bridge ros
       skydroid_cam_bridge mavlink
       skydroid_cam_bridge init-config [--dir <dir>]
       skydroid_cam_bridge split-fleet <cameras.yaml> [--dir <dir>] [--dry-run]
       skydroid_cam_bridge --ros-args ...'''
CONFIG_VERBS = {'init-config': 'init', 'split-fleet': 'split'}


def main(argv=None) -> int:
    args = list(sys.argv[1:] if argv is None else argv)
    role = args[0] if args else ''
    if role in ('core', 'headless'):
        from .core import main as core_main
        return core_main(args[1:])
    if role in CONFIG_VERBS:
        from .config_store import main as config_main
        return config_main([CONFIG_VERBS[role]] + args[1:])
    if role == 'ros':
        from .adapter import ros_main
        return ros_main(args[1:])
    if role == 'mavlink':
        from .adapter import mavlink_main
        return mavlink_main(args[1:])
    if role in ('-h', '--help'):
        print(USAGE)
        return 0
    if role and not role.startswith('-'):
        print(f'skydroid_cam_bridge  {role} unknown. '
              'Run skydroid_cam_bridge core, ros, mavlink, init-config or split-fleet.', file=sys.stderr)
        return 2
    from .bridge_node import main as node_main
    node_main(None if argv is None else args)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
