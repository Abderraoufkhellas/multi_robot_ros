"""
Save the SLAM map of a scenario, in the scenario's coordinates.

    ros2 run mr_bringup save_map scenario_02_cross
    ros2 run mr_bringup save_map scenario_02_cross --out ~/some/folder

A saved map is two files: <name>.pgm, a grey image of the grid (white free,
black occupied, grey unknown), and <name>.yaml, which says how to read it:
metres per pixel ("resolution") and where the image's lower-left pixel lies
in the map frame ("origin": x, y, yaw).

While mapping, slam_toolbox puts the map frame's (0, 0) where the robot
started. The mapping robot starts facing +x (see scenario.mapping_robot), so
the room is only shifted by the start position: adding that position to
"origin" puts the map in the scenario's coordinates, those of the Gazebo
world, the scenario starts and goals.
"""

import argparse
import os
import subprocess
import sys

import yaml

from mr_bringup.scenario import load_scenario, mapping_robot


def shift_origin(map_info: dict, dx: float, dy: float) -> dict:
    """Map metadata (a map .yaml loaded as a dict) moved by (dx, dy) metres."""
    x, y, yaw = map_info['origin']
    if abs(yaw) > 1e-9:
        raise ValueError('only maps with origin yaw 0 can be shifted')
    shifted = dict(map_info)
    shifted['origin'] = [round(x + dx, 6), round(y + dy, 6), 0.0]
    return shifted


def source_maps_dir() -> str:
    """
    mr_bringup/maps in the source folder, so the map can be committed.

    Built with --symlink-install, the installed package.xml is a link to the
    source one, which shows where the source folder is.
    """
    from ament_index_python.packages import get_package_share_directory
    installed = os.path.join(get_package_share_directory('mr_bringup'), 'package.xml')
    if not os.path.islink(installed):
        raise RuntimeError('cannot find the source folder (package not built with '
                           '--symlink-install): give the folder with --out')
    return os.path.join(os.path.dirname(os.path.realpath(installed)), 'maps')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('scenario', help='scenario name or .yaml path, as given to the launch')
    parser.add_argument('--robot', default='', help='robot that mapped (default: the first)')
    parser.add_argument('--name', default='', help='map file name (default: the scenario name)')
    parser.add_argument('--out', default='', help='folder (default: mr_bringup/maps in src)')
    args = parser.parse_args(argv)

    from mr_bringup.sim import find_scenario
    scenario = load_scenario(find_scenario(args.scenario))
    robot = mapping_robot(scenario, args.robot)
    out = os.path.expanduser(args.out) if args.out else source_maps_dir()
    os.makedirs(out, exist_ok=True)
    base = os.path.join(out, args.name or scenario.name)

    # map_saver_cli takes one map from /map and writes base.pgm and base.yaml.
    result = subprocess.run(
        ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', base,
         '--ros-args', '-p', 'use_sim_time:=true'])
    if result.returncode != 0 or not os.path.isfile(base + '.yaml'):
        sys.exit('map_saver_cli failed: is slam_mapping.launch.py running?')

    with open(base + '.yaml') as f:
        info = yaml.safe_load(f)
    info = shift_origin(info, robot.x, robot.y)
    with open(base + '.yaml', 'w') as f:
        f.write(f'# SLAM map of {scenario.name}, mapped by {robot.name}. Origin shifted by '
                f'its start ({robot.x}, {robot.y}) to the scenario coordinates.\n')
        yaml.safe_dump(info, f, sort_keys=False, default_flow_style=None)
    print(f'Map saved: {base}.yaml and {base}.pgm')


if __name__ == '__main__':
    main()
