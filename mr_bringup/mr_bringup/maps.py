"""
Save the SLAM map of a scenario, in the scenario's coordinates.

    ros2 run mr_bringup save_map scenario_02_cross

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

import os
import subprocess
import sys

import yaml

from mr_bringup.scenario import load_scenario, mapping_robot


def shift_origin(map_info: dict, dx: float, dy: float) -> dict:
    """Map metadata (a map .yaml loaded as a dict) moved by (dx, dy) metres."""
    x, y, _ = map_info['origin']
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
    return os.path.join(os.path.dirname(os.path.realpath(installed)), 'maps')


def main():
    from mr_bringup.sim import find_scenario
    scenario = load_scenario(find_scenario(sys.argv[1]))
    robot = mapping_robot(scenario)
    name = (scenario.map_file or scenario.name).removesuffix('.yaml')   # the scenario's map
    base = os.path.join(source_maps_dir(), name)

    # map_saver_cli takes one map from /map and writes base.pgm and base.yaml.
    subprocess.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', base])
    with open(base + '.yaml') as f:
        info = shift_origin(yaml.safe_load(f), robot.x, robot.y)
    with open(base + '.yaml', 'w') as f:
        f.write(f'# SLAM map of {scenario.name}, mapped by {robot.name}. Origin shifted by '
                f'its start ({robot.x}, {robot.y}) to the scenario coordinates.\n')
        yaml.safe_dump(info, f, sort_keys=False, default_flow_style=None)
    print(f'Map saved: {base}.yaml and {base}.pgm')


if __name__ == '__main__':
    main()
