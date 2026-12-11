"""Check installed preparation resources without creating ROS nodes or publishers."""
import hashlib
import json
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory


REQUIRED = (
    'nav_car', 'course_navigation', 'nav2_bringup', 'nav2_map_server',
    'nav2_amcl', 'nav2_lifecycle_manager', 'nav2_msgs', 'slam_toolbox',
    'ros_gz_sim', 'ros_gz_bridge', 'ros_gz_image', 'robot_state_publisher',
)
RESOURCES = (
    'sdf/nav_world.sdf', 'sdf/nav_car.sdf', 'sdf/nav_bridge.yaml',
    'urdf/nav_car.urdf', 'launch/build_map.launch.py',
    'launch/self_map_nav.launch.py', 'param/nav2_params_initial.yaml',
    'map/slam_toolbox/map_1725111373.yaml',
    'map/slam_toolbox/map_1725111373.pgm',
)


def main():
    result = {'scope': 'package and resource preparation only',
              'ros_nodes_started': False, 'mapping_or_navigation_validated': False,
              'ros_distro': os.environ.get('ROS_DISTRO'), 'packages': {},
              'resources': {}, 'errors': []}
    for name in REQUIRED:
        try:
            share = Path(get_package_share_directory(name))
            root = ET.parse(share / 'package.xml').getroot()
            result['packages'][name] = {'prefix': get_package_prefix(name),
                                        'version': root.findtext('version')}
        except Exception as exc:
            result['errors'].append(f'{name}: {exc}')
    if 'nav_car' in result['packages']:
        share = Path(get_package_share_directory('nav_car'))
        for relative in RESOURCES:
            path = share / relative
            if path.is_file():
                result['resources'][relative] = hashlib.sha256(path.read_bytes()).hexdigest()
            else:
                result['errors'].append(f'missing installed resource: {path}')
    try:
        share = Path(get_package_share_directory('course_navigation'))
        result['preparation_scope'] = json.loads((share / 'config/preparation_scope.json').read_text())
        if not (share / 'README.md').is_file():
            result['errors'].append('course_navigation README is not installed')
    except Exception as exc:
        result['errors'].append(f'course_navigation installed resources: {exc}')
    if result['ros_distro'] != 'humble':
        result['errors'].append('ROS_DISTRO must be humble')
    for name in ('AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'PYTHONPATH', 'COLCON_PREFIX_PATH'):
        value = os.environ.get(name, '')
        if 'ros2_ws7' in value:
            result['errors'].append(f'old overlay found in {name}')
    if any('ros2_ws7' in p for p in sys.path):
        result['errors'].append('old overlay found in Python sys.path')
    result['pass'] = not result['errors']
    print(json.dumps(result, indent=2))
    return 0 if result['pass'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
