import os

from setuptools import find_packages, setup

package_name = 'mr_bringup'

# Folders installed to share/mr_bringup/, keeping their sub-folders, so launch
# files find them with get_package_share_directory('mr_bringup').
DATA_DIRS = ['launch', 'config', 'worlds', 'maps', 'rviz']


def data_files_for(folder):
    """One (install_dir, files) entry per sub-folder of folder."""
    entries = []
    for root, _, files in os.walk(folder):
        paths = [os.path.join(root, f) for f in files if f != '.gitkeep']
        if paths:
            entries.append((os.path.join('share', package_name, root), paths))
    return entries


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ] + [entry for d in DATA_DIRS for entry in data_files_for(d)],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='abderraouf',
    maintainer_email='khellas.abderraouf@gmail.com',
    description='Launch files, scenarios, worlds, maps and configs for the TurtleBot3 fleet',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'save_map = mr_bringup.maps:main',
            'send_goals = mr_bringup.send_goals:main',
        ],
    },
)
