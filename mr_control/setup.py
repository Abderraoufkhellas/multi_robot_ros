from setuptools import find_packages, setup

package_name = 'mr_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='abderraouf',
    maintainer_email='khellas.abderraouf@gmail.com',
    description='Local planner (MPC/ORCA) and mission nodes',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'controller = mr_control.controller_node:main',
        ],
    },
)
