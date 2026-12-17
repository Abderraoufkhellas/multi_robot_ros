from setuptools import find_packages, setup

package_name = 'mr_perception'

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
    description='Lidar-based neighbour robot detection and tracking',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'ground_truth_neighbors = mr_perception.ground_truth_neighbors:main',
            'shared_neighbors = mr_perception.shared_neighbors:main',
        ],
    },
)
