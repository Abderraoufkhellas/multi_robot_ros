from setuptools import find_packages, setup

package_name = 'mr_evaluation'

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
    description='Metrics and evaluation of multi-robot runs',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'localization_check = mr_evaluation.localization_check:main',
            'path_check = mr_evaluation.path_check:main',
        ],
    },
)
