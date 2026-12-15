from setuptools import find_packages, setup

package_name = 'arm_task_manager'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wassim',
    maintainer_email='wassimragoubi10@gmail.com',
    description='Planning scene setup and task manager for the sorting arm',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'scene_setup = arm_task_manager.scene_setup:main',
            'pick_place_test = arm_task_manager.pick_place_test:main',
            'task_manager = arm_task_manager.task_manager:main',
        ],
    },
)
