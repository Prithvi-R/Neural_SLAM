from setuptools import find_packages, setup

package_name = 'pseudo_rgbd_slam'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='atomic',
    maintainer_email='atomic@todo.todo',
    description='Pseudo RGB-D SLAM ROS2 pipeline Python modules',
    license='Apache-2.0',
)
