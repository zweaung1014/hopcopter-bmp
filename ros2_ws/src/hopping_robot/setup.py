from setuptools import find_packages, setup

package_name = 'hopping_robot'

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
    maintainer='zweminhtetaung',
    maintainer_email='zweminhtetaung@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'hopcopter = hopping_robot.hopcopter:main',
            'odom_noise = hopping_robot.odom_noise_node:main',
        ],
    },
)
