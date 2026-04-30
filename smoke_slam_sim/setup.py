from setuptools import setup

package_name = 'smoke_slam_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    install_requires=['setuptools'],
    entry_points={
        'console_scripts': [
            'smoke_toggle = smoke_slam_sim.smoke_toggle:main',
        ],
    },
)
