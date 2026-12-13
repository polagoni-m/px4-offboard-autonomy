from setuptools import find_packages, setup

package_name = 'px4_offboard_eval'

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
    maintainer='polagoni-m',
    maintainer_email='polagoni-m@users.noreply.github.com',
    description='Recording, metrics and plots for px4_offboard_control SITL runs.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'recorder = px4_offboard_eval.recorder:main',
            'run_experiments = px4_offboard_eval.run_experiments:main',
            'analyze = px4_offboard_eval.analyze:main',
            'fit_velocity_lag = px4_offboard_eval.fit_velocity_lag:main',
            'animate = px4_offboard_eval.animate:main',
        ],
    },
)
