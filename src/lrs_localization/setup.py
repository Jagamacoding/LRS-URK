# Copyright (c) 2026 STU FEI URK
# SPDX-License-Identifier: MIT
from glob import glob
from setuptools import find_packages, setup

setup(
    name='lrs_localization', version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[('share/ament_index/resource_index/packages', ['resource/lrs_localization']),
                ('share/lrs_localization', ['package.xml', 'README.md']),
                ('share/lrs_localization/config', glob('config/*.yaml')+glob('config/*.config')),
                ('share/lrs_localization/launch', glob('launch/*.launch.py'))],
    install_requires=['setuptools', 'numpy'], zip_safe=True,
    maintainer='xGajdosJ', maintainer_email='119427883+Jagamacoding@users.noreply.github.com',
    description='Own eight-state filter and localization experiments.', license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['sensor_monitor = lrs_localization.monitor:main',
                                      'estimator = lrs_localization.estimator:main']},
)
