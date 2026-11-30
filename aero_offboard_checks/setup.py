# Copyright 2026 Max Gardenswartz
# SPDX-License-Identifier: MPL-2.0

from setuptools import setup

package_name = 'aero_offboard_checks'

setup(
    name=package_name,
    version='2.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Max Gardenswartz',
    maintainer_email='mgardenswartz@ufl.edu',
    description='Modular checks for offboard programs, to refuse to arm or to land on',
    license='MPL-2.0',
    extras_require={'test': ['pytest']},
)
