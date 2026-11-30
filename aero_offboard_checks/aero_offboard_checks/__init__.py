# Copyright 2026 Max Gardenswartz
# SPDX-License-Identifier: MPL-2.0

"""
Modular checks for offboard programs, to refuse to arm or to land on.

Telemetry freshness, MAVROS link, RTK fix, battery, rangefinder, clock sync.
Pure Python, no ROS.
"""

# Keep in sync with the repository CHANGELOG.md and package.xml (test/test_versions.py).
__version__ = '2.0.0'
