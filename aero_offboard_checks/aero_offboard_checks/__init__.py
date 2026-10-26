# Copyright 2026 Max Gardenswartz
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Modular checks for offboard programs (telemetry freshness, MAVROS link, RTK fix, battery, rangefinder, clock sync) to refuse to arm or to land on; pure Python, no ROS."""

# Keep in sync with package.xml, setup.py and CHANGELOG.md (test/test_version.py checks).
__version__ = '0.1.0'
