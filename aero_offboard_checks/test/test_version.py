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

"""The version is written in four places; they must agree."""

import os
import re
import xml.etree.ElementTree as ET

from aero_offboard_checks import __version__

ROOT = os.path.join(os.path.dirname(__file__), '..')


def test_versions_match():
    package_xml = ET.parse(os.path.join(ROOT, 'package.xml')).getroot().findtext('version')
    with open(os.path.join(ROOT, 'setup.py')) as f:
        setup_py = re.search(r"version='([^']+)'", f.read()).group(1)
    with open(os.path.join(ROOT, 'CHANGELOG.md')) as f:
        changelog = re.search(r'^## (\S+)', f.read(), re.MULTILINE).group(1)
    assert __version__ == package_xml == setup_py == changelog
