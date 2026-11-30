# SPDX-License-Identifier: MPL-2.0
"""The repository has one version: CHANGELOG.md, every package.xml and aero_offboard_checks."""
import re
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def changelog_version() -> str:
    match = re.search(r'^## (\d+\.\d+\.\d+)$', (ROOT / 'CHANGELOG.md').read_text(), re.MULTILINE)
    assert match, 'CHANGELOG.md has no "## X.Y.Z" heading'
    return match.group(1)


def test_every_package_xml_matches_the_changelog() -> None:
    version = changelog_version()
    package_xmls = sorted(ROOT.glob('*/package.xml'))
    assert package_xmls
    for package_xml in package_xmls:
        assert ET.parse(package_xml).getroot().findtext('version') == version, package_xml


def test_aero_offboard_checks_matches_the_changelog() -> None:
    version = changelog_version()
    setup_py = (ROOT / 'aero_offboard_checks' / 'setup.py').read_text()
    init_py = (ROOT / 'aero_offboard_checks' / 'aero_offboard_checks' / '__init__.py').read_text()
    assert re.search(r"version='([^']+)'", setup_py).group(1) == version
    assert re.search(r"__version__ = '([^']+)'", init_py).group(1) == version
