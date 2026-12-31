#!/usr/bin/env python3
"""Rename the tree to the *_v3 packages released for ROS Humble and Jazzy.

v2 already owns depthai_ros_driver, depthai_bridge, ... (and depthai) on Humble and
Jazzy, so v3 is released there under *_v3 names. This rewrites a checkout in place:
package names, include directories, Python modules, CMake targets and the
depthai-core submodule (depthai -> depthai_v3). C++ namespaces stay unchanged,
except for the generated depthai_ros_msgs one, which follows the package name.

Usage: prepare_v3_release.py [repo_root]
"""
from pathlib import Path
import re
import subprocess
import sys

PACKAGES = ('depthai_ros_driver', 'depthai_bridge', 'depthai_ros_msgs', 'depthai_examples',
            'depthai_filters', 'depthai_descriptions')
CPP_NAMESPACES = ('depthai_ros_driver', 'depthai_bridge', 'depthai_filters')
# Their headers stay at include/<package>_v3/<package>/, so include paths keep the old name.
KEEP_INCLUDE_DIR = ('depthai_bridge', 'depthai_filters')
# A package name, also as the prefix of CMake variables such as depthai_ros_msgs_TARGETS.
NAME = re.compile(r'(?<![\w-])(%s)(?![a-z0-9]|_(?!TARGETS|INCLUDE_DIRS|LIBRARIES)\w)' % '|'.join(PACKAGES))
RENAMED_PATHS = ('depthai_ros_driver/include/depthai_ros_driver', 'depthai_ros_driver/depthai_ros_driver',
                 'depthai_descriptions/env-hooks/depthai_descriptions.dsv.in',
                 'depthai_descriptions/env-hooks/depthai_descriptions.sh.in')
TEXT_SUFFIXES = {'.txt', '.cmake', '.xml', '.py', '.cpp', '.hpp', '.h', '.in', '.yaml', '.yml', '.xacro',
                 '.urdf', '.sh', '.dsv', '.rviz', '.md', '.rst', '.json', '.launch', '.msg', '.srv', '.action'}


def rename(match, text, cmake, path_suffix):
    name, start, end = match.group(1), match.start(), match.end()
    before = text[max(0, start - 16):start]
    if name in KEEP_INCLUDE_DIR and (text.startswith('/', end) or before.endswith('}/')):
        return name
    # C++ namespaces; in CMake only quoted class names, so depthai_bridge::depthai_bridge targets are renamed.
    if name in CPP_NAMESPACES and text.startswith('::', end) and (not cmake or before.endswith('"')):
        return name
    if not cmake and name in CPP_NAMESPACES and before.endswith('namespace '):
        return name
    # Source-tree paths: the top-level package directories keep their names.
    if path_suffix == '.py' and before.endswith(("ROOT / '", 'python3 ')):
        return name
    return name + '_v3'


def rewrite(text, path):
    cmake = path.name == 'CMakeLists.txt' or path.suffix == '.cmake'
    text = NAME.sub(lambda m: rename(m, text, cmake, path.suffix), text)
    text = re.sub(r'\bdepthai::core\b', 'depthai_v3::core', text)
    if cmake:
        text = re.sub(r'(?<![\w:/.$-])depthai(?![\w:/.-])', 'depthai_v3', text)
    text = re.sub(r'(<(?:\w+_)?depend\b[^>]*>)depthai(</)', r'\1depthai_v3\2', text)
    if path.suffix in ('.msg', '.srv'):
        # Lyrical dropped geometry_msgs/Pose2D; Humble and Jazzy keep the released interface.
        text = text.replace('vision_msgs/Pose2D', 'geometry_msgs/Pose2D')
    if path.parent.name == 'depthai-ros':
        text = re.sub(r'(?<![\w/.-])depthai-ros(?![\w/.-])', 'depthai_ros_v3', text)
    return text


def tracked_files(root):
    out = subprocess.run(['git', 'ls-files', '-z'], cwd=root, check=True, capture_output=True).stdout
    return [root / p for p in out.decode().split('\0') if p and not p.startswith('external/')]


def main(root):
    for path in tracked_files(root):
        if path.is_symlink() or not path.is_file() or 'fixtures' in path.parts:
            continue
        if path.suffix in TEXT_SUFFIXES or path.name == 'CMakeLists.txt':
            text = path.read_text()
            new = rewrite(text, path)
            if new != text:
                path.write_text(new)

    for relative in RENAMED_PATHS:
        path = root / relative
        path.rename(path.with_name(NAME.sub(r'\1_v3', path.name)))

    core = root / 'external/depthai-core'
    if (core / 'package.xml').exists():
        package = core / 'package.xml'
        package.write_text(package.read_text().replace('<name>depthai</name>', '<name>depthai_v3</name>', 1))
        cmake = core / 'CMakeLists.txt'
        cmake.write_text(re.sub(r'set\(DEPTHAI_PROJECT_NAME "depthai"\)', 'set(DEPTHAI_PROJECT_NAME "depthai_v3")',
                                cmake.read_text(), count=1))


if __name__ == '__main__':
    main(Path(sys.argv[1] if len(sys.argv) > 1 else Path(__file__).resolve().parents[1]).resolve())
