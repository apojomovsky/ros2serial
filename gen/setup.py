# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""
The r2s-gen distribution.

Pip installs it, and colcon builds the same sources as an ament_python package.

The version comes from the package itself, where the release cut writes it, so
a wheel and a colcon build of one commit always agree.

The firmware trees the Arduino library stages travel through the installed
ROS shares (r2s_core, r2s_cpp, r2s_arduino), never through this sdist: the
package builds from its own directory, so setup.py stages nothing from
outside gen/.
"""

import sys
from pathlib import Path

from setuptools import find_packages
from setuptools import setup

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from r2s_gen.version import __version__  # noqa: E402

packages = find_packages(include=['r2s_gen', 'r2s_gen.*'])
package_dir = {}
package_data = {
    'r2s_gen': [
        'snapshots/README.md',
        'snapshots/*/*/msg/*.msg',
        'snapshots/*/*/srv/*.srv',
        'snapshots/*/*/action/*.action',
        'schema/*.json',
    ]
}

setup(
    name='r2s_gen',
    version=__version__,
    description='The ros2serial code generator',
    license='MIT',
    # The release stages the MIT licence and the third-party notices beside
    # setup.py, so the sdist and the wheel carry both as licence files. A
    # plain build from gen/ alone omits the missing names instead of
    # warning, and ships the same payload either way.
    license_files=[name for name in ('LICENSE', 'THIRD_PARTY_NOTICES') if (HERE / name).is_file()],
    # Plain `colcon test` runs pytest only for a package naming pytest as a
    # test dependency; without it colcon falls back to unittest, which
    # collects none of the pytest-style tests and fails the package (#1003).
    # A test extra declares that dependency where colcon's runner selection
    # reads it, unlike the deprecated tests_require spelling.
    extras_require={'test': ['pytest']},
    # The config pipeline reads YAML and validates it against the schema, so
    # a pip install carries both libraries. The floors track the
    # PYYAML_VERSION and JSONSCHEMA_VERSION pins in ci/versions.env, checked
    # by gen/tests/test_packaging.py; a pin bump moves them in the same PR.
    install_requires=['pyyaml>=6.0.3', 'jsonschema>=4.26.0'],
    packages=packages,
    package_dir=package_dir,
    package_data=package_data,
    python_requires='>=3.10',
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/r2s_gen']),
        ('share/r2s_gen', ['package.xml']),
    ],
    zip_safe=False,
    entry_points={
        'console_scripts': ['r2s-gen = r2s_gen.cli:main', 'r2s-arduino = r2s_gen.arduino:main']
    },
)
