# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The isolated-build tree helpers: checkout trees, installed shares and vector skips."""

import re
import sys
import types
from pathlib import Path

import pytest
import support


def test_the_tests_run_from_a_checkout_here():
    if not support.in_checkout():
        pytest.skip('an isolated build stages one package, not a checkout')
    assert support.in_checkout(), 'these unit tests run from the checkout'


def test_checkout_tree_finds_a_checked_in_file():
    if not support.in_checkout():
        pytest.skip('an isolated build stages one package, not a checkout')
    found = support.checkout_tree('gen', 'tests', 'support.py')
    assert found is not None and found.is_file()


def test_checkout_tree_is_none_for_a_missing_tree():
    assert support.checkout_tree('no', 'such', 'tree') is None


def test_checkout_tree_is_none_outside_a_checkout(tmp_path, monkeypatch):
    monkeypatch.setattr(support, '_anchor', lambda: tmp_path)
    assert support.checkout_tree('core', 'include') is None


def test_core_tree_prefers_the_checkout():
    assert support.core_tree('include') is not None


def _fake_ament(monkeypatch, shares: dict):
    """Serve get_package_share_directory from a throwaway module."""
    module = types.ModuleType('ament_index_python.packages')

    class PackageNotFoundError(Exception):
        pass

    def get_package_share_directory(package):
        try:
            return str(shares[package])
        except KeyError:
            raise PackageNotFoundError(package) from None

    module.PackageNotFoundError = PackageNotFoundError
    module.get_package_share_directory = get_package_share_directory
    monkeypatch.setitem(sys.modules, 'ament_index_python', types.ModuleType('ament_index_python'))
    monkeypatch.setitem(sys.modules, 'ament_index_python.packages', module)


def test_core_tree_falls_back_to_the_installed_share(tmp_path, monkeypatch):
    monkeypatch.setattr(support, '_anchor', lambda: tmp_path)
    include = tmp_path / 'share' / 'r2s_core' / 'core' / 'include'
    include.mkdir(parents=True)
    _fake_ament(monkeypatch, {'r2s_core': tmp_path / 'share' / 'r2s_core'})
    assert support.core_tree('include') == include


def test_installed_tree_is_none_for_a_missing_package(tmp_path, monkeypatch):
    monkeypatch.setattr(support, '_anchor', lambda: tmp_path)
    _fake_ament(monkeypatch, {})
    assert support.installed_tree('r2s_core', 'core') is None


def test_vector_files_list_the_checkout_vectors():
    assert support.vector_files('messages'), 'the checkout carries message vectors'


def test_vector_files_skip_when_the_vectors_are_absent(tmp_path):
    (params,) = support.vector_files('messages', vectors_dir=tmp_path)
    assert params.id == 'no-vectors'
    assert any(mark.name == 'skip' for mark in params.marks)


def test_vector_cases_skip_when_the_vectors_are_absent(tmp_path):
    (params,) = support.vector_cases('crc', vectors_dir=tmp_path)
    assert params.id == 'no-vectors'
    assert any(mark.name == 'skip' for mark in params.marks)


def _staged_cpp_include(root: Path) -> Path:
    """An installed cpp include tree shaped like the real one: the r2s layer only."""
    include = root / 'share' / 'r2s_cpp' / 'cpp' / 'include'
    (include / 'r2s').mkdir(parents=True)
    (include / 'r2s' / 'action.hpp').write_text('// staged action layer\n', encoding='utf-8')
    return include


def _staged_core_include(root: Path) -> Path:
    """An installed core include tree shaped like the real one: headers only."""
    include = root / 'share' / 'r2s_core' / 'core' / 'include'
    (include / 'r2s').mkdir(parents=True)
    (include / 'r2s' / 'r2s.h').write_text('// staged core header\n', encoding='utf-8')
    return include


def test_cpp_headers_skip_when_the_share_lacks_the_top_headers(tmp_path, monkeypatch):
    """A header-less include tree is never a compile input: the test skips instead."""
    monkeypatch.setattr(support, '_anchor', lambda: tmp_path)
    _staged_cpp_include(tmp_path)
    _fake_ament(monkeypatch, {'r2s_cpp': tmp_path / 'share' / 'r2s_cpp'})

    with pytest.raises(pytest.skip.Exception):
        support.require_cpp_headers('ros2serial.h', 'r2s/action.hpp')


def test_cpp_headers_resolve_from_a_complete_tree(tmp_path, monkeypatch):
    monkeypatch.setattr(support, '_anchor', lambda: tmp_path)
    include = _staged_cpp_include(tmp_path)
    (include / 'ros2serial.h').write_text('// staged top header\n', encoding='utf-8')
    _fake_ament(monkeypatch, {'r2s_cpp': tmp_path / 'share' / 'r2s_cpp'})

    assert support.require_cpp_headers('ros2serial.h', 'r2s/action.hpp') == include


def test_core_headers_skip_when_the_share_lacks_them(tmp_path, monkeypatch):
    monkeypatch.setattr(support, '_anchor', lambda: tmp_path)
    include = tmp_path / 'share' / 'r2s_core' / 'core' / 'include'
    include.mkdir(parents=True)
    _fake_ament(monkeypatch, {'r2s_core': tmp_path / 'share' / 'r2s_core'})

    with pytest.raises(pytest.skip.Exception):
        support.require_core_headers('r2s/r2s.h')


def test_core_headers_resolve_from_a_complete_tree(tmp_path, monkeypatch):
    monkeypatch.setattr(support, '_anchor', lambda: tmp_path)
    include = _staged_core_include(tmp_path)
    _fake_ament(monkeypatch, {'r2s_core': tmp_path / 'share' / 'r2s_core'})

    assert support.require_core_headers('r2s/r2s.h') == include


def test_cpp_headers_skip_when_no_share_is_installed(tmp_path, monkeypatch):
    monkeypatch.setattr(support, '_anchor', lambda: tmp_path)
    _fake_ament(monkeypatch, {})

    with pytest.raises(pytest.skip.Exception):
        support.require_cpp_headers('ros2serial.h')


def test_core_headers_skip_when_no_share_is_installed(tmp_path, monkeypatch):
    monkeypatch.setattr(support, '_anchor', lambda: tmp_path)
    _fake_ament(monkeypatch, {})

    with pytest.raises(pytest.skip.Exception):
        support.require_core_headers('r2s/r2s.h')


_SIBLING_USE = re.compile(r"ROOT\s*/\s*['\"](core|cpp|ports|examples|spec|rosidl|bridge)")

_MODULE_SKIP = re.compile(r'pytestmark\s*=\s*pytest\.mark\.skipif\(\s*checkout_tree\(')

_LINE_GUARD = (
    'require_checkout',
    'checkout_tree',
    'in_checkout',
    'require_core_tree',
    'require_cpp_tree',
    'require_core_headers',
    'require_cpp_headers',
    'installed_tree',
    'is_dir',
    'is_file',
    'exists(',
)


def test_no_gen_test_input_reaches_a_checkout_sibling():
    """Every checkout-sibling use goes through a helper that skips in isolation."""
    tests = Path(__file__).parent
    offenders = sorted(
        f'{path.name}:{number}: {line.strip()}'
        for path in tests.glob('test_*.py')
        for number, line in enumerate(path.read_text(encoding='utf-8').splitlines(), 1)
        if _SIBLING_USE.search(line)
        and not _MODULE_SKIP.search(path.read_text(encoding='utf-8'))
        and not any(guard in line for guard in _LINE_GUARD)
    )
    assert offenders == [], (
        'gen tests naming checkout siblings without an isolated skip:\n' + '\n'.join(offenders)
    )
