# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The isolated-build tree helpers: checkout trees, installed shares and vector skips."""

import sys
import types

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
