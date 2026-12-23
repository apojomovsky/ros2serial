# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The generator's structural gates: small modules, public imports, no cycles.

Ticket 867 splits naming, formatting and descriptor emission out of topics:
no function exceeds 80 lines, no module reaches into another module's
underscore names, and the top-level imports form a DAG. The ruff gate for the
two complexity rules lives in the gen-local config, restating the root
selections, so this test pins that parity too.
"""

import ast
from pathlib import Path

import pytest
import tomllib

PACKAGE = Path(__file__).resolve().parent.parent / 'r2s_gen'
ROOT = Path(__file__).resolve().parent.parent.parent
MAX_LINES = 80
NEW_RULES = frozenset({'C901', 'PLR0915'})


def modules() -> list[Path]:
    """Return every generator source file, including the reference codec."""
    return sorted(PACKAGE.rglob('*.py'))


def module_name(path: Path) -> str:
    """Return the dotted module name of one file under the package."""
    return 'r2s_gen.' + '.'.join(path.relative_to(PACKAGE).with_suffix('').parts)


def test_no_function_exceeds_eighty_lines():
    """Every generator function fits in 80 lines, so no emitter needs splitting."""
    long = [
        f'{path.relative_to(PACKAGE)}:{node.lineno} {node.name} '
        f'({node.end_lineno - node.lineno + 1})'
        for path in modules()
        for node in ast.walk(ast.parse(path.read_text(encoding='utf-8')))
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
        and node.end_lineno - node.lineno + 1 > MAX_LINES
    ]
    assert not long, 'functions over 80 lines:\n' + '\n'.join(long)


def _top_level(tree: ast.Module):
    """Yield the top-level statements, skipping the TYPE_CHECKING block."""
    for node in tree.body:
        if isinstance(node, ast.If) and any(
            isinstance(test, ast.Name) and test.id == 'TYPE_CHECKING'
            for test in ast.walk(node.test)
        ):
            continue
        yield node


def _is_private(name: str) -> bool:
    """Tell whether a name is a private one: leading underscore, but no dunder."""
    return name.startswith('_') and not (name.startswith('__') and name.endswith('__'))


def _from_import_aliases(node: ast.ImportFrom, path: Path, bad: list[str]) -> dict[str, str]:
    """Map one from-import's aliases, flagging a private name taken from r2s_gen."""
    module = node.module or ''
    aliases: dict[str, str] = {}
    if module == 'r2s_gen' or module.startswith('r2s_gen.'):
        for name in node.names:
            if _is_private(name.name):
                bad.append(f'{path.name}: from {module} import {name.name}')
    if module == 'r2s_gen':
        for name in node.names:
            aliases[name.asname or name.name] = f'r2s_gen.{name.name}'
    elif module.startswith('r2s_gen.'):
        aliases[module.split('.')[1]] = module
    return aliases


def _module_aliases(tree: ast.Module, path: Path, bad: list[str]) -> dict[str, str]:
    """Map each module alias to its r2s_gen module, flagging private from-imports."""
    aliases: dict[str, str] = {}
    for node in _top_level(tree):
        if isinstance(node, ast.ImportFrom):
            aliases.update(_from_import_aliases(node, path, bad))
        elif isinstance(node, ast.Import):
            for name in node.names:
                if name.name.startswith('r2s_gen'):
                    aliases[(name.asname or name.name).split('.')[0]] = name.name
    return aliases


def _attribute_uses(tree: ast.Module, path: Path, aliases: dict[str, str], bad: list[str]) -> None:
    """Flag every attribute use of another module's underscore names."""
    for node in ast.walk(tree):
        if (
            isinstance(node, ast.Attribute)
            and isinstance(node.value, ast.Name)
            and node.value.id in aliases
            and _is_private(node.attr)
        ):
            bad.append(f'{path.name}: {node.value.id}.{node.attr}')


def test_no_cross_module_private_imports():
    """No module imports another module's underscore names, directly or by attribute."""
    bad: list[str] = []
    for path in modules():
        tree = ast.parse(path.read_text(encoding='utf-8'))
        aliases = _module_aliases(tree, path, bad)
        _attribute_uses(tree, path, aliases, bad)
    assert not bad, 'private cross-module uses:\n' + '\n'.join(sorted(set(bad)))


def _edges(path: Path) -> tuple[str, list[str]]:
    """Return one module's name and the r2s_gen modules its top level imports."""
    tree = ast.parse(path.read_text(encoding='utf-8'))
    here = module_name(path)
    package = here.rpartition('.')[0] if '.' in here else here
    deps: set[str] = set()
    for node in _top_level(tree):
        if isinstance(node, ast.ImportFrom) and node.module:
            if node.module == 'r2s_gen':
                deps.update(f'r2s_gen.{name.name}' for name in node.names)
            elif node.module.startswith('r2s_gen'):
                deps.add(node.module)
            elif node.level and node.module:
                deps.add(f'{package}.{node.module}')
            elif node.level:
                deps.update(f'{package}.{name.name}' for name in node.names)
        elif isinstance(node, ast.Import):
            deps.update(name.name for name in node.names if name.name.startswith('r2s_gen'))
    deps.discard(here)
    return here, sorted(deps)


def test_no_import_cycles():
    """The top-level imports form a DAG, so no cycle hides behind a local import."""
    graph = dict(_edges(path) for path in modules())
    order: dict[str, int] = {}
    stack: list[str] = []

    def visit(name: str) -> None:
        order[name] = 1
        stack.append(name)
        for dep in graph.get(name, []):
            if dep not in graph:
                continue
            state = order.get(dep, 0)
            if state == 1:
                cycle = ' -> '.join([*stack[stack.index(dep) :], dep])
                raise AssertionError(f'import cycle: {cycle}')
            if state == 0:
                visit(dep)
        stack.pop()
        order[name] = 2

    for name in graph:
        if order.get(name, 0) == 0:
            visit(name)


def _gen_ruff() -> dict:
    """Read the gen-local ruff settings."""
    path = PACKAGE.parent / 'pyproject.toml'
    return tomllib.loads(path.read_text(encoding='utf-8'))['tool']['ruff']


def test_gen_ruff_gate_selects_complexity_rules():
    """The gen-local gate enables the two complexity rules, wherever the package builds."""
    select = _gen_ruff()['lint']['select']
    assert NEW_RULES <= set(select)


def _root_ruff(root_config: Path) -> dict | None:
    """Read the root ruff settings, or None when this layout carries none."""
    if not root_config.is_file():
        return None
    return tomllib.loads(root_config.read_text(encoding='utf-8')).get('tool', {}).get('ruff')


def test_root_ruff_absent_when_the_root_config_has_no_ruff_table(tmp_path):
    """The mutation workspace swaps in a root config with no ruff table; that is not a failure."""
    config = tmp_path / 'pyproject.toml'
    config.write_text('[tool.mutmut]\nsource_paths = ["r2s_gen"]\n', encoding='utf-8')
    assert _root_ruff(config) is None
    assert _root_ruff(tmp_path / 'missing.toml') is None


def test_gen_ruff_gate_matches_root():
    """The gen-local gate restates the root selections, which include the complexity rules."""
    root = _root_ruff(ROOT / 'pyproject.toml')
    if root is None:
        pytest.skip('the checkout root carries no ruff settings in this build layout')
    local = _gen_ruff()
    assert NEW_RULES <= set(root['lint']['select'])
    assert set(local['lint']['select']) == set(root['lint']['select'])
    for section in (
        ('target-version',),
        ('line-length',),
        ('format', 'quote-style'),
        ('lint', 'flake8-quotes', 'inline-quotes'),
        ('lint', 'isort', 'force-single-line'),
    ):
        node, leaf = root, local
        for key in section:
            node, leaf = node[key], leaf[key]
        assert leaf == node, f'gen-local {".".join(section)} drifted from the root'
    # The root leaves the import roots at their default (the checkout root);
    # the gen-local config restates that root relative to gen/.
    assert local['src'] == ['..']
