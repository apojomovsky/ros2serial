#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Merge normalized mutation results into one triage report.

Mull and mutmut speak different formats, so scripts/run-mutation.sh
normalizes each into {"component", "mutants": [{id, file, line, mutator,
outcome}]} before calling this: mull.json for the core, mutmut.json for
the generator, bridge.json for the ROS-free bridge harness, cpp.json for
the C++ layer harness. Only the results passed score: a leg that uploads
no result file leaves its suite at no data, which never fails the gate.
A suite split over several legs passes one result per leg, each naming its
part and how many there are: the parts score as one component, and a
component with a part missing reads incomplete and never fails the gate.
An optional --timings file maps each component, or each part of one, to
the wall seconds it took, which the report shows beside the score.
This script scores each component against the
floors in tools/robustness.yaml (which repeat docs/01-testing.md,
section 6), lists the surviving mutants that still need a test, and
records the acknowledged equivalents with their reasons. Without --gate
a low score only shows in the report; with it a measured score below its
floor fails, so the nightly run goes red. An area without results reads
no data and never fails. Malformed input always fails, so a broken
nightly run is loud.
"""

import argparse
import json
import sys
from pathlib import Path

import yaml

DEFAULT_FLOORS = Path(__file__).resolve().parent.parent / 'tools' / 'robustness.yaml'

# Every area the report scores, whether the nightly run measures it yet or
# not: an unmeasured area reads "no data" and never fails the gate.
COMPONENTS = ('core', 'cpp', 'gen', 'bridge')


def load_json(path):
    try:
        return json.loads(Path(path).read_text(encoding='utf-8'))
    except FileNotFoundError:
        sys.exit(f'mutation_triage: result file not found: {path}')
    except json.JSONDecodeError as exc:
        sys.exit(f'mutation_triage: result file is not valid JSON: {path}: {exc}')


def load_equivalent(path):
    try:
        entries = yaml.safe_load(Path(path).read_text(encoding='utf-8')) or []
    except FileNotFoundError:
        sys.exit(f'mutation_triage: equivalent file not found: {path}')
    known = {}
    for entry in entries:
        known[entry['mutant']] = entry['reason']
    return known


def timed_part(key):
    """The component and part a timings key names: 'gen-2' is ('gen', 2)."""
    component, dash, part = key.partition('-')
    if component not in COMPONENTS:
        return None
    if not dash:
        return component, 0
    if part.isascii() and part.isdigit() and int(part) > 0:
        return component, int(part)
    return None


def load_timings(path):
    try:
        timings = json.loads(Path(path).read_text(encoding='utf-8'))
    except FileNotFoundError:
        sys.exit(f'mutation_triage: timings file not found: {path}')
    except json.JSONDecodeError as exc:
        sys.exit(f'mutation_triage: timings file is not valid JSON: {path}: {exc}')
    if not isinstance(timings, dict):
        sys.exit(f'mutation_triage: timings file names no suite times: {path}')
    for component, seconds in timings.items():
        if timed_part(component) is None:
            sys.exit(f'mutation_triage: timings file names no component {component!r}: {path}')
        if not isinstance(seconds, int) or isinstance(seconds, bool) or seconds < 0:
            sys.exit(
                f'mutation_triage: timings file names no second count for {component}: {path}'
            )
    return timings


def timing_cell(timings, component):
    """The seconds of one component, one figure per part it ran in."""
    parts = sorted(
        (timed_part(key)[1], seconds)
        for key, seconds in timings.items()
        if timed_part(key)[0] == component
    )
    return ' + '.join(str(seconds) for _, seconds in parts) or 'n/a'


def load_floors(path):
    try:
        floors = yaml.safe_load(Path(path).read_text(encoding='utf-8'))['mutation_floors']
    except FileNotFoundError:
        sys.exit(f'mutation_triage: floors file not found: {path}')
    except (yaml.YAMLError, KeyError, TypeError) as exc:
        sys.exit(f'mutation_triage: floors file is not valid: {path}: {exc}')
    for component in COMPONENTS:
        if component not in floors:
            sys.exit(f'mutation_triage: floors file names no floor for {component}: {path}')
        if not isinstance(floors[component], int) or isinstance(floors[component], bool):
            sys.exit(
                f'mutation_triage: floors file names no integer floor for {component}: {path}'
            )
    return floors


def check_results(results, floors):
    for result in results:
        if result.get('component') not in floors:
            sys.exit(f'mutation_triage: unknown component: {result.get("component")!r}')
        for mutant in result.get('mutants', []):
            if mutant.get('outcome') not in ('survived', 'killed'):
                sys.exit(f'mutation_triage: unknown outcome for {mutant.get("id")!r}')


def check_parts(component, results):
    """Fail on results that cannot be the parts of one component."""
    counts = {result.get('parts') for result in results}
    if len(counts) > 1:
        sys.exit(f'mutation_triage: the results of {component} disagree on its parts')
    (count,) = counts
    if count is None:
        if len(results) > 1:
            sys.exit(f'mutation_triage: the results hold {component} twice')
        return
    owner = {}
    seen = set()
    for result in results:
        part = result.get('part')
        if part not in range(1, count + 1):
            sys.exit(f'mutation_triage: {component} has no part {part} of {count}')
        if part in seen:
            sys.exit(f'mutation_triage: the results hold part {part} of {component} twice')
        seen.add(part)
        for mutant in result.get('mutants', []):
            if owner.setdefault(mutant['id'], part) != part:
                sys.exit(f'mutation_triage: {mutant["id"]!r} is in two parts of {component}')


def merge_parts(results):
    """The mutants per component, and (measured, expected) per partial one."""
    grouped = {}
    for result in results:
        grouped.setdefault(result['component'], []).append(result)
    by_component = {}
    incomplete = {}
    for component, parts in grouped.items():
        check_parts(component, parts)
        count = parts[0].get('parts')
        if count is not None and len(parts) < count:
            incomplete[component] = (len(parts), count)
        by_component[component] = [m for result in parts for m in result.get('mutants', [])]
    return by_component, incomplete


def score(mutants):
    killed = sum(1 for mutant in mutants if mutant['outcome'] == 'killed')
    total = len(mutants)
    percent = 'n/a' if total == 0 else f'{100 * killed // total}%'
    return killed, total, percent


def gate_failures(by_component, floors, incomplete):
    failures = []
    for component in COMPONENTS:
        if component in incomplete:
            continue
        killed, total, percent = score(by_component.get(component, []))
        if total and 100 * killed // total < floors[component]:
            failures.append(
                f'mutation: {component} {percent} is below the floor {floors[component]}%'
            )
    return failures


def main():  # noqa: C901, PLR0915
    parser = argparse.ArgumentParser()
    parser.add_argument('--mull', default=None)
    parser.add_argument('--mutmut', action='append', default=[])
    parser.add_argument('--bridge', default=None)
    parser.add_argument('--cpp', default=None)
    parser.add_argument('--equivalent', required=True)
    parser.add_argument('--out', required=True)
    parser.add_argument('--timings', default=None)
    parser.add_argument('--gate', action='store_true')
    parser.add_argument('--floors', default=str(DEFAULT_FLOORS))
    args = parser.parse_args()
    floors = load_floors(args.floors)
    results = []
    if args.mull is not None:
        results.append(load_json(args.mull))
    results += [load_json(path) for path in args.mutmut]
    if args.bridge is not None:
        results.append(load_json(args.bridge))
    if args.cpp is not None:
        results.append(load_json(args.cpp))
    check_results(results, floors)
    timings = load_timings(args.timings) if args.timings is not None else {}
    known = load_equivalent(args.equivalent)
    by_component, incomplete = merge_parts(results)
    # The wall time each suite took, when the run measured it: one figure per
    # nightly leg, so the margin each keeps inside its timeout stays visible
    # beside its score. An unmeasured suite reads n/a and never fails.
    lines = ['# Mutation triage', '']
    lines += [
        '| Component | Killed | Total | Score | Floor | Status | Seconds |',
        '| --- | --- | --- | --- | --- | --- | --- |',
    ]
    for component in COMPONENTS:
        killed, total, percent = score(by_component.get(component, []))
        mark = (
            'ok'
            if total and 100 * killed // total >= floors[component]
            else ('below floor' if total else 'no data')
        )
        if component in incomplete:
            mark = 'incomplete: {} of {} parts'.format(*incomplete[component])
        seconds = timing_cell(timings, component)
        row = [component, killed, total, percent, f'{floors[component]}%', mark, seconds]
        lines.append('| ' + ' | '.join(str(cell) for cell in row) + ' |')
    lines += ['', '## Scores per file', '']
    lines += [
        '| Component | File | Killed | Total | Score | Status |',
        '| --- | --- | --- | --- | --- | --- |',
    ]
    for component in COMPONENTS:
        by_file = {}
        for mutant in by_component.get(component, []):
            by_file.setdefault(mutant['file'], []).append(mutant)
        for path in sorted(by_file):
            killed, total, percent = score(by_file[path])
            mark = 'ok' if 100 * killed // total >= floors[component] else 'below floor'
            lines.append(f'| {component} | {path} | {killed} | {total} | {percent} | {mark} |')
    survivors = [
        m for mutants in by_component.values() for m in mutants if m['outcome'] == 'survived'
    ]
    fresh = [m for m in survivors if m['id'] not in known]
    lines += ['', '## Acknowledged equivalents', '']
    if known:
        for mutant, reason in sorted(known.items()):
            status = (
                'seen'
                if any(m['id'] == mutant for m in survivors)
                else 'stale: names no surviving mutant'
            )
            lines.append(f'- {mutant}: {reason} ({status})')
    else:
        lines.append('None.')
    lines += ['', '## Needs triage', '']
    if fresh:
        for mutant in sorted(fresh, key=lambda m: m['id']):
            lines.append(f'- {mutant["file"]}:{mutant["line"]}: {mutant["mutator"]}')
    else:
        lines.append('None.')
    lines += ['']
    Path(args.out).write_text('\n'.join(lines), encoding='utf-8')
    if args.gate:
        failures = gate_failures(by_component, floors, incomplete)
        if failures:
            sys.exit('\n'.join(failures))


if __name__ == '__main__':
    main()
