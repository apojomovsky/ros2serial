# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Worst-case stack budgets: static analysis from .su files and the call graph.

avr-gcc -fstack-usage writes one .su file per compiled unit; avr-objdump -d
gives the call edges from call, rcall and tail-jump targets. The core allows
no recursion and no indirect calls (the zone check enforces both), so the deepest path from an
entry is the static worst case. Functions without .su data (precompiled
Arduino core, libc) count as zero and are listed as unknown; dynamic frames
are listed, not summed. The measured table below stands the painted simavr
peak next to this figure; it is report-only and never judged.
"""

import argparse
import bisect
import json
import os
import re
import subprocess
import sys
from collections import Counter
from pathlib import Path

import size_report

OBJDUMP = os.environ.get('R2S_AVR_OBJDUMP', 'avr-objdump')
CXXFILT = os.environ.get('R2S_AVR_CXXFILT', 'avr-c++filt')

LABEL = re.compile(r'^([0-9a-fA-F]+)\s+<([^>]+)>:')
INSN = re.compile(r'^\s*([0-9a-fA-F]+):')
CALL = re.compile(r'\s(call|rcall|jmp|rjmp)\s+[^\n;]*;\s*0x([0-9a-fA-F]+)(?:\s*<([^>]+)>)?')
OFFSET = re.compile(r'\+0x[0-9a-fA-F]+$')
LOCATION = re.compile(r'^(.*?):([0-9]+):([0-9]+):(.+)$')
OPERATOR = re.compile(r'\boperator(?:\(\)|(?: (?:new|delete))? ?\[\]|[^\w\s(]+| [^(]+)')
INTEGER = re.compile(r'\b(long long|long|short) (unsigned )?int\b')
CONSTANT = re.compile(r'(?:\([\w ]+\))?(?<![\w.])(-?\d+)[ul]*\b')
CLONE = re.compile(r'(?<=\w)\.(?:constprop|isra|part)\..*$')
CLONE_NUMBER = re.compile(r'(?<=\.constprop)\.\d+$')


def _spell(text: str) -> str:
    """One spelling for what avr-gcc and avr-c++filt write differently.

    Integer types read long unsigned int against unsigned long, constants 5
    against 5u or (unsigned char)5, pointers const char* against char const*.
    """
    text = INTEGER.sub(lambda m: (m.group(2) or '') + m.group(1), text)
    text = CONSTANT.sub(r'\1', text)
    text = re.sub(r'\bconst ((?:unsigned )?(?:long long|[\w:]+))', r'\1 const', text)
    return re.sub(r'(?<=>) (?=>)|(?<=\w) (?=\[)', '', text)


def _qualified(signature: str) -> str:
    """The qualified name in a signature, without return type and parameters.

    Spaces and parentheses inside template arguments belong to the name, and
    so do the brackets of an operator.
    """
    depth = start = at = 0
    while at < len(signature):
        operator = OPERATOR.match(signature, at)
        if operator:
            at = operator.end()
            continue
        char = signature[at]
        if char == '(' and depth == 0:
            break
        if char == ' ' and depth == 0:
            start = at + 1
        depth += {'<': 1, '>': -1}.get(char, 0)
        at += 1
    return signature[start:at]


def _canon(name: str) -> str:
    """The link name: C++ signatures and return types stripped.

    avr-gcc records C++ frames with their full signature, while objdump
    labels the same function demangled; both reduce to the qualified name.
    avr-gcc also names a template by its parameters and lists the arguments
    in a trailing [with T = ...] note, where the demangled name carries the
    arguments in place. A parameter the qualified name does not mention is
    the function's own, so its argument goes at the end.
    An anonymous namespace takes the .su spelling, which holds no bracket
    that would end the name.
    """
    name = name.replace('(anonymous namespace)', '{anonymous}')
    signature, _, note = name.partition(' [with ')
    qualified = _qualified(signature)
    values = {}
    for binding in note.removesuffix(']').split('; ') if note else []:
        parameter, _, value = binding.partition(' = ')
        values[parameter.rsplit(' ', 1)[-1]] = value
    own = dict(values)

    def argument(match: re.Match) -> str:
        own.pop(match.group(), None)
        return values.get(match.group(), match.group())

    qualified = re.sub(r'(?<![\w:])\w+(?![\w:])', argument, qualified)
    if own:
        qualified += f'<{", ".join(own.values())}>'
    return _spell(qualified)


class StackError(Exception):
    """The stack inputs cannot be used as given."""


def _keep_larger(sizes: dict, found: dict) -> None:
    """Add frames to sizes; a name recorded twice keeps its larger frame.

    The .su files cannot tell two clones of one function apart, nor two
    static functions of one name, so only the larger frame is safe for both.
    """
    for name, frame in found.items():
        if name not in sizes or frame[0] > sizes[name][0]:
            sizes[name] = frame


def _frame(sizes: dict, name: str) -> tuple | None:
    """The frame recorded for a linked function, or None.

    avr-gcc drops the number of a constant-propagation clone: the linked
    send_ack.constprop.2 is send_ack.constprop in the .su file of a C unit.
    A C++ unit records any clone under the plain function name.
    """
    for known in (name, CLONE_NUMBER.sub('', name), CLONE.sub('', name)):
        if known in sizes:
            return sizes[known]
    return None


def parse_su(text: str) -> dict:
    """Map function names to (frame bytes, static or dynamic) from .su text.

    Two generations of the format exist: the old name:size:kind lines and
    the newer location lines, where tabs separate file:line:col:name from the
    size and the kind.
    """
    sizes: dict = {}
    for line in text.splitlines():
        if not line.strip():
            continue
        fields = line.split('\t')
        if len(fields) == 3:
            located = LOCATION.match(fields[0])
            if located is None:
                raise StackError(f'not a .su line: {line[:120]}')
            name = _canon(located.group(4))
            number, kind = fields[1], fields[2]
        elif len(line.split(':')) == 3:
            name, number, kind = line.split(':')
            name = _canon(name)
        else:
            raise StackError(f'not a .su line: {line[:120]}')
        if not number.isdigit():
            raise StackError(f'not a .su line: {line[:120]}')
        if kind == 'static':
            _keep_larger(sizes, {name: (int(number), 'static')})
        elif kind.startswith('dynamic'):
            _keep_larger(sizes, {name: (int(number), 'dynamic')})
        else:
            raise StackError(f'unknown .su frame kind in: {line[:120]}')
    return sizes


def _demangle(names: set) -> dict:
    """Demangle Itanium names in one c++filt run; unknown lines pass through."""
    mangled = sorted(n for n in names if n.startswith('_Z'))
    if not mangled:
        return {}
    try:
        proc = subprocess.run(
            [CXXFILT], input='\n'.join(mangled), capture_output=True, text=True, check=False
        )
    except OSError as error:
        raise StackError(f'{CXXFILT} cannot run: {error}') from error
    if proc.returncode != 0:
        raise StackError(f'{CXXFILT} failed: {proc.stderr.strip()[:200]}')
    demangled = proc.stdout.splitlines()
    pairs = zip(mangled, demangled, strict=False)
    if len(demangled) != len(mangled):
        raise StackError(f'{CXXFILT} answered {len(demangled)} lines for {len(mangled)} names')
    return dict(pairs)


def _name_nodes(addresses: dict) -> dict:
    """Name the function at each address, one node per function.

    Static functions in different files and C++ overloads reduce to one name.
    Each of them carries its address, so a jump from one to another stays an
    edge instead of reading as a jump inside one function.
    """
    demangled = _demangle(set(addresses.values()))
    names = {at: _canon(demangled.get(raw, raw)) for at, raw in addresses.items()}
    shared = Counter(names.values())
    return {at: f'{name}@{at}' if shared[name] > 1 else name for at, name in names.items()}


def _target_node(
    op: str, address: str, annotated: str | None, addresses: dict, nodes: dict, entries: list
) -> str | None:
    """The node a call or jump targets, or None."""
    if address in nodes:
        return nodes[address]
    held = bisect.bisect_right(entries, int(address, 16))
    holder = f'{entries[held - 1]:x}' if held else None
    label = OFFSET.sub('', annotated) if annotated is not None else None
    # objdump names a jump target inside a function after the nearest symbol,
    # which can be an absolute one such as __stack, so the function that
    # holds the address gives the name.
    if op in ('jmp', 'rjmp') or label in addresses.values():
        return nodes[holder] if holder is not None else None
    return _canon(label) if label is not None else None


def parse_calls(text: str, tails: dict | None = None) -> dict:  # noqa: C901
    """Map callers to callees from avr-objdump -d output.

    When tails is given, it receives the callees a caller reaches only by a
    tail jump: the caller's frame is already popped there, so the path
    through that edge does not add the caller's frame.
    """
    addresses = {}
    for line in text.splitlines():
        match = LABEL.match(line)
        if match:
            addresses[match.group(1).lower().lstrip('0') or '0'] = match.group(2)
    nodes = _name_nodes(addresses)
    entries = sorted(int(address, 16) for address in addresses)

    calls: dict[str, list[str]] = {}
    jumped: dict[str, set[str]] = {}
    called: dict[str, set[str]] = {}
    caller = None
    at = 0
    for line in text.splitlines():
        label = LABEL.match(line)
        if label:
            # The vector table's jumps are interrupt entries, not calls. A
            # guarded call to an absent weak function compiles to a jump to
            # address 0, so following them would report a false cycle.
            start = label.group(1).lower().lstrip('0') or '0'
            caller = None if label.group(2) == '__vectors' else nodes[start]
            continue
        insn = INSN.match(line)
        if insn is not None:
            at = int(insn.group(1), 16)
        if caller is None:
            continue
        # A call whose target is the next instruction is a dead call the
        # linker relaxed away, unless a function starts there, in which case
        # the callee genuinely follows its caller.
        match = CALL.search(line)
        if not match:
            continue
        op, target, annotated = match.group(1), match.group(2), match.group(3)
        address = target.lower().lstrip('0') or '0'
        callee = _target_node(op, address, annotated, addresses, nodes, entries)
        if callee is not None:
            # A jump to another function is a tail call: the callee runs in
            # the caller's frame slot, so it is an edge. A jump back into
            # the same function is control flow, never a call.
            if op in ('jmp', 'rjmp') and callee == caller:
                continue
            instruction = 4 if op in ('call', 'jmp') else 2
            if int(address, 16) == at + instruction and address not in nodes:
                continue
            # A call into the middle of its own caller is folded identical
            # code the linker shared, not recursion, since real recursion
            # enters at the start address.
            if callee == caller and address not in nodes:
                continue
            if op in ('jmp', 'rjmp'):
                jumped.setdefault(caller, set()).add(callee)
            else:
                called.setdefault(caller, set()).add(callee)
            if callee not in calls.setdefault(caller, []):
                calls[caller].append(callee)
    if tails is not None:
        for name, targets in jumped.items():
            only = targets - called.get(name, set())
            if only:
                tails[name] = only
    return calls


def worst_stack(sizes: dict, calls: dict, entries: list, tails: dict | None = None) -> dict:
    """The deepest static path from the entries, with gaps listed.

    A callee in tails[name] is reached by a tail jump, after the caller popped
    its frame, so that edge adds only the callee's own depth.
    """
    tails = tails or {}
    best: dict = {'total': 0, 'path': [], 'unknown': [], 'dynamic': [], 'cycles': []}
    unknown: set[str] = set()
    dynamic: set[str] = set()

    def visit(name: str, stack: list) -> tuple[int, list]:
        if name in stack:
            best['cycles'].append(stack[stack.index(name) :] + [name])
            return 0, []
        frame = _frame(sizes, name.split('@')[0])
        size, kind = frame or (0, 'static')
        if frame is None:
            unknown.add(name)
        elif kind == 'dynamic':
            dynamic.add(name)
            size = 0
        depth, path = size, [name]
        for callee in calls.get(name, []):
            child_depth, child_path = visit(callee, stack + [name])
            held = 0 if callee in tails.get(name, ()) else size
            if held + child_depth > depth:
                depth, path = held + child_depth, [name] + child_path
        return depth, path

    for entry in entries:
        depth, path = visit(entry, [])
        if depth > best['total']:
            best['total'], best['path'] = depth, path
    best['unknown'] = sorted(unknown)
    best['dynamic'] = sorted(dynamic)
    return best


def _run(tool: str, *args: str) -> str:
    try:
        proc = subprocess.run([tool, *args], capture_output=True, text=True, check=False)
    except OSError as error:
        raise StackError(f'{tool} cannot run: {error}') from error
    if proc.returncode != 0:
        raise StackError(f'{tool} {" ".join(args)} failed: {proc.stderr.strip()[:200]}')
    return proc.stdout


def static_worst(elf: str, su_root: Path) -> dict:
    """The worst static stack for one ELF with .su files under su_root."""
    sizes: dict = {}
    for path in sorted(su_root.rglob('*.su')):
        _keep_larger(sizes, parse_su(path.read_text(encoding='utf-8')))
    if not sizes:
        raise StackError(f'no .su files under {su_root}')
    tails: dict = {}
    calls = parse_calls(_run(OBJDUMP, '-d', elf), tails)
    return worst_stack(sizes, calls, ['main'], tails)


def _stack_source(build_dir: Path, key: str) -> Path:
    """The ELF whose frames the stack number is computed from.

    Arduino ships link-time optimized firmware, under which avr-gcc writes no
    .su files, so the budget builds each sketch again without LTO under
    stack/ and analyzes that build. The cmake firmware carries no LTO, so its
    shipped ELF is analyzed directly.
    """
    stacked = build_dir / 'stack' / key
    if stacked.is_file():
        return stacked
    return build_dir / key


def collect(build_dir: Path) -> dict:
    """Worst static stack per firmware, keyed like the size measurements."""
    elfs = [
        p
        for p in sorted(build_dir.rglob('*.elf'))
        if 'build' not in p.relative_to(build_dir).parts
        and 'stack' not in p.relative_to(build_dir).parts
    ]
    elfs += sorted(
        p for p in build_dir.rglob('hello_cmake') if p.is_file() and os.access(p, os.X_OK)
    )
    if not elfs:
        raise StackError(f'no firmware under {build_dir}')
    stacks = {}
    for elf in sorted(elfs):
        name = elf.relative_to(build_dir).as_posix()
        # The AVR call-graph analysis cannot read Xtensa, Arm or RISC-V
        # firmware: the ESP32, STM32, RP2040 and CH32V builds report flash
        # and RAM only, so they skip the stack analysis.
        machine = size_report.elf_machine(elf)
        if machine in (size_report.EM_XTENSA, size_report.EM_ARM, size_report.EM_RISCV):
            continue
        source = _stack_source(build_dir, name)
        if not source.is_file():
            raise StackError(f'no stack build for {name}')
        sizes: dict = {}
        for path in sorted(source.parent.rglob('*.su')):
            # CMake probes the compiler beside the firmware and its .su names
            # its own main, so only the firmware frames count.
            if any('CompilerId' in part for part in path.parts):
                continue
            _keep_larger(sizes, parse_su(path.read_text(encoding='utf-8')))
        if not sizes:
            raise StackError(f'no .su files beside {source}')
        tails: dict = {}
        calls = parse_calls(_run(OBJDUMP, '-d', str(source)), tails)
        stacks[name] = worst_stack(sizes, calls, ['main'], tails)
    return stacks


def check_stacks(stacks: dict, budgets: dict) -> list:
    """One line per breached stack budget or call cycle; unbudgeted is skipped."""
    problems = []
    for name, worst in stacks.items():
        limits = budgets.get('firmware', {}).get(name)
        if limits is None:
            continue
        for cycle in worst.get('cycles', []):
            problems.append(f'{name}: call cycle {" -> ".join(cycle)} makes the stack unbounded')
        if 'stack' not in limits:
            continue
        if worst.get('total', 0) > limits['stack']:
            problems.append(f'{name}: stack {worst["total"]} exceeds budget {limits["stack"]}')
    return problems


STATIC_HEADER = 'static stack (non-LTO -fstack-usage rebuild)'
MEASURED_HEADER = 'measured stack (shipped LTO firmware)'


def measured_table(statics: dict, measured: dict) -> str:
    """A report-only table: painted peaks next to the static worst case.

    The headers name which binary each column comes from, since the static
    figure is computed from a non-LTO rebuild while the peak is painted on
    the shipped firmware. Firmware with no measurement reads n/a; nothing
    here is ever judged, so a missing peak warns but never fails.
    """
    rows = [f'| firmware | {STATIC_HEADER} | {MEASURED_HEADER} |', '| --- | --- | --- |']
    for name in sorted(set(statics) | set(measured)):
        static = str(statics[name]) if name in statics else 'n/a'
        peak = str(measured[name]) if name in measured else 'n/a'
        rows.append(f'| {name} | {static} | {peak} |')
    return '\n'.join(rows) + '\n'


def markdown_table(stacks: dict, budgets: dict, base: dict | None = None) -> str:
    """A PR comment table: head worst case against base and budget."""
    rows = ['| firmware | stack | stack budget |', '| --- | --- | --- |']
    for name in sorted(stacks):
        worst = stacks[name]
        cell = str(worst.get('total', '?'))
        if base is not None and name in base:
            head, ref = worst.get('total', '?'), base[name].get('total', '?')
            if isinstance(head, int) and isinstance(ref, int) and head != ref:
                cell = f'{head} ({head - ref:+d} vs base {ref})'
            else:
                cell += f' (base {ref})'
        if worst.get('unknown'):
            cell += f'; unknown: {", ".join(worst["unknown"][:3])}'
            if len(worst['unknown']) > 3:
                cell += ', ...'
        if worst.get('dynamic'):
            cell += f'; dynamic: {", ".join(worst["dynamic"][:3])}'
            if len(worst['dynamic']) > 3:
                cell += ', ...'
        budget = budgets.get('firmware', {}).get(name, {}).get('stack', 'n/a')
        rows.append(f'| {name} | {cell} | {budget} |')
    return '\n'.join(rows) + '\n'


def main(argv: list | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    collect_cmd = sub.add_parser('collect', help='collect worst stacks under a build directory')
    collect_cmd.add_argument('--build-dir', required=True)
    collect_cmd.add_argument('--out', required=True)
    check_cmd = sub.add_parser('check', help='judge stacks against budgets')
    check_cmd.add_argument('--stack', required=True)
    check_cmd.add_argument('--budgets', required=True)
    check_cmd.add_argument('--base')
    check_cmd.add_argument('--markdown')
    args = parser.parse_args(argv)
    if args.command == 'collect':
        try:
            data = collect(Path(args.build_dir))
        except (StackError, OSError) as error:
            print(f'stack_report: error: {error}', file=sys.stderr)
            return 1
        Path(args.out).write_text(json.dumps(data, indent=2) + '\n', encoding='utf-8')
        return 0
    try:
        from size_report import load_budgets

        stacks = json.loads(Path(args.stack).read_text(encoding='utf-8'))
        budgets = load_budgets(Path(args.budgets))
        problems = check_stacks(stacks, budgets)
    except (OSError, ValueError, StackError) as error:
        print(f'stack_report: error: {error}', file=sys.stderr)
        return 1
    if args.markdown:
        base = None
        if args.base:
            try:
                base = json.loads(Path(args.base).read_text(encoding='utf-8'))
            except (OSError, ValueError) as error:
                print(f'stack_report: error: {error}', file=sys.stderr)
                return 1
        Path(args.markdown).write_text(markdown_table(stacks, budgets, base), encoding='utf-8')
    for problem in problems:
        print(problem)
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())
