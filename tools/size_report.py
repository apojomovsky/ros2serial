# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Flash and RAM budgets: measure firmware ELFs and check them against budgets.yaml.

avr-size prints the Berkeley text/data/bss split. Flash holds the image
(the code plus the initialized data image) and static RAM holds data plus
bss, except on ESP32 firmware, where RAM sums the .dram0.data, .dram0.bss
and .noinit sections from size -A: the Berkeley data plus bss sweeps in
the linker script's NOBITS reservation sections (over half a megabyte on
the S3), while the DRAM sum is the Global variables count arduino-cli
prints. The kept text-plus-data flash figure runs a little above the
Sketch size arduino-cli prints (32 bytes on button_led for the S3).
Xtensa firmware (the ESP32 builds) measures through the matching
xtensa-esp32-elf-size, and RISC-V firmware (the CH32V builds) through
riscv-none-elf-size, whose Berkeley tables read the same way. Firmware
the budgets file does not name is reported, never judged, so a new example
cannot fail the gate before its budget is set.
"""

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

import yaml

AVRSIZE = os.environ.get('R2S_AVR_SIZE', 'avr-size')
AVRNM = os.environ.get('R2S_AVR_NM', 'avr-nm')

# The Xtensa machine number: ESP32 firmware measures with the Xtensa tools.
# Arm firmware (STM32, RP2040) measures with the Arm tools: the dev image
# ships them, and a run whose image predates them uses the pinned fetch
# in the cache. The RISC-V machine number: CH32V firmware measures with
# the RISC-V tools, which the dev image carries. Every other (or
# unreadable) ELF uses the AVR ones.
EM_XTENSA = 0x5E
EM_ARM = 0x28
EM_RISCV = 0xF3


def _arm_tool(filename: str, override_var: str) -> str:
    """The Arm binutil for the STM32 and RP2040 firmware: an explicit
    override wins, then PATH, then the pinned fetch in the cache, then
    the bare name, which fails loudly when no toolchain is installed."""
    override = os.environ.get(override_var)
    if override:
        return override
    found = shutil.which(filename)
    if found:
        return found
    cache = os.environ.get(
        'R2S_CACHE_DIR', os.path.join(os.path.expanduser('~'), '.cache', 'ros2serial')
    )
    matches = sorted(Path(cache, 'xpack-arm').glob('xpack-arm-none-eabi-gcc-*/bin/' + filename))
    if matches:
        return str(matches[-1])
    return filename


def arm_size() -> str:
    """The size tool for STM32 and RP2040 firmware (see _arm_tool)."""
    return _arm_tool('arm-none-eabi-size', 'R2S_ARM_SIZE')


def arm_nm() -> str:
    """The nm tool for STM32 and RP2040 firmware (see _arm_tool)."""
    return _arm_tool('arm-none-eabi-nm', 'R2S_ARM_NM')


def _arduino_data_dir() -> Path:
    """Where the ESP32 core lives: the scratch directory the example build
    manages, defaulting under the shared cache like the build script."""
    cache = os.environ.get(
        'R2S_CACHE_DIR', os.path.join(os.path.expanduser('~'), '.cache', 'ros2serial')
    )
    return Path(os.environ.get('R2S_ARDUINO_DATA_DIR', os.path.join(cache, 'arduino-esp32')))


def _xtensa_tool(filename: str, override_var: str) -> str:
    """The Xtensa binutil for the installed core: an explicit override wins,
    then the core's own toolchain, then the bare name, which fails loudly
    when no toolchain is installed."""
    override = os.environ.get(override_var)
    if override:
        return override
    matches = sorted(_arduino_data_dir().rglob(filename))
    if matches:
        return str(matches[0])
    return filename


def xtensa_size() -> str:
    """The size tool for ESP32 firmware (see _xtensa_tool)."""
    return _xtensa_tool('xtensa-esp32-elf-size', 'R2S_XTENSA_SIZE')


def xtensa_nm() -> str:
    """The nm tool for ESP32 firmware (see _xtensa_tool)."""
    return _xtensa_tool('xtensa-esp32-elf-nm', 'R2S_XTENSA_NM')


def riscv_size() -> str:
    """The size tool for CH32V firmware: an override wins, then PATH."""
    return os.environ.get('R2S_RISCV_SIZE', 'riscv-none-elf-size')


def riscv_nm() -> str:
    """The nm tool for CH32V firmware (see riscv_size)."""
    return os.environ.get('R2S_RISCV_NM', 'riscv-none-elf-nm')


def elf_machine(path) -> int | None:
    """The ELF e_machine field of a firmware file, or None when unreadable.

    Reads only the 20 bytes the header needs, so a stubbed or truncated
    file reports None instead of failing the measurement.
    """
    try:
        with open(path, 'rb') as handle:
            header = handle.read(20)
    except OSError:
        return None
    if len(header) < 20 or header[0:4] != b'\x7fELF':
        return None
    if header[5] == 1:
        order = 'little'
    elif header[5] == 2:
        order = 'big'
    else:
        return None
    return int.from_bytes(header[18:20], order)


class SizeError(Exception):
    """The measurement or the budgets file cannot be used as given."""


def parse_avr_size(text: str) -> dict:
    """Split an avr-size run into flash and static RAM byte counts."""
    for line in text.splitlines():
        fields = line.split()
        if len(fields) >= 6 and all(part.isdigit() for part in fields[:3]):
            code, data, bss = (int(part) for part in fields[:3])
            return {
                'text': code,
                'data': data,
                'bss': bss,
                'flash': code + data,
                'ram': data + bss,
            }
    raise SizeError(f'no avr-size table in: {text.strip()[:120]}')


def parse_nm_sizes(text: str) -> dict:
    """Map symbol names to sizes from avr-nm --print-size output."""
    sizes = {}
    for line in text.splitlines():
        match = re.match(r'^[0-9a-fA-F]+\s+([0-9a-fA-F]+)\s+\S+\s+(\S+)', line)
        if match:
            sizes[match.group(2)] = int(match.group(1), 16)
    return sizes


def parse_sysv_size(text: str) -> dict:
    """Map section names to sizes from size -A output.

    Only lines carrying a section, a decimal size and an address count, so
    the filename line, the header and the Total line never enter the map.
    """
    sections = {}
    for line in text.splitlines():
        fields = line.split()
        if len(fields) == 3 and fields[1].isdigit():
            sections[fields[0]] = int(fields[1])
    if not sections:
        raise SizeError(f'no size -A table in: {text.strip()[:120]}')
    return sections


def esp32_ram(sections: dict) -> int:
    """The static RAM of ESP32 firmware from its size -A sections, in bytes.

    The DRAM data, bss and noinit sections hold the live RAM; the .dram0
    dummy reservation, the flash rodata dummy and the external RAM dummy
    never do. The sum is the Global variables count arduino-cli prints.
    """
    try:
        data = sections['.dram0.data']
        bss = sections['.dram0.bss']
    except KeyError as error:
        raise SizeError(f'size -A names no {error} section') from None
    return data + bss + sections.get('.noinit', 0)


def _run(tool: str, *args: str) -> str:
    try:
        proc = subprocess.run([tool, *args], capture_output=True, text=True, check=False)
    except OSError as error:
        raise SizeError(f'{tool} cannot run: {error}') from error
    if proc.returncode != 0:
        raise SizeError(f'{tool} {" ".join(args)} failed: {proc.stderr.strip()[:200]}')
    return proc.stdout


def measure(build_dir: Path) -> dict:
    """Measure every ELF under the build directory, keyed by relative path."""
    # Arduino keeps its intermediates under a build/ directory next to the
    # exported ELF, and the non-LTO stack builds live under stack/: neither
    # counts, so those copies are skipped.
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
        raise SizeError(f'no firmware under {build_dir}')
    measurements = {}
    for elf in sorted(elfs):
        name = elf.relative_to(build_dir).as_posix()
        machine = elf_machine(elf)
        if machine == EM_XTENSA:
            size_tool, nm_tool = xtensa_size(), xtensa_nm()
        elif machine == EM_ARM:
            size_tool, nm_tool = arm_size(), arm_nm()
        elif machine == EM_RISCV:
            size_tool, nm_tool = riscv_size(), riscv_nm()
        else:
            size_tool, nm_tool = AVRSIZE, AVRNM
        sizes = parse_avr_size(_run(size_tool, str(elf)))
        # The DRAM rule keys on the sections, not the machine: the C3
        # builds are RISC-V like the CH32V ones, so only the .dram0
        # sections tell an ESP32 reservation layout from a plain table.
        try:
            sections = parse_sysv_size(_run(size_tool, '-A', str(elf)))
        except SizeError:
            sections = {}
        if '.dram0.data' in sections and '.dram0.bss' in sections:
            sizes['ram'] = esp32_ram(sections)
        symbols = parse_nm_sizes(_run(nm_tool, '--print-size', str(elf)))
        if 'r2s_runtime_topics' in symbols:
            sizes['topics_bytes'] = symbols['r2s_runtime_topics']
        measurements[name] = sizes
    return measurements


def load_budgets(path: Path) -> dict:
    """Read the budgets file; anything but a firmware mapping is rejected."""
    try:
        budgets = yaml.safe_load(path.read_text(encoding='utf-8'))
    except (OSError, yaml.YAMLError) as error:
        raise SizeError(f'budgets file {path} cannot be read: {error}') from error
    if not isinstance(budgets, dict) or not isinstance(budgets.get('firmware'), dict):
        raise SizeError(f'budgets file {path} names no firmware mapping')
    return budgets


def check_sizes(measurements: dict, budgets: dict) -> list:
    """One line per breached budget; unbudgeted firmware is skipped."""
    problems = []
    for name, sizes in measurements.items():
        limits = budgets.get('firmware', {}).get(name)
        if limits is None:
            continue
        for metric in ('flash', 'ram'):
            if metric not in limits:
                continue
            if metric not in sizes:
                raise SizeError(f'measurement for {name} names no {metric}')
            if sizes[metric] > limits[metric]:
                problems.append(
                    f'{name}: {metric} {sizes[metric]} exceeds budget {limits[metric]}'
                )
    return problems


def _with_delta(head: object, base: object) -> str:
    """A head number with its explicit move against base, or base when unchanged."""
    if not isinstance(head, int) or not isinstance(base, int):
        return f'{head} (base {base})'
    if head == base:
        return f'{head} (base {base})'
    return f'{head} ({head - base:+d} vs base {base})'


def markdown_table(measurements: dict, budgets: dict, base: dict | None = None) -> str:
    """A PR comment table: head against base and budget per firmware."""
    rows = [
        '| firmware | flash | RAM | flash budget | RAM budget |',
        '| --- | --- | --- | --- | --- |',
    ]
    for name in sorted(measurements):
        sizes = measurements[name]
        limits = budgets.get('firmware', {}).get(name, {})
        cells = [name, str(sizes.get('flash', '?')), str(sizes.get('ram', '?'))]
        if base is not None and name in base:
            cells[1] = _with_delta(sizes.get('flash', '?'), base[name].get('flash', '?'))
            cells[2] = _with_delta(sizes.get('ram', '?'), base[name].get('ram', '?'))
        cells += [str(limits.get('flash', 'n/a')), str(limits.get('ram', 'n/a'))]
        rows.append('| ' + ' | '.join(cells) + ' |')
    return '\n'.join(rows) + '\n'


def main(argv: list | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    measure_cmd = sub.add_parser('measure', help='measure ELFs under a build directory')
    measure_cmd.add_argument('--build-dir', required=True)
    measure_cmd.add_argument('--out', required=True)
    check_cmd = sub.add_parser('check', help='judge measurements against budgets')
    check_cmd.add_argument('--measurements', required=True)
    check_cmd.add_argument('--budgets', required=True)
    check_cmd.add_argument('--base')
    check_cmd.add_argument('--markdown')
    args = parser.parse_args(argv)
    if args.command == 'measure':
        try:
            data = measure(Path(args.build_dir))
        except SizeError as error:
            print(f'size_report: error: {error}', file=sys.stderr)
            return 1
        Path(args.out).write_text(json.dumps(data, indent=2) + '\n', encoding='utf-8')
        return 0
    try:
        measurements = json.loads(Path(args.measurements).read_text(encoding='utf-8'))
        budgets = load_budgets(Path(args.budgets))
        problems = check_sizes(measurements, budgets)
    except (OSError, ValueError, SizeError) as error:
        print(f'size_report: error: {error}', file=sys.stderr)
        return 1
    if args.markdown:
        base = None
        if args.base:
            try:
                base = json.loads(Path(args.base).read_text(encoding='utf-8'))
            except (OSError, ValueError) as error:
                print(f'size_report: error: {error}', file=sys.stderr)
                return 1
        Path(args.markdown).write_text(
            markdown_table(measurements, budgets, base), encoding='utf-8'
        )
    for problem in problems:
        print(problem)
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())
