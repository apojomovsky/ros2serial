# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""How many topics and services fit on a board: measured, never guessed.

The tool builds a ladder of synthetic sketches (publishers, subscriptions,
services, and a mixed list carrying one Twist) for the runtime objects route
and the X-macro route, on each board, at the same explicit R2S_MAX_FRAME for
both. It then walks a mixed list up until a build stops linking, so the
ceiling the page states is a firmware that linked, not an extrapolation.
`measure` takes the numbers, `render` writes docs/capacity.md from them, and
`check` fails when the page or the sources behind it moved.
`refresh-inputs` rewrites the digest alone after a version stamp, which moves
the banners the digest hashes but no measured byte.
"""

import argparse
import hashlib
import json
import math
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'gen'))
sys.path.insert(0, str(ROOT / 'gen' / 'tests'))

PAGE = ROOT / 'docs' / 'capacity.md'
MEASUREMENTS = ROOT / 'tools' / 'capacity_measurements.json'

SCHEMA = 1
ROUTES = ('runtime', 'xmacro')
BOARDS = ('uno', 'mega')


def _bundle_frame() -> int:
    """The frame limit the bundled library emits, read from the bundle itself."""
    import golden_cases

    return golden_cases.bundle_frame()


# The two limits the page compares: the one a firmware caps itself at to fit
# an Uno beside its own buffers, and the one the bundled library emits.
FRAMES = {'128': 128, 'bundle': _bundle_frame()}
# The service channel shares one scratch buffer, and a bigger frame fails
# the AVR frame guard, so a service firmware caps at 64; this is the cap
# examples/arduino_service already builds at.
SERVICE_FRAME = 64
TOPIC_COUNTS = (1, 2, 4, 8, 16)
SERVICE_COUNTS = (1, 2, 4)
# The ceiling probe: a mixed list that grows until the board refuses it.
PROBE_COUNTS = (1, 2, 4, 8, 16, 32, 48, 64, 96, 128, 160, 192, 224, 240, 248, 255)
# Bytes each board reserves for the application's own code, libraries and the
# worst-case stack before the library's entities may claim the rest. The
# stack figure follows the budgets page, whose worst case for a shipped
# sketch is under a quarter of it.
ALLOWANCE = {'uno': 512, 'mega': 512}
ALLOWANCE_FIELD = 'application allowance'

STAGED_FILES = (
    'ports/arduino/r2s_arduino_port.cpp',
    'ports/arduino/r2s_arduino_port.h',
    'cpp/include/r2s/runtime.hpp',
    'cpp/include/r2s/dispatch.hpp',
    'cpp/include/r2s/registry.hpp',
    'cpp/src/runtime.cpp',
    'cpp/include/r2s/service.hpp',
    'cpp/src/service.cpp',
)
# What moves a measured byte: the core, the runtime layer, the port glue, the
# generator that emits the bundle, and this tool's own sketch templates.
DIGEST_ROOTS = ('core', 'cpp', 'ports/arduino')
# The pins alone, not the whole of ci/: a pin sets the code the boards are
# measured with, while the PIC gap lists in that directory have no say in an
# AVR measurement.
DIGEST_FILES = ('ci/versions.env',)

RUNTIME_SKETCH = """#include <ros2serial.h>
#include <std_msgs/msg/float32.hpp>
#include <geometry_msgs/msg/twist.hpp>

{callbacks}
r2s::Node node("capacity");
{publishers}
{subscriptions}
void setup()
{{
    node.begin(Serial, 115200);
}}

void loop()
{{
{body}    node.spin_some();
}}
"""

XM_SKETCH = """#define R2S_NODE_NAME "capacity"
#define R2S_TOPICS(X) \\
{rows}
#include <ros2serial.h>

static uint32_t s_sent;
{callbacks}
void setup(void)
{{
    Serial.begin(115200);
    if (r2s_session_configure(R2S_NODE_NAME, r2s_topics, R2S_TOPIC_COUNT) != R2S_OK) {{
        return;
    }}
    r2s_init();
}}

void loop(void)
{{
    r2s_spin_some();
    if (r2s_connected() == 0u || s_sent != 0u) {{
        return;
    }}
    s_sent++;
{body}}}
"""

SERVICE_SKETCH = """#include <ros2serial.h>
#include <r2s/service.hpp>
#include <std_srvs/srv/trigger.hpp>

{callbacks}
r2s::Node node("capacity");
{servers}
void setup()
{{
    node.begin(Serial, 115200);
}}

void loop()
{{
    node.spin_some();
}}
"""


class CapacityError(Exception):
    """The measurement cannot run, or the numbers cannot be used as given."""


def shapes() -> tuple:
    """The ladders every route measures."""
    return ('publisher', 'subscription', 'mixed')


def ceiling_shapes() -> tuple:
    """The ladders the probe walks up: the two the page publishes, and the mix."""
    return ('publisher', 'subscription')


def split(shape: str, count: int) -> tuple:
    """Publishers, subscriptions and Twist subscriptions for one ladder step.

    A mixed list splits the count in half, publishers first, and its first
    subscription carries a Twist so the ladder pays for the largest bundled
    payload as well as the narrow one.
    """
    if shape == 'publisher':
        return count, 0, 0
    if shape == 'subscription':
        return 0, count, 0
    publishers = count // 2
    subscriptions = count - publishers
    return publishers, subscriptions, 1 if subscriptions else 0


def sketch(route: str, shape: str, count: int) -> str:
    """The synthetic sketch one ladder step builds."""
    if shape == 'service':
        return _service_sketch(count)
    publishers, subscriptions, twists = split(shape, count)
    callbacks, pubdecl, subdecl, body = [], [], [], []
    for index in range(publishers):
        body.append(f'    std_msgs::msg::Float32 p{index} = {{}};\n')
        if route == 'xmacro':
            body.append(f'    (void)r2s_publish_cap_p{index}(&p{index});\n')
        else:
            pubdecl.append(
                f'r2s::Publisher<std_msgs::msg::Float32> cap_p{index}(node, "cap_p{index}");'
            )
            body.append(f'    r2s_status_t cap_rc{index} = cap_p{index}.publish(p{index});\n')
            body.append(f'    (void)cap_rc{index};\n')
    for index in range(subscriptions):
        kind = 'geometry_msgs::msg::Twist' if index < twists else 'std_msgs::msg::Float32'
        callbacks.append(
            f'{_linkage(route)}void on_s{index}(const {kind} &msg)\n{{\n    (void)msg;\n}}'
        )
        if route == 'xmacro':
            subdecl.append('')
        else:
            subdecl.append(
                f'r2s::Subscription<{kind}> cap_s{index}(node, "cap_s{index}", on_s{index});'
            )
    if route == 'xmacro':
        rows = [
            f'    X(Publisher, std_msgs::msg::Float32, cap_p{index}, "cap_p{index}") \\'
            for index in range(publishers)
        ]
        rows += [
            f'    X(Subscription, {_kind(index, twists)}, cap_s{index}, "cap_s{index}",'
            f' on_s{index}) \\'
            for index in range(subscriptions)
        ]
        if not rows:
            return EMPTY_XM_SKETCH
        rows[-1] = rows[-1].rstrip(' \\')
        return XM_SKETCH.format(
            rows='\n'.join(rows), callbacks='\n'.join(callbacks), body=''.join(body)
        )
    return RUNTIME_SKETCH.format(
        callbacks='\n'.join(callbacks),
        publishers='\n'.join(pubdecl),
        subscriptions='\n'.join(subdecl),
        body=''.join(body),
    )


EMPTY_XM_SKETCH = """#define R2S_NODE_NAME "capacity"
#include <ros2serial.h>

void setup(void)
{
    Serial.begin(115200);
    r2s_init();
}

void loop(void) { r2s_spin_some(); }
"""


def _linkage(route: str) -> str:
    """The X-macro header carries C linkage, so only the runtime rows need static."""
    return '' if route == 'xmacro' else 'static '


def _kind(index: int, twists: int) -> str:
    return 'geometry_msgs::msg::Twist' if index < twists else 'std_msgs::msg::Float32'


def _service_sketch(count: int) -> str:
    callbacks, servers = [], []
    for index in range(count):
        callbacks.append(
            f'static void on_r{index}(const std_srvs::srv::Trigger::Request &req,\n'
            f'  std_srvs::srv::Trigger::Response &res)\n'
            f'{{\n    (void)req;\n    res.success = 1u;\n}}'
        )
        servers.append(
            f'r2s::Service<std_srvs::srv::Trigger> cap_r{index}'
            f'(node, "cap_r{index}", on_r{index});'
        )
    return SERVICE_SKETCH.format(callbacks='\n'.join(callbacks), servers='\n'.join(servers))


def fit(runs: list, metric: str) -> tuple | None:
    """The least-squares slope and intercept of one ladder, or None under two points.

    The zero row stays out: it is the base cost the count ladder starts from,
    and its topic table holds one slot rather than none.
    """
    points = [(run['count'], run[metric]) for run in runs if metric in run and run['count'] > 0]
    if len(points) < 2:
        return None
    total = len(points)
    mean_x = sum(x for x, _ in points) / total
    mean_y = sum(y for _, y in points) / total
    spread = sum((x - mean_x) ** 2 for x, _ in points)
    if spread == 0:
        return None
    slope = sum((x - mean_x) * (y - mean_y) for x, y in points) / spread
    return slope, mean_y - slope * mean_x


def capacity(marginal: float, base: float, usable: float) -> int:
    """How many entities fit in the RAM left after the base cost.

    Only whole entities count, and a marginal cost of zero or less fits
    nothing: the ladder measured no per-entity cost to divide by.
    """
    if marginal <= 0:
        return 0
    return max(0, int(math.floor((usable - base) / marginal)))


def input_digest(root: Path = ROOT) -> str:
    """A digest of everything that moves a measured byte.

    The C core, the runtime layer, the port glue, the pinned toolchain and this
    tool's own recipe. The generator enters as the library it emits rather than
    as its sources, so a page or a docstring it gains does not demand a
    remeasure while one byte of the bundle does.
    """
    digest = hashlib.sha256()
    digest.update(bundle_digest(root).encode())
    digest.update(b'\0')
    paths = [root / name for name in DIGEST_FILES]
    for entry in DIGEST_ROOTS:
        base = root / entry
        if base.exists():
            paths.extend(
                path
                for path in sorted(base.rglob('*'))
                if path.is_file() and '__pycache__' not in path.parts
            )
    for path in paths:
        if not path.is_file():
            continue
        digest.update(str(path.relative_to(root)).encode())
        digest.update(b'\0')
        digest.update(path.read_bytes())
        digest.update(b'\0')
    recipe = repr(
        (
            BOARDS,
            FRAMES,
            SERVICE_FRAME,
            TOPIC_COUNTS,
            SERVICE_COUNTS,
            PROBE_COUNTS,
            defines(FRAMES['128'], 1),
            defines(FRAMES['bundle'], 16),
            defines(SERVICE_FRAME, 1, 0),
            defines(SERVICE_FRAME, 1, max(SERVICE_COUNTS)),
            # The templates themselves, through one sample sketch per shape
            # and route, so a changed body is a changed digest.
            [sketch(route, shape, 5) for route in ROUTES for shape in shapes()],
            sketch('runtime', 'service', 3),
        )
    )
    digest.update(recipe.encode())
    return digest.hexdigest()


def bundle_digest(root: Path = ROOT) -> str:
    """A digest of the Arduino library the generator emits, file for file."""
    sys.path.insert(0, str(root / 'gen'))
    from r2s_gen import bundle

    digest = hashlib.sha256()
    for name, text in sorted(bundle.bundle('jazzy').items()):
        digest.update(name.encode())
        digest.update(b'\0')
        digest.update(text.encode())
        digest.update(b'\0')
    return digest.hexdigest()


def stage(root: Path, out: Path) -> Path:
    """Lay the bundled library plus the runtime layer into an Arduino library.

    The stage is rebuilt on every run: a reused copy would compile the ladder
    against sources the digest no longer names, which is the one way these
    numbers could describe a tree that does not exist.
    """
    if out.exists():
        shutil.rmtree(out)
    (out / 'src' / 'r2s').mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    env['PYTHONPATH'] = str(root / 'gen')
    _run(
        [sys.executable, '-m', 'r2s_gen.cli', 'bundle', '--distro', 'jazzy', '--out', str(out)],
        cwd=root,
        env=env,
    )
    for header in sorted((root / 'core' / 'include' / 'r2s').glob('*.h')):
        shutil.copy2(header, out / 'src' / 'r2s' / header.name)
    for source in sorted((root / 'core' / 'src').glob('*.c')):
        if source.name != 'test_reset.c':
            shutil.copy2(source, out / 'src' / source.name)
    for name in STAGED_FILES:
        target = out / 'src' / ('r2s' if '/include/' in name else '')
        shutil.copy2(root / name, target / Path(name).name)
    return out


def _run(command: list, cwd: Path, env: dict | None = None) -> str:
    proc = subprocess.run(
        command, cwd=cwd, capture_output=True, text=True, env=env or dict(os.environ), check=False
    )
    if proc.returncode != 0:
        raise CapacityError(f'{" ".join(command)} failed: {(proc.stderr or proc.stdout)[-400:]}')
    return proc.stdout


def defines(frame: int, topics: int, services: int | None = None) -> str:
    """The compile flags one ladder step needs.

    A topic ladder sizes the runtime topic table to the count the step
    registers, so the step pays for its own slot. A service ladder turns the
    channel on and keeps the topic table at one slot while the service table
    grows, so its slope is the service's cost and not a topic table counted
    twice. Both routes compile at the same explicit frame limit.
    """
    flags = [
        '-DR2S_WITH_CODEC',
        f'-DR2S_MAX_FRAME={frame}',
        '-DR2S_MAX_NEST=4',
        f'-DR2S_TOPIC_MAX_COUNT={max(topics, 1)}',
    ]
    if services is not None:
        flags += ['-DR2S_WITH_SERVICES', f'-DR2S_SERVICE_MAX_COUNT={max(services, 1)}']
    return ' '.join(flags)


def build(
    root: Path,
    work: Path,
    library: Path,
    board: str,
    frame: int,
    name: str,
    text: str,
    services: int | None = None,
    topics: int = 1,
) -> dict | None:
    """Compile one sketch and measure it; None when the board refuses it."""
    sketch_dir = work / 'sketches' / name
    sketch_dir.mkdir(parents=True, exist_ok=True)
    (sketch_dir / f'{name}.ino').write_text(text, encoding='utf-8')
    flags = defines(frame, topics, services)
    proc = subprocess.run(
        [
            'arduino-cli',
            'compile',
            '--fqbn',
            f'arduino:avr:{board}',
            '--build-property',
            f'compiler.c.extra_flags={flags}',
            '--build-property',
            f'compiler.cpp.extra_flags={flags}',
            '--library',
            str(library),
            '--build-path',
            str(work / 'build' / name),
            '--output-dir',
            str(work / 'out' / name),
            str(sketch_dir),
        ],
        capture_output=True,
        text=True,
        env=dict(os.environ),
        check=False,
    )
    if proc.returncode != 0:
        return None
    sizes = parse_size(_run(['avr-size', str(work / 'out' / name / f'{name}.ino.elf')], cwd=root))
    sizes['limits'] = parse_limits(proc.stdout)
    return sizes


def parse_size(text: str) -> dict:
    """Flash and static RAM from an avr-size run, as the budgets page reads them."""
    for line in text.splitlines():
        fields = line.split()
        if len(fields) >= 6 and all(part.isdigit() for part in fields[:3]):
            code, data, bss = (int(part) for part in fields[:3])
            return {'flash': code + data, 'ram': data + bss}
    raise CapacityError(f'no avr-size table in: {text.strip()[:120]}')


def parse_limits(text: str) -> dict:
    """The board's flash and RAM ceilings, as the compiler reports them."""
    limits = {}
    flash = re.search(r'Maximum is (\d+) bytes', text)
    ram = re.search(r'Maximum is (\d+) bytes', text[flash.end() :] if flash else text)
    if flash:
        limits['flash'] = int(flash.group(1))
    if ram:
        limits['ram'] = int(ram.group(1))
    return limits


def measure(root: Path, work: Path) -> dict:  # noqa: C901
    """Build every ladder and the ceiling probe; the numbers the page renders."""
    library = stage(root, work / 'library')
    boards = {board: {} for board in BOARDS}
    topics, services, ceiling = [], [], []
    for board in BOARDS:
        for label, frame in FRAMES.items():
            for route in ROUTES:
                for shape in shapes():
                    for count in TOPIC_COUNTS:
                        name = f'{board}_{label}_{route}_{shape}_{count}'
                        sizes = build(
                            root,
                            work,
                            library,
                            board,
                            frame,
                            name,
                            sketch(route, shape, count),
                            topics=count,
                        )
                        if sizes is None:
                            continue
                        boards[board].update(sizes['limits'])
                        topics.append(_run_row(board, label, route, shape, count, sizes))
            # The library's fixed cost: a sketch that registers nothing.
            name = f'{board}_{label}_runtime_base'
            sizes = build(
                root,
                work,
                library,
                board,
                frame,
                name,
                sketch('runtime', 'publisher', 0),
                topics=0,
            )
            if sizes is not None:
                boards[board].update(sizes['limits'])
                topics.append(_run_row(board, label, 'runtime', 'publisher', 0, sizes))
            # The ceiling of each published ladder, found by building it up
            # until the board refuses the next step.
            for route in ROUTES:
                for shape in ceiling_shapes():
                    ceiling.append(
                        _probe(root, work, library, board, label, frame, route, shape, boards)
                    )
        # Services run at their own cap, once per board: a bigger frame
        # fails the AVR frame guard rather than fitting tight.
        for count in (0, *SERVICE_COUNTS):
            name = f'{board}_service_{count}'
            sizes = build(
                root,
                work,
                library,
                board,
                SERVICE_FRAME,
                name,
                sketch('runtime', 'service', count),
                services=count,
            )
            if sizes is None:
                continue
            boards[board].update(sizes['limits'])
            services.append(
                {
                    'board': board,
                    'count': count,
                    'flash': sizes['flash'],
                    'ram': sizes['ram'],
                }
            )
    return {
        'schema': SCHEMA,
        'inputs': input_digest(root),
        'boards': {board: boards[board] for board in BOARDS},
        'frames': FRAMES,
        'topics': topics,
        'services': services,
        'ceiling': ceiling,
    }


def _run_row(board: str, label: str, route: str, shape: str, count: int, sizes: dict) -> dict:
    """One measured run, keyed by the fields the page reads.

    The file keeps one compact object per line: the keys repeat on every row,
    so indenting them would triple a generated file nobody edits by hand.
    """
    return {
        'board': board,
        'frame': label,
        'route': route,
        'shape': shape,
        'count': count,
        'flash': sizes['flash'],
        'ram': sizes['ram'],
    }


def _probe(
    root: Path,
    work: Path,
    library: Path,
    board: str,
    label: str,
    frame: int,
    route: str,
    shape: str,
    boards: dict,
) -> dict:
    """The largest ladder of one shape that still links, found by building it.

    The ladder stops at the first refusal, and also stops at the end of the
    probe: a step that linked at the last rung is a lower bound, never a
    ceiling, and the page marks it as one. A published count is therefore a
    firmware that linked, not a fit extrapolated past the last measured build.
    """
    last = None
    refused = False
    for count in PROBE_COUNTS:
        name = f'{board}_{label}_{route}_{shape}_probe_{count}'
        sizes = build(
            root,
            work,
            library,
            board,
            frame,
            name,
            sketch(route, shape, count),
            topics=count,
        )
        if sizes is None:
            refused = True
            break
        boards[board].update(sizes['limits'])
        last = {'count': count, 'flash': sizes['flash'], 'ram': sizes['ram']}
    # A first rung that refuses is a ceiling too: the ladder stopped because
    # the board said no, not because the probe ran out of steps.
    row = {
        'board': board,
        'frame': label,
        'route': route,
        'shape': shape,
        'links': 0,
        'ceiling': refused,
    }
    if last:
        row.update(
            {
                'links': last['count'],
                'flash': last['flash'],
                'ram': last['ram'],
            }
        )
    return row


def _ladder(rows: list, board: str, frame: str, route: str, shape: str) -> list:
    return sorted(
        (
            row
            for row in rows
            if row['board'] == board
            and row['frame'] == frame
            and row['route'] == route
            and row['shape'] == shape
        ),
        key=lambda row: row['count'],
    )


def _base(rows: list):
    return next((row for row in rows if row['count'] == 0), None)


def _marginal(rows: list, metric: str):
    fitted = fit(rows, metric)
    return None if fitted is None else fitted[0]


def _fmt(value) -> str:
    if value is None:
        return 'n/a'
    if isinstance(value, float):
        return f'{value:.1f}'
    return str(value)


NOTE = (
    '<!-- DO NOT EDIT: generated by tools/capacity_report.py from'
    ' tools/capacity_measurements.json. Refresh with make capacity-report. -->'
)

TITLE = """# How many topics and services fit

Every count below is a firmware that compiled and fit the board, measured by
`make capacity-report`.
"""

DEFAULT_FRAME = '128'


def _fmt(value) -> str:
    if value is None:
        return 'n/a'
    if isinstance(value, float):
        return f'{value:.1f}'
    return str(value)


def _link(row: dict) -> str:
    """A published count, marked when the probe stopped before the board did."""
    if not row or not row.get('links'):
        return '0'
    mark = '' if row.get('ceiling') else '>='
    return f'{mark}{row["links"]}'


def _count(measurements: dict, board: str, label: str, route: str, shape: str):
    for row in measurements['ceiling']:
        if (
            row['board'] == board
            and row['frame'] == label
            and row['route'] == route
            and row['shape'] == shape
        ):
            return row
    return None


def _headline(measurements: dict) -> str:
    """The one table the page opens with: how many fit, per board and route."""
    lines = [
        '| board | RAM | publishers, X-macro | publishers, runtime'
        ' | subscriptions, X-macro | subscriptions, runtime |',
        '| --- | --- | --- | --- | --- | --- |',
    ]
    boards = measurements['boards']
    for board in BOARDS:
        if board not in boards:
            continue
        cells = [board.capitalize(), str(boards[board]['ram'])]
        for shape in ('publisher', 'subscription'):
            for route in ('xmacro', 'runtime'):
                cells.append(_link(_count(measurements, board, DEFAULT_FRAME, route, shape)))
        lines.append('| ' + ' | '.join(cells) + ' |')
    return '\n'.join(lines)


def _assumptions(measurements: dict) -> str:
    values = sorted({ALLOWANCE[board] for board in measurements['boards']})
    amount = f'{values[0]} bytes' if len(values) == 1 else 'the allowance in each row'
    return (
        f'Each count is one publisher or subscription of `std_msgs/msg/Float32`'
        f' in a sketch that does nothing else, at the'
        f' {DEFAULT_FRAME}-byte frame limit, after reserving {amount} of RAM'
        f' (`{ALLOWANCE_FIELD}`) for your code, your libraries and the stack.'
        f' A count of `>=` means the probe stopped at its last step before the'
        f' board did, so the real ceiling is higher. Only boards whose ceiling a'
        f' build can reach are listed: a board whose RAM the probe cannot exhaust'
        f' would carry a guess, not a measurement.'
    )


def _frame_section(measurements: dict) -> str:
    """How the frame limit moves the count, in the rows where it moves it."""
    frames = measurements['frames']
    labels = list(frames)
    if len(labels) < 2:
        return ''
    rows = []
    for board in BOARDS:
        for route in ('xmacro', 'runtime'):
            cells = []
            for shape in ('publisher', 'subscription'):
                counts = [
                    _link(_count(measurements, board, label, route, shape)) for label in labels
                ]
                cells.append(' / '.join(counts))
            # A route whose count does not move with the frame says nothing here.
            if all(cell.split(' / ')[0] == cell.split(' / ')[-1] for cell in cells):
                continue
            rows.append(f'| {board.capitalize()} | {route} | ' + ' | '.join(cells) + ' |')
    if not rows:
        return ''
    header = ' / '.join(str(frames[label]) for label in labels)
    return '\n'.join(
        [
            f'A bigger frame takes RAM from the buffers, which costs entities.'
            f' Only these rows move; the columns read {header} bytes:',
            '',
            '| board | route | publishers | subscriptions |',
            '| --- | --- | --- | --- |',
            *rows,
        ]
    )


def _details(measurements: dict) -> str:
    """Below the fold: the method, the marginal cost per entity and the services."""
    values = sorted({ALLOWANCE[board] for board in measurements['boards']})
    allowance = (
        f'{values[0]} bytes' if len(values) == 1 else f'the {ALLOWANCE_FIELD} each row states'
    )
    parts = [
        """## Details and method

The tool builds one synthetic sketch per step: N topics of
`std_msgs/msg/Float32`, either all publishers, all subscriptions, or half of
each with the first subscription carrying a `geometry_msgs/msg/Twist`. It does
this once for the runtime objects route and once for the X-macro route, on each
board, at the same explicit `R2S_MAX_FRAME`. Flash is text plus data and static
RAM is data plus bss, as `avr-size` prints them.

The marginal cost of an entity is the least-squares slope of its ladder, and
the base cost is the measured build that registers nothing. A count fits when
`base + count * marginal <= RAM - allowance`, where the allowance is the
ALLOWANCE reserved for the application. The headline counts are not that
formula: they are the largest ladder that still linked, so a whole build backs
each one. The raw ladders live in `tools/capacity_measurements.json`.

The digest those numbers carry names every source that can move a measured
byte. A version stamp rewrites the generated banners under `cpp/` without
moving one, so the release cut refreshes the digest after `make regen`
(`capacity_report.py refresh-inputs --after-stamp`) instead of demanding a
remeasure. The cut checks the tree against the digest before it stamps, so
the refresh can only correct the stamp's own banners.
""".replace('ALLOWANCE', allowance)
    ]
    for board in BOARDS:
        if board not in measurements['boards']:
            continue
        parts.append(_cost_section(measurements, board))
    parts.append(_services_section(measurements))
    parts.append(_route_gap(measurements))
    return '\n'.join(part.strip('\n') + '\n' for part in parts if part)


def _cost_section(measurements: dict, board: str) -> str:
    """The fitted marginal cost per entity, per board and frame limit."""
    lines = [f'### Marginal cost, {board.capitalize()}', '']
    lines.append('| frame | route | entity | RAM per entity | flash per entity |')
    lines.append('| --- | --- | --- | --- | --- |')
    for label in measurements['frames']:
        for route in ('xmacro', 'runtime'):
            for shape in ('publisher', 'subscription'):
                runs = _ladder(measurements['topics'], board, label, route, shape)
                lines.append(
                    f'| {measurements["frames"][label]} | {route} | {shape}'
                    f' | {_fmt(_marginal(runs, "ram"))} | {_fmt(_marginal(runs, "flash"))} |'
                )
    lines.append('')
    return '\n'.join(lines)


def _services_section(measurements: dict) -> str:
    if not measurements['services']:
        return ''
    lines = [
        '### Services',
        '',
        'The runtime route serving `std_srvs/srv/Trigger` at 64-byte frames, the'
        " cap the service channel's shared scratch buffer allows on an Uno. The"
        ' service table grows with the ladder while the topic table stays at one'
        ' slot, so the slope is the cost of the service alone.',
        '',
        '| board | services | flash | RAM |',
        '| --- | --- | --- | --- |',
    ]
    for board in BOARDS:
        for row in sorted(
            (row for row in measurements['services'] if row['board'] == board),
            key=lambda row: row['count'],
        ):
            lines.append(
                f'| {board.capitalize()} | {row["count"]} | {row["flash"]} | {row["ram"]} |'
            )
    lines.append('')
    for board in BOARDS:
        runs = [row for row in measurements['services'] if row['board'] == board]
        if not runs:
            continue
        marginal, base = _marginal(runs, 'ram'), _base(runs)
        usable = measurements['boards'][board]['ram'] - ALLOWANCE[board]
        fits = capacity(marginal, base['ram'], usable) if marginal and base else 0
        # The ladder stops at four, so a fitted count past that is arithmetic
        # on a slope rather than a firmware: it is reported as a bound.
        bound = '' if fits <= max(SERVICE_COUNTS) else ' (fitted, not built)'
        lines.append(
            f'{board.capitalize()}: {_fmt(marginal)} bytes of RAM per service,'
            f' and {fits} fit the RAM left by the allowance{bound}.'
        )
    lines.append('')
    return '\n'.join(lines)


def _route_gap(measurements: dict) -> str:
    """What the runtime route costs more than the X-macro route, at equal limits."""
    pairs = []
    for board in BOARDS:
        for label in measurements['frames']:
            runtime = {
                row['count']: row
                for row in _ladder(measurements['topics'], board, label, 'runtime', 'mixed')
            }
            gaps = [
                runtime[row['count']]['ram'] - row['ram']
                for row in _ladder(measurements['topics'], board, label, 'xmacro', 'mixed')
                if row['count'] in runtime
            ]
            if gaps:
                pairs.append((board, measurements['frames'][label], min(gaps), max(gaps)))
    if not pairs:
        return ''
    lines = [
        '### Runtime route against the X-macro route',
        '',
        'The same mixed list on both routes at equal frame limits. The runtime'
        ' route costs this much more RAM:',
        '',
        '| board | frame limit | cost of the runtime route |',
        '| --- | --- | --- |',
        *[f'| {board} | {frame} | {low} to {high} bytes |' for board, frame, low, high in pairs],
    ]
    lines.append('')
    return '\n'.join(lines)


def render_page(measurements: dict) -> str:
    """docs/capacity.md: the counts first, the method and the numbers below."""
    parts = [
        NOTE,
        '',
        TITLE,
        _headline(measurements),
        '',
        _assumptions(measurements),
        '',
        _frame_section(measurements),
        '',
        _details(measurements),
    ]
    return '\n'.join(part.strip('\n') + '\n' for part in parts if part.strip())


def save(measurements: dict, path: Path) -> None:
    """Write the measurements where the page and the check read them.

    One run per line: the file is generated and never edited, so the line is
    the unit a reader diffs when two measurements of one run disagree.
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(dumps(measurements), encoding='utf-8')


def dumps(measurements: dict) -> str:
    """The measurements as JSON text, one run per line."""
    lines = [
        '{',
        f'  "schema": {measurements["schema"]},',
        f'  "inputs": "{measurements["inputs"]}",',
        '  "frames": ' + json.dumps(measurements['frames'], sort_keys=True) + ',',
        '  "boards": ' + json.dumps(measurements['boards'], sort_keys=True) + ',',
    ]
    for name in ('topics', 'services', 'ceiling'):
        rows = measurements[name]
        lines.append(f'  "{name}": [')
        lines += [
            '    ' + json.dumps(row, sort_keys=True) + (',' if index < len(rows) - 1 else '')
            for index, row in enumerate(rows)
        ]
        lines.append('  ],' if name != 'ceiling' else '  ]')
    lines.append('}')
    return '\n'.join(lines) + '\n'


def load(path: Path) -> dict:
    """Read the measurements; anything but this schema is refused."""
    try:
        data = json.loads(path.read_text(encoding='utf-8'))
    except (OSError, ValueError) as error:
        raise CapacityError(f'measurements {path} cannot be read: {error}') from error
    if data.get('schema') != SCHEMA:
        raise CapacityError(f'measurements {path} carry schema {data.get("schema")}, not {SCHEMA}')
    return data


def _name(path: Path, root: Path) -> str:
    """A path as the message names it: relative to the tree when it lives there."""
    try:
        return str(path.relative_to(root))
    except ValueError:
        return str(path)


def check(
    measurements_path: Path = MEASUREMENTS, page_path: Path = PAGE, root: Path = ROOT
) -> list:
    """Drift problems: a missing or stale page, or sources the numbers no longer match."""
    try:
        measurements = load(measurements_path)
    except CapacityError as error:
        return [str(error)]
    problems = []
    if not page_path.is_file():
        problems.append(f'{_name(page_path, root)}: missing')
    elif page_path.read_text(encoding='utf-8') != render_page(measurements):
        problems.append(f'{_name(page_path, root)}: stale, run make capacity-report and commit it')
    if measurements.get('inputs') != input_digest(root):
        problems.append(
            f'{_name(measurements_path, root)}: measured a different tree,'
            ' run make capacity-report and commit it'
        )
    return problems


def refresh_inputs(measurements_path: Path = MEASUREMENTS, root: Path = ROOT) -> None:
    """Rewrite the digest alone, leaving every measured row as it was.

    A version stamp rewrites the banners under cpp/ that the digest hashes,
    so a release commit would otherwise claim it measured a tree that no
    longer exists, with every measured byte unchanged. This is not a way to
    accept a source change: the rows keep describing the last measurement,
    and the caller attests to that with `--after-stamp`, which only the cut
    passes after `check` accepted the tree it stamps. A hand-run flag
    attests to the same thing and is trusted; the measured rows are what a
    reader compares, and only `make capacity-report` may move them.
    """
    measurements = load(measurements_path)
    measurements['inputs'] = input_digest(root)
    save(measurements, measurements_path)


def main(argv: list | None = None) -> int:
    """measure, render, refresh or check the capacity page."""
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    measure_cmd = sub.add_parser('measure', help='build the ladders and save the numbers')
    measure_cmd.add_argument('--build-dir', required=True)
    measure_cmd.add_argument('--out', default=str(MEASUREMENTS))
    measure_cmd.add_argument('--page', default=str(PAGE))
    render_cmd = sub.add_parser('render', help='write the page from the saved numbers')
    render_cmd.add_argument('--measurements', default=str(MEASUREMENTS))
    render_cmd.add_argument('--out', default=str(PAGE))
    refresh_cmd = sub.add_parser(
        'refresh-inputs',
        help='rewrite the digest of the measured tree (release cut only)',
    )
    refresh_cmd.add_argument('--measurements', default=str(MEASUREMENTS))
    refresh_cmd.add_argument(
        '--after-stamp',
        action='store_true',
        required=True,
        help='state that the caller stamped the version and rebuilt nothing',
    )
    check_cmd = sub.add_parser('check', help='fail on a stale page or moved sources')
    check_cmd.add_argument('--measurements', default=str(MEASUREMENTS))
    check_cmd.add_argument('--page', default=str(PAGE))
    args = parser.parse_args(argv)
    try:
        if args.command == 'measure':
            work = Path(args.build_dir) / 'capacity'
            work.mkdir(parents=True, exist_ok=True)
            measurements = measure(ROOT, work)
            save(measurements, Path(args.out))
            Path(args.page).write_text(render_page(measurements), encoding='utf-8')
            print(
                f'capacity: {len(measurements["topics"])} topic runs,'
                f' {len(measurements["services"])} service runs,'
                f' {len(measurements["ceiling"])} ceilings'
            )
            return 0
        if args.command == 'render':
            Path(args.out).write_text(render_page(load(Path(args.measurements))), encoding='utf-8')
            return 0
        if args.command == 'refresh-inputs':
            refresh_inputs(Path(args.measurements))
            return 0
        problems = check(Path(args.measurements), Path(args.page))
    except CapacityError as error:
        print(f'capacity: error: {error}', file=sys.stderr)
        return 1
    for problem in problems:
        print(problem)
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())
