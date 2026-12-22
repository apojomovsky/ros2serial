# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""C emission: the line wrapping the generated files share.

Every emitter breaks long lines the way uncrustify would, so the golden files
are already formatted: calls pack greedily one level past the line, string
rows never touch the literal text, and comments refill greedily. Topics,
services and actions share these helpers instead of each growing their own.
"""

from __future__ import annotations

from r2s_gen import escaping
from r2s_gen.msgs import MessageError


def _indent_of(line: str) -> str:
    """Return the leading spaces of a line."""
    return line[: len(line) - len(line.lstrip(' '))]


def _cont_for(first: str) -> str:
    """Return the continuation indent uncrustify uses: one level past the line."""
    return _indent_of(first) + '  '


def _arg_text(arg) -> str:
    """Render the source of an argument: plain text, or head(inner)tail for a call."""
    if isinstance(arg, str):
        return arg
    head, sub, tail = arg
    return f'{head}({", ".join(sub)}){tail}'


def _flush(lines: list, line: str) -> None:
    """Append a built line, unless it holds nothing but its indent."""
    if line.strip():
        lines.append(line)


def _split_member(arg: str) -> tuple | None:
    """Split an address-of-member argument as (receiver, member), else None."""
    head, dot, member = arg.partition('.')
    if not dot or not head.startswith('&') or not member:
        return None
    if '(' in arg or ')' in arg:
        return None
    return head, member


def _fill(start: str, cont: str, args: list, last: str, limit: int) -> list:
    """Greedy bin-pack of args; a member access splits when it fits nowhere whole."""
    lines: list = []
    line = start
    fresh = True
    for position, arg in enumerate(args):
        comma = ',' if position < len(args) - 1 else ''
        rest = last if position == len(args) - 1 else ''
        text = _arg_text(arg) + comma
        gap = '' if fresh else ' '
        if len(line) + len(gap) + len(text) + len(rest) <= limit:
            line += gap + text + rest
            fresh = False
            continue
        if len(cont) + len(text) + len(rest) <= limit:
            _flush(lines, line)
            line = cont + text + rest
            fresh = False
            continue
        member = _split_member(arg) if isinstance(arg, str) else None
        if member is not None:
            if line.endswith('(') or fresh or cont == '    ':
                if not line.endswith('('):
                    _flush(lines, line)
                    lines.append(cont + member[0] + '.')
                else:
                    lines.append(line + member[0] + '.')
                line = cont + member[1] + comma + rest
            else:
                _flush(lines, line)
                lines.append(cont + member[0] + '.')
                line = cont + '  ' + member[1] + comma + rest
            fresh = False
            continue
        if not isinstance(arg, str):
            head, sub, tail = arg
            opener = head + '('
            if not fresh and len(line) + 1 + len(opener) <= limit:
                head_start = line + ' ' + opener
            else:
                _flush(lines, line)
                head_start = cont + opener
            inner = call_lines(head_start, sub, ')' + tail + comma + rest, limit, cont)
            lines.extend(inner[:-1])
            line = inner[-1]
            fresh = False
            continue
        _flush(lines, line)
        line = cont + text + rest
        fresh = False
    lines.append(line)
    return lines


def call_lines(first: str, args: list, last: str, limit: int = 100, cont=None) -> list:
    """
    Wrap a call the way uncrustify wraps one.

    A single line when it fits, else broken after the paren with the
    arguments packed greedily one level past the line. A head that alone
    overflows splits between the name and the paren instead.
    """
    if cont is None:
        cont = _cont_for(first)
    single = first + ', '.join(_arg_text(arg) for arg in args) + last
    if len(single) <= limit:
        return [single]
    if len(first) > limit:
        if not first.endswith('('):
            raise MessageError(
                'formatting.call_lines',
                'the overflowing head does not end with an opening paren',
                'regenerate the sources',
            )
        new_first = _indent_of(first) + '('
        return [first[:-1], *_fill(new_first, cont, args, last, limit)]
    return [first, *_fill(cont, cont, args, last, limit)]


def switch_call_lines(first: str, args: list, limit: int = 100) -> list:
    """
    Wrap a switch on a call the way uncrustify wraps one.

    A single line when it fits, else the call packed like call_lines with
    its closes hugging the last argument and the brace on its own line.
    """
    single = first + ', '.join(_arg_text(arg) for arg in args) + ')) {'
    if len(single) <= limit:
        return [single]
    cont = _cont_for(first)
    return [first, *_fill(cont, cont, args, '))', limit), _indent_of(first) + '{']


def decl_lines(ret: str, name: str, params: str, last: str, limit: int = 100) -> list:
    """
    Wrap a declaration the way uncrustify wraps one.

    A single line when it fits, else broken after the paren with the
    parameters one level past the line. A head that alone overflows keeps
    the name on its own line with the paren opening the parameters.
    """
    if len(f'{ret} {name}({params}){last}') <= limit:
        return [f'{ret} {name}({params}){last}']
    head = f'{ret} {name}('
    if len(head) <= limit:
        return [head, f'  {params}){last}']
    if len(f'{name}(') <= limit:
        return [ret, f'{name}(', f'  {params}){last}']
    return [ret, name, f'  ({params}){last}']


def assign_lines(indent: str, lhs: str, head: str, arg: str, last: str, limit: int = 100) -> list:
    """
    Wrap an assignment the way uncrustify wraps one.

    Unbroken, then after the equals sign, then after the call paren.
    """
    if len(f'{indent}{lhs} = {head}{arg}{last}') <= limit:
        return [f'{indent}{lhs} = {head}{arg}{last}']
    cont = indent + '  '
    return [f'{indent}{lhs} =', *call_lines(f'{cont}{head}', [arg], last, limit, cont)]


def reset_lines(c_name: str, ctype: str, limit: int = 100) -> list[str]:
    """
    Wrap a dispatch slot reset the way uncrustify wraps one.

    A single line when it fits, else the member access split after its
    dot with the equals sign and the value one level past the line.
    """
    single = f'        r2s_rx_buf.{c_name} = ({ctype}) {{0}};'
    if len(single) <= limit:
        return [single]
    return [
        '        r2s_rx_buf.',
        f'        {c_name}',
        '          =',
        f'          ({ctype}) {{0}};',
    ]


def member_lines(indent: str, kind: str, name: str, last: str = ';', limit: int = 100) -> list:
    """Wrap a struct member the way uncrustify wraps one: after the type."""
    if len(f'{indent}{kind} {name}{last}') <= limit:
        return [f'{indent}{kind} {name}{last}']
    return [f'{indent}{kind}', f'{indent}  {name}{last}']


def _string_chunks(content: str, cap: int) -> list:
    """
    Split content into string pieces.

    Longest prefix ending after a non-alphanumeric.
    """
    piece = content[:cap]
    cut = len(piece)
    for at in range(len(piece), 0, -1):
        if not piece[at - 1].isalnum():
            cut = at
            break
    if cut >= len(content):
        cut = min(len(content) - 1, cap)
    return [content[:cut], content[cut:]]


def string_row(indent: str, content: str, last: str, limit: int = 100) -> list:
    """Split a table string row across lines: never touch the literal text."""
    literal = escaping.c_string(content)
    if len(f'{indent}{literal}{last}') <= limit:
        return [f'{indent}{literal}{last}']
    cap = limit - len(indent) - 2
    final = cap - len(last)
    chunks: list = []
    rest = content
    while len(rest) > final:
        head, rest = _string_chunks(rest, cap)
        chunks.append(head)
    chunks.append(rest)
    escaped = [escaping.c_string(chunk)[1:-1] for chunk in chunks]
    rows = [f'{indent}"{escaped[0]}"']
    rows.extend(f'{indent}"{chunk}"' for chunk in escaped[1:-1])
    rows.append(f'{indent}"{escaped[-1]}"{last}')
    return rows


def define_lines(name: str, value: str, limit: int = 100) -> list:
    """
    Emit a define: one line within the limit, else the value on its own line.

    A head past the limit breaks after the define first.
    """
    if len(f'#define {name} {value}') <= limit:
        return [f'#define {name} {value}']
    if len(f'#define {name}') > limit:
        return ['#define \\', f'  {name} \\', f'  {value}']
    return [f'#define {name} \\', f'  {value}']


def comment_lines(first: str, cont: str, last: str, text: str, limit: int = 100) -> list:
    """Greedy word fill of a comment paragraph, first word always placed."""
    words = text.split(' ')
    rows: list = []
    line = first
    fresh = True
    for position, word in enumerate(words):
        ending = last if position == len(words) - 1 else ''
        if fresh:
            line += word
            fresh = False
        elif len(line) + 1 + len(word) + len(ending) <= limit:
            line += ' ' + word
        else:
            rows.append(line)
            line = cont + word
    rows.append(line + last)
    return rows


def doc_lines(template: list, text: str, limit: int = 100) -> list:
    """
    Refill a doc comment greedily when the template overflows.

    Uncrustify leaves comments alone, so the refill is stable wherever the
    comment lands.
    """
    if all(len(row) <= limit for row in template):
        return template
    return comment_lines('/* ', ' * ', ' */', text, limit)
