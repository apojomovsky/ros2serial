# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Unit tests for tools/stack_report.py: .su parsing, call graphs, worst paths."""

import pytest
import stack_report

SU = """\
main:48:static
setup:32:static
r2s_spin:64:static
grow:16:dynamic
"""

OBJDUMP = """\
00000100 <main>:
 100:\t1c d1 \trcall\t.+56\t; 0x13a <setup>
0000013a <setup>:
 13a:\t2a d1 \trcall\t.+84\t; 0x190 <r2s_spin>
00000190 <r2s_spin>:
 190:\t08 95 \tret
"""


def test_su_maps_functions_to_frame_sizes():
    assert stack_report.parse_su(SU) == {
        'main': (48, 'static'),
        'setup': (32, 'static'),
        'r2s_spin': (64, 'static'),
        'grow': (16, 'dynamic'),
    }


def test_su_rejects_garbage():
    with pytest.raises(stack_report.StackError):
        stack_report.parse_su('main:lots:static\n')


def test_su_reads_location_lines():
    text = 'codec.c:244:15:emit_byte\t4\tstatic\ncodec.c:1:1:grow\t16\tdynamic\n'
    assert stack_report.parse_su(text) == {'emit_byte': (4, 'static'), 'grow': (16, 'dynamic')}


def test_su_reduces_cpp_signatures_to_names():
    text = 'sketch.ino:32:6:void setup()\t2\tstatic\n'
    assert stack_report.parse_su(text) == {'setup': (2, 'static')}


def test_su_keeps_cpp_scope_operators():
    text = (
        'HardwareSerial.cpp:117:6:void HardwareSerial::begin(long unsigned int, byte)\t9\tstatic\n'
    )
    assert stack_report.parse_su(text) == {'HardwareSerial::begin': (9, 'static')}


def test_call_graph_strips_target_offsets():
    text = '00000100 <loop>:\n 100:\t1c d1 \trcall\t.+56\t; 0x13a <r2s_framer_poll+0x16>\n'
    assert stack_report.parse_calls(text) == {'loop': ['r2s_framer_poll']}


def test_call_graph_demangles_callee_names(monkeypatch):
    monkeypatch.setattr(stack_report, '_demangle', lambda names: {'_Z3foov': 'foo()'})
    text = (
        '00000100 <_Z3foov>:\n 100:\t08 95 \tret\n00000200 <main>:\n 200:\t1c d1 '
        '\trcall\t.+0\t; 0x100\n'
    )
    assert stack_report.parse_calls(text) == {'main': ['foo']}


def test_call_graph_skips_a_folded_self_call():
    text = (
        '00000100 <encode>:\n'
        ' 100:\t1c d1 \trcall\t.+0\t; 0x108 <encode+0x8>\n'
        ' 108:\t08 95 \tret\n'
        '00000200 <loop>:\n'
        ' 200:\t2a d1 \trcall\t.+0\t; 0x100 <encode>\n'
    )
    assert stack_report.parse_calls(text) == {'loop': ['encode']}


def test_call_graph_skips_a_relaxed_dead_call():
    text = (
        '00000400 <emit_varint>:\n 40c:\t00 d0 '
        '\trcall\t.+0\t; 0x40e <__LOCK_REGION_LENGTH__+0xe>\n'
    )
    assert stack_report.parse_calls(text) == {}


def test_call_graph_follows_rcall_targets():
    assert stack_report.parse_calls(OBJDUMP) == {'main': ['setup'], 'setup': ['r2s_spin']}


def test_worst_path_sums_the_deepest_chain():
    sizes = {'main': (48, 'static'), 'setup': (32, 'static'), 'r2s_spin': (64, 'static')}
    calls = {'main': ['setup'], 'setup': ['r2s_spin']}
    worst = stack_report.worst_stack(sizes, calls, ['main'])
    assert worst['total'] == 144
    assert worst['path'] == ['main', 'setup', 'r2s_spin']


def test_worst_path_counts_unknown_frames_as_zero_and_lists_them():
    worst = stack_report.worst_stack({'setup': (32, 'static')}, {'main': ['setup']}, ['main'])
    assert worst['total'] == 32
    assert worst['unknown'] == ['main']


def test_check_fails_on_a_breached_fixture():
    data = {'uno': {'total': 144, 'path': ['main'], 'unknown': [], 'dynamic': [], 'cycles': []}}
    budgets = {'firmware': {'uno': {'stack': 1}}}
    problems = stack_report.check_stacks(data, budgets)
    assert len(problems) == 1
    assert 'uno' in problems[0] and 'stack' in problems[0]


def test_check_fails_on_a_call_cycle():
    data = {'uno': {'total': 0, 'path': [], 'unknown': [], 'dynamic': [], 'cycles': [['a', 'a']]}}
    budgets = {'firmware': {'uno': {'stack': 10**9}}}
    assert stack_report.check_stacks(data, budgets) != []


def test_measured_table_reports_measured_next_to_static():
    table = stack_report.measured_table({'slice-atmega328p': 144}, {'slice-atmega328p': 100})
    assert table.splitlines()[:2] == [
        '| firmware | static stack (non-LTO -fstack-usage rebuild) | measured stack '
        '(shipped LTO firmware) |',
        '| --- | --- | --- |',
    ]
    assert '| slice-atmega328p | 144 | 100 |' in table.splitlines()


def test_measured_table_marks_missing_measured_as_not_available():
    table = stack_report.measured_table({'slice-atmega328p': 144, 'flood-atmega328p': 160}, {})
    assert '| flood-atmega328p | 160 | n/a |' in table.splitlines()
    assert '| slice-atmega328p | 144 | n/a |' in table.splitlines()


def test_static_worst_sums_the_deepest_chain_from_su_files(tmp_path, monkeypatch):
    (tmp_path / 'firmware.su').write_text(SU)
    monkeypatch.setattr(stack_report, '_run', lambda *args: OBJDUMP)
    worst = stack_report.static_worst(str(tmp_path / 'firmware.elf'), tmp_path)
    assert worst['total'] == 144
    assert worst['path'] == ['main', 'setup', 'r2s_spin']


def test_static_worst_rejects_a_build_without_su_files(tmp_path, monkeypatch):
    monkeypatch.setattr(stack_report, '_run', lambda *args: OBJDUMP)
    with pytest.raises(stack_report.StackError):
        stack_report.static_worst(str(tmp_path / 'firmware.elf'), tmp_path)


def test_collect_skips_xtensa_firmware(tmp_path, monkeypatch):
    avr = tmp_path / 'arduino_hello' / 'uno'
    avr.mkdir(parents=True)
    (avr / 'arduino_hello.ino.elf').write_bytes(b'')
    esp = tmp_path / 'arduino_hello' / 'esp32'
    esp.mkdir(parents=True)
    header = bytearray(64)
    header[0:4] = b'\x7fELF'
    header[4] = 1
    header[5] = 1
    header[18:20] = (0x5E).to_bytes(2, 'little')
    (esp / 'arduino_hello.ino.elf').write_bytes(bytes(header))
    stacked = tmp_path / 'stack' / 'arduino_hello' / 'uno'
    stacked.mkdir(parents=True)
    (stacked / 'arduino_hello.ino.elf').write_bytes(b'')
    (stacked / 'firmware.su').write_text(SU)
    calls = []
    monkeypatch.setattr(stack_report, '_run', lambda *args: calls.append(args[-1]) or OBJDUMP)
    stacks = stack_report.collect(tmp_path)
    assert sorted(stacks) == ['arduino_hello/uno/arduino_hello.ino.elf']
    assert all('esp32' not in elf for elf in calls)


def test_markdown_table_reports_the_delta_against_base():
    stacks = {'uno': {'total': 192}}
    budgets = {'firmware': {'uno': {'stack': 200}}}
    base = {'uno': {'total': 184}}
    table = stack_report.markdown_table(stacks, budgets, base)
    assert '192 (+8 vs base 184)' in table


def test_markdown_table_marks_an_unchanged_stack_as_base():
    stacks = {'uno': {'total': 192}}
    budgets = {'firmware': {'uno': {'stack': 200}}}
    base = {'uno': {'total': 192}}
    table = stack_report.markdown_table(stacks, budgets, base)
    assert '192 (base 192)' in table


def test_collect_skips_cmake_compiler_id_frames(tmp_path, monkeypatch):
    fw = tmp_path / 'fw'
    fw.mkdir()
    (fw / 'firmware.elf').write_bytes(b'')
    (fw / 'firmware.su').write_text('main:48:static\n')
    probe = fw / 'zzz' / 'CompilerIdC'
    probe.mkdir(parents=True)
    (probe / 'probe.su').write_text('CMakeCCompilerId.c:853:5:main\t10\tstatic\n')
    monkeypatch.setattr(stack_report, '_run', lambda *args: OBJDUMP)
    assert stack_report.collect(tmp_path)['fw/firmware.elf']['total'] == 48


def test_call_graph_follows_a_tail_jump_to_another_function():
    text = (
        '00000100 <publish>:\n'
        ' 100:\t0c 94 90 01 \tjmp\t0x190\t; 0x190 <r2s_publish_msg>\n'
        '00000190 <r2s_publish_msg>:\n'
        ' 190:\t08 95 \tret\n'
    )
    assert stack_report.parse_calls(text) == {'publish': ['r2s_publish_msg']}


def test_call_graph_follows_an_rjmp_tail_jump():
    text = (
        '00000100 <publish>:\n'
        ' 100:\t00 c0 \trjmp\t.+120\t; 0x17a <r2s_publish_msg>\n'
        '00000170 <other>:\n'
        ' 170:\t08 95 \tret\n'
        '0000017a <r2s_publish_msg>:\n'
        ' 17a:\t08 95 \tret\n'
    )
    assert stack_report.parse_calls(text) == {'publish': ['r2s_publish_msg']}


def test_call_graph_ignores_jumps_inside_the_same_function():
    text = (
        '00000100 <loop>:\n'
        ' 100:\t00 00 \tnop\n'
        ' 102:\t0c 94 80 00 \tjmp\t0x100\t; 0x100 <loop>\n'
        ' 106:\t00 c0 \trjmp\t.+4\t; 0x10c <loop+0xc>\n'
    )
    assert stack_report.parse_calls(text) == {}


def test_tail_jump_reaches_the_callee_without_the_callers_frame():
    sizes = {'main': (2, 'static'), 'publish': (4, 'static'), 'r2s_publish_msg': (100, 'static')}
    calls = {'main': ['publish'], 'publish': ['r2s_publish_msg']}
    tails = {'publish': {'r2s_publish_msg'}}
    assert stack_report.worst_stack(sizes, calls, ['main'], tails)['total'] == 102
    assert stack_report.worst_stack(sizes, calls, ['main'])['total'] == 106


def test_parse_calls_reports_tail_only_edges():
    text = (
        '00000100 <publish>:\n'
        ' 100:\t0c 94 90 01 \tjmp\t0x190\t; 0x190 <r2s_publish_msg>\n'
        '00000110 <both>:\n'
        ' 110:\t0e 94 90 01 \tcall\t0x190\t; 0x190 <r2s_publish_msg>\n'
        ' 114:\t0c 94 90 01 \tjmp\t0x190\t; 0x190 <r2s_publish_msg>\n'
        '00000190 <r2s_publish_msg>:\n'
        ' 190:\t08 95 \tret\n'
    )
    tails: dict = {}
    stack_report.parse_calls(text, tails)
    assert tails == {'publish': {'r2s_publish_msg'}}


def test_vector_table_jumps_are_not_call_edges():
    text = (
        '00000000 <__vectors>:\n'
        '   0:\t0c 94 66 00 \tjmp\t0xcc\t; 0xcc <__dtors_end>\n'
        '   4:\t0c 94 8e 00 \tjmp\t0x11c\t; 0x11c <__bad_interrupt>\n'
        '0000011c <__bad_interrupt>:\n'
        ' 11c:\t0c 94 00 00 \tjmp\t0\t; 0x0 <__vectors>\n'
        '00000120 <serialEventRun>:\n'
        ' 120:\t0c 94 00 00 \tjmp\t0\t; 0x0 <__vectors>\n'
        '00000200 <main>:\n'
        ' 200:\t0e 94 90 00 \tcall\t0x120\t; 0x120 <serialEventRun>\n'
    )
    tails: dict = {}
    calls = stack_report.parse_calls(text, tails)
    assert '__vectors' not in calls
    worst = stack_report.worst_stack({'main': (2, 'static')}, calls, ['main'], tails)
    assert worst['cycles'] == []
    assert worst['total'] == 2
    assert '__vectors' in worst['unknown']


def test_a_jump_into_a_function_body_ignores_a_foreign_symbol_name():
    text = (
        '00000100 <setup>:\n'
        ' 100:\t00 c0 \trjmp\t.+30\t; 0x120 <__stack+0x20>\n'
        ' 120:\t08 95 \tret\n'
        '00000200 <loop>:\n'
        ' 200:\t00 c0 \trjmp\t.+30\t; 0x120 <__stack+0x20>\n'
    )
    assert stack_report.parse_calls(text) == {'loop': ['setup']}


CALL_TRIGGER = (
    'service.hpp:520:22:bool r2s::Client<Svc>::call(const Request&, r2s::Client<Svc>::Response&)'
    ' [with Svc = std_srvs::srv::Trigger]\t97\tstatic\n'
)
CALL_SET_BOOL = CALL_TRIGGER.replace('Trigger', 'SetBool').replace('\t97\t', '\t41\t')


def test_template_members_join_the_call_graph_with_their_own_frames(monkeypatch):
    names = {
        '_Zt': 'r2s::Client<std_srvs::srv::Trigger>::call(std_srvs::srv::Trigger_Request const&)',
        '_Zs': 'r2s::Client<std_srvs::srv::SetBool>::call(std_srvs::srv::SetBool_Request const&)',
    }
    monkeypatch.setattr(stack_report, '_demangle', lambda raw: names)
    text = (
        '00000100 <_Zt>:\n 100:\t08 95 \tret\n'
        '00000110 <_Zs>:\n 110:\t08 95 \tret\n'
        '00000200 <main>:\n'
        ' 200:\t0e 94 80 00 \tcall\t0x100\t; 0x100 <_Zt>\n'
        '00000210 <loop>:\n'
        ' 210:\t0e 94 88 00 \tcall\t0x110\t; 0x110 <_Zs>\n'
    )
    sizes = stack_report.parse_su(CALL_TRIGGER + CALL_SET_BOOL + 'main:2:static\nloop:2:static\n')
    calls = stack_report.parse_calls(text)
    trigger = stack_report.worst_stack(sizes, calls, ['main'])
    set_bool = stack_report.worst_stack(sizes, calls, ['loop'])
    assert (trigger['total'], trigger['unknown']) == (99, [])
    assert (set_bool['total'], set_bool['unknown']) == (43, [])


# Both spellings as avr-gcc 7.3.0 and its avr-c++filt print them.
@pytest.mark.parametrize(
    ('recorded', 'demangled', 'name'),
    [
        (
            'void r2s::detail::dispatch_subscriber(void*, uint8_t) [with T = std_msgs::msg::Bool]',
            'void r2s::detail::dispatch_subscriber<std_msgs::msg::Bool>(void*, unsigned char)',
            'r2s::detail::dispatch_subscriber<std_msgs::msg::Bool>',
        ),
        (
            'void ns::C<T>::mem(U) [with U = long int; T = ns::A]',
            'void ns::C<ns::A>::mem<long>(long) [clone .isra.9]',
            'ns::C<ns::A>::mem<long>',
        ),
        (
            'void ns::D<T, N>::run() [with T = long unsigned int; unsigned char N = 200]',
            'ns::D<unsigned long, (unsigned char)200>::run() [clone .isra.16]',
            'ns::D<unsigned long, 200>::run',
        ),
        (
            'void ns::freeu() [with unsigned int N = 5]',
            'void ns::freeu<5u>()',
            'ns::freeu<5>',
        ),
        (
            'bool ns::C<T>::call(const T&) [with T = ns::Pair<ns::Pair<int> >]',
            'ns::C<ns::Pair<ns::Pair<int> > >::call(ns::Pair<ns::Pair<int> > const&)',
            'ns::C<ns::Pair<ns::Pair<int>>>::call',
        ),
        (
            'ns::C<T>::C() [with T = const char*]',
            'ns::C<char const*>::C()',
            'ns::C<char const*>::C',
        ),
        (
            'bool ns::C<T>::operator<(const ns::C<T>&) [with T = ns::A]',
            'ns::C<ns::A>::operator<(ns::C<ns::A> const&) [clone .isra.12]',
            'ns::C<ns::A>::operator<',
        ),
        (
            'bool ns::C<T>::operator()(int) [with T = ns::A]',
            'ns::C<ns::A>::operator()(int) [clone .isra.13]',
            'ns::C<ns::A>::operator()',
        ),
        (
            'ns::C<T>::operator bool() [with T = ns::A]',
            'ns::C<ns::A>::operator bool() [clone .isra.11]',
            'ns::C<ns::A>::operator bool',
        ),
    ],
)
def test_both_sources_spell_a_template_function_the_same(recorded, demangled, name):
    assert list(stack_report.parse_su(f't.hpp:1:1:{recorded}\t4\tstatic\n')) == [name]
    assert stack_report._canon(demangled) == name


def test_a_compiler_clone_gets_the_frame_its_su_line_records():
    sizes = stack_report.parse_su(
        'session.c:534:13:send_ack.constprop\t3\tstatic\n'
        'topics.c:69:21:bind.part.1\t29\tstatic\n'
        'main.c:1:1:main\t2\tstatic\n'
    )
    calls = {'main': ['send_ack.constprop.2'], 'send_ack.constprop.2': ['bind.part.1']}
    worst = stack_report.worst_stack(sizes, calls, ['main'])
    assert worst['total'] == 34
    assert worst['unknown'] == []


def test_a_clone_from_a_cpp_unit_gets_the_frame_under_its_plain_name():
    sizes = stack_report.parse_su(
        'ros2serial.h:482:28:r2s_status_t r2s_publish_one(r2s_session_t*, uint8_t)\t26\tstatic\n'
    )
    calls = {'main': ['r2s_publish_one.constprop.1']}
    worst = stack_report.worst_stack(sizes, calls, ['main'])
    assert (worst['total'], worst['unknown']) == (26, ['main'])


def test_clones_sharing_one_su_name_count_the_larger_frame():
    # The .su file drops the number, so which line belongs to which clone is
    # unknowable; only the larger frame is safe for both.
    sizes = stack_report.parse_su(
        'a.c:1:1:send.constprop\t40\tstatic\na.c:1:1:send.constprop\t3\tstatic\n'
    )
    calls = {'main': ['send.constprop.0'], 'loop': ['send.constprop.1']}
    assert stack_report.worst_stack(sizes, calls, ['main'])['total'] == 40
    assert stack_report.worst_stack(sizes, calls, ['loop'])['total'] == 40


def test_a_frame_shared_between_su_files_keeps_the_larger(tmp_path, monkeypatch):
    (tmp_path / 'a.su').write_text('main:48:static\n')
    (tmp_path / 'b.su').write_text('main:10:static\n')
    monkeypatch.setattr(stack_report, '_run', lambda *args: '00000100 <main>:\n')
    assert stack_report.static_worst(str(tmp_path / 'firmware.elf'), tmp_path)['total'] == 48


def test_anonymous_namespace_functions_count_as_separate_nodes(monkeypatch):
    names = {
        '_Zf': '(anonymous namespace)::find_publisher(unsigned char)',
        '_Za': '(anonymous namespace)::admit(void const*)',
    }
    monkeypatch.setattr(stack_report, '_demangle', lambda raw: names)
    text = (
        '00000100 <_Zf>:\n 100:\t08 95 \tret\n'
        '00000110 <_Za>:\n'
        ' 110:\t0e 94 80 00 \tcall\t0x100\t; 0x100 <_Zf>\n'
        '00000200 <main>:\n'
        ' 200:\t0e 94 88 00 \tcall\t0x110\t; 0x110 <_Za>\n'
    )
    sizes = stack_report.parse_su(
        'runtime.cpp:73:9:uint8_t {anonymous}::find_publisher(uint8_t)\t8\tstatic\n'
        'runtime.cpp:132:6:bool {anonymous}::admit(const void*)\t3\tstatic\n'
        'main.cpp:1:5:int main()\t2\tstatic\n'
    )
    worst = stack_report.worst_stack(sizes, stack_report.parse_calls(text), ['main'])
    assert worst['path'] == ['main', '{anonymous}::admit', '{anonymous}::find_publisher']
    assert worst['total'] == 13
    assert worst['unknown'] == []


def test_a_tail_jump_between_functions_of_one_name_is_kept():
    # Two C files may each hold a static function called bind.
    text = (
        '00000100 <bind>:\n'
        ' 100:\t0c 94 90 00 \tjmp\t0x120\t; 0x120 <bind>\n'
        '00000120 <bind>:\n'
        ' 120:\t0e 94 a0 00 \tcall\t0x140\t; 0x140 <emit>\n'
        '00000140 <emit>:\n'
        ' 140:\t08 95 \tret\n'
        '00000200 <main>:\n'
        ' 200:\t0e 94 80 00 \tcall\t0x100\t; 0x100 <bind>\n'
    )
    sizes = {'main': (2, 'static'), 'bind': (10, 'static'), 'emit': (30, 'static')}
    tails: dict = {}
    calls = stack_report.parse_calls(text, tails)
    worst = stack_report.worst_stack(sizes, calls, ['main'], tails)
    assert worst['path'] == ['main', 'bind@100', 'bind@120', 'emit']
    assert worst['total'] == 42
    assert (worst['unknown'], worst['cycles']) == ([], [])


def test_a_call_into_the_body_of_a_shared_name_reaches_the_right_function():
    text = (
        '00000100 <bind>:\n 100:\t08 95 \tret\n'
        '00000120 <bind>:\n 120:\t08 95 \tret\n'
        '00000200 <main>:\n'
        ' 200:\t0e 94 92 00 \tcall\t0x124\t; 0x124 <bind+0x4>\n'
    )
    assert stack_report.parse_calls(text) == {'main': ['bind@120']}
