# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Unit tests for tools/size_report.py: avr-size parsing and budget checks."""

import pytest
import size_report

AVR_SIZE = """\
   text\t   data\t    bss\t    dec\t    hex\tfilename
   8000\t    200\t    600\t   8800\t   2260\tfirmware.elf
"""

NM_SIZES = """\
00800100 00000020 t _etext
008001eb 00000004 b r2s_rx_buf
00800460 000000e0 b r2s_runtime_topics
"""

S3_BERKELEY = """\
   text\t   data\t    bss\t    dec\t    hex\tfilename
 233871\t  72195\t 520110\t 826176\t  c9b40\tarduino_button_led.ino.elf
"""

S3_SYSV = """\
arduino_button_led.ino.elf  :
section                  size         addr
.rtc.text                   0   1611653120
.rtc.force_fast             0   1611653120
.rtc_noinit                 0   1342177792
.rtc.force_slow            32   1342177792
.rtc_reserved              40   1611661272
.iram0.vectors           1028   1077362688
.iram0.text             67791   1077363716
.dram0.dummy            52480   1070104576
.dram0.data             14855   1070157056
.noinit                     1   1070171911
.dram0.bss               8824   1070171912
.flash.text            160396   1107296288
.flash_rodata_dummy    196608   1006632992
.flash.appdesc            256   1006829600
.flash.rodata           57308   1006829856
.eh_frame                4400   1006887164
.ext_ram.dummy         262112   1006632992
.iram0.text_end            45   1077431507
.dram0.heap_start           0   1070180736
Total                 7297200
"""

S3_CLASSIC_SYSV = """\
arduino_button_led.ino.elf  :
section                 size         addr
.rtc.force_slow           32   1342177792
.rtc_fast_reserved        16   1073225712
.rtc_slow_reserved        24   1342185448
.iram0.vectors          1028   1074266112
.iram0.text            62003   1074267140
.dram0.data            16961   1073470304
.ext_ram_noinit            0   1065353216
.noinit                    3   1073487265
.ext_ram.bss               0   1065353216
.dram0.bss              6512   1073487272
.flash.appdesc           256   1061158944
.flash.rodata          52484   1061159200
.eh_frame               3808   1061211684
.flash.text           144728   1074593824
.dram0.heap_start          0   1073493784
Total                5760091
"""

C3_SYSV = """\
arduino_button_led.ino.elf  :
section                  size         addr
.rtc.force_slow            32   1342177280
.rtc_reserved              40   1342185432
.iram0.text             57702   1077411840
.iram0.text_end           154   1077469542
.dram0.dummy            57856   1070071808
.dram0.data              7954   1070129664
.noinit                     2   1070137618
.dram0.bss               7888   1070137632
.flash.text            173106   1107296288
.flash_rodata_dummy    196608   1006632992
.flash.appdesc            256   1006829600
.flash.rodata           55236   1006829856
.eh_frame               12260   1006885372
.dram0.heap_start           0   1070145520
Total                 6596882
"""


def test_flash_is_text_plus_data_and_ram_is_data_plus_bss():
    sizes = size_report.parse_avr_size(AVR_SIZE)
    assert sizes['flash'] == 8200
    assert sizes['ram'] == 800


def test_avr_size_rejects_garbage():
    with pytest.raises(size_report.SizeError):
        size_report.parse_avr_size('not an avr-size table\n')


def test_nm_sizes_maps_symbols_to_byte_counts():
    assert size_report.parse_nm_sizes(NM_SIZES) == {
        '_etext': 32,
        'r2s_rx_buf': 4,
        'r2s_runtime_topics': 224,
    }


def test_check_passes_inside_budget():
    measurements = {'uno': {'flash': 8200, 'ram': 800}}
    budgets = {'firmware': {'uno': {'flash': 9000, 'ram': 1000}}}
    assert size_report.check_sizes(measurements, budgets) == []


def test_check_names_each_breach():
    measurements = {'uno': {'flash': 9500, 'ram': 800}}
    budgets = {'firmware': {'uno': {'flash': 9000, 'ram': 1000}}}
    problems = size_report.check_sizes(measurements, budgets)
    assert len(problems) == 1
    assert 'uno' in problems[0] and 'flash' in problems[0]


def test_check_ignores_firmware_without_a_budget():
    measurements = {'new_board': {'flash': 10**9, 'ram': 10**9}}
    assert size_report.check_sizes(measurements, {'firmware': {}}) == []


def test_check_fails_on_a_breached_fixture():
    measurements = {'uno': {'flash': 8200, 'ram': 800}}
    budgets = {'firmware': {'uno': {'flash': 1, 'ram': 1}}}
    assert len(size_report.check_sizes(measurements, budgets)) == 2


def test_markdown_table_reports_the_delta_against_base():
    measurements = {'uno': {'flash': 8200, 'ram': 800}}
    budgets = {'firmware': {'uno': {'flash': 9000, 'ram': 1000}}}
    base = {'uno': {'flash': 8100, 'ram': 800}}
    table = size_report.markdown_table(measurements, budgets, base)
    assert '8200 (+100 vs base 8100)' in table
    assert '800 (base 800)' in table


def test_markdown_table_reports_a_shrink_against_base():
    measurements = {'uno': {'flash': 8000, 'ram': 800}}
    budgets = {'firmware': {'uno': {'flash': 9000, 'ram': 1000}}}
    base = {'uno': {'flash': 8100, 'ram': 800}}
    table = size_report.markdown_table(measurements, budgets, base)
    assert '8000 (-100 vs base 8100)' in table


def elf_bytes(machine):
    header = bytearray(64)
    header[0:4] = b'\x7fELF'
    header[4] = 1
    header[5] = 1
    header[18:20] = machine.to_bytes(2, 'little')
    return bytes(header)


def test_elf_machine_reads_a_riscv_header(tmp_path):
    firmware = tmp_path / 'ch32v' / 'ch32v_minimal.elf'
    firmware.parent.mkdir(parents=True)
    firmware.write_bytes(elf_bytes(0xF3))
    assert size_report.elf_machine(firmware) == 0xF3


def test_elf_machine_reads_an_xtensa_header(tmp_path):
    firmware = tmp_path / 'esp32.elf'
    firmware.write_bytes(elf_bytes(0x5E))
    assert size_report.elf_machine(firmware) == 0x5E


def test_elf_machine_reads_an_avr_header(tmp_path):
    firmware = tmp_path / 'uno.elf'
    firmware.write_bytes(elf_bytes(83))
    assert size_report.elf_machine(firmware) == 83


def test_elf_machine_reads_an_arm_header(tmp_path):
    firmware = tmp_path / 'bluepill.elf'
    firmware.write_bytes(elf_bytes(0x28))
    assert size_report.elf_machine(firmware) == 0x28


def test_elf_machine_is_none_when_unreadable(tmp_path):
    assert size_report.elf_machine(tmp_path / 'missing.elf') is None
    empty = tmp_path / 'empty.elf'
    empty.write_bytes(b'')
    assert size_report.elf_machine(empty) is None


def fake_run(calls):
    def run(tool, *args):
        calls.append(tool)
        if '--print-size' in args:
            return NM_SIZES
        return AVR_SIZE

    return run


def empty_data_dir(tmp_path, monkeypatch):
    data = tmp_path / 'arduino-data'
    data.mkdir()
    monkeypatch.setenv('R2S_ARDUINO_DATA_DIR', str(data))
    return data


def test_measure_uses_the_xtensa_tools_for_xtensa_firmware(tmp_path, monkeypatch):
    empty_data_dir(tmp_path, monkeypatch)
    firmware = tmp_path / 'arduino_minimal' / 'esp32' / 'arduino_minimal.ino.elf'
    firmware.parent.mkdir(parents=True)
    firmware.write_bytes(elf_bytes(0x5E))
    calls = []

    def run(tool, *args):
        calls.append(tool)
        if args and args[0] == '-A':
            return S3_SYSV
        if '--print-size' in args:
            return NM_SIZES
        return S3_BERKELEY

    monkeypatch.setattr(size_report, '_run', run)
    sizes = size_report.measure(tmp_path)['arduino_minimal/esp32/arduino_minimal.ino.elf']
    assert 'xtensa-esp32-elf-size' in calls
    assert 'avr-size' not in calls
    assert sizes['flash'] == 233871 + 72195
    assert sizes['ram'] == 23680


def test_measure_uses_the_riscv_tools_for_riscv_firmware(tmp_path, monkeypatch):
    empty_data_dir(tmp_path, monkeypatch)
    firmware = tmp_path / 'ch32v_minimal' / 'ch32v003' / 'ch32v_minimal.elf'
    firmware.parent.mkdir(parents=True)
    firmware.write_bytes(elf_bytes(0xF3))
    calls = []
    monkeypatch.setattr(size_report, '_run', fake_run(calls))
    sizes = size_report.measure(tmp_path)['ch32v_minimal/ch32v003/ch32v_minimal.elf']
    assert 'riscv-none-elf-size' in calls
    assert 'avr-size' not in calls
    assert sizes['flash'] == 8200


def test_measure_keeps_the_avr_tools_for_avr_firmware(tmp_path, monkeypatch):
    empty_data_dir(tmp_path, monkeypatch)
    firmware = tmp_path / 'arduino_minimal' / 'uno' / 'arduino_minimal.ino.elf'
    firmware.parent.mkdir(parents=True)
    firmware.write_bytes(elf_bytes(83))
    calls = []
    monkeypatch.setattr(size_report, '_run', fake_run(calls))
    size_report.measure(tmp_path)
    assert 'avr-size' in calls
    assert 'xtensa-esp32-elf-size' not in calls


def test_measure_keeps_the_avr_tools_when_the_machine_is_unknown(tmp_path, monkeypatch):
    empty_data_dir(tmp_path, monkeypatch)
    firmware = tmp_path / 'stubbed' / 'uno' / 'stubbed.ino.elf'
    firmware.parent.mkdir(parents=True)
    firmware.write_bytes(b'')
    calls = []
    monkeypatch.setattr(size_report, '_run', fake_run(calls))
    size_report.measure(tmp_path)
    assert 'avr-size' in calls
    assert 'xtensa-esp32-elf-size' not in calls


def test_measure_uses_the_arm_tools_for_arm_firmware(tmp_path, monkeypatch):
    empty_data_dir(tmp_path, monkeypatch)
    cache = tmp_path / 'empty-cache'
    cache.mkdir()
    monkeypatch.setenv('R2S_CACHE_DIR', str(cache))
    monkeypatch.setenv('PATH', '/usr/bin:/bin')
    firmware = tmp_path / 'stm32' / 'firmware.elf'
    firmware.parent.mkdir(parents=True)
    firmware.write_bytes(elf_bytes(0x28))
    calls = []
    monkeypatch.setattr(size_report, '_run', fake_run(calls))
    sizes = size_report.measure(tmp_path)['stm32/firmware.elf']
    assert 'arm-none-eabi-size' in calls
    assert 'avr-size' not in calls
    assert 'xtensa-esp32-elf-size' not in calls
    assert sizes['flash'] == 8200


def test_arm_tool_overrides_win(tmp_path, monkeypatch):
    monkeypatch.setenv('R2S_ARM_SIZE', 'custom-size')
    monkeypatch.setenv('R2S_ARM_NM', 'custom-nm')
    assert size_report._arm_tool('arm-none-eabi-size', 'R2S_ARM_SIZE') == 'custom-size'
    assert size_report._arm_tool('arm-none-eabi-nm', 'R2S_ARM_NM') == 'custom-nm'


def test_arm_tools_prefer_path_then_cache_then_bare_name(tmp_path, monkeypatch):
    monkeypatch.delenv('R2S_ARM_SIZE', raising=False)
    monkeypatch.setenv('PATH', '/usr/bin:/bin')
    cache = tmp_path / 'cache'
    tool = cache / 'xpack-arm' / 'xpack-arm-none-eabi-gcc-1' / 'bin' / 'arm-none-eabi-size'
    tool.parent.mkdir(parents=True)
    tool.write_bytes(b'')
    monkeypatch.setenv('R2S_CACHE_DIR', str(cache))
    assert size_report._arm_tool('arm-none-eabi-size', 'R2S_ARM_SIZE') == str(tool)


def test_arm_tools_fall_back_to_the_bare_name(tmp_path, monkeypatch):
    monkeypatch.delenv('R2S_ARM_SIZE', raising=False)
    monkeypatch.delenv('R2S_ARM_NM', raising=False)
    cache = tmp_path / 'empty-cache'
    cache.mkdir()
    monkeypatch.setenv('R2S_CACHE_DIR', str(cache))
    monkeypatch.setenv('PATH', '/usr/bin:/bin')
    assert size_report._arm_tool('arm-none-eabi-size', 'R2S_ARM_SIZE') == 'arm-none-eabi-size'
    assert size_report._arm_tool('arm-none-eabi-nm', 'R2S_ARM_NM') == 'arm-none-eabi-nm'


def test_xtensa_tools_resolve_into_the_installed_core(tmp_path, monkeypatch):
    data = empty_data_dir(tmp_path, monkeypatch)
    tool = (
        data
        / 'packages'
        / 'esp32'
        / 'tools'
        / 'esp-x32'
        / '2601'
        / 'bin'
        / 'xtensa-esp32-elf-size'
    )
    tool.parent.mkdir(parents=True)
    tool.write_bytes(b'')
    assert size_report.xtensa_size() == str(tool)


def test_xtensa_tools_fall_back_to_the_bare_name(tmp_path, monkeypatch):
    empty_data_dir(tmp_path, monkeypatch)
    assert size_report.xtensa_size() == 'xtensa-esp32-elf-size'
    assert size_report.xtensa_nm() == 'xtensa-esp32-elf-nm'


def test_xtensa_tool_overrides_win(tmp_path, monkeypatch):
    empty_data_dir(tmp_path, monkeypatch)
    monkeypatch.setenv('R2S_XTENSA_SIZE', 'custom-size')
    monkeypatch.setenv('R2S_XTENSA_NM', 'custom-nm')
    assert size_report.xtensa_size() == 'custom-size'
    assert size_report.xtensa_nm() == 'custom-nm'


def test_sysv_maps_sections_to_byte_counts():
    sections = size_report.parse_sysv_size(S3_SYSV)
    assert sections['.dram0.data'] == 14855
    assert sections['.dram0.bss'] == 8824
    assert sections['.dram0.dummy'] == 52480
    assert sections['.flash_rodata_dummy'] == 196608
    assert sections['.ext_ram.dummy'] == 262112
    assert '.debug_info' not in sections


def test_sysv_rejects_garbage():
    with pytest.raises(size_report.SizeError):
        size_report.parse_sysv_size('not a size table\n')


def test_esp32_ram_counts_dram_data_bss_and_noinit_only():
    sections = size_report.parse_sysv_size(S3_SYSV)
    assert size_report.esp32_ram(sections) == 23680


def test_esp32_ram_matches_arduino_cli_on_the_classic_chip():
    sections = size_report.parse_sysv_size(S3_CLASSIC_SYSV)
    assert size_report.esp32_ram(sections) == 23476


def test_esp32_ram_matches_arduino_cli_on_the_c3():
    sections = size_report.parse_sysv_size(C3_SYSV)
    assert size_report.esp32_ram(sections) == 15844


def test_esp32_ram_refuses_an_elf_without_dram_sections():
    with pytest.raises(size_report.SizeError):
        size_report.esp32_ram(size_report.parse_sysv_size(AVR_SIZE))


CH32V_SYSV = """\
ch32v_minimal.elf  :
section                  size         addr
.text                    8000   134217728
.data                     200   536870912
.bss                      600   536871112
Total                    8800
"""


def test_measure_reports_dram_ram_for_riscv_firmware_with_dram_sections(tmp_path, monkeypatch):
    empty_data_dir(tmp_path, monkeypatch)
    firmware = tmp_path / 'arduino_button_led' / 'esp32c3' / 'arduino_button_led.ino.elf'
    firmware.parent.mkdir(parents=True)
    firmware.write_bytes(elf_bytes(0xF3))

    def run(tool, *args):
        if args and args[0] == '-A':
            return C3_SYSV
        if '--print-size' in args:
            return NM_SIZES
        return S3_BERKELEY

    monkeypatch.setattr(size_report, '_run', run)
    sizes = size_report.measure(tmp_path)['arduino_button_led/esp32c3/arduino_button_led.ino.elf']
    assert sizes['flash'] == 233871 + 72195
    assert sizes['ram'] == 15844


def test_measure_keeps_berkeley_ram_for_riscv_firmware_without_dram_sections(
    tmp_path, monkeypatch
):
    empty_data_dir(tmp_path, monkeypatch)
    firmware = tmp_path / 'ch32v_minimal' / 'ch32v003' / 'ch32v_minimal.elf'
    firmware.parent.mkdir(parents=True)
    firmware.write_bytes(elf_bytes(0xF3))

    def run(tool, *args):
        if args and args[0] == '-A':
            return CH32V_SYSV
        if '--print-size' in args:
            return NM_SIZES
        return AVR_SIZE

    monkeypatch.setattr(size_report, '_run', run)
    sizes = size_report.measure(tmp_path)['ch32v_minimal/ch32v003/ch32v_minimal.elf']
    assert sizes['flash'] == 8200
    assert sizes['ram'] == 800


def test_measure_reports_dram_ram_for_xtensa_firmware(tmp_path, monkeypatch):
    empty_data_dir(tmp_path, monkeypatch)
    firmware = tmp_path / 'arduino_button_led' / 'esp32s3' / 'arduino_button_led.ino.elf'
    firmware.parent.mkdir(parents=True)
    firmware.write_bytes(elf_bytes(0x5E))
    outputs = []

    def run(tool, *args):
        outputs.append((tool, args))
        if args and args[0] == '-A':
            return S3_SYSV
        if '--print-size' in args:
            return NM_SIZES
        return S3_BERKELEY

    monkeypatch.setattr(size_report, '_run', run)
    sizes = size_report.measure(tmp_path)['arduino_button_led/esp32s3/arduino_button_led.ino.elf']
    assert sizes['flash'] == 233871 + 72195
    assert sizes['ram'] == 23680
    assert any(args and args[0] == '-A' for _, args in outputs)
