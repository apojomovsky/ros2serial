# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Message loading: the .msg grammar, the search order and the bundled snapshots."""

import os
from pathlib import Path

import pytest
from hypothesis import given
from hypothesis import seed
from hypothesis import settings
from hypothesis import strategies as st
from hypothesis.database import DirectoryBasedExampleDatabase
from r2s_gen import msgs
from support import write_message

PARSE_DB = Path(__file__).resolve().parent / 'parse_db'
PARSE_SEED = 20261026

DISTROS = ['jazzy', 'lyrical', 'rolling']


def source_tree(tmp_path: Path) -> Path:
    """Make a directory of packages in a source tree layout: <root>/<package>/msg/<Type>.msg."""
    return tmp_path / 'messages'


def installed_prefix(tmp_path: Path, type_name: str, text: str) -> Path:
    """Make a ROS install prefix: <prefix>/share/<package>/msg/<Type>.msg."""
    package, _, name = type_name.partition('/msg/')
    path = tmp_path / 'prefix' / 'share' / package / 'msg' / f'{name}.msg'
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding='utf-8')
    return tmp_path / 'prefix'


def test_a_message_path_wins_over_the_snapshot(tmp_path):
    root = source_tree(tmp_path)
    write_message(root, 'std_msgs/msg/Float32', 'int16 data\n')
    repository = msgs.MessageRepository(msg_paths=[root])

    message = repository.load('std_msgs/msg/Float32')

    assert message.field('data').type_name == 'int16'


def test_a_sourced_prefix_is_searched_after_the_message_paths(tmp_path):
    root = source_tree(tmp_path)
    write_message(root, 'std_msgs/msg/Float32', 'int16 data\n')
    prefix = installed_prefix(tmp_path, 'std_msgs/msg/Float32', 'int32 data\n')
    repository = msgs.MessageRepository(msg_paths=[root], ament_prefix_path=[prefix])

    message = repository.load('std_msgs/msg/Float32')

    assert message.field('data').type_name == 'int16'


def test_a_sourced_prefix_answers_when_no_message_path_does(tmp_path):
    prefix = installed_prefix(tmp_path, 'std_msgs/msg/Float32', 'int32 data\n')
    repository = msgs.MessageRepository(ament_prefix_path=[prefix])

    message = repository.load('std_msgs/msg/Float32')

    assert message.field('data').type_name == 'int32'


def test_the_snapshot_answers_when_no_path_matches():
    repository = msgs.MessageRepository()

    message = repository.load('std_msgs/msg/Float32')

    assert message.field('data').type_name == 'float32'
    assert 'snapshots' in message.path.parts


@pytest.mark.parametrize('distro', DISTROS)
def test_every_bundled_distro_resolves_joint_state(distro):
    repository = msgs.MessageRepository(distro=distro)

    message = repository.load('sensor_msgs/msg/JointState')

    assert [field.name for field in message.fields] == [
        'header',
        'name',
        'position',
        'velocity',
        'effort',
    ]
    assert message.path.parts[-4] == distro


def test_the_message_records_the_file_it_came_from(tmp_path):
    root = source_tree(tmp_path)
    path = write_message(root, 'demo_msgs/msg/Sample', 'uint8 value\n')
    repository = msgs.MessageRepository(msg_paths=[root])

    assert repository.load('demo_msgs/msg/Sample').path == path


def test_an_unreadable_definition_names_the_path_and_how_to_fix_it(tmp_path, monkeypatch):
    path = write_message(tmp_path / 'messages', 'demo_msgs/msg/Note', 'uint8 value\n')

    def _denied(self, *args, **kwargs):
        raise PermissionError(13, 'Permission denied')

    monkeypatch.setattr(Path, 'read_text', _denied)
    repository = msgs.MessageRepository(msg_paths=[tmp_path / 'messages'])
    with pytest.raises(msgs.MessageError) as caught:
        repository.load('demo_msgs/msg/Note')

    assert str(path) in str(caught.value)
    assert 'check the path' in str(caught.value)


def test_an_unknown_type_is_an_error_naming_the_type():
    repository = msgs.MessageRepository()

    with pytest.raises(msgs.MessageError) as caught:
        repository.load('test_msgs/msg/Missing')

    assert str(caught.value) == (
        'test_msgs/msg/Missing: no message definition found; add its package to --msg-path '
        'or check the type name'
    )


def test_a_type_name_is_canonicalised_from_the_package_form(tmp_path):
    root = source_tree(tmp_path)
    write_message(root, 'demo_msgs/msg/Sample', 'uint8 value\n')
    repository = msgs.MessageRepository(msg_paths=[root])

    assert repository.load('demo_msgs/Sample').type_name == 'demo_msgs/msg/Sample'


def test_a_sourced_distro_that_differs_warns():
    repository = msgs.MessageRepository(distro='jazzy', sourced_distro='humble')

    assert repository.warnings == (
        "the sourced ROS distro is 'humble' but 'jazzy' is configured; "
        'search paths may resolve different definitions',
    )


def test_a_matching_sourced_distro_does_not_warn():
    assert msgs.MessageRepository(distro='jazzy', sourced_distro='jazzy').warnings == ()


def test_comments_and_blank_lines_are_not_fields(tmp_path):
    root = source_tree(tmp_path)
    write_message(root, 'demo_msgs/msg/Sample', '# a comment\n\nuint8 value  # trailing\n')
    repository = msgs.MessageRepository(msg_paths=[root])

    message = repository.load('demo_msgs/msg/Sample')

    assert [field.name for field in message.fields] == ['value']


def test_a_constant_is_not_a_field(tmp_path):
    root = source_tree(tmp_path)
    write_message(root, 'demo_msgs/msg/Sample', 'int32 LIMIT=7\nuint8 value\n')
    repository = msgs.MessageRepository(msg_paths=[root])

    message = repository.load('demo_msgs/msg/Sample')

    assert [field.name for field in message.fields] == ['value']
    assert [(constant.name, constant.value) for constant in message.constants] == [('LIMIT', '7')]


def test_a_default_value_stays_on_the_field(tmp_path):
    root = source_tree(tmp_path)
    write_message(root, 'demo_msgs/msg/Sample', 'float64 x 0.5\n')
    repository = msgs.MessageRepository(msg_paths=[root])

    assert repository.load('demo_msgs/msg/Sample').field('x').default == '0.5'


def test_a_same_package_reference_is_qualified(tmp_path):
    root = source_tree(tmp_path)
    write_message(root, 'demo_msgs/msg/Header', 'uint8 seq\n')
    write_message(root, 'demo_msgs/msg/Sample', 'Header header\n')
    repository = msgs.MessageRepository(msg_paths=[root])

    assert (
        repository.load('demo_msgs/msg/Sample').field('header').type_name == 'demo_msgs/msg/Header'
    )


def test_a_package_reference_is_qualified(tmp_path):
    root = source_tree(tmp_path)
    write_message(root, 'std_msgs/msg/Header', 'uint8 seq\n')
    write_message(root, 'demo_msgs/msg/Sample', 'std_msgs/Header header\n')
    repository = msgs.MessageRepository(msg_paths=[root])

    assert (
        repository.load('demo_msgs/msg/Sample').field('header').type_name == 'std_msgs/msg/Header'
    )


def test_an_unbounded_sequence_records_no_bound(tmp_path):
    root = source_tree(tmp_path)
    write_message(root, 'demo_msgs/msg/Sample', 'float64[] values\n')
    repository = msgs.MessageRepository(msg_paths=[root])

    field = repository.load('demo_msgs/msg/Sample').field('values')

    assert field.is_array
    assert field.array_length is None
    assert field.array_bound is None


def test_a_bounded_sequence_records_its_bound(tmp_path):
    root = source_tree(tmp_path)
    write_message(root, 'demo_msgs/msg/Sample', 'float64[<=4] values\n')
    repository = msgs.MessageRepository(msg_paths=[root])

    field = repository.load('demo_msgs/msg/Sample').field('values')

    assert field.is_array
    assert field.array_bound == 4


def test_a_fixed_array_records_its_length(tmp_path):
    root = source_tree(tmp_path)
    write_message(root, 'demo_msgs/msg/Sample', 'float64[9] values\n')
    repository = msgs.MessageRepository(msg_paths=[root])

    field = repository.load('demo_msgs/msg/Sample').field('values')

    assert field.is_array
    assert field.array_length == 9


def test_a_string_bound_is_recorded(tmp_path):
    root = source_tree(tmp_path)
    write_message(root, 'demo_msgs/msg/Sample', 'string<=12 name\n')
    repository = msgs.MessageRepository(msg_paths=[root])

    assert repository.load('demo_msgs/msg/Sample').field('name').string_bound == 12


def test_a_malformed_line_names_the_file_and_line(tmp_path):
    root = source_tree(tmp_path)
    path = write_message(root, 'demo_msgs/msg/Sample', 'float32\n')
    repository = msgs.MessageRepository(msg_paths=[root])

    with pytest.raises(msgs.MessageError) as caught:
        repository.load('demo_msgs/msg/Sample')

    assert (
        str(caught.value)
        == f"{path}:1: expected a type and a field name; write it as 'float32 value'"
    )


@pytest.mark.parametrize(
    ('declaration', 'length'),
    [
        ('float64[0] values', '0'),
        ('float64[-1] values', '-1'),
        ('float64[<=0] values', '0'),
        ('string<=0 name', '0'),
    ],
)
def test_a_declared_length_below_one_is_an_error(tmp_path, declaration, length):
    root = source_tree(tmp_path)
    path = write_message(root, 'demo_msgs/msg/Sample', declaration + '\n')
    repository = msgs.MessageRepository(msg_paths=[root])

    with pytest.raises(msgs.MessageError) as caught:
        repository.load('demo_msgs/msg/Sample')

    assert (
        str(caught.value)
        == f"{path}:1: '{length}' is not a length; write a whole number of at least 1"
    )


@pytest.mark.parametrize(
    ('declaration', 'name'), [('float32 bad-name', 'bad-name'), ('float32 9bad', '9bad')]
)
def test_an_invalid_field_name_names_the_file_and_line(tmp_path, declaration, name):
    root = source_tree(tmp_path)
    path = write_message(root, 'demo_msgs/msg/Sample', declaration + '\n')
    repository = msgs.MessageRepository(msg_paths=[root])

    with pytest.raises(msgs.MessageError) as caught:
        repository.load('demo_msgs/msg/Sample')

    assert str(caught.value) == (
        f"{path}:1: '{name}' is not a field name; "
        'use lowercase letters, digits and single underscores, starting with a letter'
    )


@pytest.mark.parametrize(
    ('declaration', 'problem', 'fix'),
    [
        ('int32 class', "'class' is a reserved word in C or C++", 'rename the field'),
        ('float64 new', "'new' is a reserved word in C or C++", 'rename the field'),
        ('uint8 true', "'true' is a reserved word in C or C++", 'rename the field'),
        ('int32 int', "'int' is a reserved word in C or C++", 'rename the field'),
        (
            'bar header',
            "'bar' is not a message name",
            'start with an uppercase letter and use letters and digits only',
        ),
        (
            'Foo/Bar value',
            "'Foo' is not a package name",
            'use lowercase letters, digits and single underscores, starting with a letter',
        ),
        (
            'a/b/c value',
            "'a/b/c' is not a type",
            "write a primitive type, a same-package type, or 'package/Type'",
        ),
        (
            'std_msgs/float32 value',
            "'float32' is not a message name",
            'start with an uppercase letter and use letters and digits only',
        ),
        (
            'float64[1_0] values',
            "'1_0' is not a length",
            'write a whole number of at least 1',
        ),
        (
            'float64] values',
            "'float64]' is not a type",
            'write a primitive type or package/Type',
        ),
        (
            'float64[12 ] values',
            "'float64[12' is not a type",
            'write a primitive type or package/Type',
        ),
        (
            'float64[١٢] values',
            "'١٢' is not a length",
            'write a whole number of at least 1',
        ),
        (
            'string<=1_0 name',
            "'1_0' is not a length",
            'write a whole number of at least 1',
        ),
    ],
)
def test_a_rejected_spelling_names_the_file_and_line(tmp_path, declaration, problem, fix):
    root = source_tree(tmp_path)
    path = write_message(root, 'demo_msgs/msg/Sample', declaration + '\n')
    repository = msgs.MessageRepository(msg_paths=[root])

    with pytest.raises(msgs.MessageError) as caught:
        repository.load('demo_msgs/msg/Sample')

    assert str(caught.value) == f'{path}:1: {problem}; {fix}'


@pytest.mark.parametrize(
    ('type_name', 'problem', 'fix'),
    [
        (
            'Foo/msg/Bar',
            "'Foo' is not a package name",
            'use lowercase letters, digits and single underscores, starting with a letter',
        ),
        (
            'foo/msg/bar',
            "'bar' is not a message name",
            'start with an uppercase letter and use letters and digits only',
        ),
        (
            'foo/msg/Bar_Baz',
            "'Bar_Baz' is not a message name",
            'start with an uppercase letter and use letters and digits only',
        ),
        (
            'foo/msg/9Bar',
            "'9Bar' is not a message name",
            'start with an uppercase letter and use letters and digits only',
        ),
        (
            'foo__bar/msg/Baz',
            "'foo__bar' is not a package name",
            'use lowercase letters, digits and single underscores, starting with a letter',
        ),
    ],
)
def test_a_rejected_type_name_names_the_type(tmp_path, type_name, problem, fix):
    root = source_tree(tmp_path)
    write_message(root, type_name, 'int32 value\n')
    repository = msgs.MessageRepository(msg_paths=[root])

    with pytest.raises(msgs.MessageError) as caught:
        repository.load(type_name)

    assert str(caught.value) == f'{type_name}: {problem}; {fix}'


@pytest.mark.parametrize(
    ('declaration', 'problem', 'fix'),
    [
        (
            'int8 count 300',
            "'300' is not a valid int8 value",
            'write a whole number from -128 to 127',
        ),
        (
            'uint8 count -1',
            "'-1' is not a valid uint8 value",
            'write a whole number from 0 to 255',
        ),
        (
            'bool flag maybe',
            "'maybe' is not a valid bool value",
            'write true, false, 1 or 0',
        ),
        (
            'bool flag 2',
            "'2' is not a valid bool value",
            'write true, false, 1 or 0',
        ),
        (
            'float64 x oops',
            "'oops' is not a valid float64 value",
            'write a decimal number',
        ),
        (
            'float64 x 1_0',
            "'1_0' is not a valid float64 value",
            'write a decimal number',
        ),
        (
            'int8 huge ' + '9' * 5000,
            "'" + '9' * 5000 + "' is not a valid int8 value",
            'write a whole number from -128 to 127',
        ),
        (
            'uint8 code 0' + '7' * 5000,
            "'0" + '7' * 5000 + "' is not a valid uint8 value",
            'write a whole number from 0 to 255',
        ),
        (
            'string s "a"b"',
            '\'"a"b"\' is not a valid string value',
            'escape the inner quotes',
        ),
        (
            'uint8 code 1_0',
            "'1_0' is not a valid uint8 value",
            'write a whole number from 0 to 255',
        ),
        (
            'string s "a"b',
            '\'"a"b\' is not a valid string value',
            'escape the inner quotes',
        ),
        (
            'string<=2 tag abcdef',
            "'abcdef' is not a valid string value",
            'shorten it to at most 2 characters',
        ),
        (
            'int32[2] pair [1]',
            "'[1]' is not a valid int32[2] value",
            'write exactly 2 elements',
        ),
        (
            'int32[<=1] pair [1, 2]',
            "'[1, 2]' is not a valid int32[<=1] value",
            'write at most 1 elements',
        ),
        (
            'int32[2] pair [1, x]',
            "'x' is not a valid int32 value in element 1",
            'write a whole number from -2147483648 to 2147483647',
        ),
        (
            'int32[2] pair 1, 2',
            "'1, 2' is not a valid int32[2] value",
            'write the elements in [a, b] form',
        ),
        (
            'string[2] tags ["a", "b", "c"]',
            '\'["a", "b", "c"]\' is not a valid string[2] value',
            'write exactly 2 elements',
        ),
        (
            'string[<=1] tags ["a", "b"]',
            '\'["a", "b"]\' is not a valid string[<=1] value',
            'write at most 1 elements',
        ),
        (
            'string[2] tags ["a]',
            "'[\"a]' is not a valid string[2] value",
            'write the elements in [a, b] form',
        ),
        (
            'string[2] tags ["a",]',
            '\'["a",]\' is not a valid string[2] value',
            'write exactly 2 elements',
        ),
        (
            'string[2] tags [,]',
            "'[,]' is not a valid string[2] value",
            'write the elements in [a, b] form',
        ),
        (
            'string[1] tags ["a" "b"]',
            '\'["a" "b"]\' is not a valid string[1] value',
            'write exactly 1 elements',
        ),
        (
            'string[1] tags ["a"b"]',
            '\'["a"b"]\' is not a valid string[1] value',
            'write exactly 1 elements',
        ),
        (
            'string[1] tags ["a\\""]',
            "'a\"' is not a valid string value in element 0",
            'escape the inner quotes',
        ),
        (
            'string[1] tags ["\\"]',
            '\'["\\"]\' is not a valid string[1] value',
            'write the elements in [a, b] form',
        ),
        (
            'string[1] tags ["a", "]',
            '\'["a", "]\' is not a valid string[1] value',
            'write the elements in [a, b] form',
        ),
        (
            'string[1] tags ["a\\]',
            "'[\"a\\]' is not a valid string[1] value",
            'write the elements in [a, b] form',
        ),
        (
            'std_msgs/Header header x',
            "a default for 'std_msgs/msg/Header' is not supported",
            'write the field without a default',
        ),
    ],
)
def test_a_rejected_default_names_the_file_and_line(tmp_path, declaration, problem, fix):
    root = source_tree(tmp_path)
    path = write_message(root, 'demo_msgs/msg/Sample', declaration + '\n')
    repository = msgs.MessageRepository(msg_paths=[root])

    with pytest.raises(msgs.MessageError) as caught:
        repository.load('demo_msgs/msg/Sample')

    assert str(caught.value) == f'{path}:1: {problem}; {fix}'


@pytest.mark.parametrize(
    ('declaration', 'problem', 'fix'),
    [
        (
            'int32 lower=7',
            "'lower' is not a constant name",
            'use uppercase letters, digits and single underscores, starting with a letter',
        ),
        (
            'int32 class=7',
            "'class' is not a constant name",
            'use uppercase letters, digits and single underscores, starting with a letter',
        ),
        (
            'uint8 BIG=300',
            "'300' is not a valid uint8 value",
            'write a whole number from 0 to 255',
        ),
        (
            'bool FLAG=maybe',
            "'maybe' is not a valid bool value",
            'write true, false, 1 or 0',
        ),
        (
            'int32[2] PAIR=[1,2]',
            'a constant cannot be an array or a bounded string',
            'declare it without a bound',
        ),
        (
            'string<=3 SHORT=toolong',
            'a constant cannot be an array or a bounded string',
            'declare it without a bound',
        ),
        (
            'Header HEAD=x',
            "a constant of type 'demo_msgs/msg/Header' is not supported",
            'use a number, bool or string',
        ),
        (
            'uint8 COUNT=1_0',
            "'1_0' is not a valid uint8 value",
            'write a whole number from 0 to 255',
        ),
    ],
)
def test_a_rejected_constant_names_the_file_and_line(tmp_path, declaration, problem, fix):
    root = source_tree(tmp_path)
    path = write_message(root, 'demo_msgs/msg/Sample', declaration + '\n')
    repository = msgs.MessageRepository(msg_paths=[root])

    with pytest.raises(msgs.MessageError) as caught:
        repository.load('demo_msgs/msg/Sample')

    assert str(caught.value) == f'{path}:1: {problem}; {fix}'


@pytest.mark.parametrize(
    'declaration',
    [
        'uint8 code 0x10\n',
        'bool flag True\n',
        'int32[2] pair [1, 2]\n',
        'int32[] many [1, 2, 3]\n',
        'string greeting hi\n',
        'string quoted "hi there"\n',
        'uint8 COUNT=0x10\n',
        'bool FLAG=True\n',
        'string[2] tags ["a", "b"]\n',
        'string[<=2] tags [a, b]\n',
        'string[2] tags ["a", "b" ]\n',
        'string[1] tags ["a\\"b"]\n',
        'string[1] tags ["a\\\\"b"]\n',
        'string[1] tags ["a\\\\"]\n',
        'string s "a\\\\"\n',
        'string s "a\\\\"b"\n',
    ],
)
def test_checked_values_still_load(tmp_path, declaration):
    root = source_tree(tmp_path)
    write_message(root, 'demo_msgs/msg/Sample', declaration)
    repository = msgs.MessageRepository(msg_paths=[root])

    assert repository.load('demo_msgs/msg/Sample').type_name == 'demo_msgs/msg/Sample'


def test_a_sample_prefixed_name_loads(tmp_path):
    root = source_tree(tmp_path)
    write_message(root, 'demo_msgs/msg/Sample_Foo', 'int32 value\n')
    repository = msgs.MessageRepository(msg_paths=[root])

    assert repository.load('demo_msgs/msg/Sample_Foo').type_name == 'demo_msgs/msg/Sample_Foo'


@pytest.mark.parametrize(
    ('body', 'problem'),
    [
        ('int32 a\nint32 a\n', "'a' is declared twice"),
        ('int32 A=1\nint32 A=2\n', "'A' is declared twice"),
    ],
)
def test_a_duplicate_name_names_the_file_and_line(tmp_path, body, problem):
    root = source_tree(tmp_path)
    path = write_message(root, 'demo_msgs/msg/Sample', body)
    repository = msgs.MessageRepository(msg_paths=[root])

    with pytest.raises(msgs.MessageError) as caught:
        repository.load('demo_msgs/msg/Sample')

    assert str(caught.value) == f'{path}:2: {problem}; rename one of them'


def _parse_examples() -> int:
    """Examples to run: R2S_PARSE_EXAMPLES, or the PR default of 100."""
    raw = os.environ.get('R2S_PARSE_EXAMPLES')
    if raw is None:
        return 100
    if not raw.isdigit() or int(raw) < 1:
        raise ValueError(f'R2S_PARSE_EXAMPLES must be a positive integer, got {raw!r}')
    return int(raw)


def _parse_seed() -> int:
    """Seed to run with: R2S_PARSE_SEED, or the fixed gen suite seed."""
    raw = os.environ.get('R2S_PARSE_SEED')
    if raw is None:
        return PARSE_SEED
    if not raw.isdigit():
        raise ValueError(f'R2S_PARSE_SEED must be a non-negative integer, got {raw!r}')
    return int(raw)


@seed(_parse_seed())
@settings(
    max_examples=_parse_examples(),
    deadline=None,
    database=DirectoryBasedExampleDatabase(str(PARSE_DB)),
    derandomize=False,
)
@given(text=st.text(max_size=300), name=st.text(max_size=60))
def test_parse_message_returns_or_raises_message_error(text, name):
    try:
        message = msgs.parse_message(text, name, Path('probe.msg'))
    except msgs.MessageError:
        pass
    else:
        assert isinstance(message, msgs.Message)
