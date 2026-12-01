#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Host checks of the Open-Ensemble firmware modules and tools: builds and runs the C tests (Unity, ESP-IDF's copy; each
#includes the firmware modules it checks) and the --selftest of each tool (skipped while the tool is not present).
  python3 -m pytest -n auto tests      (pytest-xdist; without -n the tests run one after another)"""

import glob, os, re, subprocess, sys
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.join(HERE, '../tools')
UNITY = os.path.join(
    os.environ.get('IDF_PATH', os.path.expanduser('~/esp/esp-idf')), 'components/unity/unity/src'
)
# acq_test builds all of acq.c: the ESP-IDF headers it includes, empty
STUBS = [
    'esp_heap_caps.h',
    'esp_timer.h',
    'nvs.h',
    'driver/usb_serial_jtag.h',
    'freertos/FreeRTOS.h',
    'freertos/queue.h',
    'freertos/semphr.h',
    'freertos/task.h',
]
C_TESTS = {
    'acq_test': [],
    'sym_test': [],
    'demod_bench': [],
    'demod_test': [],
    'gate_test': [],
    'i2s_test': [],
    'pcm_test': [],
    'replay_test': [],
    'usb_test': [],
}
# the sanitizer build: AddressSanitizer and UndefinedBehaviorSanitizer, any finding fatal. Run without address space
# randomisation: this ASan (GCC 11) fails to start under the high mmap randomisation of newer kernels
SAN = ['-O1', '-g', '-fsanitize=address,undefined', '-fno-sanitize-recover=all']
SAN_RUN = ['setarch', os.uname().machine, '-R']


def run(cmd):
    r = subprocess.run(
        cmd,
        cwd=HERE,
        capture_output=True,
        text=True,
        env=dict(os.environ, ASAN_OPTIONS='detect_leaks=0'),
    )
    assert r.returncode == 0, f'{" ".join(cmd)}: exit {r.returncode}\n{r.stdout}{r.stderr}'


@pytest.mark.parametrize('san', [False, True], ids=['', 'san'])
@pytest.mark.parametrize('name', C_TESTS)
def test_c(name, san, tmp_path):
    for h in STUBS:
        (tmp_path / 'inc' / h).parent.mkdir(parents=True, exist_ok=True)
        (tmp_path / 'inc' / h).touch()
    exe = str(tmp_path / name)
    run(
        [
            'cc',
            *(SAN if san else ['-O2']),
            '-Wall',
            '-DUNITY_INCLUDE_DOUBLE',
            f'-I{UNITY}',
            f'-I{tmp_path}/inc',
            '-o',
            exe,
            f'{name}.c',
            f'{UNITY}/unity.c',
            '-lm',
        ]
    )
    run((SAN_RUN if san else []) + [exe] + C_TESTS[name])


@pytest.mark.parametrize(
    'tool', ['open_ensemble_serial', 'open_ensemble_play', 'open_ensemble_tool']
)
def test_selftest(tool):
    path = os.path.join(TOOLS, f'{tool}.py')
    if not os.path.exists(path):
        pytest.skip(f'tools/{tool}.py not present')
    run([sys.executable, path, '--selftest'])


def test_format():
    """The C and Python sources as the pinned clang-format and ruff leave them (format.sh); each absent
    tool is skipped, the test when both are."""
    r = subprocess.run(['sh', os.path.join(HERE, 'format.sh')], capture_output=True, text=True)
    if r.stdout.count('not installed') == 2:
        pytest.skip('neither clang-format 23.1.5 nor ruff 0.17.6 installed')
    assert r.returncode == 0, r.stdout + r.stderr


def test_say_fits():
    """Every say()/note() format with all fields at their widest (%s up to 64 characters: console lines are 48,
    feed names shorter) fits say()'s buffer with its terminator."""
    main = os.path.join(HERE, '../firmware/main')
    cap = int(re.search(r'#define SAY_MAX (\d+)', open(f'{main}/usb_io.c').read())[1])
    width = {
        'u': 10,
        'd': 11,
        'x': 8,
        'c': 1,
        's': 64,
        'lu': 10,
        'ld': 11,
        'lx': 8,
        'lld': 20,
        'llu': 20,
        'llx': 16,
    }
    for f in glob.glob(f'{main}/*.c'):
        src = open(f).read()
        for m in re.finditer(r'\b(?:say|note)\(((?:\s*"(?:[^"\\]|\\.)*")+)', src):
            fmt = ''.join(re.findall(r'"((?:[^"\\]|\\.)*)"', m[1])).replace('\\n', '\n')
            n = sum(
                1
                if not t[0].startswith('%') or t[3] == '%'
                else max(width[t[2] + t[3]], int(t[1] or 0))
                for t in re.findall(r'(%-?0?(\d*)(ll|l)?([udxcs%])|[^%])', fmt)
            )
            assert n < cap, (
                f'{os.path.basename(f)}: {fmt[:40]!r} up to {n} characters, say() holds {cap - 1}'
            )
