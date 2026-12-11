#!/usr/bin/env python3
"""Host-side C99 (STM32/Interface), C++17, zero-legacy-scan, and Python verification for Rescue_omni."""
from __future__ import annotations

import ast
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

JETSON_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = JETSON_ROOT.parent

LEGACY_TOKENS = (
    'interface_pkg',
    'vision_pkg',
    'track_pkg',
    'mission_pkg',
    'bridge_pkg',
    'bringup_pkg',
    'teleop_pkg',
    'record_pkg',
    'RegisterPickupRoute',
    'CheckRoi',
    'rescue_diff_jetson',
    'rescue_omni_jetson',
)


def _env_with_ucrt64() -> dict[str, str]:
    env = os.environ.copy()
    ucrt64 = Path('D:/Software/msys64/ucrt64/bin')
    if ucrt64.is_dir():
        env['PATH'] = str(ucrt64) + os.pathsep + env.get('PATH', '')
    return env


def _run(cmd: list[str], env: dict[str, str]) -> None:
    print(f'[RUN] {" ".join(cmd)}', flush=True)
    subprocess.run(cmd, cwd=str(JETSON_ROOT), env=env, check=True)


def _check_cmake_sources() -> None:
    """CMake 里写死的本地源文件必须真实存在。"""
    source_ext = ('.cpp', '.cu', '.py')
    skip_words = {
        'STATIC', 'SHARED', 'MODULE', 'OBJECT', 'INTERFACE', 'ALIAS', 'IMPORTED',
        'PROGRAMS', 'FILES', 'DIRECTORY', 'DESTINATION', 'RENAME', 'OPTIONAL',
    }
    missing: list[str] = []
    for cmake in (JETSON_ROOT / 'src').rglob('CMakeLists.txt'):
        text = re.sub(r'#.*', '', cmake.read_text(encoding='utf-8'))
        for match in re.finditer(
            r'\b(add_executable|add_library|install)\s*\((.*?)\)', text, re.S):
            kind = match.group(1)
            tokens = match.group(2).split()
            if kind == 'install':
                if not tokens or tokens[0] != 'PROGRAMS':
                    continue
                candidates = tokens[1:]
            else:
                candidates = tokens[1:]
            for raw in candidates:
                token = raw.strip('"').strip("'")
                if token in skip_words or '$' in token:
                    continue
                if not token.endswith(source_ext):
                    continue
                path = Path(token)
                if not path.is_absolute():
                    path = cmake.parent / path
                if not path.is_file():
                    missing.append(f'{cmake.relative_to(REPO_ROOT)}: {token}')
    if missing:
        raise AssertionError('CMake source files missing:\n' + '\n'.join(missing))
    print('[OK] CMake listed source files exist')


def _check_zero_legacy() -> None:
    hits: list[str] = []
    self_path = Path(__file__).resolve()
    for p in REPO_ROOT.rglob('*'):
        if not p.is_file() or p.suffix.lower() in ('.png', '.jpg', '.jpeg', '.trt', '.engine'):
            continue
        if '.git' in p.parts or p.resolve() == self_path:
            continue
        try:
            text = p.read_text(encoding='utf-8')
        except UnicodeDecodeError:
            continue
        for tok in LEGACY_TOKENS:
            if tok in text:
                hits.append(f'{p.relative_to(REPO_ROOT)}: {tok}')
    if hits:
        raise AssertionError('Legacy references found:\n' + '\n'.join(hits[:20]))
    print('[OK] Zero legacy package/service references verified')


def main() -> int:
    env = _env_with_ucrt64()
    gcc = shutil.which('gcc', path=env.get('PATH'))
    gxx = shutil.which('g++', path=env.get('PATH'))
    if not gcc or not gxx:
        print('gcc/g++ not found in PATH', file=sys.stderr)
        return 1

    # 0. Verify STM32/ contains zero .c implementation files
    stm32_c_files = list((REPO_ROOT / 'STM32').rglob('*.c'))
    assert not stm32_c_files, f'Unexpected .c files in STM32/: {stm32_c_files}'
    print('[OK] STM32/ contains 0 .c files (interface contract only)')
    _check_cmake_sources()

    with tempfile.TemporaryDirectory(prefix='omni_host_tests_') as tmp:
        tmp_dir = Path(tmp)

        # 1. C99 STM32 interface headers check
        _run([
            gcc, '-std=c99', '-Wall', '-Wextra', '-Werror',
            '-fsyntax-only', '../STM32/Interface/chassis_protocol.h',
        ], env)
        _run([
            gcc, '-std=c99', '-Wall', '-Wextra', '-Werror',
            '-fsyntax-only', '../STM32/Interface/chassis_hal_hooks.h',
        ], env)
        _run([
            gcc, '-std=c99', '-Wall', '-Wextra', '-Werror',
            '-fsyntax-only', '../STM32/Interface/chassis_core.h',
        ], env)

        # 2. C99 golden-vector round trip, kinematics, and watchdog
        c99_exe = tmp_dir / 'test_stm32_c99_protocol.exe'
        _run([
            gcc, '-std=c99', '-Wall', '-Wextra', '-Werror',
            '-I', '../STM32/Interface',
            'tools/test_stm32_c99_protocol.c',
            '-o', str(c99_exe),
            '-lm',
        ], env)
        _run([str(c99_exe)], env)

        # 3. omni_driver host tests
        drv_exe = tmp_dir / 'test_omni_driver.exe'
        _run([
            gxx, '-std=c++17', '-Wall', '-Wextra', '-Werror',
            '-I', 'src/omni_driver/include',
            'src/omni_driver/test/host/test_omni_driver.cpp',
            'src/omni_driver/src/control/velocity_arbiter.cpp',
            'src/omni_driver/src/chassis_session.cpp',
            '-o', str(drv_exe),
        ], env)
        _run([str(drv_exe)], env)

        # 4. omni_mission host tests (FieldGeometry + CargoPolicy + 15-state FSM)
        mis_exe = tmp_dir / 'test_omni_mission.exe'
        _run([
            gxx, '-std=c++17', '-Wall', '-Wextra', '-Werror',
            '-I', 'src/omni_mission/include',
            '-I', 'src',
            'src/omni_mission/test/host/test_omni_mission.cpp',
            'src/omni_mission/src/rules/cargo_policy.cpp',
            'src/omni_mission/src/fsm/omni_mission_fsm.cpp',
            '-o', str(mis_exe),
        ], env)
        _run([str(mis_exe)], env)

    # 4. Zero-legacy scan across entire repository
    _check_zero_legacy()

    # 5. Python AST check across entire repository
    for py_file in REPO_ROOT.rglob('*.py'):
        if '.git' in py_file.parts:
            continue
        ast.parse(py_file.read_text(encoding='utf-8'), str(py_file))
    print('[OK] Python AST check passed')

    # 6. CLI, bringup config, and console tests
    _run([sys.executable, 'tools/serial_codec_cli.py', 'self-test'], env)
    _run([sys.executable, 'tools/mock_stm32_chassis.py', '--self-test'], env)
    _run([sys.executable, 'src/omni_bringup/test/test_bringup_config.py'], env)
    _run([sys.executable, 'src/omni_console/test/test_omni_console.py'], env)
    print('ALL Rescue_omni HOST TESTS PASSED.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
