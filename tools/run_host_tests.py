#!/usr/bin/env python3
"""Host-side C99, C++17, zero-legacy-scan, and Python sanity verification for rescue_omni_jetson."""
from __future__ import annotations

import ast
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]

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
)


def _env_with_ucrt64() -> dict[str, str]:
    env = os.environ.copy()
    ucrt64 = Path('D:/Software/msys64/ucrt64/bin')
    if ucrt64.is_dir():
        env['PATH'] = str(ucrt64) + os.pathsep + env.get('PATH', '')
    return env


def _run(cmd: list[str], env: dict[str, str]) -> None:
    print(f'[RUN] {" ".join(cmd)}', flush=True)
    subprocess.run(cmd, cwd=str(ROOT), env=env, check=True)


def _check_zero_legacy() -> None:
    hits: list[str] = []
    for p in ROOT.rglob('*'):
        if not p.is_file() or p.suffix.lower() in ('.png', '.jpg', '.jpeg', '.trt', '.engine'):
            continue
        if '.git' in p.parts or p == Path(__file__).resolve():
            continue
        try:
            text = p.read_text(encoding='utf-8')
        except UnicodeDecodeError:
            continue
        for tok in LEGACY_TOKENS:
            if tok in text:
                hits.append(f'{p.relative_to(ROOT)}: {tok}')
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

    with tempfile.TemporaryDirectory(prefix='omni_host_tests_') as tmp:
        tmp_dir = Path(tmp)

        # 1. C99 STM32 protocol header check
        _run([
            gcc, '-std=c99', '-Wall', '-Wextra', '-Werror',
            '-fsyntax-only', 'docs/protocol/chassis_protocol.h',
        ], env)

        # 2. omni_driver host tests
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

        # 3. omni_mission host tests (FieldGeometry + CargoPolicy + 12-state FSM)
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

    # 4. Zero-legacy scan
    _check_zero_legacy()

    # 5. Python AST check
    for py_file in ROOT.rglob('*.py'):
        ast.parse(py_file.read_text(encoding='utf-8'), str(py_file))
    print('[OK] Python AST check passed')

    # 6. CLI, bringup config, and console tests
    _run([sys.executable, 'tools/serial_codec_cli.py', 'self-test'], env)
    _run([sys.executable, 'src/omni_bringup/test/test_bringup_config.py'], env)
    _run([sys.executable, 'src/omni_console/test/test_omni_console.py'], env)
    print('ALL rescue_omni_jetson HOST TESTS PASSED.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
