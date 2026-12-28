#!/usr/bin/env python3
"""Host-side C99 (STM32/Core/Communication), C++17, zero-legacy-scan, and Python verification for Rescue_omni."""
from __future__ import annotations

import ast
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

REPO_ROOT = Path(__file__).resolve().parents[1]
JETSON_ROOT = REPO_ROOT / 'Jetson'
TOOLS_ROOT = REPO_ROOT / 'tools'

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
    'omni_vision',
    'omni_tracking',
    'omni_driver',
    'omni_mission',
    'omni_bringup',
    'omni_description',
    'omni_console',
)


def _env_with_ucrt64() -> dict[str, str]:
    env = os.environ.copy()
    ucrt64 = Path('D:/Software/msys64/ucrt64/bin')
    if ucrt64.is_dir():
        env['PATH'] = str(ucrt64) + os.pathsep + env.get('PATH', '')
    return env


def _run(cmd: list[str], env: dict[str, str], allowed: tuple[int, ...] = (0,)) -> None:
    print(f'[RUN] {" ".join(cmd)}', flush=True)
    completed = subprocess.run(cmd, cwd=str(JETSON_ROOT), env=env)
    if completed.returncode not in allowed:
        raise subprocess.CalledProcessError(completed.returncode, cmd)


def _compile_and_run(
    gxx: str,
    sources: list[str],
    output: Path,
    env: dict[str, str],
    before: list[str] | None = None,
    after: list[str] | None = None,
    optimize: bool = False,
    allowed: tuple[int, ...] = (0,),
) -> None:
    """编译 sources 并运行。before 放在源文件前，after 放在后面（静态库和 OpenCV）。"""
    command = [gxx, '-std=c++17', '-Wall', '-Wextra', '-Werror']
    if optimize:
        command.append('-O2')
    if before:
        command.extend(before)
    command.extend(sources)
    if after:
        command.extend(after)
    command.extend(['-o', str(output)])
    _run(command, env)
    _run([str(output)], env, allowed)


def _opencv4(env: dict[str, str]) -> tuple[list[str], list[str]] | None:
    """pkg-config 能找到 opencv4 时返回 (cflags, libs)，否则返回 None。"""
    pkg_config = shutil.which('pkg-config', path=env.get('PATH'))
    if not pkg_config:
        return None
    exists = subprocess.run([pkg_config, '--exists', 'opencv4'], env=env)
    if exists.returncode != 0:
        return None
    cflags = subprocess.run(
        [pkg_config, '--cflags', 'opencv4'], env=env, check=True, capture_output=True, text=True)
    libs = subprocess.run(
        [pkg_config, '--libs', 'opencv4'], env=env, check=True, capture_output=True, text=True)
    return cflags.stdout.split(), libs.stdout.split()


def _require_set_lines(path: Path) -> None:
    text = path.read_text(encoding='utf-8')
    if not text.strip() or 'SET(' not in text:
        raise AssertionError(f'{path} did not emit SET() lines')
    print(f'[OK] {path.name} emits SET()')


def _build_vision_field(
    gxx: str, env: dict[str, str], tmp_dir: Path, cflags: list[str],
) -> Path:
    """field 与 opencv 后端只编一次，打成 libvision_field.a。"""
    obj_dir = tmp_dir / 'vision_field_obj'
    obj_dir.mkdir()
    sources = sorted((JETSON_ROOT / 'src/omni_perception/vision/field').glob('*.cpp'))
    sources += sorted((JETSON_ROOT / 'src/omni_perception/vision/field/opencv').glob('*.cpp'))
    objects: list[Path] = []
    for src in sources:
        obj = obj_dir / f'{src.parent.name}_{src.stem}.o'
        _run([
            gxx, '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror', '-c',
            '-I', 'src/omni_perception/vision', *cflags,
            src.relative_to(JETSON_ROOT).as_posix(),
            '-o', str(obj),
        ], env)
        objects.append(obj)
    ar = shutil.which('ar', path=env['PATH'])
    if not ar:
        raise AssertionError('ar not found in PATH')
    library = tmp_dir / 'libvision_field.a'
    _run([ar, 'rcs', str(library), *[str(obj) for obj in objects]], env)
    return library


def _check_cmake_sources() -> None:
    """CMake 里写死的本地源文件必须真实存在。"""
    source_ext = ('.cpp', '.cu', '.py')
    skip_words = {
        'STATIC', 'SHARED', 'MODULE', 'OBJECT', 'INTERFACE', 'ALIAS', 'IMPORTED',
        'PROGRAMS', 'FILES', 'DIRECTORY', 'DESTINATION', 'RENAME', 'OPTIONAL',
    }
    missing: list[str] = []
    sources = list((JETSON_ROOT / 'src').rglob('CMakeLists.txt'))
    sources.extend([JETSON_ROOT / 'src/omni_perception/vision/cmake/libraries.cmake',
                    REPO_ROOT / 'tools/sim/gazebo_vision/CMakeLists.txt'])
    for cmake in sources:
        base = cmake.parent
        if cmake.suffix == '.cmake':
            base = next(parent for parent in cmake.parents if (parent / 'CMakeLists.txt').is_file())
        text = re.sub(r'#.*', '', cmake.read_text(encoding='utf-8'))
        values = {'CMAKE_CURRENT_SOURCE_DIR': cmake.parent.as_posix()}
        for name, value in re.findall(r'\bset\s*\((\w+)\s+([^\s()]+)\s*\)', text):
            values[name] = value.strip('"').replace('${CMAKE_CURRENT_SOURCE_DIR}', values['CMAKE_CURRENT_SOURCE_DIR'])
        for match in re.finditer(
            r'\b(add_executable|add_library|vision_static_library|install)\s*\((.*?)\)', text, re.S):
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
                for name, value in values.items():
                    token = token.replace('${' + name + '}', value)
                if token in skip_words or '$' in token:
                    continue
                if not token.endswith(source_ext):
                    continue
                path = Path(token)
                if not path.is_absolute():
                    path = base / path
                if not path.is_file():
                    missing.append(f'{cmake.relative_to(REPO_ROOT)}: {token}')
    if missing:
        raise AssertionError('CMake source files missing:\n' + '\n'.join(missing))
    print('[OK] CMake listed source files exist')


def _repository_files():
    for directory, children, files in os.walk(REPO_ROOT):
        root = Path(directory)
        children[:] = [name for name in children if name != '.git' and not (
            root == JETSON_ROOT and name in ('build', 'install', 'log'))]
        for name in files:
            yield root / name


def _check_zero_legacy() -> None:
    hits: list[str] = []
    self_path = Path(__file__).resolve()
    for p in _repository_files():
        if not p.is_file() or p.suffix.lower() in ('.png', '.jpg', '.jpeg', '.trt', '.engine'):
            continue
        if p.resolve() == self_path:
            continue
        try:
            text = p.read_text(encoding='utf-8')
        except UnicodeDecodeError:
            continue
        for tok in LEGACY_TOKENS:
            if tok in p.name or tok in text:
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
    skipped: list[str] = []

    core_includes = [
        flag for folder in ('Algorithm', 'Bsp', 'Communication', 'Control', 'Devices', 'Inc', 'Task')
        for flag in ('-I', f'../STM32/Core/{folder}')
    ]
    # Keep the serial protocol header-only.
    protocol_sources = list((REPO_ROOT / 'STM32' / 'Core' / 'Communication').rglob('*.c'))
    assert not protocol_sources, f'Unexpected .c files in STM32/Core/Communication/: {protocol_sources}'
    print('[OK] STM32/Core/Communication/ contains 0 .c files (interface contract only)')
    _check_cmake_sources()

    with tempfile.TemporaryDirectory(prefix='omni_host_tests_') as tmp:
        tmp_dir = Path(tmp)

        # 1. C99 STM32 interface headers check
        _run([
            gcc, '-std=c99', '-Wall', '-Wextra', '-Werror',
            *core_includes, '-fsyntax-only', '../STM32/Core/Communication/chassis_protocol.h',
        ], env)
        _run([
            gcc, '-std=c99', '-Wall', '-Wextra', '-Werror',
            *core_includes, '-fsyntax-only', '../STM32/Core/Control/chassis_core.h',
        ], env)

        # 2. C99 golden-vector round trip, kinematics, watchdog, and 6-axis Quaternion INS
        ins_command = [
            gcc, '-std=c99', '-Wall', '-Wextra', '-Werror',
            *core_includes,
            '../STM32/Core/Control/chassis_core.c',
            '../STM32/Core/Algorithm/quaternion_ins.c',
            '../STM32/Core/Algorithm/heading_eskf.c',
        ]
        for test in ('test_stm32_c99_protocol', 'test_heading', 'test_wheel_encoder'):
            exe = tmp_dir / f'{test}.exe'
            _run([*ins_command, '../STM32/Core/Algorithm/wheel_encoder.c',
                  f'../tools/protocol/{test}.c', '-o', str(exe), '-lm'], env)
            _run([str(exe)], env)

        # 2b. C99 DM-H3510 official motor driver & controller host test
        dm_exe = tmp_dir / 'test_dm_h3510_protocol.exe'
        _run([
            gcc, '-std=c99', '-Wall', '-Wextra', '-Werror',
            '-DDM_MOTOR_HOST_TEST',
            *core_includes,
            '../STM32/Core/Devices/dm_motor_drv.c',
            '../STM32/Core/Control/dm_motor_ctrl.c',
            '../tools/protocol/test_dm_h3510_protocol.c',
            '-o', str(dm_exe),
            '-lm',
        ], env)
        _run([str(dm_exe)], env)

        # UART 和 ADC 各自使用独立的模拟寄存器，不把桩 main.h 加入 core_includes。
        uart_exe = tmp_dir / 'test_bsp_usart.exe'
        _run([
            gcc, '-std=c99', '-Wall', '-Wextra', '-Werror', '-O2', '-DBSP_UART_HOST_TEST',
            '-I', '../tools/protocol/uart', '-I', '../STM32/Core/Bsp',
            '-I', '../STM32/Core/Communication',
            '../STM32/Core/Bsp/bsp_usart.c', '../tools/protocol/uart/test_bsp_usart.c',
            '-o', str(uart_exe),
        ], env)
        _run([str(uart_exe)], env)

        adc_exe = tmp_dir / 'test_bsp_adc.exe'
        _run([
            gcc, '-std=c99', '-Wall', '-Wextra', '-Werror', '-O2', '-DBSP_ADC_HOST_TEST',
            '-I', '../tools/protocol/adc', '-I', '../STM32/Core/Bsp',
            '../STM32/Core/Bsp/bsp_adc.c', '../tools/protocol/adc/test_bsp_adc.c',
            '-o', str(adc_exe),
        ], env)
        _run([str(adc_exe)], env)

        # Jetson 编解码器与 C 板生产代码互通，只有串口与 CAN 外设用桩替换。
        motor_objects = []
        for folder, name in (('Devices', 'dm_motor_drv'), ('Control', 'dm_motor_ctrl'),
                             ('Control', 'chassis_core'), ('Algorithm', 'wheel_encoder'),
                             ('Task', 'chassis_task')):
            obj = tmp_dir / f'{name}.o'
            _run([
                gcc, '-std=c99', '-Wall', '-Wextra', '-Werror', '-DDM_MOTOR_HOST_TEST',
                *core_includes,
                '-c', f'../STM32/Core/{folder}/{name}.c', '-o', str(obj),
            ], env)
            motor_objects.append(str(obj))
        heading_obj = tmp_dir / 'heading_eskf.o'
        _run([gcc, '-std=c99', '-Wall', '-Wextra', '-Werror', '-c',
              '../STM32/Core/Algorithm/heading_eskf.c', '-o', str(heading_obj)], env)
        motor_objects.append(str(heading_obj))
        motor_loop = tmp_dir / 'test_motor_loop.exe'
        _run([
            gxx, '-std=c++17', '-Wall', '-Wextra', '-Werror', '-DDM_MOTOR_HOST_TEST',
            '-I', 'src/omni_control/include', '-I', 'src', *core_includes,
            '../tools/protocol/test_motor_loop.cpp', *motor_objects,
            'src/omni_control/src/driver/control/velocity_arbiter.cpp',
            'src/omni_control/src/driver/chassis_session.cpp',
            '-o', str(motor_loop),
        ], env)
        capture = tmp_dir / 'motor-debug.bin'
        _run([str(motor_loop), str(capture)], env)
        _run([sys.executable, '-B', '../tools/protocol/test_motor_capture.py',
              '--fixture', str(capture)], env)
        for test in ('test_motor_report', 'test_torque_zero'):
            _run([sys.executable, '-B', f'../tools/protocol/{test}.py'], env)

        # 3. omni_control driver host tests
        mission_sources = [
            'src/omni_control/src/mission/rules/cargo_policy.cpp',
            'src/omni_control/src/mission/fsm/mission_fsm.cpp',
            'src/omni_control/src/mission/fsm/motion_helpers.cpp',
            'src/omni_control/src/mission/fsm/gripper_steps.cpp',
            'src/omni_control/src/mission/fsm/startup_steps.cpp',
            'src/omni_control/src/mission/fsm/cargo_steps.cpp',
            'src/omni_control/src/mission/fsm/delivery_steps.cpp',
        ]
        drv_exe = tmp_dir / 'test_driver.exe'
        _run([
            gxx, '-std=c++17', '-Wall', '-Wextra', '-Werror',
            '-I', 'src/omni_control/include',
            '-I', 'src',
            'src/omni_control/test/host/test_driver.cpp',
            *mission_sources,
            'src/omni_control/src/driver/control/velocity_arbiter.cpp',
            'src/omni_control/src/driver/chassis_session.cpp',
            '-o', str(drv_exe),
        ], env)
        _run([str(drv_exe)], env)

        # 4. omni_control mission host tests (field_geometry + CargoPolicy + continuous FSM)
        mis_exe = tmp_dir / 'test_mission.exe'
        _run([
            gxx, '-std=c++17', '-Wall', '-Wextra', '-Werror',
            '-I', 'src/omni_control/include',
            '-I', 'src',
            'src/omni_control/test/host/test_mission.cpp',
            'src/omni_control/test/host/test_mission_cargo.cpp',
            'src/omni_control/test/host/test_mission_delivery.cpp',
            'src/omni_control/test/host/test_mission_fault_pause.cpp',
            *mission_sources,
            '-o', str(mis_exe),
        ], env)
        _run([str(mis_exe)], env)

        _compile_and_run(
            gxx,
            ['../tools/sim/test_pickup_loop.cpp', 'src/omni_perception/tracking/target_selector.cpp',
             *mission_sources],
            tmp_dir / 'test_pickup_loop.exe', env,
            before=['-I', 'src/omni_control/include', '-I', 'src/omni_perception', '-I', 'src'],
        )

        # 5. omni_recorder host tests
        _compile_and_run(
            gxx,
            ['src/omni_recorder/test/host/test_control_requests.cpp'],
            tmp_dir / 'test_control_requests.exe',
            env,
            before=['-I', 'src/omni_recorder/src'],
        )
        _compile_and_run(
            gxx,
            [
                'src/omni_recorder/test/host/test_stream_protocol.cpp',
                'src/omni_recorder/src/stream_protocol.cpp',
            ],
            tmp_dir / 'test_stream_protocol.exe',
            env,
            before=['-I', 'src/omni_recorder/src'],
        )

        _compile_and_run(
            gxx,
            ['src/omni_perception/test/engine/test_engine_cache.cpp',
             'src/omni_perception/vision/yolo/engine/engine_cache.cpp'],
            tmp_dir / 'test_engine_cache.exe', env,
            before=['-I', 'src/omni_perception/vision'],
        )

        # 6. omni_perception selector host test（不链接 Eigen / OC-SORT）
        _compile_and_run(
            gxx,
            [
                'src/omni_perception/test/tracking/test_selector_host.cpp',
                'src/omni_perception/tracking/target_selector.cpp',
            ],
            tmp_dir / 'test_selector_host.exe',
            env,
            before=['-I', 'src/omni_perception', '-I', 'src'],
        )

        # OC-SORT 只需要 Eigen 头文件，不依赖 ROS 或 GoogleTest。
        eigen = Path(env.get('EIGEN3_INCLUDE_DIR', '/usr/include/eigen3'))
        if 'EIGEN3_INCLUDE_DIR' not in env and os.name == 'nt':
            eigen = Path(gxx).parent.parent / 'include/eigen3'
        if (eigen / 'Eigen/Dense').is_file():
            core = Path('src/omni_perception/tracking/third_party/ocsort')
            sources = sorted((JETSON_ROOT / core / 'src').glob('*.cpp'))
            _compile_and_run(
                gxx,
                ['src/omni_perception/test/tracking/test_association_host.cpp',
                 'src/omni_perception/tracking/seg_tracker.cpp',
                 'src/omni_perception/tracking/target_selector.cpp',
                 *(str(src.relative_to(JETSON_ROOT)) for src in sources)],
                tmp_dir / 'test_association_host.exe', env,
                before=['-I', 'src/omni_perception', '-I', 'src', '-I', str(core / 'include'),
                        '-isystem', str(eigen)],
            )
        else:
            skipped.append('OC-SORT (set EIGEN3_INCLUDE_DIR)')

        # 7. omni_perception NVMM 像素与回放（SDK 调用由 stubs 替换）
        for nvmm_name in ('test_nvmm_pixels', 'test_nvmm_replay', 'test_nvmm_lifetime'):
            _compile_and_run(
                gxx,
                [f'src/omni_perception/test/nvmm/{nvmm_name}.cpp'],
                tmp_dir / f'{nvmm_name}.exe',
                env,
                before=['-pthread', '-I', 'src/omni_perception/test/nvmm/stubs', '-I', 'src/omni_perception/vision'],
            )

        # 8. 角点顺序不依赖 OpenCV
        _compile_and_run(
            gxx,
            ['src/omni_perception/test/field/test_corner_order.cpp'],
            tmp_dir / 'test_corner_order.exe',
            env,
            before=['-I', 'src/omni_perception/vision', '-I', 'src/omni_perception/test/host'],
        )

        # 9. 场地与宿主测试共用一份生成参数。
        field_inc = tmp_dir / 'field_inc'
        field_inc.mkdir()
        field_values = field_inc / 'field_config_values.inc'
        _run([sys.executable, 'src/omni_perception/test/field/field_config.py', str(field_values)], env)
        _require_set_lines(field_values)

        # 10. 有 OpenCV 时编译场地核心，并跑后处理、host 场景和快速 field 测试
        opencv = _opencv4(env)
        if opencv is None:
            skipped.append('OpenCV field/vision tests (pkg-config opencv4 not available)')
            print('[SKIP] OpenCV (pkg-config opencv4) not available')
        else:
            cflags, opencv_libs = opencv
            cflags = ['-I', 'src', *cflags]
            _compile_and_run(
                gxx, ['../tools/sim/gazebo_vision/test_frame_input.cpp'],
                tmp_dir / 'test_frame_input.exe', env, before=cflags, after=opencv_libs,
            )
            library = _build_vision_field(gxx, env, tmp_dir, cflags)
            vision_include = ['-I', 'src/omni_perception/vision', *cflags]
            _compile_and_run(
                gxx,
                [
                    'src/omni_perception/test/postprocess/test_postprocess.cpp',
                    'src/omni_perception/vision/yolo/postprocess.cpp',
                    'src/omni_perception/vision/yolo/candidates.cpp',
                ],
                tmp_dir / 'test_postprocess.exe',
                env,
                before=vision_include,
                after=opencv_libs,
                optimize=True,
            )
            _compile_and_run(
                gxx,
                [
                    'src/omni_perception/test/host/test_main.cpp',
                    'src/omni_perception/test/host/test_color.cpp',
                    'src/omni_perception/test/host/test_field.cpp',
                ],
                tmp_dir / 'field_host_tests.exe',
                env,
                before=[
                    '-I', 'src/omni_perception/test/host',
                    '-I', 'src/omni_perception/vision',
                    '-I', str(field_inc),
                    *cflags,
                ],
                after=[str(library), *opencv_libs],
                optimize=True,
            )
            data_dir = (JETSON_ROOT / 'src/omni_perception/test/field/data').as_posix()
            field_before = [
                f'-DFIELD_DATA_DIR="{data_dir}"',
                '-I', 'src/omni_perception/test/field',
                '-I', 'src/omni_perception/test/host',
                '-I', 'src/omni_perception/vision',
                '-I', str(field_inc),
                *cflags,
            ]
            field_after = [str(library), *opencv_libs]
            fast_sources = {
                'color': [
                    'src/omni_perception/test/field/test_field_color.cpp',
                    'src/omni_perception/test/host/test_color.cpp',
                ],
                'centers': ['src/omni_perception/test/field/test_field_centers.cpp'],
                'truth': ['src/omni_perception/test/field/test_field_truth.cpp'],
                'split': ['src/omni_perception/test/field/test_field_split.cpp'],
                'geometry': ['src/omni_perception/test/field/test_field_geometry.cpp'],
                'regions': ['src/omni_perception/test/field/test_field_regions.cpp'],
                'replay': ['src/omni_perception/test/field/test_field_replay.cpp'],
            }
            for name, sources in fast_sources.items():
                allowed = (0, 77) if name == 'replay' else (0,)
                _compile_and_run(
                    gxx,
                    sources,
                    tmp_dir / f'test_field_{name}.exe',
                    env,
                    before=field_before,
                    after=field_after,
                    optimize=True,
                    allowed=allowed,
                )

    # 4. Zero-legacy scan across entire repository
    _check_zero_legacy()

    # 5. Python AST check across entire repository
    for py_file in _repository_files():
        if py_file.suffix != '.py':
            continue
        ast.parse(py_file.read_text(encoding='utf-8'), str(py_file))
    print('[OK] Python AST check passed')

    _run([sys.executable, '-B', '-m', 'unittest', 'discover', '-s', 'tools/chassis_calibration'], env)

    # 6. CLI, system config, console, and lifecycle tests
    _run([sys.executable, '../tools/protocol/serial_codec_cli.py', 'self-test'], env)
    _run([sys.executable, '../tools/protocol/mock_stm32_chassis.py', '--self-test'], env)
    _run([sys.executable, '../tools/sim/ros2_sim_harness.py', '--self-test'], env)
    _run([sys.executable, 'src/omni_system/test/test_system_config.py'], env)
    _run([sys.executable, 'src/omni_system/test/test_console_and_lifecycle.py'], env)
    if skipped:
        print('Rescue_omni HOST TESTS PASSED WITH SKIPPED GROUPS: ' + '; '.join(skipped))
    else:
        print('ALL Rescue_omni HOST TESTS PASSED.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
