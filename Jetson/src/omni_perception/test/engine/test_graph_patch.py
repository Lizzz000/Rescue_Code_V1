#!/usr/bin/env python3
"""对本地 yolos-v3.1.0.tar.gz 验证实际 CMake 补丁，不下载归档或运行 CUDA。"""
from pathlib import Path
import subprocess
import sys
import tempfile


YOLO = Path(__file__).resolve().parents[2] / 'vision/yolo'


def check_patch(archive: Path, upstream: Path) -> None:
    headers = ['core/trt_session_base.hpp', 'core/trt_utils.hpp', 'tasks/segmentation.hpp']
    vendor = upstream.parent
    files = [upstream / 'include/yolos' / name for name in headers]
    for path in files:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text('// stale generated header', encoding='utf-8')

    command = [
        'cmake', f'-D_upstream={upstream}', f'-D_vendor={vendor}', f'-D_archive={archive}',
        '-P', str(YOLO / 'patch_host_outputs.cmake'),
    ]
    subprocess.run(command, check=True, timeout=30)
    first = [path.read_bytes() for path in files]
    subprocess.run(command, check=True, timeout=30)
    if first != [path.read_bytes() for path in files]:
        raise AssertionError('再次配置改变了已打补丁的头文件')

    session = first[0].decode('utf-8')
    if session.index('warmUp(warmupRuns);') > session.index('captureInferenceGraph();'):
        raise AssertionError('构造阶段必须先预热再捕获')
    if session.count('context_->enqueueV3(') != 2:
        raise AssertionError('只有预热和图捕获可以提交 TensorRT 推理')
    for removed in ('graphCaptured_', 'DLA not available, using GPU', 'setInputShape(', 'fallback'):
        if removed in session:
            raise AssertionError(f'仍存在旧路径 {removed}')
    online = (YOLO / 'yolo.cpp').read_text(encoding='utf-8')
    if 'enqueueV3(' in online or 'cudaGraphLaunch(graphExec_, stream_.get())' not in online:
        raise AssertionError('在线 NVMM 推理必须只启动构造时捕获的图')


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as folder:
        check_patch(Path(sys.argv[1]).resolve(), Path(folder) / 'YOLOs-CPP-TensorRT-3.1.0')
    print('CUDA graph patch tests passed')
