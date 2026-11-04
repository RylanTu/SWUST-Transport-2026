"""停车收尾回归：编译真实头文件，在有限速度执行器上验证收尾与异常路径。"""
from pathlib import Path
import subprocess
import tempfile
from source_for_tests import prepare_test_headers

ROOT = Path(__file__).resolve().parents[2]
prepare_test_headers()
with tempfile.TemporaryDirectory(dir=ROOT / 'tmp') as directory:
    for flags in ([], ['-DPOSITION_FINISH_TEST_FLOW']):
        exe = Path(directory) / 'position_finish.exe'
        subprocess.run([
            'gcc', '-std=c99', '-O2', '-Wall', '-Wextra', '-Werror',
            '-Wno-unused-function', '-Wno-sign-compare', *flags,
            str(ROOT / 'firmware/tests/position_finish_control_test.c'),
            str(ROOT / 'firmware/app/robot_parameters.c'), '-lm', '-o', str(exe),
        ], check=True)
        subprocess.run([str(exe)], check=True)
