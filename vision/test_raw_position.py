"""Execute the firmware's raw-position decoder with six-color packets."""
from source_for_tests import read_main
from pathlib import Path
import subprocess
import tempfile
import unittest

class RawPositionTests(unittest.TestCase):
    def test_green_coordinate_is_valid_and_zero_failure_is_rejected(self):
        source = read_main(Path(__file__).resolve().parents[1] / 'firmware/app/main.c')
        start = source.index('static uint8_t raw_position_failed(void)')
        helper = source[start:source.index('\n}', start)+2]
        program = '#include <stdint.h>\n#include <assert.h>\n#include <string.h>\nuint8_t Serial_RxPacket[16];\n'+helper+r"""
int main(void) {
 const char *packets[]={"035002171","035002172","035002173","035002174","035002175","035002176"};
 unsigned i;
 for(i=0;i<6;i++){memcpy(Serial_RxPacket,packets[i],9);assert(!raw_position_failed());}
 memcpy(Serial_RxPacket,"000000004",9);assert(raw_position_failed());return 0;
}
"""
        with tempfile.TemporaryDirectory() as folder:
            code = Path(folder)/'decode.c'
            executable = Path(folder)/'decode.exe'
            code.write_text(program, encoding='utf-8')
            subprocess.run(['gcc', '-std=c99', '-Wall', '-Wextra', '-Werror', str(code), '-o', str(executable)], check=True)
            subprocess.run([str(executable)], check=True)

if __name__ == '__main__':
    unittest.main()
