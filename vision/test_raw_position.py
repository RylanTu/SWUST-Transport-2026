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
        start = source.index('void transfer_position_wukuai(uint8_t task_choose,float distance,uint8_t color)\n{')
        decoder = source[start:source.index('//与任务码相关联', start)]
        program = r'''
#include <stdint.h>
#include <assert.h>
#include <string.h>
#include <math.h>
uint8_t Serial_RxPacket[16];
float x_origin, y_origin, direct_x, direct_y, distance_wukuai;
''' + '#include "'+(Path(__file__).resolve().parents[1]/'firmware/app/raw_grab_config.h').as_posix()+'"\n' + helper + decoder + r'''
int main(void) {
 memcpy(Serial_RxPacket,"03500217437",11);
 assert(!raw_position_failed());
 transfer_position_wukuai(1,70.0f,0);
 assert(fabsf(direct_x-(350-RAW_IMAGE_CENTER_U)*.6717f*2464.0f/1080.0f)<0.001f);
 assert(fabsf(direct_y-(217-RAW_IMAGE_CENTER_V)*.6717f*2464.0f/1080.0f)<0.001f);
 memcpy(Serial_RxPacket,"000000004",9);
 assert(raw_position_failed());
 transfer_position_wukuai(1,70.0f,0);
 assert(direct_x==-5 && direct_y==5);
 memcpy(Serial_RxPacket,"03750175180",11);
 assert(!raw_position_failed());
 return 0;
}
'''
        with tempfile.TemporaryDirectory() as folder:
            code = Path(folder)/'decode.c'
            executable = Path(folder)/'decode.exe'
            code.write_text(program, encoding='utf-8')
            subprocess.run(['gcc', '-std=c99', '-Wall', '-Wextra', '-Werror', str(code), '-o', str(executable)], check=True)
            subprocess.run([str(executable)], check=True)

if __name__ == '__main__':
    unittest.main()
