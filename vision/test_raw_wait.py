"""Raw-material communication regressions without cameras or serial devices."""
import ast
from pathlib import Path
import subprocess
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parents[1]

class RawWaitTests(unittest.TestCase):
    def scope(self):
        tree = ast.parse((ROOT/'vision/SWUST2026.py').read_text(encoding='utf-8'))
        names = {'RecognitionError', 'read_raw_frame', 'prepare_raw_camera', 'SerialInterruptHandler', 'open_camera', 'restart_program'}
        nodes = [n for n in tree.body if isinstance(n, (ast.FunctionDef, ast.ClassDef)) and n.name in names]
        scope = dict(time=time, os=__import__('os'), cv2=SimpleNamespace(error=RuntimeError, CAP_V4L2=1,
                     CAP_PROP_FRAME_WIDTH=3, CAP_PROP_FRAME_HEIGHT=4, CAP_GSTREAMER=1800, VideoCapture=Mock()), cap=None,
                     COLOR_CALIBRATION=SimpleNamespace(active=False), MSG_ERROR=ord('E'),
                     send_data=Mock(), apply_camera_controls=Mock(), open_camera=Mock(),
                     MovingTaskScanner=Mock())
        exec(compile(ast.Module(body=nodes, type_ignores=[]), '<raw>', 'exec'), scope)
        scope['real_open_camera'] = scope['open_camera']
        scope['open_camera'] = Mock()
        return scope

    def test_imx219_uses_argus_bgr_and_negotiates_fine_size(self):
        scope = self.scope()
        capture = Mock()
        scope['cv2'].VideoCapture.return_value = capture
        scope['real_open_camera']('csi:0', backend=1, group=None, size=(1920, 1080))
        pipeline, backend = scope['cv2'].VideoCapture.call_args.args
        self.assertEqual(backend, 1800)
        self.assertIn('nvarguscamerasrc sensor-id=0', pipeline)
        self.assertIn('width=(int)1920, height=(int)1080', pipeline)
        self.assertIn('format=(string)BGR !', pipeline)
        self.assertIn('appsink max-buffers=1 drop=true', pipeline)

    def test_camera_faults_produce_error_replies(self):
        for error in ('CAMERA ERROR', 'FRAME ERROR', 'RAW FRAME SIZE'):
            with self.subTest(error=error):
                scope = self.scope()
                camera = Mock()
                camera.isOpened.return_value = True
                scope['cap'] = camera
                scope['prepare_raw_camera'] = Mock()
                handler = scope['SerialInterruptHandler']()
                handler._handle_serial_data = Mock(side_effect=scope['RecognitionError'](error))
                handler.handle_serial_data('2')
                scope['send_data'].assert_called_once_with(error, ord('E'))
                camera.release.assert_called_once()

    def test_raw_frame_errors_and_resolution(self):
        scope = self.scope()
        camera = Mock()
        camera.isOpened.return_value = True
        for ok, frame, error in ((False, None, 'FRAME ERROR'),
                                 (True, SimpleNamespace(shape=(900, 1600, 3)), 'RAW FRAME SIZE')):
            camera.read.return_value = (ok, frame)
            with self.assertRaisesRegex(scope['RecognitionError'], error):
                scope['read_raw_frame'](camera)
        frame = SimpleNamespace(shape=(480, 640, 3))
        camera.read.return_value = (True, frame)
        self.assertIs(scope['read_raw_frame'](camera), frame)

    def test_failed_warmup_releases_session_and_retry_reopens(self):
        scope=self.scope();bad=Mock();good=Mock()
        bad.isOpened.return_value=True;bad.read.return_value=(False,None)
        good.isOpened.return_value=True;good.read.return_value=(True,object())
        scope['open_camera'].side_effect=[bad,good]
        with self.assertRaisesRegex(scope['RecognitionError'],'FRAME ERROR'):
            scope['prepare_raw_camera']()
        bad.release.assert_called_once();self.assertIsNone(scope['cap'])
        scope['prepare_raw_camera']()
        self.assertIs(scope['cap'],good)
        self.assertEqual(scope['open_camera'].call_count,2)

    def test_restart_releases_shared_session_once_before_exec(self):
        scope=self.scope();camera=Mock();qr=Mock();events=[]
        camera.release.side_effect=lambda:events.append('material-release')
        qr.release.side_effect=lambda:events.append('qr-release')
        scope.update(cap=camera,cap2=camera,task_cap=qr,
                     time=SimpleNamespace(sleep=lambda _:events.append('wait')),
                     sys=SimpleNamespace(executable='python',argv=['vision.py']),
                     os=SimpleNamespace(execl=lambda *args:events.append('exec')))
        scope['restart_program']()
        self.assertEqual(events,['material-release','qr-release','wait','exec'])
        camera.release.assert_called_once();qr.release.assert_called_once()
        self.assertIsNone(scope['cap'])

    def test_raw_camera_opens_without_prior_qr(self):
        scope = self.scope()
        camera = Mock()
        camera.isOpened.return_value = True
        camera.read.return_value = (True, object())
        scope['open_camera'].return_value = camera
        scope['prepare_raw_camera']()
        self.assertIs(scope['cap'], camera)
        scope['open_camera'].assert_called_once_with('/dev/video0', 1, group='material')

    def test_lost_material_clears_old_stability_before_result(self):
        import itertools
        import math
        tree = ast.parse((ROOT/'vision/SWUST2026.py').read_text(encoding='utf-8'))
        node = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'run_wukuaiyuanxin_1')
        node.body = [ast.Assign(targets=[ast.Name(id='detect_stacking_and_color', ctx=ast.Store())],
                               value=ast.Name(id='detector', ctx=ast.Load()))
                     if isinstance(n, ast.FunctionDef) else n for n in node.body]
        candidate = ('position', (320,160), '1')
        read = Mock(return_value=object())
        ticks = itertools.count(0,200)
        scope = dict(cap=Mock(), time=time, apply_camera_controls=Mock(), read_raw_frame=read,
                     np=SimpleNamespace(ones=Mock(),uint8=int,sqrt=math.sqrt,
                                        median=lambda points,axis:(320,160)),
                     cv2=SimpleNamespace(CAP_PROP_FRAME_WIDTH=3,CAP_PROP_FRAME_HEIGHT=4,
                                         rectangle=Mock(),getTickCount=lambda: next(ticks),getTickFrequency=lambda:1000),
                     detector=Mock(side_effect=[candidate]*2+[(None,None,None)]*2+[candidate]*4),
                     defaultdict=__import__('collections').defaultdict,send_data=Mock())
        exec(compile(ast.fix_missing_locations(ast.Module(body=[node],type_ignores=[])), '<material>', 'exec'), scope)
        self.assertEqual(scope['run_wukuaiyuanxin_1'](), '1')
        self.assertEqual(read.call_count,8)
        scope['send_data'].assert_called_once()

    def test_firmware_raw_waits_beyond_20_seconds_but_errors_stop(self):
        code = (ROOT/'firmware/app/main.c').read_text(encoding='utf-8')
        start = code.index('static uint8_t wait_serial_message(', code.index('static void hmi_show_vision_point'))
        end = code.index('static uint8_t vision_query(', start)
        function = code[start:end]
        stubs = r"""
#include <stdint.h>
#include <assert.h>
#define SERIAL_MSG_ERROR 69
uint8_t Serial_RxFlag, Serial_RxType;
static uint8_t qr_request_inflight,station_prefetched_command;
static unsigned ticks, ready_at, error_at, timed_out;
void Serial_ClearRxPacket(void) { ticks=0; Serial_RxFlag=0; Serial_RxType=0; timed_out=0; }
void Serial_SendByte(uint8_t c) {(void)c;}
uint8_t Serial_GetRxMessage(uint8_t t) {(void)t;return ticks>=ready_at;}
uint8_t Serial_GetRxFlag(void) {Serial_RxFlag=0;return 1;}
void hmi_show_vision_state(const char *s) {if(s[4]=='T') timed_out=1;}
void delay_ms1(unsigned ms) {(void)ms;if(++ticks==error_at){Serial_RxFlag=1;Serial_RxType=69;}assert(ticks<3000);}
"""
        suite = r"""
int main(void) {
 const char raw[]="2a3456bc";unsigned i;
 for(i=0;i<8;i++) {ready_at=2100;error_at=0;assert(wait_serial_message(raw[i],80,20000)==1);assert(ticks==2100);}
 ready_at=9999;error_at=2100;assert(wait_serial_message('2',80,20000)==0);assert(ticks==2100);
 ready_at=2100;error_at=0;assert(wait_serial_message('7',80,20000)==0);assert(timed_out && ticks==2000);
 ready_at=2100;assert(wait_serial_message('h',83,20000)==0);assert(timed_out && ticks==2000);
 return 0;
}
"""
        with tempfile.TemporaryDirectory() as folder:
            source = Path(folder)/'raw.c'
            output = Path(folder)/'raw.exe'
            source.write_text(stubs+function+suite, encoding='utf-8')
            subprocess.run(['gcc', '-std=c99', '-Wall', '-Wextra', '-Werror', str(source), '-o', str(output)], check=True)
            subprocess.run([str(output)], check=True)

if __name__ == '__main__':
    unittest.main()
