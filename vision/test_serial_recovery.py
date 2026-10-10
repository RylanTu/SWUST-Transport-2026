import ast,time,unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

class SerialRecoveryTests(unittest.TestCase):
    def test_reconnect_keeps_process_and_does_not_send_ready(self):
        tree=ast.parse(Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8'))
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='SerialInterruptHandler')
        node=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='recover_serial')
        old=Mock(port='/dev/ttyUSB0',baudrate=9600)
        new=Mock();factory=Mock(side_effect=[OSError('disconnect'),new])
        sleep=Mock();send=Mock()
        scope=dict(ser=old,serial=SimpleNamespace(Serial=factory,SerialException=OSError),
                   time=SimpleNamespace(sleep=sleep),send_data=send,_serial_pending='stale')
        exec(compile(ast.Module(body=[node],type_ignores=[]),'<recovery>','exec'),scope)
        owner=SimpleNamespace(running=True)
        self.assertTrue(scope['recover_serial'](owner))
        old.close.assert_called_once();self.assertIs(scope['ser'],new)
        self.assertEqual(scope['_serial_pending'],'');sleep.assert_called_once_with(1)
        send.assert_not_called();self.assertEqual(factory.call_count,2)
    def test_main_loop_retries_observation_without_cached_coordinates(self):
        tree=ast.parse(Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8'))
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='SerialInterruptHandler')
        node=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='run')
        port=Mock(port='/dev/ttyUSB0',is_open=True)
        receive=Mock(return_value='j');send=Mock();recover=Mock(return_value=True)
        owner=SimpleNamespace(running=True,paused=False,last_data_time=time.time(),recover_serial=recover,
                              deliver_task_if_ready=Mock())
        calls=[]
        def handle(command):
            calls.append(command)
            if len(calls)==1:raise OSError('failed to send observation')
            owner.running=False
        owner.handle_serial_data=handle
        scope=dict(ser=port,os=SimpleNamespace(name='nt'),time=time,receive_data=receive,send_data=send,
                   serial=SimpleNamespace(SerialException=OSError),MSG_STATUS=83,cap=None,cap2=None,task_cap=None)
        exec(compile(ast.Module(body=[node],type_ignores=[]),'<run>','exec'),scope)
        scope['run'](owner)
        self.assertEqual(calls,['j','j']);receive.assert_called_once()
        recover.assert_called_once();send.assert_called_once_with('ready',83)

if __name__=='__main__':unittest.main()
