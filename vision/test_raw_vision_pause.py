"""Verify the actual production handler releases resources and stays paused."""
import ast
from pathlib import Path
from types import SimpleNamespace
import unittest


class RawVisionPauseTests(unittest.TestCase):
    def test_pause_releases_cameras_and_uart_without_reopening(self):
        source=Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8')
        node=next(n for n in ast.parse(source).body if isinstance(n,ast.ClassDef) and n.name=='SerialInterruptHandler')
        events=[]
        class Capture:
            def __init__(self,name): self.name,self.open=name,True
            def isOpened(self): return self.open
            def release(self): events.append(self.name);self.open=False
        class Port:
            is_open=True
            port='test'
            def open(self): events.append('unexpected reopen');self.is_open=True
            def close(self): events.append('close UART');self.is_open=False
            def flush(self): events.append('flush')
        sleeps=[]
        def sleep(seconds):
            sleeps.append(seconds)
            if len(sleeps)==3: raise KeyboardInterrupt()
        reads=[]
        def receive():
            reads.append(True)
            return 'g'
        def send(text,kind): events.append(('send',text,kind))
        scope=dict(time=SimpleNamespace(time=lambda:0,sleep=sleep),cap=Capture('release cap'),cap2=Capture('release cap2'),
                   ser=Port(),receive_data=receive,send_data=send,MSG_STATUS=ord('S'))
        exec(compile(ast.Module(body=[node],type_ignores=[]),'handler','exec'),scope)
        handler=scope['SerialInterruptHandler']()
        handler.run()
        self.assertTrue(handler.paused)
        self.assertEqual(len(reads),1)
        self.assertNotIn('unexpected reopen',events)
        pause=events.index(('send','RAW PAUSED',ord('S')))
        self.assertLess(events.index('release cap'),pause)
        self.assertLess(events.index('release cap2'),pause)
        self.assertEqual(events[pause+1:pause+3],['flush','close UART'])
        self.assertEqual(sleeps,[.1,.1,.1])


if __name__=='__main__':
    unittest.main()
