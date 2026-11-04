"""实际HTTP端点验收；不会连接Jetson、访问摄像头或串口。"""
import http.client
import json
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import Mock
from dual_camera_web import Panel, make_server


class HttpTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.panel = Panel('http://offline.invalid', 'test-token', Path(self.temp.name)/'cal.json')
        self.panel.remote = Mock(side_effect=AssertionError('页面和草稿不应访问Jetson'))
        self.server = make_server('127.0.0.1', 0, self.panel)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()
        self.temp.cleanup()

    def request(self, path, data=None, token=True):
        headers = {'Content-Type': 'application/json'}
        if token:
            headers['X-Calibration-Token'] = self.panel.ui_token
        conn = http.client.HTTPConnection('127.0.0.1', self.server.server_port, timeout=3)
        conn.request('POST' if data is not None else 'GET', path,
                     None if data is None else json.dumps(data), headers)
        response = conn.getresponse()
        result = response.status, response.read()
        conn.close()
        return result

    def complete(self):
        deadline = time.monotonic()+3
        while self.panel.snapshot()['busy'] and time.monotonic()<deadline:
            time.sleep(.01)
        self.assertFalse(self.panel.snapshot()['busy'])

    def test_offline_pages_and_draft_do_not_command_hardware(self):
        for url in ('/advanced', '/advanced.js', '/api/state', '/combined-targets.pdf'):
            self.assertEqual(self.request(url)[0], 200, url)
        status, body = self.request('/api/action', dict(action='advanced_evidence', evidence={'measurement_note':'未测草稿'}))
        self.assertEqual(status, 202, body)
        self.complete()
        self.assertEqual(self.panel.snapshot()['advanced']['evidence']['measurement_note'], '未测草稿')
        self.panel.remote.assert_not_called()

    def test_authentication_busy_and_unmeasured_export(self):
        self.assertEqual(self.request('/api/action', dict(action='advanced_export', kind='dynamic'), False)[0], 403)
        self.panel.job_lock.acquire()
        try:
            self.assertEqual(self.request('/api/action', dict(action='advanced_export', kind='dynamic'))[0], 409)
        finally:
            self.panel.job_lock.release()
        self.assertEqual(self.request('/api/action', dict(action='advanced_export', kind='dynamic'))[0], 202)
        self.complete()
        self.assertTrue(self.panel.snapshot()['error'])
        self.assertEqual(self.request('/advanced-export?kind=dynamic')[0], 409)
        self.assertEqual(self.request('/advanced-export?kind=../cal')[0], 409)
        self.panel.remote.assert_not_called()

    def test_cancel_bypasses_busy_job_but_requires_authentication(self):
        self.panel.remote=Mock(return_value=(b'{}',{}))
        self.panel.job_lock.acquire()
        try:
            self.assertEqual(self.request('/api/action',dict(action='advanced_workflow_cancel'),False)[0],403)
            self.panel.remote.assert_not_called()
            self.assertEqual(self.request('/api/action',dict(action='advanced_workflow_cancel'))[0],202)
            self.panel.remote.assert_called_once_with('/cancel',{})
        finally:
            self.panel.job_lock.release()
        code,body=self.request('/health')
        self.assertEqual(code,200)
        self.assertEqual(json.loads(body)['version'],'unified-calibration-v1')


if __name__ == '__main__':
    unittest.main()
