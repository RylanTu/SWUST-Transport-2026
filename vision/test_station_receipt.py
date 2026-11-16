import json, threading, unittest, uuid
from unittest.mock import patch
from urllib.request import Request
import numpy as np
from station_batch_protocol import pack_frames,profile_digest
from keepalive_http import urlopen

class ReceiptTests(unittest.TestCase):
    def test_receipt_arrives_before_computation_finishes(self):
        from station_batch_worker import serve
        gate=threading.Event()
        config={'camera':{},'target':[300,240]}
        def detect(*args,**kwargs):
            if not gate.wait(3):raise ValueError('test gate timeout')
            return dict(u=300,v=240,line_angle_deg=None)
        with patch('station_batch_worker.load_held_station',return_value=config), \
             patch('station_batch_worker.station_view',side_effect=lambda frame,*a:frame), \
             patch('station_batch_worker.cv2.imdecode',return_value=np.zeros((1080,1920,3),np.uint8)), \
             patch('station_batch_worker.find_station_center',side_effect=detect), \
             patch('station_batch_worker.StationArchive',create=True):
            with patch('station_archive.StationArchive'):
                server=serve('127.0.0.1',0,'test',None,'.',run=False)
            thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
            uid=str(uuid.uuid4())
            try:
                request=Request('http://127.0.0.1:%d/station-batch'%server.server_port,
                    data=pack_frames([b'jpeg']*5),headers={'Authorization':'Bearer test',
                    'X-Request-ID':uid,'X-Calibration':profile_digest({},[300,240]),'X-Receipt-Required':'1'})
                with urlopen(request,timeout=2) as response:
                    self.assertEqual(response.accepted_id,uid)
                    self.assertFalse(gate.is_set())
                    gate.set()
                    result=json.loads(response.read(65537))
                    self.assertTrue(result['ok']);self.assertEqual(result['request_id'],uid)
            finally:
                gate.set();server.shutdown();server.server_close();server.batch_pool.shutdown();thread.join()
