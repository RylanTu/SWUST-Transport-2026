"""统一桌面入口的模式路由测试，不连接设备。"""
import sys
import hashlib
import json
import tempfile
from types import SimpleNamespace
import unittest
from pathlib import Path
from unittest.mock import Mock,MagicMock,patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'vision'))
import motion_vision_ui as ui
from vision_display_state import compute_location,visual_stage,select_task


ROUTING=b'SWUST_QR_WORKER_URL=http://192.168.137.1:18978\nSWUST_STATION_BATCH_URL=http://192.168.137.1:18982\nSWUST_STATION_LOCAL_BATCH=0\n'

class DashboardTests(unittest.TestCase):
    def test_algorithm_module_change_triggers_deployment(self):
        from release_identity import source_manifest
        config=(ui.ROOT/'output/two-camera-calibration-20261029/dynamic_pick_calibration.trial.json').read_bytes()
        for name in ('material_circle_fast.py','vision_capture.py','pick_cadence.py','recognition.py'):
            c=MagicMock();manifest=source_manifest(ui.ROOT/'vision');manifest[name]='old'
            c.open_sftp.return_value.__enter__.return_value.file.return_value.__enter__.return_value.read.side_effect=[config,ROUTING,json.dumps(manifest).encode()]
            with self.subTest(name=name),patch.object(ui,'raw_pick_mode',return_value=True),patch.object(ui,'connect',return_value=(c,'secret')), \
                 patch.object(ui,'command',return_value='active'),patch('start_hybrid_workers.start') as start, \
                 patch('start_station_batch_worker.main'),patch.object(ui.subprocess,'run',return_value=Mock(returncode=0,stdout='ok')) as run:
                ui.deploy(Mock());start.assert_called_once();run.assert_called_once()

    def test_active_trial_connect_does_not_deploy_or_restart(self):
        c=MagicMock()
        config=(ui.ROOT/'output/two-camera-calibration-20261029/dynamic_pick_calibration.trial.json').read_bytes()
        manifest={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in (ui.ROOT/'vision').glob('*.py')}
        c.open_sftp.return_value.__enter__.return_value.file.return_value.__enter__.return_value.read.side_effect=[config,ROUTING,json.dumps(manifest).encode()]
        with patch.object(ui,'raw_pick_mode',return_value=True),patch.object(ui,'connect',return_value=(c,'secret')), \
             patch.object(ui,'command',return_value='active'),patch('start_hybrid_workers.start'), \
             patch('start_station_batch_worker.main'), \
             patch.object(ui.subprocess,'run') as run:
            ui.deploy(Mock())
            run.assert_not_called()
        self.assertEqual(c.close.call_count,2)

    def test_active_trial_different_config_deploys(self):
        c=MagicMock()
        c.open_sftp.return_value.__enter__.return_value.file.return_value.__enter__.return_value.read.return_value=b'{}'
        with patch.object(ui,'raw_pick_mode',return_value=True),patch.object(ui,'connect',return_value=(c,'secret')), \
             patch.object(ui,'command',return_value='active'),patch('start_hybrid_workers.start') as start, \
             patch('start_station_batch_worker.main'),patch.object(ui.subprocess,'run',return_value=Mock(returncode=0,stdout='ok')) as run:
            ui.deploy(Mock())
            start.assert_called_once()
            run.assert_called_once()

    def test_grasp_stage_and_task(self):
        state=dict(service='active',visual_phase='raw_pick',grasp=dict(phase='align_descend',color=2))
        self.assertEqual(select_task('qr',state),'grasp')
        self.assertEqual(visual_stage(state)[1],'对中并下降')
        state['visual_phase']='raw_pick_end'
        self.assertEqual(visual_stage(state)[1],'本次抓取会话结束')

    def test_entry_forwards_only_in_explicit_trial(self):
        from motion_station_entry import make_service
        with patch('station_remote.enabled',return_value=False):
            svc=make_service(Mock(in_waiting=0))
        svc.publish=Mock();svc.serial.send=Mock()
        with patch('SWUST2026.VisionService.handle_command') as parent:
            with patch.dict('os.environ',{'SWUST_RAW_PICK_TRIAL':'0'}):
                svc.handle_command('#D,1,1,1,0,100,0,283.5,0,0,5')
                parent.assert_not_called()
            with patch.dict('os.environ',{'SWUST_RAW_PICK_TRIAL':'1'}):
                for command in ('#D,1,1,1,0,100,0,283.5,0,0,5','#A,1,1','#X,1,1'):
                    svc.handle_command(command)
                self.assertEqual(parent.call_count,3)
                self.assertEqual(svc.visual_phase,'raw_pick_end')

    def test_publish_grasp_with_qr_string_and_after_session_end(self):
        from motion_station_entry import make_service
        import numpy as np
        with tempfile.TemporaryDirectory() as folder,patch.dict('os.environ',{'SWUST_TRIAL_STATUS':folder+'/status.json'}),patch('station_remote.enabled',return_value=False):
            svc=make_service(Mock(in_waiting=0))
            svc.scanner=Mock()
            svc.scanner.snapshot.return_value=('123+123+213+321',None)
            svc.scanner.running.return_value=False
            svc.scanner.result_source.return_value='pc'
            svc.dynamic=SimpleNamespace(indexed=SimpleNamespace(phase='scan'),
                indexed_pose=np.array([40.,0.,283.5]),color=1,session=1,compute_source='jetson')
            for session in (1,None):
                svc.dynamic.session=session;svc.last_publish=0
                svc.publish()
                state=json.loads(Path(folder,'status.json').read_text(encoding='utf8'))
                self.assertEqual(state['qr_result'],'123+123+213+321')
                self.assertEqual(state['qr_compute_source'],'pc')
                self.assertEqual(state['grasp']['compute_source'],'jetson')
                self.assertEqual(compute_location('qr',state),'电脑本机')
                self.assertEqual(compute_location('grasp',state),'Jetson')
                self.assertEqual(compute_location('station',state),'暂无记录')
                self.assertEqual(state['grasp']['pose'],[40.,0.,283.5])
                self.assertEqual(state['grasp']['session'],session)


if __name__=='__main__':unittest.main()
