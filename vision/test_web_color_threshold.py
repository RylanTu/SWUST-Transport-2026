"""Threshold drafts from corrected frozen images; no camera/robot access."""
import copy
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock
import cv2
import numpy as np
import recognition

with mock.patch.dict(sys.modules, {'serial': SimpleNamespace()}):
    import calibration_web as web


class ThresholdTests(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.config = recognition.ColorCalibration(Path(self.folder.name)/'colors.json')
        self.patch = mock.patch.object(web, 'COLOR_CALIBRATION', self.config)
        self.patch.start()
        self.addCleanup(self.patch.stop)
        self.panel = web.Panel(Path(self.folder.name)/'settings.json')
        self.panel.frozen_id = 'frame'

    def frame(self, hsv):
        bgr = cv2.cvtColor(hsv.astype(np.uint8), cv2.COLOR_HSV2BGR)
        ok, image = cv2.imencode('.png', bgr)
        self.assertTrue(ok)
        self.panel.frozen = image.tobytes()

    def auto(self, color, group='material', **extra):
        request = dict(operation='auto', color=color, group=group, frame_id='frame',
                       roi=dict(x=0, y=0, width=20, height=20))
        request.update(extra)
        return self.panel.color_threshold(request)

    def test_red_wrap_preserves_saved_and_active_screen_draft(self):
        hsv = np.full((20, 20, 3), (179, 200, 160), np.uint8)
        hsv[:10, :, 0] = 1
        self.frame(hsv)
        self.config.begin()
        before = copy.deepcopy(self.config.saved)
        draft = copy.deepcopy(self.config.draft)
        result = self.auto('1')
        self.assertEqual(len(result['bands']), 2)
        self.assertFalse(result['saved'])
        self.assertEqual(self.config.saved, before)
        self.assertEqual(self.config.draft, draft)
        self.assertFalse(self.config.path.exists())

    def test_black_and_pale_cyan(self):
        for color, value in [('5', (0, 0, 35)), ('6', (97, 45, 200))]:
            self.frame(np.full((20, 20, 3), value, np.uint8))
            result = self.auto(color)
            self.assertGreaterEqual(result['coverage'], 65)
            if color == '5':
                self.assertEqual(result['bands'][0][0], [0, 0, 0])
                self.assertLessEqual(result['bands'][0][1][2], 100)

    def test_background_stale_frame_and_bad_region_rejected(self):
        self.frame(np.full((20, 20, 3), (0, 0, 230), np.uint8))
        for extra in ({}, {'frame_id': 'old'}, {'roi': dict(x=-1,y=0,width=20,height=20)},
                      {'roi': dict(x=0,y=0,width=9,height=20)}, {'group': 'invalid'}):
            with self.assertRaises(ValueError): self.auto('2', **extra)

    def test_ring_save_reload_and_preview_leave_material_unchanged(self):
        self.frame(np.full((20, 20, 3), (22, 200, 170), np.uint8))
        material = copy.deepcopy(self.config.ranges('material'))
        result = self.auto('2', 'ring')
        self.assertGreater(len(self.panel.threshold_preview('2', result['bands'], 'ring')), 100)
        self.panel.color_threshold(dict(operation='save', group='ring', color='2', bands=result['bands']))
        again = recognition.ColorCalibration(self.config.path)
        self.assertEqual(again.ranges('ring')['2'], result['bands'])
        self.assertEqual(again.ranges('material'), material)


    def test_multiple_positions_survive_new_frame_and_remain_isolated(self):
        before=copy.deepcopy(self.config.saved)
        for hue, value in [(115,100),(123,215)]:
            self.frame(np.full((20,20,3),(hue,180,value),np.uint8))
            result=self.panel.color_threshold(dict(operation='sample',group='material',color='3',
                frame_id='frame',roi=dict(x=0,y=0,width=20,height=20)))
        self.assertEqual(result['sample_count'],2)
        self.panel.frozen_id='new-frame'
        result=self.panel.color_threshold(dict(operation='auto',group='material',color='3',use_samples=True))
        self.assertEqual(result['sample_count'],2)
        for hsv in [(115,180,100),(123,180,215)]:
            self.assertTrue(any(all(a<=v<=b for a,v,b in zip(lo,hsv,hi)) for lo,hi in result['bands']))
        self.assertEqual(self.config.saved,before)
        self.assertEqual(self.panel.color_threshold(dict(operation='get',group='ring',color='3'))['sample_count'],0)
        self.panel.color_threshold(dict(operation='clear_samples',group='material',color='3'))
        self.assertEqual(self.panel.color_threshold(dict(operation='get',group='material',color='3'))['sample_count'],0)

    def test_small_region_is_not_drowned_out_and_hue_wrap_is_preserved(self):
        from color_threshold_samples import ColorThresholdSamples
        pool=ColorThresholdSamples()
        pool.add(self.config,'material','1',np.tile([178,200,90],(10000,1)))
        pool.add(self.config,'material','1',np.tile([2,170,210],(100,1)))
        result=pool.propose('material','1')
        self.assertEqual(len(result['bands']),2)
        for hue,value in [(178,90),(2,210)]:
            self.assertTrue(any(lo[0]<=hue<=hi[0] and lo[2]<=value<=hi[2] for lo,hi in result['bands']))
        with self.assertRaises(recognition.RecognitionError):
            pool.add(self.config,'material','1',np.tile([85,200,160],(100,1)))
        self.assertEqual(pool.count('material','1'),2)

if __name__ == '__main__': unittest.main()
