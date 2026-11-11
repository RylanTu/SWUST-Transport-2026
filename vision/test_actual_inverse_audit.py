"""使用实际配置独立核对抓取反解；不连接相机、串口或网络。"""
import copy
import math
import unittest
import numpy as np
from build_raw_pick_runtime import build
from dynamic_pick_service import Geometry, packet
import struct


class ActualInverseAudit(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config, _ = build()

    def test_local_displacement_against_independent_polar_formula(self):
        # 从夹爪局部前/左误差直接算目标，不调用tool生成测试目标。
        c = self.config
        g = Geometry(c)
        for push in (10., 118.8, 179.14, 200.):
            for yaw in (245., 267., 283.5, 320.):
                for forward, left in ((0.,0.), (20.,0.), (-20.,0.), (0.,20.), (15.,-30.)):
                    radius = c['base_radius_mm'] + push*c['push_scale']
                    theta = math.radians((yaw-c['yaw_zero_deg'])*c['yaw_sign'])
                    a, b = radius+forward, left
                    xy = [a*math.cos(theta)-b*math.sin(theta),
                          a*math.sin(theta)+b*math.cos(theta)]
                    expected = [(math.hypot(a,b)-c['base_radius_mm'])/c['push_scale'],
                                c['home_grip_z_mm']-132.,
                                yaw+math.degrees(math.atan2(b,a))/c['yaw_sign']]
                    np.testing.assert_allclose(g.inverse(xy,132.,yaw),expected,atol=1e-10)

    def test_extension_fixed_base_target(self):
        # 同一个真实基座目标前移25mm安装后，应少推25/倍率，而非25指令mm。
        c = copy.deepcopy(self.config)
        old = Geometry(c)
        c = copy.deepcopy(c); c['base_radius_mm'] += 25.
        new = Geometry(c)
        xy = [300., -50.]
        a, b = old.inverse(xy,132.,267.), new.inverse(xy,132.,267.)
        self.assertAlmostEqual(a[0]-b[0],25./c['push_scale'])
        np.testing.assert_allclose(a[1:],b[1:])

    def test_moving_camera_center_does_not_create_extension_error(self):
        # 随动相机看到夹爪正下方时，反解应保持当前前推/角度，仅改变高度。
        # 手工用相机外参求该像素，覆盖真实非零相机横向偏置。
        c = self.config; g = Geometry(c)
        relative = np.array([0.,0.,140.-(c['home_grip_z_mm']-0.)])
        camera = g.tc[:3,:3].T @ (relative-g.tc[:3,3])
        uv = g.k @ camera; uv = uv[:2]/uv[2]
        for yaw in (245.,267.,283.5,320.):
            pose = [179.14,0.,yaw]
            point = g.plane_point(uv,pose,140.)
            np.testing.assert_allclose(g.inverse(point[:2],132.,yaw),
                                      [179.14,18.,yaw],atol=1e-9)

    def test_packet_has_absolute_joint_target_without_second_offset(self):
        q = Geometry(self.config).inverse([300.,-50.],132.,267.)
        raw = packet(1,2,1,q)
        fields = struct.unpack('<HHBhhhHH',raw[2:17])
        np.testing.assert_allclose(np.array(fields[3:6])/10.,q,atol=.05)


if __name__ == '__main__':
    unittest.main()
