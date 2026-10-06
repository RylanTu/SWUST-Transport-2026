# 预合并重构验证记录（2026-10-03）

正式与放置标定固件分别编译，标定编译脚本最后恢复正式模式。测试使用实际源代码和模拟时钟/设备，未执行车辆动作。

当前回归集命令（在 vision 目录执行）：

```powershell
python -m unittest test_premerge_panel test_placement_alignment test_material_circle_fast test_material_center_calibration test_station_ring test_height_grasp test_moving_task_scan test_qr_capture test_vision_service test_color_calibration test_jetson_reboot test_raw_wait test_raw_position test_claw_pwm test_vector_correction
```

97项通过；另外 `firmware/tests/test_*.py` 共13个脚本通过。C模拟需要 gcc，视觉测试需要 OpenCV/NumPy。Keil编译需要本机Keil环境。

测试更新原因：旧测试直接从 SWUST2026.py 提取旧服务类或已删除的2025检测函数，现改为测试真正使用的模块和接口。扫码预取、预热先于ready、部分串口包、双批次颜色索引、错误回复、暂停释放、阈值维护重复包等行为由 test_vision_service.py 直接执行真实服务类验证。

仍存在的历史照片回归问题：

- 测试：`test_high_resolution.HighResolutionTests.test_saved_full_tops_survive_base_rim_and_background_color`
- 照片：`vision/testdata/raw_reflective_top.jpg`
- 测试直接调用无半径约束、Hough阈值15的候选检测并使用合成地面投影选择候选。
- 预期中心约(340.5,163.5)，选中约(350.0,155.9)，相差12.2像素。这个裸像素差不等于整条补偿链最终机械误差。
- recognition.py、material_circle_fast.py、material_center_calibration.py没有在本轮修改，因此重构没有修复或引入该案例。测试保留为失败断言，未跳过或放宽阈值。

后续需单独用现场原始画面和实际映射评估反光下的候选选择，再决定算法修改。本轮不混入识别调参，以便比较重构前后的动作和定位行为。

## 底盘更新验证（2026-10-07）

固件Python/C模拟入口18个脚本全部通过；另执行滚动位置、道路速度积分和圆角偏移C测试。
覆盖：完整帧发送顺序、邮箱拥塞、发送失败/超时、跳过不完整批次及恢复；前进/后退减速前瞻；曲线几何；航向旧数据/NaN拒绝；终点航向保持；四轮同步及局部斜向速度分配；扫码路线连接、原料准备位、最后一个物块先放车上再离站。

正式和放置标定固件均通过Keil编译，0 errors、73条原有warnings。运动模式0/1和放置标定模式会分别编译检查；结束时恢复正式模式0和位置运动模式1。

本轮不修改视觉/HMI和实测抓放参数；只同步当前底盘配置、重构底盘修正并修复预合并版的旧离站放盘分支。未烧录或运行车辆，实际点位需现场复测。
