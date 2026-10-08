# 屏幕陀螺仪标定

适用于 Research、main、NeedReview/premerge 三个本地分支。

屏幕工程：`hmi/SmartTransport_4_8_IMU_COMPACT.HMI`。使用 USART HMI 编辑器编译、下载到屏幕；STM32 也必须使用包含 kind 6 协议的新固件。这个工程已经检查资源、变量和布局，尚未经过官方编辑器编译或实机测试。

1. 车辆停稳，水平放置。标定只在发车前有效，运行期间不会接受标定指令。
2. 路线页点击“IMU标定”：主控保持停车，阻止视觉 ready 自动发车。
3. 点击“确认”：静止等待 3 秒，然后校准 8 秒，保存并等待 1 秒。
4. 看到 `IMU SAVED / EXIT` 后点击“退出”。正式自动发车模式恢复等待视觉 ready。

若视觉服务启动后已自动发车，应先停止车辆、停止正式视觉服务并重新上电；不要在车辆运行中校准。标定期间不要移动或振动车辆。

调用维特 SDK 的 `WitStartAccCali` / `WitStopAccCali`，实际指令为 `CALGYROACC`，同时校准陀螺仪和加速度计，结束时发送保存参数。SDK 返回成功只能证明指令发送成功，需实机检查传感器校准结果。

协议：14 字节 `A7 04 06 sequenceLE16 tokenLE16 01 00000000 XOR 7A`；token=3 进入停车等待，1 校准，2 退出。重复校准序号不会再次执行。错误后继续保持停车，需人工退出。退出不是紧急停止按钮，正在校准时应等待提示完成。

维护位置：`firmware/app/screen_imu_calibration.h`（流程），`firmware/drivers/vision_uart/uart6_ckp.c`（接收），`hmi/build_48_task_panel.py`（界面生成），`firmware/tests/test_screen_imu.py`（模拟 SDK 和真实解析器测试）。

修正版取消了 IMU 按钮事件中的独立 `else`，改为 token=1／3 的互斥条件判断；原工程被编辑器占用时生成新文件，不覆盖打开的工程。

字库精简版保留完整 Unicode 索引，但未使用字形共享问号位图；任务大字保留数字及必要符号，小字保留 ASCII 和界面／主控所用中文。字号和原字形像素不变。总字库约 2 MB，编辑工程约 9 MB；最终 TFT 大小与下载兼容性仍需官方编辑器及屏幕验证。
