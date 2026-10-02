# 预合并版维护说明

分支：`NeedReview/premerge`，独立工作目录：`E:/Research/SWUST-Transport-2026/premerge`。
从当前工作文件建立基线，保留已有实测配置，尚未合并到 Research 或 main。

## 保留内容

- 正式比赛的导航、扫码、原料夹取、粗加工、暂存平放/码垛、离站途中放到车上的动作链。
- 放置标定网页 `/placement`（默认首页）：三圆自动对正、转盘取料、正常速度对位、小步调节、试放、回读并保存实际姿态、导出配置。
- 颜色阈值网页 `/threshold`：实时预览、冻结、HSV 色带预览和保存。
- 屏幕陀螺仪标定；详情见 `docs/SCREEN_IMU_CALIBRATION.md`。
- 原有地面、机械、圆心偏差等已保存映射数据及正式运行时的补偿。

本版移除了地面、标签、机械精细、导航等标定工具和网页接口。没有删除现有 JSON/CSV 数据。保存到新的放置 JSON 时仍使用主控回报的实测位置，不使用输入框的预测值覆盖实测值。

## 常改参数

`firmware/app/placement_config.h`：车上取料/放料高度 28 mm；地面升降 125 mm；码垛 65 mm（物块高度60 mm）；三组推出/命令角 `(111.5,141.9)`、`(47,189.9)`、`(113.5,236.9)`；车上推出1 mm、命令角61.8°。网页显示的是扣除7.9°后的实际PWM角，导出时加回偏置。

`firmware/app/raw_height_config.h`：原料夹取45 mm及当前映射。
`firmware/app/navigation_config.h`：导航距离、速度和补偿。
已有 `placement_calibration.json` 优先于网页默认值，避免覆盖此前保存的数据。

## 文件职责

| 文件 | 职责 |
|---|---|
| `firmware/app/main.c` | 初始化、屏幕发车配置、正式比赛流程 |
| `navigation_graph.h` / `navigation_route.h` | 九点图规划、路线执行和转弯 |
| `station_alignment.h` | 加工/暂存区对正和重试 |
| `match_actions.h` / `placement_actions.h` | 各批次抓放链和机械动作 |
| `placement_calibration.h` | 停车状态下网页串口动作 |
| `vision/SWUST2026.py` | 正式视觉请求和任务状态 |
| `vision/recognition.py` | 正式视觉与网页共用识别算法 |
| `vision/calibration_web.py` | 两个页面的HTTP接口及状态 |
| `vision/calibration_camera.py` | 相机预览和阈值保存 |
| `vision/calibration_motion.py` | 放置串口动作和实际姿态回读 |
| `vision/saved_mapping.py` | 只读取现有映射和去畸变参数 |

C模块由 main.c 按顺序包含一次，保持原来的共享状态及调用顺序，不新增框架或复杂对象。Python正式视觉移除了与 recognition.py 完全相同的嵌入实现及未使用的旧圆环算法。

## 编译和使用

正式固件：Keil 打开 `firmware/keil/SmartTransport.uvprojx`，`PLACEMENT_CALIBRATION_MODE=0`，或执行 `tools/build_firmware.ps1`。输出 `firmware/build/SmartTransport.hex`。

放置标定固件：执行 `tools/build_placement_calibration.ps1`，输出 `firmware/build/PlacementCalibration.hex`；脚本在结束/失败时恢复源文件，并重新生成正式固件。标定固件上电不发车、不自动移动，点击网页“建立机械臂准备位”后才建立坐标。

Jetson启动：`sudo bash vision/start_calibration_web.sh`。默认首页即放置标定，右上角可切换阈值页。进入标定会停止正式视觉，释放相机和串口。正式运行前恢复正式固件并启动正式视觉。

本次仅本地修改、编译和模拟测试，没有部署Jetson、烧录STM32或执行车辆动作。

## 本地验证记录

- Research、main、预合并正式固件以及预合并放置标定固件均通过 Keil 编译（0 errors，仍有历史 warnings）。
- 预合并正式 HEX 与当前 Research 工作文件生成的 HEX 完全一致：SHA256 `61e3e8eee440b47815123d37e066ff4c61fdb889048616434c70e936f4b4ae09`。
- 67项网页/视觉/坐标/移动扫码测试通过；IMU校准流程、重复包、错误保持停车、真实UART校验与锁定测试通过。
- 机械并行动作、最后一个物块延后放盘、原料预伸出、导航转向等 C 模拟测试通过。
- Python、网页 JavaScript、PowerShell 语法以及 HMI 资源/校验和检查通过。
- 屏幕需在 USART HMI 编辑器中正式编译；传感器保存结果、车辆动作尚未实机验证。
