# 预合并版维护说明

分支：`NeedReview/premerge`。独立目录：`E:/Research/SWUST-Transport-2026/premerge`。
本轮只重构这个目录，没有把变更合并到 Research/main，也没有连接或重启 Jetson。

## 保留的功能

正式比赛导航、移动扫码、原料夹取、粗加工、暂存平放/码垛、物料放到车上后离站（空夹爪收回可并行）；屏幕任务统计、路线选择、Jetson 重启、陀螺仪标定。
网页只保留放置标定 `/placement`（默认首页）和颜色阈值 `/threshold`。三圆对正、实际姿态回读、微调、试放和保存仍可用。
已保存的地面、机械、圆心偏差和精细映射继续供正式视觉读取。

## 本轮实际清理

- 函数定义不再通过六个业务头文件串入 main.c；业务改为六个独立编译的 C 文件，Keil 工程已更新。
- 删除未使用的旧原料流程、旧转盘循环、旧像素换算和重复屏幕发送辅助函数。
- 正式视觉不再保存多组旧赛程索引和全局摄像头句柄；摄像头统一由 Cameras 管理，串口由 VisionSerial 管理。
- 定位函数明确接收摄像头和发送函数，不再依赖服务入口中的隐式全局变量。
- 删除 2025 年服务分支及其重复检测逻辑，更新对应测试，保留当前 j～o 六个原料定位命令。
- 未引入插件、继承体系、通用任务框架或多层状态机。

## 文件职责

| 文件 | 维护内容 |
|---|---|
| `firmware/app/main.c` | 调用 robot_run，作为 Keil 入口 |
| `firmware/app/robot_app.c` | 共享比赛状态和完整比赛顺序 |
| `firmware/app/robot_startup.c` | 静止发车配置、视觉 ready、屏幕维护指令与 IMU 标定 |
| `firmware/app/robot_io.c` | 硬件初始化、任务码解析、视觉收包和屏幕显示 |
| `firmware/app/robot_navigation.c` | 九点路线、行驶、航向和加工/暂存对正 |
| `firmware/app/robot_arm.c` | 原料/加工/暂存抓放、最后一块延后放盘 |
| `firmware/app/robot_placement.c` | 停车放置标定串口命令，仅标定固件启用 |
| `firmware/app/robot_internal.h` | 共用类型、状态声明和跨模块接口 |
| `firmware/app/robot_build_config.h` | 正式/放置标定模式及自动发车开关 |
| `vision/SWUST2026.py` | 命令调度和任务状态；main 才打开串口 |
| `vision/vision_capture.py` | 摄像头预热、共用和释放 |
| `vision/vision_protocol.py` | 固定响应帧、分段 ASCII 命令解析 |
| `vision/vision_qr.py` | 960×540 ZBar 多帧并行扫码，首个有效码确认 |
| `vision/vision_targets.py` | 校正图像上的物块/三圆定位及高度坐标补偿 |
| `vision/vision_color_maintenance.py` | 停车屏幕颜色采样协议 |
| `vision/recognition.py` / `station_ring.py` / `material_circle_fast.py` | 网页与正式服务共用识别算法 |
| `vision/calibration_web.py` | 两个标定页面的 HTTP 接口和状态 |
| `vision/calibration_camera.py` / `calibration_motion.py` | 预览、阈值保存、串口动作和实际姿态回读 |
| `vision/saved_mapping.py` | 读取现有映射，不修改标定数据 |

## 常改参数

`firmware/app/placement_config.h`：车上取/放高度28 mm，车上推出1 mm、命令角61.8°；地面升降125 mm，码垛65 mm（60 mm物块）；三组推出/命令角 `(111.5,141.9)`、`(47,189.9)`、`(113.5,236.9)`。
网页显示的实际 PWM 角扣除7.9°，导出时加回。已有 `placement_calibration.json` 优先于默认值。

`firmware/app/raw_height_config.h`：原料夹取45 mm、推出上限190 mm及现有映射。
`firmware/app/navigation_config.h`：当前位置/时间模式、速度、缓启动/缓停、前瞻和补偿。
当前沿用正在测试的参数：直线/出库200、扫码130、圆角100、中间N5圆角60；起步300 ms、终点缓停600 ms；横移倍率1.100、圆角半径100 mm、向内偏移20 mm，原料区额外行程补偿均0。
`firmware/drivers/motor/car_xy_steps.h`：位置模式前后10.674、横向11.230脉冲/mm。
点位不准的具体测量方法和修改位置见 [点位与行程标定](docs/NAVIGATION_CALIBRATION.md)。

## 编译与使用

正式固件：Keil 打开 `firmware/keil/SmartTransport.uvprojx`，模式开关在 `robot_build_config.h`，不是 main.c。
也可执行 `tools/build_firmware.ps1`，输出 `firmware/build/SmartTransport.hex`。

放置标定固件：执行 `tools/build_placement_calibration.ps1`，输出 `firmware/build/PlacementCalibration.hex`。脚本结束或失败时恢复模式0，并重建正式固件。标定固件上电不发车；网页建立准备位后操作。

Jetson 标定网页：`sudo bash vision/start_calibration_web.sh`，切换正式运行前恢复正式固件并启动正式视觉。
正式视觉入口仍为 `vision/SWUST2026.py`。部署脚本的文件清单已经包含新的五个视觉模块。

## 验证与边界

- 正式版和放置标定版均通过 Keil 编译：0 errors。73 warnings 主要来自既有驱动头声明/文件末尾和重复包含；未修改驱动以压低警告数量。
- 97项当前网页、颜色阈值、坐标补偿、圆环定位、移动扫码、串口协议和服务调度回归通过。
- 13个固件模拟脚本通过，覆盖并行动作、最后一块放盘、原料预伸出、导航转向、路线组合、对正重试以及屏幕IMU流程。
- 额外跑完整视觉测试集时，一张历史反光照片的裸候选圆心断言仍失败：约12.2像素。该识别函数与重构前一致，没有为了通过测试改识别参数；详见 `docs/PREMERGE_REFACTOR_VALIDATION.md`。
- 本地编译和模拟不能证明实车电机、串口、摄像头及屏幕效果。未烧录、部署或实车运行。

## 2026-10-07 底盘维护更新

前瞻目标改为路线在未来时刻的实际位置，不再按当前速度外推。四轮发送等待每帧完成；失败批次跳过同步，有界超时后下一批可恢复。停车追赶最终位置期间仍修正航向；无效/过期角度不进入平移PID。局部斜向移动按轮行程分配速度，并更新零行程轮的指令。

维护入口：`pid.c` 负责路线/航向调度；`chassis_position_stream.h` 负责脉冲目标和反馈；`can_tx_ordered.h` 负责发送顺序和超时；`can.c` 负责协议分帧；`yyb_move.c` 负责四轮映射。沿用原有独立业务C文件，没有引入新的通用框架。

保留放置和阈值标定网页、屏幕IMU标定及现有抓放实测参数。Keil的Application/Motor Control/Board Peripherals文件树包含导航配置、脉冲标定和新增辅助头文件。

CAN总线发送完成不等同于驱动器实际到位。此更新已编译和离线验证，仍需烧录后复测导航；本轮没有部署Jetson或执行车辆动作。
