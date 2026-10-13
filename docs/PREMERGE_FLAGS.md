# Premerge 标志位

数值定义在 firmware/app/robot_build_config.h，修改后重新编译 STM32。

| 标志位 | 当前值 | 作用 | 行号 |
|---|---:|---|---:|
| `PLACEMENT_CALIBRATION_MODE` | 0 | 0正式比赛，1停车放置标定 | 4 |
| `AUTO_START_ZONE2_WHEN_VISION_READY` | 0 | 1视觉ready后从发车点2自动出发；0屏幕/实体按钮 | 6 |
| `NAV_RATIO_TEST_MODE` | 1 | 1直接使用两轴脉冲/mm，取消原料区纵向偏移 | 8 |
| `NAV_DISTANCE_TEST_MODE` | 0 | 1屏幕触发单段距离测试（比例模式开启时强制关闭） | 9 |
| `NAV_FIELD_CALIBRATED` | 1 | 1允许使用已测地图运行 | 18 |
| `NAV_TRANSLATION_CONTROL_MODE` | 1 | 固定1：滚动轮位置+航向PID，不允许速度平移模式 | 22 |
| `NAV_POSITION_TIMEOUT_CONTINUE_ENABLED` | 1 | 1最终位置等待超时后记录并继续；初始反馈缺失不切模式 | 24 |
| `NAV_POSITION_INDIVIDUAL_CATCHUP_ENABLED` | 0 | 1启用各轮独立追赶速度 | 26 |
| `NAV_TEMP_REVERSE_DEPARTURE_ENABLED` | 1 | 1暂存区反向离站 | 28 |
| `NAV_TURN_LEGACY_PROFILE` | 1 | 1最早旋转PID参数，0优化旋转参数；独立于平移PID | 30 |
| `NAV_STATION_NO_RING_RETREAT_ENABLED` | 1 | 1没看到圆时后退一次 | 32 |
| `NAV_CURVE_ENABLED` | 1 | 1圆角路线，0分段直线路线 | 34 |
| `NAV_RAW_ROUTE_COMP_ENABLED` | 1 | 原料到站补偿总开关 | 36 |
| `NAV_RAW_LATERAL_COMP_ENABLED` | 1 | 原料左右补偿独立开关，比例模式也有效 | 38 |
| `RAW_COLOR_FIRST_ENABLED` | 1 | 1先抓可见待取颜色，车上槽位仍按任务码 | 40 |
| `START_PROJECTION_POSE_ENABLED` | 1 | 1上电30度/滑台160mm的投影姿态 | 42 |
| `PLACEMENT_TRAY_CONFIRMED` | 1 | 1启用已确认车上姿态 | 44 |

兼容常量固定为0：`BASIC_MOTION_ONLY`, `IMU_CALIBRATION_MODE`, `VISION_MECHANICAL_CALIBRATION_MODE`, `RAW_GRAB_DEBUG_MODE`, `NAV_POINT_CALIBRATION_MODE`, `WHEEL_CALIBRATION_MODE`。预合并版不提供这些旧标定入口，不能将它们当作可用测试模式开启；屏幕 IMU 校准不依赖 IMU_CALIBRATION_MODE。

`RAW_HEIGHT_CALIBRATED=1`、`RAW_FULL_FRAME_FIT=1` 是已保存映射格式/状态，不是动作模式。`ARM_RETRACT_ASYNC` 是模块内部实现宏。

视觉：vision/raw_color_first.py 内 `RAW_CENTER_FALLBACK_ENABLED=1`，超时20秒使用画面中心；可改为0继续等实际圆心。阈值和放置JSON仍由网页保存。
