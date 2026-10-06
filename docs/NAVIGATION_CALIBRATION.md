# 点位与行程标定

先确认车身方向正确，再测距离。用底盘上固定的基准点测起点与终点，不用会旋转的机械臂或摄像头。每个方向至少重复两次，确认是固定偏差还是偶发偏差。

## 当前位置模式（默认标志位为 1）

Keil 打开 `firmware/keil/SmartTransport.uvprojx`。
`firmware/app/navigation_config.h` 的 `NAV_TRANSLATION_CONTROL_MODE`：1 是位置模式，0 是时间速度模式。

| 现象 | 改哪里 | 如何改 |
| --- | --- | --- |
| 多段前后移动都按相同比例多走/少走 | `firmware/drivers/motor/car_xy_steps.h` 的 `CAR_Y_PULSES_PER_MM` | 新值 = 当前值 × 指令距离 / 实测距离 |
| 多段横移都按相同比例多走/少走 | `navigation_config.h` 的 `NAV_LATERAL_DISTANCE_GAIN` | 新值 = 当前倍率 × 指令距离 / 实测距离 |
| 只有某个节点存在固定偏差 | `navigation_config.h` 的 `NAV_TRIM_INITIALIZER` | 对该节点填写世界坐标 X/Y 的毫米偏移；默认都为 0 |
| 只有第一次到原料区纵向偏差 | `NAV_FIRST_RAW_LONGITUDINAL_EXTRA_MM` | 正数多走，负数少走；先确认该段的前进方向 |
| 只有第二次从暂存到原料区纵向偏差 | `NAV_TEMP_TO_RAW_SHORTEN_MM` | 正数少走，负数多走 |
| 只有圆角向内/外偏 | `NAV_CURVE_TRACK_OFFSET_MM` | 正值向弯内侧，负值向弯外侧；不改直线终点 |
| 车身方向也变了，或每次偏差不同 | 先查航向、CAN、车轮打滑和机械阻力 | 暂时不调距离参数 |

例如：前后指令 1000 mm，实际 950 mm，当前 `CAR_Y_PULSES_PER_MM=10.674f`，新值为 `11.2358f`。
横移指令 1000 mm，实际 950 mm，当前倍率已经是 `1.100f`，新值为 `1.1579f`。
横移倍率和 `CAR_X_PULSES_PER_MM` 都能改变横移距离，一次只调整一个。

`CAR_Y_PULSES_PER_MM` 也用于局部位置微调；不要用改变它来补偿某一个工位的独立偏差。
`NAV_TRIM_INITIALIZER` 的顺序是 N1～N9：N2 原料、N4 暂存、N6 扫码、N8 粗加工。这里是世界坐标 X/Y，不是摄像头像素。节点偏移会在离开时撤销；视觉工位对正的位移是另一套逻辑。

位置模式中，`NAV_FORWARD_DISTANCE_SCALE` / `NAV_LATERAL_DISTANCE_SCALE` 的 2.500 参与时间与脉冲逆换算，会相互抵消；不要用它标定位置终点。
如果该次没有取得四轮位置反馈，会退回时间速度模式，先查看 `stream_feedback_fallbacks`，避免混着两种模式标定。

## 时间速度模式（标志位 0）

多段同轴存在稳定比例误差时，对应距离系数按“当前系数 × 指令距离 / 实测距离”调整。
横向另有 `NAV_LATERAL_DISTANCE_GAIN`，同样一次只调一个。速度、启动和制动时间保持不变，再用同样的距离复测。

## 异常检查与复测

- `can_tx_failures`：CAN 帧发送失败次数。
- `can_sync_skipped`：四轮指令不完整，跳过同步的次数。
- `translation_imu_stale_ticks`：平移过程中角度过期或无效的控制周期数。
- `stream_finish_timeouts`：终点位置/航向没有在收尾时间内完成的次数。

这些计数是排查线索，不直接证明某个电机或传感器损坏。先烧录修正后的固件，再测试直行、横移、圆角和粗加工到暂存区。改参数后重新 Keil 编译、烧录 STM32；这部分不需要部署 Jetson。
