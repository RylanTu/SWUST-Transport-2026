# 点位与行程标定

Keil 打开 `firmware/keil/SmartTransport.uvprojx`。`robot_build_config.h` 的 `NAV_TRANSLATION_CONTROL_MODE` 固定为 1，平移使用轮位置目标并保留航向 PID。原地转向使用原旋转控制器。位置反馈不足时报告 `NAV POS NO FB`，不切换成速度平移。

先确认车身方向正确，再用底盘固定基准点测实际距离。每个方向至少重复两次，区分固定比例误差和随机打滑。

| 现象 | 修改位置 | 调整方法 |
| --- | --- | --- |
| 前后普遍多走或少走 | `firmware/drivers/motor/car_xy_scale.h` 的 `CAR_Y_PULSES_PER_MM` | 当前值 × 指令距离 / 实测距离 |
| 左右普遍多走或少走 | 同文件的 `CAR_X_PULSES_PER_MM` | 当前值 × 指令距离 / 实测距离 |
| 仅某一路段有固定偏差 | `firmware/app/robot_parameters.c` 对应补偿参数 | 按路段方向调整毫米数 |
| 圆角偏内或偏外 | 同文件的 `NAV_CURVE_TRACK_OFFSET_MM` | 正值向弯内侧、负值向弯外侧 |
| 车身转歪或每次偏差不同 | 检查 IMU、CAN 同步、打滑及机械阻力 | 先排除随机误差再调比例 |

当前比例测试默认开启，直接使用 X=11.230、Y=10.674 脉冲/mm。比例测试取消原料区纵向补偿，其余补偿是否有效见 `PREMERGE_FLAGS.md`。调整脉冲比例也会影响局部位置微调。

例如前后指令 1000 mm、实测 950 mm，当前 Y=10.674，新值为 11.2358。一次只改一组参数，再复测。

异常计数包括 `can_tx_failures`、`can_sync_skipped`、`translation_imu_stale_ticks`、`stream_finish_timeouts`。这些是排查线索，不直接证明硬件损坏。修改后需重新编译并烧录 STM32，不需要部署 Jetson。
