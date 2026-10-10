# 主目录 Keil 工程同步

工程入口：`firmware/keil/SmartTransport.uvprojx`，固件输出：`firmware/build/SmartTransport.hex`。

默认开启 `RAW_COLOR_FIRST_ENABLED=1`，通过 `&HH\n` 请求待抓颜色集合。识别结果按任务码映射到固定转盘槽位，物块完成放料后再更新装载状态。保留当前工程的末次转运和导航接口。

发车点1首次到原料区：`NAV_START1_FIRST_RAW_LATERAL_EXTRA_MM=-60.0f`，按发车点2看向原料区的方向向左60mm，合并进道路行程。发车点2和暂存返回的现有补偿保留。

工位航向容差恢复已要求的0.5度。圆心筛选支持负分圆弧候选，避免空列表导致VIS ERR。共享多颜色搜索、局部确认和广域恢复一并同步。

验证：48项相关视觉测试，240组颜色顺序/盘位/回复检查，以及两发车点全部20/21障碍组合和旧模式流水线通过；Keil默认模式编译0错误，有现存编译警告。

Jetson上已部署的Research视觉支持同一协议。主控需重新烧录本工程生成的固件。本次未重启Jetson或烧录主控。
