# Premerge 维护说明

分支 `NeedReview/premerge`，独立目录 `E:/Research/SWUST-Transport-2026/premerge`。

打开 `firmware/keil/SmartTransport.uvprojx`。业务仍按启动、导航、机械臂、放置调试和界面通信拆成 C 文件；main.c 只调用 robot_run。

## 参数在哪里改

- `firmware/app/robot_build_config.h`：功能标志位。默认屏幕/实体按钮发车，位置模式、曲线、比例测试和先见颜色先抓启用。
- `firmware/app/robot_parameters.c`：速度、PID、补偿、抓放高度/角度、地面与机械映射、启动姿态、舵机和放置调试数值。配置头只声明共享数值和换算公式，不再每个模块复制一份姿态表。
- `firmware/drivers/motor/car_xy_scale.h`：横向 11.230、纵向 10.674 脉冲/mm。比例测试启用时直接使用，不再叠加轴倍率。
- 地图静态初始化和控制周期仍是编译期常量，保留在 navigation_config.h；地图数据在 robot_navigation.c 使用。

车上取料 35 mm、放料 25 mm；原料夹取 45 mm；地面抓放 128 mm、码垛 68 mm。保留本次同步时工作工程的实测数值。当前首次左补：发车点1为80 mm、发车点2为90 mm；暂存返回右补90 mm。

比例测试只取消原料区纵向补偿。左右补偿、暂存侧道路内移30 mm、N5转弯前少走25 mm、停车前20/左10 mm，以及原料区到粗加工最后纵向段少走30 mm仍有效。位置模式初始反馈不齐时报告 NAV POS NO FB，不切换成速度模式。

## 网页与视觉

保留放置 `/placement` 和阈值 `/threshold` 页面、屏幕 IMU 标定。Jetson 已保存的阈值/几何/放置 JSON 不被本轮覆盖。

放置网页默认值与固件一致。下载 `placement_parameters.c` 后，替换 robot_parameters.c 内 BEGIN_PLACEMENT_POSES 到 END_PLACEMENT_POSES 的整个段，再 Keil 编译烧录；不要拿旧 placement_config.h 覆盖声明头。

视觉服务使用已有模块化入口：SWUST2026.py 调度，vision_targets.py 处理定位，vision_protocol.py 解析串口。新增 &HH 待取颜色掩码，保留 j～o 单色请求。raw_color_first.py 内的 RAW_CENTER_FALLBACK_ENABLED=1、RAW_CENTER_FALLBACK_SECONDS=20.0 控制超时画面中心抓取；此结果不代表颜色已验证，仍检查坐标可达。

## 编译与验证

正式：`tools/build_firmware.ps1` → `firmware/build/SmartTransport.hex`。
放置标定：`tools/build_placement_calibration.ps1` → `firmware/build/PlacementCalibration.hex`；脚本最后恢复并编译正式版。放置标定上电不执行投影展开，不自动发车。

本轮正式/放置均0错误；68项编译警告主要为既有驱动声明和文件末尾、未使用变量/静态辅助函数。101项视觉/网页/协议/黑色样本及部署检查回归通过，机械臂边界和四轮脉冲换算通过，比例/左右开关的三组组合通过直达及绕行方向验证。

未烧录 STM32，未连接或重启 Jetson，未验证实车点位。标志位完整表见 docs/PREMERGE_FLAGS.md。
