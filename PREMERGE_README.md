# Premerge 维护说明

预合并代码已合入 `main`，当前工程目录为 `E:/Research/SWUST-Transport-2026`。

打开 `firmware/keil/SmartTransport.uvprojx`。比赛主流程、初始化、屏幕通信、发车、导航、机械臂抓放和放置调试集中在 main.c，以中文分区注释组织。标志位和参数实值集中在 robot_config.h；robot_parameters.c 仅有参数定义入口，驱动仍在 drivers 目录。

## 参数在哪里改

- `firmware/app/robot_config.h`：功能标志位。仅屏幕/实体按钮发车，已删除视觉 ready 自动发车路径。位置模式、曲线、比例测试和先见颜色先抓启用。
- `firmware/app/robot_config.h`：速度、PID、补偿、抓放高度/角度、地面与机械映射、启动姿态、舵机和放置调试数值。配置头集中声明、换算公式和参数实值，修改实值后重新编译。
- `firmware/drivers/motor/car_xy_scale.h`：横向 11.230、纵向 10.674 脉冲/mm。比例测试启用时直接使用，不再叠加轴倍率。
- 地图静态初始化和控制周期仍是编译期常量，保留在 robot_config.h；地图数据在 main.c 使用。

车上取料 35 mm、放料 25 mm；原料夹取 45 mm；地面抓放 128 mm、码垛 68 mm。保留本次同步时工作工程的实测数值。当前首次左补：发车点1为80 mm、发车点2为90 mm；暂存返回右补90 mm。

比例测试只取消原料区纵向补偿。左右补偿、暂存侧道路内移30 mm、N5转弯前少走25 mm、停车前20/左10 mm，以及原料区到粗加工最后纵向段少走30 mm仍有效。位置模式初始反馈不齐时报告 NAV POS NO FB，不切换成速度模式。

## 网页与视觉

保留放置 `/placement` 和阈值 `/threshold` 页面、屏幕 IMU 标定。Jetson 已保存的阈值/几何/放置 JSON 不被本轮覆盖。

放置网页默认值与固件一致。下载 `placement_parameters.c` 后，替换 robot_config.h 内 BEGIN_PLACEMENT_POSES 到 END_PLACEMENT_POSES 的整个段，再 Keil 编译烧录；不要拿旧 robot_config.h 覆盖声明头。

视觉服务使用已有模块化入口：SWUST2026.py 调度，vision_targets.py 处理定位，vision_protocol.py 解析串口。新增 &HH 待取颜色掩码，保留 j～o 单色请求。raw_color_first.py 内的 RAW_CENTER_FALLBACK_ENABLED=1、RAW_CENTER_FALLBACK_SECONDS=20.0 控制超时画面中心抓取；此结果不代表颜色已验证，仍检查坐标可达。

## 与当前主工程的行为同步

比赛动作链和实测参数沿用主工程。启动不重复查询视觉，直接使用路线确认阶段已确认的在线状态。保留放置/阈值网页和屏幕 IMU 标定；位移平移固定启用。

三圆识别同步主工程：同帧确认三圆并精拟合中间圆、阴影边缘过滤、以圆心稳定性确认而不再以视觉连线角度抖动阻塞、失败图片后台保存；暂存请求保存定位证据。移动扫码仍为960×540 ZBar，限量保存扫码窗口图片。JSON标定数据仍保留。

## 编译与验证

正式：`tools/build_firmware.ps1` → `firmware/build/SmartTransport.hex`。
放置标定：`tools/build_placement_calibration.ps1` → `firmware/build/PlacementCalibration.hex`；脚本最后恢复并编译正式版。放置标定上电不执行投影展开，不自动发车。

固件使用上述构建脚本；核心回归为 firmware/tests/test_physical_start.py、test_premerge_parameters.py、test_qr_route_join.py 和 test_screen_imu.py。模拟算法测试从 main.c 的分区生成临时头文件到 tmp，不再保存第二套算法实现。固件构建仍有既有驱动声明、未使用变量等警告；实车点位和动作效果需要烧录后验证。

未烧录 STM32，未连接或重启 Jetson，未验证实车点位。标志位完整表见 docs/PREMERGE_FLAGS.md。
