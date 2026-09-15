# 外接屏幕视觉逐步测试

在 Jetson 的 HDMI/DP 外接显示器桌面上打开终端。这个程序是独立测试台，不需要 STM32 发送指令，也不会打开串口。先停止占用摄像头的 `SWUST2026.py` 或自启视觉服务。

```bash
cd /实际项目路径/vision
python3 visual_debug.py --camera /dev/video_xia0
```

电脑 USB 摄像头可用 `--camera 0 --other-camera 1`。需要现有 OpenCV 的 GUI 支持及 NumPy；条码、OCR 和 3D 的额外依赖同 [RECOGNITION.md](RECOGNITION.md)。不要用 headless OpenCV 替换 Jetson 原有定制版本。仅 SSH 无桌面的终端不能直接显示窗口。

Linux 上 USB 摄像头默认使用 GStreamer 的 v4l2src 解码转换管线，可选直接 V4L2；CSI Bayer 摄像头使用 `nvarguscamerasrc` / Argus ISP 管线。不能把 CSI 原始图像节点直接当作 USB 彩色摄像头。CSI 需要相应传感器驱动及 Argus 支持；不适用于所有 CSI/YUV 摄像头。读取方式参考 [NVIDIA L4T 摄像头接口说明](https://docs.nvidia.com/jetson/archives/l4t-archived/l4t-3276/Tegra%20Linux%20Driver%20Package%20Development%20Guide/jetson_xavier_camera_soft_archi.html)。

### USB 扫码 + CSI 放置识别

更新 Jetson 上的脚本后，先单独测试 CSI（不使用 `/dev/videoN` 编号）：

```bash
python3 visual_debug.py --camera-type csi --csi-sensor-id 0 --mode station_coarse
```

双路启动，假设 USB 实际图像节点是 `/dev/video1`：

```bash
python3 visual_debug.py --camera /dev/video1 --camera-type usb --other-camera-type csi --csi-sensor-id 0 --mode task
```

`C` 在 USB 和 CSI 间切换；进入 CSI 后用 `N/P` 选择放置识别项目，按 `Enter` 测试。摄像头切换不会自动切换识别模式。默认一次只打开当前摄像头。USB 节点需要用 `v4l2-ctl --list-devices` 确认，不能仅凭 video0/video1 编号判断。若没有该工具，安装 `sudo apt install v4l-utils`。

单独精定标：`python3 visual_debug.py --camera-type csi --mode station_fine --size 1920 1080`。默认 CSI sensor-id=0，另一个 CSI 接口可试 `--csi-sensor-id 1`；该编号不是 `/dev/video1`。需要纠正方向可用 `--flip-method 2`（旋转180度）。`--fps` 默认30，实际需传感器支持，管线由传感器协商输入尺寸并转换到 `--size` 输出尺寸。标定坐标只有在画面视野、方向和安装位置匹配时才有效。

可用 `gst-inspect-1.0 nvarguscamerasrc` 检查 Argus 插件；USB 可用 `v4l2-ctl -d /dev/video1 --list-formats-ext` 查看格式，`fuser -v /dev/video0 /dev/video1` 检查占用进程。仅凭节点编号无法判断摄像头类型。

窗口可拖到外接屏幕，按 `F` 全屏；扩展桌面可指定坐标，例如 `--window-pos 1920 0 --fullscreen`，坐标按实际桌面排列填写。窗口使用 OpenCV [HighGUI](https://docs.opencv.org/4.10.0/d7/dfc/group__highgui.html)。

Nano 旧版 GTK/OpenCV 不使用 `WND_PROP_VISIBLE` 判断退出，避免不支持该属性时窗口闪退。退出请让窗口获得焦点并按 Q/Esc。若仍闪退，在桌面终端运行 `python3 -X faulthandler visual_debug.py --camera /dev/video0 --camera-type usb --mode preview`，结束后立即执行 `echo $?`，保留完整错误和退出码。优先使用桌面登录用户运行；仅为串口/摄像头权限使用 sudo 可能改变 GUI 的显示认证环境。

## 按步骤测试

USB 读取更新：Linux 默认使用 `v4l2src ! decodebin ! videoconvert ! BGR ! appsink` 管线，协商摄像头原生格式，不强制设置分辨率、帧率和单帧 V4L2 缓冲。默认 USB 管线不应用 `--size/--fps`，以屏幕显示的实际分辨率为准。需要原直接 V4L2 方式时加 `--usb-backend v4l2`，该方式仍设置 `--size`。CSI 管线不变。先关闭其他占用同一个摄像头的预览程序，再启动测试。

1. 启动进入 `0 preview`，先检查左上实时画面的方向、分辨率、曝光和帧率。
2. 在左上画面用鼠标拖框选择 ROI；`R` 恢复全图。也可启动时指定 `--roi 160 120 200 200`。框选坐标自动换算回原始图像像素。
3. 按数字键选模式；`N/P` 切换下一项/上一项。按 `Enter` 开始一次稳定识别，默认持续等待直到连续 3 个采样画面一致；站点圆心要求 5 个。不是把同一张静态图片重复计数。圆心允许小于 5 像素的抖动。`--timeout 12` 可恢复12秒测试限制；默认 `--timeout 0` 不限制等待时间。`X` 取消，`Q/Esc` 退出。
4. 查看右上采样 ROI / 标注、左下灰度图和右下处理掩膜。下方显示结果、稳定计数、PASS/FAIL 和 19 字节串口帧预览。左上始终是实时画面，其余三个面板保留最近测试帧，便于直接检查。
5. 按 `S` 保存最近测试原图和 JSON 到 `vision/recognition_runs/visual_debug/`，完整识别文字保存在 JSON。结果过长会显示失败，不截断为成功帧。保存路径显示在终端。
6. 按 `N` 继续下一项；`A` 开始/停止重复测试，每次完成后保留结果 1 秒。`X` 取消并清空结果；切模式、ROI、摄像头或颜色时也清空结果，丢弃之前尚未完成的后台识别。

| 模式 | 测试对象与说明 |
|---|---|
| 0 | 实时摄像头与 ROI 预览 |
| 1 | 比赛任务二维码，例如 `156+123+516+231`，校验任务约束，预览 Q 帧 |
| 2 | 通用二维码，K 帧 |
| 3 | 一维条码，B 帧；缺 ZBar 显示错误 |
| 4 | 单个深色平面图形、浅背景，G 帧 |
| 5 | 单行印刷数字，D 帧 |
| 6 | 单行字符，T 帧；可配置 `--language eng+chi_sim` |
| 7 | ROI 六色分类，C 帧；`H` 循环选择要检查的颜色掩膜，分类本身仍比较全部六色 |
| 8 | 立体物料，O 帧；用 `--model-config material_model/config.json`，没有模型明确失败 |
| 9 | 指定颜色物料中心，P 帧；`H` 选择目标颜色，ROI 内只有一个足够大的色块才输出全图坐标 |
| 10 | 站点同心圆粗定标，P 帧，必须全图 640×480 |
| 11 | 站点同心圆精定标，P 帧，必须全图 1920×1080 |

颜色：红1、黄2、蓝3、绿4、黑5、浅蓝6。`C` 在两路摄像头间切换，默认第二路 `/dev/video_shang0`；`Q/Esc` 退出。数字键用于选择 0–9，10、11 用 N/P 进入。

站点测试示例：

```bash
python3 visual_debug.py --camera /dev/video_shang0 --mode station_coarse --size 640 480
python3 visual_debug.py --camera /dev/video_shang0 --mode station_fine --size 1920 1080
```

按 `Enter` 执行。程序检查摄像头实际返回的分辨率，不支持指定尺寸时明确失败。标注中绿色是检测圆、红色是所选中心、紫色是标定中心；JSON 的 `offset` 是相对标定中心的像素误差。

## 中间图与验证范围

条码测试按 `V` 打开放大的实时 ROI 窗口。先在左上拖框，保留条码完整线条及左右空白，再按 Enter。条码面板显示灰度放大图，不显示 Otsu 二值图；识别器尝试原灰度、放大和旋转图，不用形态学操作改变线宽。

二维码、条码、OCR、图形、六色与 3D 复用 `recognition.py`。图形使用显示的 Otsu 反向二值图；颜色掩膜直接使用同一套 HSV 阈值。二维码/条码的解码器自行预处理，OCR 内部会把灰度图放大两倍，3D 使用模型配置的预处理，这些模式的 Otsu 图仅辅助观察，不是其实际识别输入。站点圆检测使用模糊灰度图，Canny 图仅辅助观察。

模式9是独立的单色连通轮廓中心测试，不是旧程序的转盘分配、叠料判定或三位置抓取流程。站点检测参数和标定中心沿用主程序，稳定性采用相对首个中心的 5 像素范围。这些测试不会执行机械臂、底盘动作，也不会发送串口数据；串口帧用于核对协议。

识别放在单个后台线程，OCR 不阻塞窗口刷新。摄像头驱动本身的阻塞读取仍取决于驱动，需要在 Jetson 实测。本地合成画面检查可运行 `python3 test_visual_debug.py`，不代表硬件帧率、真实 OCR 或 3D 模型精度验证。
