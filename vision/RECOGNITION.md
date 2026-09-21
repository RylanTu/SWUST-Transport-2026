# 识别功能与存档

2026-09-17：正式 USB 扫码与 CSI 采集均固定为 1920×1080。USB 使用 MJPG/GStreamer 解码为 BGR；CSI 使用 Argus 的 1920×1080输入/输出，避免先把16:9压成4:3。扫码直接解码高分辨率原图；物料定位和粗站点定位仍使用现有640×480处理坐标，先从高分辨率图中央裁出4:3视野、再等比例缩小，串口位置坐标保持兼容。精站点定位使用1920×1080原图。裁切改变了物料/粗定位的水平视野，物块ROI、半径和机械对准参数必须重新实测；这不是镜头畸变校正，真实内参标定仍未完成。

比赛任务扫码先尝试ZBar，首个格式有效任务码立即进入回复路径，OpenCV作为后备。通用扫码仍拒绝多个不同结果。任务Q帧在摄像头释放前发送，避免驱动关闭等待推迟主控；日志`QR_REPLY`记录指令处理到写出Q帧的时间和原图尺寸。存档在回复之后，已回复的任务不会因相机释放异常再发送相反的E帧。

主控另修正二维码区离站的重复0°对正：原来离站和导航各调用一次固定两段2秒PID，目标已经为0°也会静止等待约8秒。仅当二维码工位朝向、视觉平移及退站距离均为0时跳过这两次对正，平移PID继续保持0°；其他工位或有修正量时仍执行原对正流程。必须烧录新版STM32固件才会消除这段主控等待，更新Jetson单独无法消除它。

屏幕颜色标定已接入正式单文件服务，支持独立物料/色环参数组、采样、试识别和保存重载；需要配套更新STM32及COLORCAL屏幕工程。详见 [颜色标定说明](COLOR_CALIBRATION.md)。

修改前版本：Git 标签 `archive/before-multimodal-vision-20260911`，已上传 GitHub。新功能不自动改变当前底盘运动模式。

## 功能和串口

当前正式脚本直接使用设备路径：USB 扫码摄像头 `/dev/video1`，物料与放置识别摄像头 `/dev/video0`，不需要 `video_xia0/video_shang0` 别名。`SWUST_RECOGNITION_CAMERA` 如已设置，仍会覆盖通用识别/任务扫码的默认路径。

Jetson 运行 `SWUST2026.py`。STM32 每次发送一个大写 ASCII 命令，等待回复后再发送下一个。

| 命令/成功回复类型 | 功能 | 输出 |
|---|---|---|
| K | 通用二维码 | UTF-8 内容 |
| B | 一维条码，ZBar 支持的 Code128/EAN 等 | 解码内容 |
| G | 单个深色平面图形，浅色背景 | TRIANGLE/SQUARE/RECTANGLE/CIRCLE 等 |
| D | 单行印刷数字 | 数字字符串，保留前导零 |
| T | 单行印刷字符 | 英文、数字、常用中文；需要相应 OCR 字库 |
| C | 单个物料 ROI 六色分类 | 红1、黄2、蓝3、绿4、黑5、浅蓝6 |
| O | 立体物料图像分类 | 模型标签，如 CYLINDER/FRUSTUM/TRI_PRISM/CUBE/SPHERE/UNKNOWN |

帧格式仍为 `FF TYPE DATA[15] XOR FE`，UTF-8 按字节计算长度，短数据补零。超过15字节返回 `E / RESULT TOO LONG`，完整内容保存在本地 JSON；不静默截断。错误返回 E 类型。原命令 `1` 用于15字符比赛任务码，每帧先尝试 QR，再尝试条形码，采用第一个通过任务规则校验的结果，回复 Q，并校验颜色不重复、两批颜色集合相同、位置为123排列。

比赛任务码（命令1，QR 或条形码）首帧通过格式及任务规则校验就立即回复 Q，不再等待连续3帧；先发送任务码再保存原图及 JSON，存档失败只打印日志，不撤销已发送任务。主控收到有效任务并解析成功后直接前往原料区，无额外扫码停车延时。本次即时回复修改只需更新 Jetson 的 SWUST2026.py。条形码（B）首帧解码有效就立即回传，不等待多帧一致；通用识别 K/G/D/T/C/O 仍要求连续3帧一致，其中数字 OCR（D）和文字 OCR（T）保留一致性确认。未检测到有效结果时继续采样，不因12秒到期而失败。OCR 单次最多3秒；缺依赖、字库、模型或摄像头故障仍明确返回错误。STM32 对命令1及 K/B/G/D/T/C/O 配套持续等待，健康查询与站点定标保留原超时；旧版主控的持续等待行为仍需更新固件。多种不同码同时出现时不任意选择，请缩小 ROI。

条码识别保留原始灰度线条，并尝试最大2倍放大及旋转90度的图像，不做腐蚀、模糊或硬二值化。放大不能恢复拍摄时已丢失的细节，仍需清晰对焦并保留条码两侧空白。识别实现与独立测试库同步，实际条码需在 USB 摄像头上验证。

识别结果及完整原图保存到脚本目录 `recognition_runs/`，文件名含时间及随机ID，避免覆盖。失败不输出虚假的识别值。历史存档和采集数据默认不进入 Git。

## 依赖与运行

外接显示器实时画面、ROI 与逐项测试：运行 `python3 visual_debug.py`，具体操作见 [VISUAL_DEBUG.md](VISUAL_DEBUG.md)。

正式部署只需复制 `SWUST2026.py` 到 `/home/rylantu/vision/`。识别实现已合并进主脚本，预览模块及窗口调用已移除，不需要 `recognition.py`、`camera_preview.py` 或外接屏幕。系统仍需安装下述第三方库及 OCR/条码系统依赖；立体识别仍需额外部署已训练模型。独立测试程序继续使用 `recognition.py`，不属于正式部署文件。

```bash
cd /home/rylantu/vision
sudo env -u SWUST_RECOGNITION_CAMERA python3 SWUST2026.py
```

Jetson 优先保留现有系统 OpenCV，不要盲目用 pip 覆盖其定制版本。需 Python 3、OpenCV 4、NumPy、pyserial、pyzbar、pytesseract。Ubuntu 系统库安装示例：

```bash
sudo apt install libzbar0 tesseract-ocr tesseract-ocr-eng tesseract-ocr-chi-sim
python3 -m pip install pyserial pyzbar pytesseract
```

离线检查（不会打开串口）：

```bash
python3 recognition.py --mode qr --image example.png
python3 recognition.py --mode digits --image digits.png
python3 recognition.py --mode text --image label.png --language eng+chi_sim
python3 recognition.py --mode shape --image triangle.png
python3 recognition.py --mode color --image material.png --roi 160 120 200 200
```

实时检查：将 `--image ...` 换成 `--camera /dev/video_xia0`，按实际设备路径配置。颜色 ROI 应主要覆盖物料；大面积黑色背景会干扰黑色分类。平面轮廓检测不用于区分立体形状。

主服务可用环境变量：`SWUST_RECOGNITION_CAMERA`、`SWUST_RECOGNITION_ROI`（x,y,w,h）、`SWUST_OCR_LANGUAGE`、`SWUST_3D_MODEL_CONFIG`、`SWUST_RECOGNITION_ARCHIVE`。使用 systemd 自启时在服务环境里设置，交互 shell 的变量不会自动传入服务。

STM32 的 `firmware/app/main.c` 中 `VISION_RECOGNITION_TEST` 默认0。改成 `'K'` 等上述字符并编译，会在启动后执行一次静止识别，显示结果并停留，不进入道路流程。上电舵机 PWM 初始化仍按原程序执行。测试完成恢复0。常规模式目前仍 `BASIC_MOTION_ONLY=1`，不会自动依次执行七种识别；恢复完整任务模式后原扫码步骤使用新的稳定识别器。

## 立体物料采集与训练

目前没有实物样本及已训练权重，O 命令会明确返回 `3D MODEL NEEDED`。这是模型接口和工具链，尚未获得立体识别能力验证。单张俯视轮廓不能可靠区分球体、圆柱和圆台；采集与实际识别应使用相同的斜视角，使侧面特征可见，必要时改摄像头安装位。工具不自动移动机械臂来拍摄。

每种类别跨颜色、尺寸、光照和姿态采集，避免模型把颜色或背景当类别。至少包括 UNKNOWN 类（空背景、手、非目标物），相同类别不能只拍一种颜色。训练/验证/测试分别独立拍摄，不能把相邻视频帧随机分到三个集合。

```bash
python3 collect_material.py --label CYLINDER --split train --roi 160 120 200 200 --count 100
python3 collect_material.py --label CYLINDER --split val --roi 160 120 200 200 --count 30
python3 collect_material.py --label CYLINDER --split test --roi 160 120 200 200 --count 30
```

对 FRUSTUM、TRI_PRISM、CUBE、SPHERE、UNKNOWN 等实际需要类别重复。每次采集前布置场景并在采集间隔调整姿态，避免触碰正在运行的小车。

在开发电脑安装 `torch torchvision onnx opencv-python numpy`，使用支持 `torch.onnx.export(..., dynamo=False)` 的 PyTorch；训练不要求在 Jetson 上执行：

```bash
python3 train_material.py --data material_dataset --output material_model --epochs 40
python3 recognition.py --mode object3d --image test.png --model-config material_model/config.json
```

训练器导出 material.onnx、config.json、weights.pt、metrics.json；用验证集选最优轮次，再报告独立测试集混淆矩阵，并对导出模型执行 OpenCV/PyTorch 数值一致性检查。初始置信度阈值0.85、前两类差值0.2，不满足则等待/拒识。小型 CNN 从零训练仅为基线，不保证达到比赛精度；应看各类误判、未知类拒识、Jetson 延迟，再决定补样本或更换模型。

部署时复制 model.onnx（本工具生成名为 material.onnx）与 config.json，并让环境变量指向配置文件；标签顺序与归一化参数必须和训练一致。当前没有自动把立体分类结果映射成抓取动作，抓取位姿须按各物料实测后接入。

## 验证范围

`python3 test_recognition.py` 覆盖实际合成二维码/条码解码、图形轮廓、六色、稳定判定、协议长度与归档；OCR 使用模拟引擎输出测试置信度过滤，3D 使用模拟网络测试接口。后两项不代表真实 OCR 字库或物料模型精度。硬件识别、摄像头曝光、抓取动作和训练耗时均需实测。

实现参考：[Tesseract 命令与 TSV](https://tesseract-ocr.github.io/tessdoc/Command-Line-Usage.html)、[OpenCV DNN](https://docs.opencv.org/4.7.0/d6/d0f/group__dnn.html)。
