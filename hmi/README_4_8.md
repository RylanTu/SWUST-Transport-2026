当前待官方验证的恢复版：`SmartTransport_4_8_THREE_PAGE_REPAIRED.HMI`。已使用下载目录里官方保存的三页模板，保留 main.HMI 工程头及 180° 设置；从未损坏的 IMU 备份恢复三页布局；复用模板原 page0 的大资源区，不增长容器、不覆盖字库；两份目录均更新校验。9 项离线检查通过，尚未确认官方编辑器打开、编译或实屏切页。

不要使用 `SmartTransport_4_8_THREE_PAGE_FIXED.HMI`。旧生成器修改工程资源清单后未更新工程头安全校验。当前 `IMU_COMPACT.HMI` 的 page0 资源目录还指向 Program.s 文本，页面头无效，可能导致 version mismatch；不能作为页面布局来源。恢复脚本从 `IMU.HMI` 读取有效布局，保留 COMPACT 中未变的精简字库作为一致性检查。

生成命令：`python -X utf8 hmi/build_three_page_panel.py --project-template "C:/Users/Rylan/Downloads/SmartTransport_4_8_THREE_PAGE_TEMPLATE.HMI"`。模板不能覆盖，只输出 REPAIRED 文件。打开恢复版后先编译并模拟验证切页，再下载 TFT。


需配套烧录 `firmware/build/SmartTransport_ThreePage.hex`（与当前 SmartTransport.hex 相同）。page0 为路线／发车／Jetson 重启／IMU 标定，page1 为四组大字任务码，page2 为任务统计。按钮直接执行原生 page 指令；必要文本设为全局作用域，主控使用 page0/page1/page2 前缀更新。返回路线页保留起点、障碍和路线确认，运行时仍锁住路线和标定按钮。

生成：先运行 `python -X utf8 hmi/build_48_task_panel.py`，再运行 `python -X utf8 hmi/build_three_page_panel.py`。验证：`python -X utf8 -m unittest hmi.test_three_page_panel -v`。已验证目录／页面校验、事件、路线保留与跨页文本访问，Keil 编译通过；尚未使用官方屏幕编辑器编译 TFT 或实屏测试。请打开 THREE_PAGE 工程编译下载，不再下载旧单页工程。Jetson 无需更新。

以下是旧单页版说明。

当前使用 `SmartTransport_4_8_IMU_COMPACT.HMI`：包含 IMU 标定、无独立 else 的事件修复及精简字库，任务码 128 像素大字不变。以下为早期版本布局说明。

# 4.8 英寸任务码与导航屏幕

编辑工程：`SmartTransport_4_8_TASK_ROUTE_LAYOUT.HMI`。地图上的起点 1/2 用蓝色标记，QR 竖排，地图上沿从 55 像素上移到 28 像素并增加纵向高度；任务码页的路线按钮位于左下角。保留全局变量修复：14 个全局变量写入 `Program.s`，隐藏回调位置分开，任务与统计视图共用一个背景。它从用户提供的空白 `4.8.HMI` 生成；输入文件未被改动。屏幕为 480×272，原有 21 点障碍选择、起点 1/2、确认路线、发车仍用主控 V4 校验协议。原颜色/机械标定页面已去除。

使用流程：上电后在“路线”页选起点及障碍，按“确认路线”；显示路线就绪后按“发车”或实体启动键。二维码识别成功时屏幕自动切到“任务”页，四组任务码用屏幕自带 128 像素字库同时显示。点击角落“路线”“统计”可切页。回到所选启停区后自动切到“统计”页，显示全部任务码、抓取计数和放置计数。“重启”只在待发车路线页可用，需连续点击两次确认；运行中主控拒收重启帧。

配套固件是 `firmware/keil/SmartTransport.uvprojx`，`AUTO_START_ZONE2_WHEN_VISION_READY=0`，所以本版须确认屏幕路线才发车。`firmware/build/SmartTransport.hex` 已由 Keil 编译，但需要实机烧录。Jetson 仍用已有的 `vision/SWUST2026.py`，接到主控 `!` 指令后执行整机重启。

统计的定义：抓取计数为程序完成原料区及粗加工区取料动作的次数；放置计数为程序完成粗加工平放、暂存平放和暂存码垛动作的次数。它们是**流程计数**，当前没有夹爪载荷或放置视觉复核，因此不能称为传感器确认的“正确次数”。需要证明实际正确次数时，必须增加抓取/放置成功检测并仅在检测通过后递增计数。

128 像素是屏幕的字模高度，是否达到规则的 **12 mm 实际字高** 应在下载屏幕后用尺量屏幕上数字的发光笔画高度；同时检查装车后在上部醒目、常亮、无遮挡。离线预览不能替代这一项实测。

生成：`python -X utf8 hmi/build_48_task_panel.py`。离线验证：`python -X utf8 -m unittest hmi.test_48_task_panel -v`。`.route.preview.png`、`.task.preview.png`、`.result.preview.png` 是三页预览。工程已通过解析、资源目录校验、事件包与视图切换测试；**尚未使用官方 USART HMI 编辑器编译 `.TFT` 或在新屏实测**。在官方编辑器打开 `.HMI`，确认型号、480×272 分辨率及三个字库，然后编译 `.TFT` 并下载；此后烧录配套 STM32 固件。

主控刷新修正：相同的路线 ACK 心跳不再重复触发 b25 全图重画；路线、状态或路径变化仍刷新，收到屏幕新请求仍强制回复，发车状态 3 仍周期重发握手。此项只需重新烧录 STM32，无需重新下载 HMI。

切页优化：SmartTransport_4_8_IMU_COMPACT.HMI 按来源视图仅隐藏退出控件、显示新增控件，共用 t30 背景保留；同页重复切换不重画。任务／统计切换为 18 次显隐操作。已通过 7 项离线事件／字库测试，尚需官方编辑器编译和实屏确认。主控屏幕串口仍保持 9600，避免只更新一端造成不匹配。

## 点击闪动修复（2026-10-08）

使用 `SmartTransport_4_8_THREE_PAGE_NO_FLICKER.HMI`。主控路线 ACK 不再强制执行 `page 0`，同一 ACK 心跳不重复触发地图回调；发车冻结握手仍正常重发。地图按钮直接比较并更新最终颜色，避免先复位为灰色再染色，重复重画时不更新相同颜色。8 项屏幕结构／事件测试通过。保留官方模板的工程头及字库，未在官方编辑器编译 TFT、未实屏验证；需在 USART HMI 编辑器编译下载此文件，并烧录配套 STM32 固件。Jetson 无需更新。
