# Jetson标定网页：离线准备与现场部署

网页运行在Jetson上，无需互联网、Flask或前端构建。电脑或手机与Jetson处于可互通的局域网即可访问。依赖Jetson现有Python3.6以上、OpenCV、NumPy和pyserial，以及systemd。当前仅完成本地代码与测试，离线期间没有启动或验证现场网页。

## 上传文件

在工程根目录的PowerShell中执行下面命令。当前离线时不执行；恢复连接后再上传。目标目录沿用已有工程目录，recognition.py和客户端会更新，现有颜色标定JSON和网页参数JSON不覆盖。

```powershell
scp vision/calibration_web.py vision/calibration_web.html vision/calibration_ui.js vision/calibration_workflow.py vision/height_grasp.py vision/plane_calibration.py vision/navigation_ui.js vision/navigation_calibration.py vision/recognition.py vision/mechanical_calibration_client.py vision/start_calibration_web.sh vision/stop_calibration_web.sh rylantu@10.198.6.168:/home/rylantu/vision/
scp output/pdf/fiducial_calibration_kit.pdf rylantu@10.198.6.168:/home/rylantu/vision/calibration_kit.pdf
ssh rylantu@10.198.6.168
```

若IP变化，使用Jetson实际地址替换。不要只复制HTML：图像与机械按钮需要Python后端。

## 启动和停止

在Jetson终端执行：

```bash
cd /home/rylantu/vision
sudo bash start_calibration_web.sh
sudo systemctl status swust-calibration-web --no-pager
```

浏览器打开 `http://10.198.6.168:8888`，首页是一屏精细试夹标定；基础镜头、平面、机械参数页面在 `/advanced`。小数点动需主控回报 `RAW GRAB V7`，旧 V6 只支持整数动作。启动脚本创建临时systemd服务，退出SSH后仍运行，重启Jetson后需要再次手动启动；不会设置开机自启，也不会自动打开相机或驱动机械。默认串口是 `/dev/ttyUSB0`。自定义端口与串口：`sudo bash start_calibration_web.sh 8889 /dev/ttyUSB1`，更换参数前先停止已有服务。

```bash
sudo journalctl -u swust-calibration-web -n 50 --no-pager
sudo bash stop_calibration_web.sh
```

停止会取消尚未发送的动作步骤，等待当前已发送步骤的应答，再释放资源。网页的“取消后续步骤”也是这个含义，不是机械实时急停。

脚本或程序文件若被编辑器转换成Windows CRLF，先在Jetson执行 `sed -i 's/\r$//' start_calibration_web.sh stop_calibration_web.sh`。

## 跑图后使用

1. 按[原料区抓取调试说明](RAW_GRAB_DEBUG.md)烧录 `RawGraspDebug.hex`。跑图前启动正式视觉：`sudo systemctl restart swust-vision`。
2. 保留正常跑图和扫码。主控到原料区自动对齐后显示 `RAW GRAB DEBUG`，正式视觉会释放相机和串口。此时网页查询固件应得到 `RAW GRAB V2`。
3. 点击“启动画面”，查看圆心、目标中线和误差。点击画面可选择目标U/V，填入参数后再保存。当前U默认365，V默认165，V仍待实测标定。
4. 现场确认机构实际姿态，再填“采用当前坐标”。刚正常进入上述调试入口，名义前推应为40mm、升降0；若之前已经点动、掉线、复位或烧录，必须按实际状态重新确认。这个按钮只登记软件坐标，不执行回零。DONE同样是主控应答，不是位置传感器反馈。
5. 用1至5mm前推按钮测真实位移，再定位和逐级下降。名义120mm来自“推出40mm时距轮边70mm、暂按1:1推算目标150mm”，仍需实测。网页禁止已知低位平推，超时会停止后续步骤并把位置标为待确认。
6. 下次重新跑图前停止网页预览或停止网页服务，再 `sudo systemctl restart swust-vision` 恢复正式视觉。

若固件返回 `CAL PUSH V4`，它仍是独立标定固件：支持相对前推和0至50mm升降，网页的绝对前推目标需要RAW GRAB固件。“转到夹取准备位”在CAL PUSH固件上发送完整P准备动作；在RAW GRAB固件上依次开爪、升回0、回到准备推出量，并以每步不超过5度转到保存的实际准备角。执行前必须在网页确认推出、升降和旋转坐标。正式视觉尚未暂停时，网页拒绝占用其串口，不会自动停掉正式服务。

## 网页内完成全部采样

页面下方“一站式视觉与机械标定”可直接下载打印套件，采集棋盘格、计算内参、冻结图像并点击记录15个平面点、拟合与独立验证、录入轮边实测距离拟合前推比例、计算目标坐标和前推量。无需填写CSV或运行命令行拟合。

板轴应沿车身左右和前推方向摆正，填写P01相对夹持中线的左右偏移及沿前推方向的轮边距离。平面点和机械点改变后对应映射作废；切换去畸变或重新标定镜头也会作废平面映射。几何参数保存到程序旁的 `calibration_workflow.json`；机械软件位置依然不持久化。

棋盘格样本仅保存当前进程内的角点，不保存照片，重启需重新采集；完成计算的内参持久化。至少15个不同姿态样本，重投影RMS不超过1px。平面最大独立验证误差和机械最大独立验证误差均要求不超过3mm，这不替代实际抓取验证。

目标计算不驱动机构。目标在平面采样覆盖区域内时可计算毫米坐标；只有前推量位于机械拟合点实测区间、且左右偏差≤3mm时网页允许填入机构区目标，再由操作者核对执行。当前不提供自动底盘移动、自动抓取或主控在线写参。网页去畸变没有接入正式识别，因此校正画面的映射暂时只可在网页内使用。

## 导航点标定

网页“导航移动与每个节点标定”提供9个道路节点、3条X和3条Y中心线、两套起点坐标、各节点世界轴停车补偿、站点转角及靠站距离、道路和点动速度。节点编号与障碍掩码不变；道路中心线按整列/整行修改，停车偏差用每节点独立补偿，不能把道路坐标改成任意斜线。世界轴方向沿当前场地图定义，和抓取板面轴不必相同。

保存到Jetson的 `navigation_calibration.json`；导出 `navigation_config.h` 替换 `firmware/app/navigation_config.h`，编译烧录后生效。文件下载包含所有节点配置；导航参数不在抓取配置头文件内。

现场逐点移动测试需要专用固件：在工程根目录执行 `powershell -ExecutionPolicy Bypass -File tools/build_navigation_calibration.ps1`，烧录 `firmware/build/NavigationCalibration.hex`。此构建只跑图、不扫码和抓取，每个经过的道路节点都停车，不合并连续道路段，跳过站点转角与靠站动作。源码原模式在构建结束后恢复；SmartTransport.hex/axf也变为这次标定构建，不能误作抓取版烧录。

启动选路前 `sudo systemctl restart swust-vision`；主控按正常地图选路和发车，第一次到点显示 `NAV CAL N编号`，通知视觉暂停并释放资源。新版网页“查询当前导航点”应返回NAV POINT V2及编号、补偿。以1mm开始确认世界X/Y方向，再小步对准场地标线；每步≤10mm，每轴相对道路中心的总补偿≤100mm。点击“记录当前点补偿”存入网页导航配置，再显式点击“继续当前路线的下一点”。离点先撤回补偿，再沿已确认道路运行；重复经过同一点只重载固件原补偿，不会实时加载网页新保存值，最终导出烧录才生效。

本流程从两套起点入口N3/N9开始。扫码道路点N6、原料N2、粗加工N8、暂存N4。新版NAV POINT V2支持网页指定N1至N9：先查询当前点，选目标及停车方式，再确认前往。逐点模式走到路径第一个后续节点就停，用“继续当前路线”推进；只在目标停车模式走完整条规划路径，到达后等待。规划使用主控本次发车确认的障碍配置、Floyd结果及道路坐标，不使用网页尚未烧录的坐标。目标不可达返回UNREACHABLE，不移动也不改原队列；目标就是当前点返回AT TARGET，不移动但替换旧队列。指定目标替换原标定路线，到目标后“继续”返回NO ROUTE，需选择新目标，不自动回到旧比赛路线。

主控ACCEPTED表示接受移动，不表示已经到达；网页清除当前位置确认，等主控再次显示NAV CAL N编号后查询，才可点动或发新目标。当前节点与上次确认不一致时，本次拒绝移动，要求重新查询。行驶期间无需频繁查询；长途查询可能超时，不会触发重试移动。旧NAV POINT V1仍可查询、点动和继续原流程，指定目标必须更新到V2。

车身实物位置仍要看地面标线或尺子，网页坐标和DONE不是定位传感器反馈。已确认的移动会执行到相应停车点；网页掉线不会自动取消已接受的路线，停点后等待，不自动继续、不重试动作。重新连接先查询主控当前位置，人工搬动、复位或运动失步后不能继续假定原节点坐标准确。恢复抓取流程时重新构建并烧录RawGraspDebug.hex，重新启动正式视觉。

导航JSON可作为整体备份，在停止网页后放回程序旁同名文件恢复配置。

## 抓取参数应用

“保存参数”保存Jetson上的 `raw_calibration_settings.json`，立即更新网页中线与误差显示。网页“下降并夹取”也使用保存的下降高度。机械坐标不会持久化，重启后需要重新确认。

STM32自动对齐、中线、运动比例与机械限位等配置需要下载网页的 `raw_grab_config.h`，替换工程 `firmware/app/raw_grab_config.h`，再在工程根目录执行：

```powershell
powershell -ExecutionPolicy Bypass -File tools/build_raw_grab_debug.ps1
```

随后烧录 `firmware/build/RawGraspDebug.hex`。网页保存不代表主控参数已经更新；网页没有直接烧录STM32的功能。参数JSON下载用于备份，保留为Jetson网页程序旁的 `raw_calibration_settings.json` 可恢复网页参数。
# 对齐失败恢复（RAW GRAB V3）

新版原料抓取调试固件在 `RAW ALIGN RANGE` 等失败状态下仍响应查询。网页每次操作先查询版本和A对齐状态；失败时阻止机构移动。现场确认机构已经停车、采用真实推出/升降的软件坐标后，勾选确认并点击进入手动标定，只发送I解锁，不移动或重做准备位。状态 `CAL MANUAL` 表示手动标定，不能视作自动对齐成功。

主控必须烧录新 `RawGraspDebug.hex` 才能使用该功能。旧固件已经卡在失败死循环时，网页更新和人工采用坐标都无法使它响应串口。
