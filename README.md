# SWUST 工创赛智能搬运项目

当前仓库保留最新固件、视觉、控制工具、机械结构和项目文档。历史工程及实验输出已移到项目外的本地归档，见 [清理记录](docs/LOCAL_ARCHIVE_20261117.md)。

| 目录 | 内容 |
|---|---|
| firmware | STM32 固件、Keil 工程、驱动与主机测试 |
| vision | Jetson 抓取视觉、电脑扫码/三圆算法及测试样本 |
| tools | 正式面板、部署、相机接线检查、标定与维护工具 |
| hardware | 机械 CAD、打印结构及 PCB 资料 |
| hmi | 串口屏工程与相关生成工具 |
| docs | 设计、规则、BOM、调试和维护文档 |
| output/two-camera-calibration-20261029 | 当前标定与运行配置；旧目录名因入口兼容保留 |
| output/pdf | 任务码等 PDF 文档 |
| tmp | 本机环境与凭据，不上传 Git |

## 运行入口

- 正式面板：`tools/motion_vision_ui.py`。
- 最新源码部署：`tools/deploy_jetson_quick.ps1`。抓取由 Jetson 计算，扫码和三圆由电脑服务处理。
- 相机接线界面：`tools/camera_wiring_check.py`。
- 快速诊断：`tools/quick_jetson_camera_check.py --preview`。
- 固件：`firmware/keil/SmartTransport.uvprojx`，用户自行在 Keil 编译烧录。

桌面固定版本恢复包独立保留，不属于当前源码仓库。电脑后台为登录自启动；正式 Jetson 部署入口会启用正式视觉自启动，不启动标定自启动、不发送发车指令。

## 本机依赖与连接配置

现有电脑入口使用 `tmp/vision-env/Scripts/python.exe`，请勿删除该环境。Jetson/电脑地址见 `tools/motion_vision_ui.py`。新电脑还需安装项目依赖并恢复实机标定，不能用测试配置直接替代。

`tools/start_dual_camera_calibration.ps1` 是本机私有连接配置，不再提交；提供不含密码的 `.example.ps1`。当前已安装入口继续读取本机配置。不要将密码、令牌、采集日志或运行目录上传。

## 验证说明

本次整理不修改运动路线或重新标定。测试和实车验证不是同一件事，具体修改的验收记录见 docs；在线服务与硬件状态需另行检查。

## 整理与机械检查

机械文件清单和 STL 检查见 [机械检查报告](docs/MECHANICAL_REVIEW.md)，历史内容迁移见 [本地归档记录](docs/LOCAL_ARCHIVE_20261117.md)。大型 STEP 以同目录 ZIP 无损保存，使用前解压；本机保留原始 STEP。摘要见 docs/mechanical-step-archives.json。

桌面工创赛文件已归入工创赛文件夹，下分当前版本、相机检查、历史版本、比赛资料。旧目录隐藏兼容链接用于保留固定版脚本路径。0728、0749、1931 移动后均通过本地发布摘要检查；未因此切换运行服务。
