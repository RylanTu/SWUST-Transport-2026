# SWUST 智能搬运工程

## Keil 工程入口

打开 [firmware/keil/SmartTransport.uvprojx](firmware/keil/SmartTransport.uvprojx)，选择 **SmartTransport**，执行 **Rebuild all target files**。

- 芯片：STM32F407ZG。
- 编译器：ARM Compiler 5；本机实际编译使用 5.06 update 7（build 960），保留工程原有的 update 5 版本选择记录。
- 设备包：Keil.STM32F4xx_DFP 3.1.1。
- 主程序与标定参数：[firmware/app/main.c](firmware/app/main.c)。
- 编译输出：`firmware/build/SmartTransport.hex` 和 `SmartTransport.axf`，不纳入 Git。
- 源文件和头文件搜索路径均相对于 Keil 工程目录；移动整个仓库无需修改路径。

命令行全量编译（PowerShell，在仓库根目录运行）：

```powershell
./tools/build_firmware.ps1 -KeilPath D:/Keil5/UV4/UV4.exe
```

## 目录

| 目录 | 内容 |
| --- | --- |
| `firmware/app` | 主程序、中断与系统初始化源码 |
| `firmware/core` | 启动汇编与 Cortex-M4 核心文件 |
| `firmware/libraries/stm32f4_stdperiph` | STM32 标准外设库 |
| `firmware/system` | 系统、延时和串口基础支持 |
| `firmware/drivers` | 电机、板级外设、视觉串口、IMU、HMI 串口、LED、OLED |
| `firmware/keil` | Keil 工程、下载调试配置与 RTE 文件 |
| `firmware/build` | 本地编译产物 |
| `vision` | Python 视觉识别、采集、训练和部署脚本 |
| `hmi` | 串口屏工程、预览、生成脚本和测试 |
| `hardware/mechanical` | 机械模型及 STEP 装配文件 |
| `hardware/pcb` | PCB 工程及配套资料 |
| `docs/bom` | BOM 与材料清单 |
| `docs/design` | 方案说明及调试细节 |
| `docs/rules` | 比赛命题和规则资料 |
| `tools` | 编译及任务码 PDF 生成工具 |
| `output/pdf` | 生成的任务码 PDF |
| `archive` | 导入的重复工程、历史压缩包、旧日志及编辑器配置 |
| `tmp` | 本地临时工作文件，不纳入 Git |

## 整理验证（2026-09-13）

整理前后均通过本机 Keil 全量编译：**0 errors / 37 warnings**，没有新增警告。133 个固件 `.c/.h/.s` 文件的 SHA-256 均未改变，生成的 HEX 文件逐字节一致。程序大小一致：Code=48988，RO-data=2880，RW-data=360，ZI-data=2992。本次仅整理文件、工程引用和文档路径，没有进行硬件烧录。

原根目录 `USER` 副本保存在 [archive/imported_user](archive/imported_user)，它缺少独立构建所需的相邻依赖，且速度参数不同；日常开发使用上面的正式工程入口。

历史项目说明与功能记录见 [docs/project_history.md](docs/project_history.md)。
