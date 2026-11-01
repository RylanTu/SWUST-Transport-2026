# 预合并版

使用和维护说明请先阅读 [PREMERGE_README.md](PREMERGE_README.md)。

核心代码阅读顺序、中文注释约定与本次检查结果见 [代码维护说明](docs/CODE_READABILITY_REVIEW_20261101.txt)。

# SWUST 智能搬运校赛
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

历史项目说明与功能记录见 [docs/project_history.md](docs/project_history.md)。
