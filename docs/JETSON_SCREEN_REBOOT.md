# 屏幕重启 Jetson

正式工程已删除机械调参页面，新按钮放在颜色标定页右上角。
点击“重启Jetson”，阅读未保存标定会丢失的提示，再点击“再次确认”。
仅发车前且没有标定请求正在处理时允许操作；其他标定操作取消确认。

使用 `hmi/SmartTransport_TJC3224_MAP21_COLORCAL_MEMFIX.HMI` 在官方编辑器编译并下载屏幕。
STM32 配套固件为 `firmware/build/SmartTransport.hex`，需要同时更新。
Jetson 的 `vision/SWUST2026.py` 接收 `!` 并执行 `/bin/systemctl reboot`，
该指令重启整机，原有 `r` 仅重启 Python 程序，保持原含义。

屏幕发送校验过的 14 字节 kind=5、token=1 维护帧，主控仅在待发车循环转发。
发车锁定后屏幕接收器拒绝该帧；重复序号不再次转发。
重启清除发车确认，需等待视觉 ready 并重新确认路线。

屏幕离线事件、校验及锁定检查通过；STM32 编译 0 错误、13 条既有警告。
未进行官方屏幕编译和实机按钮重启测试，诊断过程中没有触发整机重启。
