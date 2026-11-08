"""界面任务选择：握手与停止采集不代表开始另一个视觉任务。"""
def select_task(current, state):
    command = str(state.get('command', ''))
    if command in ('7', '9'):
        return 'station'
    if command in ('q', '1'):
        return 'qr'
    return current
