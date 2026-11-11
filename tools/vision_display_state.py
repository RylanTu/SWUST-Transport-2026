"""界面任务选择：握手与停止采集不代表开始另一个视觉任务。"""
def select_task(current, state):
    command = str(state.get('command', ''))
    if state.get('visual_phase','').startswith('raw_pick'):
        return 'grasp'
    if command in ('7', '9'):
        return 'station'
    if command in ('q', '1'):
        return 'qr'
    return current


def visual_stage(state):
    """只展示已收到的视觉状态；坐标返回不等于底盘已经完成对位。"""
    if state.get('service') != 'active':
        return 'idle', '视觉未启动', '点击右上角启动视觉'
    phase = state.get('visual_phase', '')
    command = str(state.get('command', ''))
    if phase.startswith('raw_pick'):
        grasp=state.get('grasp') or {}
        titles={'overview_raise':'抬升至总览高度','overview_move':'转到转盘总览位',
            'overview_observe':'搜索目标颜色','overview_to_stop':'前往目标停位',
            'scan':'遍历三个停位','observe_stop':'等待物块停稳',
            'target_missing_hold':'原地重新锁定','track_approach':'边跟踪边下降','align_high':'高位跟踪对中',
            'track_gap_hold':'保持位置，等待新图',
            'align_low':'保持高度并继续对中',
            'align_descend':'对中并下降','close_stationary':'闭合夹爪',
            'closing_stationary':'闭合确认','move_next_stop':'前往下一停位',
            'wait_next_stop':'等待目标到下一停位','raise_research':'抬升重新搜索'}
        title='本次抓取会话结束' if phase=='raw_pick_end' else titles.get(grasp.get('phase'),'等待抓取反馈')
        return 'grasp',title,'目标颜色编号：'+str(grasp.get('color') or '—')
    if phase == 'error':
        return 'error', '识别异常', str(state.get('last_reply') or '请查看运行日志')
    if phase == 'station_processing':
        return 'station', '正在识别三圆', '采集五帧 · 计算位置偏差'
    if phase == 'station_result':
        return 'station', '定位结果已返回', '等待主控移动或复核请求'
    if phase == 'station_ready' or command.startswith('#H,'):
        return 'station', '三圆定位准备就绪', '等待主控请求图像'
    if phase == 'waiting' or command in ('h', 'c'):
        return 'ready', '等待下一步任务', '视觉服务已就绪'
    if phase.startswith('qr') or command in ('q', '1'):
        if state.get('qr_result') and not state.get('qr_running'):
            return 'qr', '扫码完成', str(state['qr_result'])
        return 'qr', '正在动态扫码', '等待有效任务码'
    if command in ('7', '9'):
        return 'station', '三圆定位', '等待最新识别状态'
    return 'ready', '等待下一步任务', '视觉服务已就绪'


def compute_location(task, state):
    if task == 'grasp':
        source = (state.get('grasp') or {}).get('compute_source')
    elif task == 'qr':
        source = state.get('qr_compute_source')
    elif task == 'station':
        source = state.get('station_compute_source')
    else:
        source = None
    return {'pc': '电脑本机', 'jetson': 'Jetson'}.get(source, '暂无记录')


def station_numbers(data):
    """格式化同一识别批次的数据，不将缺失值伪装为零。"""
    def pair(value):
        return '%.2f / %.2f' % tuple(value) if value is not None and len(value)==2 else '— / —'
    points = [p for p in data.get('centers', []) if p is not None]
    span = [max(p[i] for p in points)-min(p[i] for p in points) for i in (0,1)] if len(points)==5 else None
    mode = {'edge':'同心边缘', 'polar':'边缘 + 极坐标'}.get(data.get('refinement'), '旧记录未注明')
    measured = '圆心 U/V   '+pair(data.get('center'))+' px'
    target = '目标 U/V   '+pair(data.get('target'))+' px'
    details = measured+'\n'+target+'\n五帧跨度   '+pair(span)+' px'+'\n有效帧   %d / 5'%len(points)+'\n算法   '+mode
    upload = data.get('upload_ms')
    compute = data.get('compute_ms', data.get('compute_save_ms'))
    fmt = lambda value: '%.0f ms'%value if value is not None else '—'
    timing = '上传   '+fmt(upload)+'\n识别   '+fmt(compute)
    return details, timing
