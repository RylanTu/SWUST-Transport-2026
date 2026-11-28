"""全屏视觉联调面板。识别图来自电脑留档；网络与图片加载不阻塞界面。"""

import os
import io
import queue
import sys
import threading
import time
from pathlib import Path
import tkinter as tk
from tkinter import ttk
from PIL import Image, ImageDraw, ImageTk
from station_result_view import ROOT, ARCHIVE, list_batches, load_result
from vision_display_state import (
    compute_location,
    select_task,
    visual_stage,
    station_numbers,
)

# 深色视觉面板，任务状态决定结果画面。
BG = '#0c1017'
PANEL = '#151c26'
TEXT = '#edf2f7'
MUTED = '#93a3b8'
ACCENT = '#69b7ff'
LINE = '#273345'


def enable_native_dpi():
    """创建Tk窗口前启用原生像素渲染，避免Windows把整个窗口当位图放大。"""
    if sys.platform != 'win32':
        return
    import ctypes

    try:
        api = ctypes.windll.user32.SetProcessDpiAwarenessContext
        api.argtypes = [ctypes.c_void_p]
        api.restype = ctypes.c_bool
        if api(ctypes.c_void_p(-4)):  # Per Monitor V2
            return
    except (AttributeError, OSError):
        pass
    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(2)
    except (AttributeError, OSError):
        ctypes.windll.user32.SetProcessDPIAware()


def _qr_preview_snapshot(last_status):
    """扫码结束时优先显示与主控任务码匹配的成功帧，其余情况显示最新帧。"""
    import json

    value = json.loads(
        (ROOT / 'output/qr-preview/latest.json').read_text(encoding='utf8')
    )
    if (
        last_status
        and last_status.get('qr_result')
        and not last_status.get('qr_running')
    ):
        success_path = ROOT / 'output/qr-preview/success.json'
        if success_path.exists():
            success = json.loads(success_path.read_text(encoding='utf8'))
            if success.get('value') == last_status['qr_result']:
                value = success
    return value


def run_dashboard(preview=False, snapshot=None):
    import motion_vision_ui as backend

    enable_native_dpi()
    root = tk.Tk()
    root.title('SWUST · Vision Control')
    root.geometry('1440x900')
    root.minsize(1080, 760)
    root.configure(bg=BG)
    # 字号使用Tk的点数缩放；固定像素宽度按显示器DPI同步调整。
    dpi_scale = max(1.0, root.winfo_fpixels('1i') / 96.0)
    root.minsize(round(1080 * dpi_scale), round(760 * dpi_scale))
    # Windows原生滚动条不接受深色配色，使用可着色的clam控件。
    style = ttk.Style(root)
    style.theme_use('clam')
    style.layout(
        'Dark.Vertical.TScrollbar',
        [
            (
                'Vertical.Scrollbar.trough',
                {
                    'sticky': 'ns',
                    'children': [
                        ('Vertical.Scrollbar.thumb', {'expand': '1', 'sticky': 'nswe'})
                    ],
                },
            )
        ],
    )
    style.configure(
        'Dark.Vertical.TScrollbar',
        background='#3b4c63',
        troughcolor=BG,
        bordercolor=BG,
        lightcolor='#3b4c63',
        darkcolor='#3b4c63',
        borderwidth=0,
        width=8,
        arrowsize=8,
    )
    style.map(
        'Dark.Vertical.TScrollbar',
        background=[('active', '#617d9f'), ('pressed', '#69b7ff')],
    )
    if snapshot:
        root.geometry('1440x900+0+0')
    else:
        root.attributes('-fullscreen', True)
    events = queue.Queue()
    closed = threading.Event()
    busy = False
    batch = None
    index = 0
    follow = True
    overlay = True
    picture = None
    photo = None
    generation = 0
    last_request = None
    last_status = None
    task_view = "station"
    qr_stamp = 0
    last_log = []
    grasp_frame_id = None

    def label(parent, text='', size=12, color=TEXT, **kwargs):
        return tk.Label(
            parent,
            text=text,
            font=('Microsoft YaHei UI', size),
            bg=parent['bg'],
            fg=color,
            **kwargs,
        )

    def button(parent, text, command):
        return tk.Button(
            parent,
            text=text,
            command=command,
            bg='#23314a',
            fg=TEXT,
            activebackground='#354b6b',
            activeforeground=TEXT,
            relief='flat',
            bd=0,
            padx=15,
            pady=9,
            font=('Microsoft YaHei UI', 11),
            cursor='hand2',
        )

    def fullscreen(event=None):
        root.attributes('-fullscreen', not root.attributes('-fullscreen'))

    root.bind('<F11>', fullscreen)
    root.bind('<Escape>', lambda e: root.attributes('-fullscreen', False))
    status = tk.StringVar(value='界面预览' if preview else '等待启动')
    strip = tk.Frame(
        root, bg='#173552', highlightbackground='#316b9b', highlightthickness=1
    )
    strip.pack(fill='x', padx=28, pady=(20, 16))
    stage_title = label(strip, '等待启动视觉', 30, '#ffffff', anchor='w')
    stage_title.pack(side='left', padx=22, pady=18)
    stage_detail = label(strip, '点击右下方「启动视觉」', 12, '#b8d9f6', anchor='e')
    stage_detail.pack(side='right', padx=22)
    content = tk.Frame(root, bg=BG)
    content.pack(fill='both', expand=True, padx=28)
    side_outer = tk.Frame(content, bg=BG, width=round(410 * dpi_scale))
    side_outer.pack(side='right', fill='y', padx=(18, 0))
    side_outer.pack_propagate(False)
    side_canvas = tk.Canvas(side_outer, bg=BG, highlightthickness=0)
    scroll = ttk.Scrollbar(
        side_outer,
        orient='vertical',
        command=side_canvas.yview,
        style='Dark.Vertical.TScrollbar',
    )
    scroll.pack(side='right', fill='y')
    side_canvas.pack(side='left', fill='both', expand=True)
    side_canvas.configure(yscrollcommand=scroll.set)
    action_area = tk.Frame(side_outer, bg=BG)
    action_area.pack(side='bottom', fill='x', pady=(12, 0))
    # 操作区固定在右侧底部；数据切换或滚动不会隐藏启动按钮。
    side_canvas.pack_forget()
    scroll.pack_forget()
    scroll.pack(side='right', fill='y')
    side_canvas.pack(side='left', fill='both', expand=True)
    sidebar = tk.Frame(side_canvas, bg=BG)
    side_window = side_canvas.create_window((0, 0), window=sidebar, anchor='nw')
    sidebar.bind(
        '<Configure>',
        lambda e: side_canvas.configure(scrollregion=side_canvas.bbox('all')),
    )
    side_canvas.bind(
        '<Configure>', lambda e: side_canvas.itemconfigure(side_window, width=e.width)
    )
    image_panel = tk.Frame(
        content, bg=PANEL, highlightbackground=LINE, highlightthickness=1
    )
    image_panel.pack(side='left', fill='both', expand=True)
    image_header = tk.Frame(image_panel, bg=PANEL)
    image_header.pack(fill='x', padx=16, pady=12)
    image_title = label(image_header, '采集图像', 17)
    image_title.pack(side='left')
    compute_label = label(image_header, '识别计算位置  暂无记录', 13, ACCENT)
    compute_label.pack(side='right')
    canvas = tk.Canvas(image_panel, bg='#080d18', highlightthickness=0)
    canvas.pack(fill='both', expand=True, padx=12)
    image_note = label(image_panel, '等待识别画面', 10, MUTED, anchor='w')
    image_note.pack(fill='x', padx=16, pady=10)
    controls = tk.Frame(image_panel, bg=PANEL)
    controls.pack(fill='x', padx=16, pady=(0, 4))

    def load(force=False):
        nonlocal generation, last_request
        key = (str(batch), index, overlay)
        if batch is None or (key == last_request and not force):
            return
        generation += 1
        version = generation
        last_request = key
        path, frame, mark = batch, index, overlay

        def work():
            try:
                events.put(
                    ('image', (version, path, frame, *load_result(path, frame, mark)))
                )
            except Exception as exc:
                events.put(('image_error', (version, str(exc))))

        threading.Thread(target=work, daemon=True).start()

    def latest():
        nonlocal follow, batch, index
        follow = True
        files = list_batches()
        if files:
            batch = files[0]
            index = 0
            load()

    def card(title):
        frame = tk.Frame(
            sidebar, bg=PANEL, highlightbackground=LINE, highlightthickness=1
        )
        frame.pack(fill='x', pady=(0, 14))
        label(frame, title, 11, MUTED, anchor='w').pack(fill='x', padx=18, pady=(10, 6))
        return frame

    qr_card = card('任务二维码')
    qr = label(
        qr_card,
        '等待扫码',
        26,
        ACCENT,
        wraplength=round(365 * dpi_scale),
        justify='left',
        anchor='w',
    )
    qr.pack(fill='x', padx=18, pady=(0, 16))
    result_card = card('识别结果')
    accept = label(result_card, '等待结果', 18)
    accept.pack(anchor='w', padx=18)
    correction = label(
        result_card,
        '前后 — mm\n左右 — mm',
        24,
        wraplength=round(365 * dpi_scale),
        justify='left',
    )
    correction.pack(anchor='w', padx=18, pady=8)
    metrics = label(
        result_card, '圆心 U/V  — / — px\n目标 U/V  — / — px', 12, MUTED, justify='left'
    )
    metrics.pack(anchor='w', padx=18, pady=(0, 16))
    timing_card = card('响应时间')
    timing = label(timing_card, '上传 — ms\n识别 — ms', 15, ACCENT, justify='left')
    timing.pack(anchor='w', padx=18, pady=(0, 15))
    log_frame = tk.Frame(root, bg=PANEL, highlightbackground=LINE, highlightthickness=1)
    log_frame.pack(fill='x', padx=28, pady=(16, 20))
    label(log_frame, '运行日志', 11, MUTED, anchor='w').pack(
        fill='x', padx=16, pady=(10, 4)
    )
    log_body = tk.Frame(log_frame, bg=PANEL)
    log_body.pack(fill='x', padx=16, pady=(0, 12))
    text = tk.Text(
        log_body,
        height=5,
        bg=PANEL,
        fg=MUTED,
        relief='flat',
        font=('Consolas', 11),
        wrap='word',
        state='disabled',
    )
    log_scroll = ttk.Scrollbar(
        log_body, command=text.yview, style='Dark.Vertical.TScrollbar'
    )
    log_scroll.pack(side='right', fill='y')
    text.pack(side='left', fill='both', expand=True)
    text.configure(yscrollcommand=log_scroll.set)

    def append_log(message):
        if not message:
            return
        at_bottom = text.yview()[1] >= 0.99
        text.config(state='normal')
        text.insert('end', message.rstrip() + '\n')
        lines = int(text.index('end-1c').split('.')[0])
        if lines > 500:
            text.delete('1.0', str(lines - 500) + '.0')
        text.config(state='disabled')
        if at_bottom:
            text.see('end')

    def start(restart=False):
        nonlocal busy
        if busy or preview:
            return
        busy = True
        start_button.config(state='disabled')
        status.set('正在连接电脑视觉与Jetson…')
        stage_title.config(text='正在启动视觉')
        stage_detail.config(text='连接电脑与 Jetson')

        def work():
            try:
                operation = backend.restart_vision if restart else backend.deploy
                operation(lambda v: events.put(('log', v)))
                events.put(('log', '服务已连接，等待主控请求'))
            except Exception as exc:
                events.put(('error', str(exc)))
            finally:
                events.put(('idle', None))

        threading.Thread(target=work, daemon=True).start()

    def edit_cadence():
        import json
        from tkinter import messagebox

        path = ROOT / 'output/two-camera-calibration-20261029/pick_cadence.json'
        try:
            data = json.loads(path.read_text(encoding='utf8'))
        except Exception as exc:
            messagebox.showerror('节拍参数', str(exc))
            return
        dialog = tk.Toplevel(root)
        dialog.title('转盘节拍')
        dialog.configure(bg=BG)
        fields = {}
        for key, title in [
            ('move_seconds', '顺时针转120° / 秒'),
            ('dwell_seconds', '停留 / 秒'),
            ('pick_budget_seconds', '对中至抬离预算 / 秒'),
            ('margin_seconds', '预留余量 / 秒'),
        ]:
            row = tk.Frame(dialog, bg=BG)
            row.pack(fill='x', padx=16, pady=6)
            label(row, title).pack(side='left')
            entry = tk.Entry(row, width=9)
            entry.insert(0, str(data[key]))
            entry.pack(side='right')
            fields[key] = entry
        label(dialog, '保存后重新启动视觉生效；运行中不改本次抓取窗口。', size=10).pack(
            padx=16, pady=6
        )

        def save_cadence():
            try:
                sys.path.insert(0, str(ROOT / 'vision'))
                from pick_cadence import PickCadence

                updated = dict(
                    enabled=True, **{k: float(e.get()) for k, e in fields.items()}
                )
                PickCadence(updated)
                path.write_text(
                    json.dumps(updated, ensure_ascii=False, indent=2), encoding='utf8'
                )
                # 入口的配置一致性检查可发现差异并重建/部署，不复用旧服务。
                trial = path.with_name('dynamic_pick_calibration.trial.json')
                if trial.exists():
                    runtime = json.loads(trial.read_text(encoding='utf8'))
                    runtime['indexed_search'].update(
                        cadence=updated,
                        move_seconds=updated['move_seconds'],
                        dwell_seconds=updated['dwell_seconds'],
                    )
                    trial.write_text(
                        json.dumps(runtime, ensure_ascii=False, indent=2),
                        encoding='utf8',
                    )
                append_log(
                    '节拍已保存，请在本轮结束后重新启动视觉。抓取预算为人工设置，需日志复核。'
                )
                dialog.destroy()
            except Exception as exc:
                messagebox.showerror('节拍参数', str(exc), parent=dialog)

        button(dialog, '保存', save_cadence).pack(fill='x', padx=16, pady=12)

    import json

    trial_path = (
        ROOT
        / 'output/two-camera-calibration-20261029/dynamic_pick_calibration.trial.json'
    )

    def edit_stop_thresholds():
        import math
        from tkinter import messagebox

        if busy or preview:
            return
        try:
            current = json.loads(trial_path.read_text(encoding='utf8'))[
                'indexed_search'
            ]
        except Exception as exc:
            messagebox.showerror('停稳阈值', str(exc), parent=root)
            return
        dialog = tk.Toplevel(root)
        dialog.title('停稳判定阈值')
        dialog.configure(bg=BG)
        fields = {}
        for key, title, default in [
            ('stop_seconds', '最短观察时间（秒）', 0.16),
            ('stop_speed_mm_s', '最大移动速度（毫米/秒）', 10),
            ('stop_spread_mm', '最大位置波动（毫米）', 2.5),
        ]:
            row = tk.Frame(dialog, bg=BG)
            row.pack(fill='x', padx=16, pady=6)
            label(row, title).pack(side='left')
            entry = tk.Entry(row, width=10)
            entry.insert(0, str(current.get(key, default)))
            entry.pack(side='right')
            fields[key] = entry
        label(
            dialog,
            '至少连续4帧，同时满足以上条件才判定停稳。\n时间越大、速度和波动越小，判定越严格。\n位置波动指各采样点到平均位置的最大距离。',
            10,
            MUTED,
        ).pack(padx=16, pady=8)
        label(dialog, '保存后，本轮结束再点击“启动视觉”生效。', 10, MUTED).pack(
            padx=16, pady=8
        )

        def save():
            if busy:
                return
            try:
                values = {key: float(entry.get()) for key, entry in fields.items()}
                if any(
                    not math.isfinite(value) or value <= 0 for value in values.values()
                ):
                    raise ValueError('三个阈值都必须是大于0的有限数字。')
                rule_path = trial_path.with_name('indexed_search.rule-trial.json')
                rule = json.loads(rule_path.read_text(encoding='utf8'))
                runtime = json.loads(trial_path.read_text(encoding='utf8'))
                rule.update(values)
                runtime['indexed_search'].update(values)
                for path, data in ((rule_path, rule), (trial_path, runtime)):
                    temporary = path.with_suffix(path.suffix + '.tmp')
                    temporary.write_text(
                        json.dumps(data, ensure_ascii=False, indent=2), encoding='utf8'
                    )
                    temporary.replace(path)
                append_log(
                    '停稳阈值已保存：观察 %.3f 秒，速度 ≤ %.3f mm/s，波动 ≤ %.3f mm；本轮结束后点击“启动视觉”生效。'
                    % (
                        values['stop_seconds'],
                        values['stop_speed_mm_s'],
                        values['stop_spread_mm'],
                    )
                )
                dialog.destroy()
            except Exception as exc:
                messagebox.showerror('停稳阈值', str(exc), parent=dialog)

        button(dialog, '保存阈值', save).pack(fill='x', padx=16, pady=12)

    def edit_pick_timeout():
        from tkinter import simpledialog, messagebox

        if busy or preview:
            return
        current = json.loads(trial_path.read_text(encoding='utf8'))[
            'indexed_search'
        ].get('pick_timeout_seconds', 40)
        seconds = simpledialog.askinteger(
            '单个物块抓取超时',
            '超时秒数（1～300）：\n未完成则跳过，后续仍执行空槽动作。',
            initialvalue=int(current),
            minvalue=1,
            maxvalue=300,
            parent=root,
        )
        if seconds is None:
            return
        try:
            from fixed_near_pick_settings import save_pick_timeout

            save_pick_timeout(trial_path.parent, seconds)
            append_log(
                '单块超时已保存为 %d 秒，仅“超时后跳过”开启时使用；本轮结束后点击“启动视觉”生效。'
                % seconds
            )
        except Exception as exc:
            messagebox.showerror('抓取超时', str(exc), parent=root)

    button(action_area, '单块抓取超时设置', edit_pick_timeout).pack(
        fill='x', pady=(0, 4)
    )
    timeout_skip_setting = tk.BooleanVar(
        value=json.loads(trial_path.read_text(encoding='utf8'))['indexed_search'].get(
            'timeout_skip_enabled', False
        )
    )

    def toggle_timeout_skip():
        from tkinter import messagebox

        if busy or preview:
            timeout_skip_setting.set(not timeout_skip_setting.get())
            return
        try:
            from fixed_near_pick_settings import save_timeout_skip_enabled

            save_timeout_skip_enabled(trial_path.parent, timeout_skip_setting.get())
            append_log(
                (
                    '超时后跳过已开启，按设定时间跳过未完成物块。'
                    if timeout_skip_setting.get()
                    else '超时后跳过已关闭，恢复原40秒超时恢复、同色重试。'
                )
                + '需配套固件，本轮结束后点击“启动视觉”生效。'
            )
        except Exception as exc:
            timeout_skip_setting.set(not timeout_skip_setting.get())
            messagebox.showerror('超时后跳过', str(exc), parent=root)

    tk.Checkbutton(
        action_area,
        text='超时后跳过（关闭恢复原逻辑）',
        variable=timeout_skip_setting,
        command=toggle_timeout_skip,
        bg=BG,
        fg=TEXT,
        selectcolor=PANEL,
        activebackground=BG,
        activeforeground=TEXT,
    ).pack(fill='x', pady=(0, 4))
    skip_black_setting = tk.BooleanVar(
        value=json.loads(trial_path.read_text(encoding='utf8'))['indexed_search'].get(
            'skip_black_pick', False
        )
    )

    def save_skip_black_setting():
        from tkinter import messagebox

        if busy or preview:
            skip_black_setting.set(not skip_black_setting.get())
            return
        try:
            from fixed_near_pick_settings import save_skip_black_pick

            save_skip_black_pick(trial_path.parent, skip_black_setting.get())
            append_log(
                '跳过黑色夹取已'
                + ('开启' if skip_black_setting.get() else '关闭')
                + '；后续仍执行空槽动作。需烧录支持跳过的新固件，本轮结束后点击“启动视觉”应用。'
            )
        except Exception as exc:
            skip_black_setting.set(not skip_black_setting.get())
            messagebox.showerror('跳过黑色夹取', str(exc), parent=root)

    tk.Checkbutton(
        action_area,
        text='跳过黑色夹取（后续空槽动作保留）',
        variable=skip_black_setting,
        command=save_skip_black_setting,
        bg=BG,
        fg=TEXT,
        selectcolor=PANEL,
        activebackground=BG,
        activeforeground=TEXT,
    ).pack(fill='x', pady=(0, 4))
    stop_setting = tk.BooleanVar(
        value=json.loads(trial_path.read_text(encoding='utf8'))['indexed_search'].get(
            'require_stopped_grasp', False
        )
    )
    fixed_setting = tk.BooleanVar(
        value=json.loads(trial_path.read_text(encoding='utf8'))['indexed_search'].get(
            'fixed_near_pick', False
        )
    )

    def save_fixed_setting():
        from tkinter import messagebox

        if busy or preview:
            fixed_setting.set(not fixed_setting.get())
            return
        try:
            from fixed_near_pick_settings import save_fixed_near_pick

            save_fixed_near_pick(trial_path.parent, fixed_setting.get())
            stop_check.config(state='disabled' if fixed_setting.get() else 'normal')
            stop_setting.set(
                True
                if fixed_setting.get()
                else json.loads(trial_path.read_text(encoding='utf8'))[
                    'indexed_search'
                ].get('require_stopped_grasp', False)
            )
            append_log(
                (
                    '已选择近车侧保底：按扫码顺序等待，强制停稳后小幅对中下抓。'
                    if fixed_setting.get()
                    else '已恢复普通总览跟踪策略。'
                )
                + '本轮结束后点击“启动视觉”应用。'
            )
        except Exception as exc:
            fixed_setting.set(not fixed_setting.get())
            messagebox.showerror('抓取策略', str(exc), parent=root)

    def save_stop_setting():
        from tkinter import messagebox

        if busy or preview or fixed_setting.get():
            stop_setting.set(not stop_setting.get())
            return
        try:
            enabled = bool(stop_setting.get())
            rule_path = trial_path.with_name('indexed_search.rule-trial.json')
            rule = json.loads(rule_path.read_text(encoding='utf8'))
            runtime = json.loads(trial_path.read_text(encoding='utf8'))
            rule['require_stopped_grasp'] = enabled
            runtime['indexed_search']['require_stopped_grasp'] = enabled
            for path, data in ((rule_path, rule), (trial_path, runtime)):
                temporary = path.with_suffix(path.suffix + '.tmp')
                temporary.write_text(
                    json.dumps(data, ensure_ascii=False, indent=2), encoding='utf8'
                )
                temporary.replace(path)
            append_log(
                '停稳后夹取已'
                + ('开启' if enabled else '关闭')
                + '并保存；本轮结束后点击“启动视觉”生效。'
            )
        except Exception as exc:
            stop_setting.set(not stop_setting.get())
            messagebox.showerror('夹取模式', str(exc), parent=root)

    tk.Checkbutton(
        action_area,
        text='近车侧固定等待（保底）',
        variable=fixed_setting,
        command=save_fixed_setting,
        bg=BG,
        fg=TEXT,
        selectcolor=PANEL,
        activebackground=BG,
        activeforeground=TEXT,
    ).pack(fill='x', pady=(0, 4))
    stop_check = tk.Checkbutton(
        action_area,
        text='停稳后夹取（保底模式强制开启）',
        variable=stop_setting,
        command=save_stop_setting,
        bg=BG,
        fg=TEXT,
        selectcolor=PANEL,
        activebackground=BG,
        activeforeground=TEXT,
    )
    stop_check.pack(fill='x', pady=(0, 4))
    if fixed_setting.get():
        stop_setting.set(True)
        stop_check.config(state='disabled')
    label(action_area, '修改后点击“启动视觉”生效', 10, MUTED).pack(
        fill='x', pady=(0, 8)
    )
    button(action_area, '停稳阈值设置', edit_stop_thresholds).pack(
        fill='x', pady=(0, 8)
    )

    def open_material_capture():
        import subprocess

        subprocess.Popen(
            [sys.executable, str(ROOT / 'tools/material_dataset_panel.py')],
            cwd=ROOT,
            creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0),
        )

    button(action_area, '物块集中采集', open_material_capture).pack(
        fill='x', pady=(0, 8)
    )

    def take_photo():
        nonlocal busy
        if busy or preview:
            return
        busy = True
        start_button.config(state='disabled')

        def work():
            try:
                from manual_photo_capture import capture_photo

                capture_photo(lambda text: events.put(('log', text)))
            except Exception as exc:
                events.put(('error', str(exc)))
            finally:
                events.put(('idle', None))

        threading.Thread(target=work, daemon=True).start()

    button(action_area, '拍照（夹爪相机）', take_photo).pack(fill='x', pady=(0, 8))
    button(action_area, '转盘节拍参数', edit_cadence).pack(fill='x', pady=(0, 8))
    start_button = button(action_area, '启动视觉', start)
    start_button.pack(fill='x', pady=(0, 8))
    start_button.configure(bg=ACCENT, fg='#0c1724', activebackground='#92cdff')
    button(action_area, '重启视觉服务', lambda: start(restart=True)).pack(
        fill='x', pady=(0, 4)
    )
    label(action_area, '重启请在停车、抓放结束后使用', 10, MUTED).pack(
        fill='x', pady=(0, 8)
    )
    secondary = tk.Frame(action_area, bg=BG)
    secondary.pack(fill='x')
    button(secondary, '全屏 F11', fullscreen).pack(
        side='left', fill='x', expand=True, padx=(0, 4)
    )
    button(secondary, '退出', lambda: close()).pack(
        side='left', fill='x', expand=True, padx=(4, 0)
    )
    if preview:
        start_button.config(state='disabled')

    def poll():
        interval = 3
        while not closed.is_set():
            if not busy:
                try:
                    current = backend.read_status()
                    events.put(('status', current))
                    interval = 1 if current.get('visual_phase') == 'raw_pick' else 3
                except Exception as exc:
                    events.put(('error', 'Jetson离线：' + str(exc)))
            closed.wait(interval)

    def draw(event=None):
        nonlocal photo
        if picture is None:
            return
        fit = picture.copy()
        fit.thumbnail(
            (max(1, canvas.winfo_width() - 24), max(1, canvas.winfo_height() - 24)),
            Image.Resampling.LANCZOS,
        )
        photo = ImageTk.PhotoImage(fit)
        canvas.delete('all')
        canvas.create_image(
            canvas.winfo_width() / 2, canvas.winfo_height() / 2, image=photo
        )

    canvas.bind('<Configure>', draw)

    def pump():
        nonlocal \
            busy, \
            picture, \
            batch, \
            last_status, \
            last_request, \
            task_view, \
            qr_stamp, \
            generation, \
            last_log, \
            grasp_frame_id
        while not events.empty():
            kind, value = events.get()
            if kind == 'idle':
                busy = False
                start_button.config(state='normal')
            elif kind in ('log', 'error'):
                append_log(value)
                if kind == 'error':
                    compute_label.config(text='识别计算位置  暂无记录')
                    status.set(value[:140])
                    stage_title.config(text='连接异常')
                    stage_detail.config(text='请查看运行日志')
                    strip.config(bg='#722f39', highlightbackground='#a34b58')
                    stage_title.config(bg='#722f39')
                    stage_detail.config(bg='#722f39')
            elif kind == 'status':
                previous_warning = (last_status or {}).get('archive_warning')
                last_status = value
                if (
                    value.get('archive_warning')
                    and value['archive_warning'] != previous_warning
                ):
                    append_log(value['archive_warning'])
                phase, title, detail = visual_stage(value)
                stage_title.config(text=title)
                stage_detail.config(
                    text=detail if len(detail) < 45 else detail[:42] + '…'
                )
                stage_color = (
                    '#722f39'
                    if phase == 'error'
                    else '#173552'
                    if phase in ('qr', 'station')
                    else '#183a30'
                )
                strip.config(
                    bg=stage_color,
                    highlightbackground='#a34b58' if phase == 'error' else LINE,
                )
                stage_title.config(bg=stage_color)
                stage_detail.config(bg=stage_color)
                for panel in (qr_card, result_card, timing_card):
                    panel.pack_forget()
                if phase == 'qr':
                    qr_card.pack(fill='x', pady=(0, 14))
                elif phase in ('station', 'grasp'):
                    result_card.pack(fill='x', pady=(0, 14))
                    timing_card.pack(fill='x', pady=(0, 14))
                if phase not in ('qr', 'station', 'grasp'):
                    generation += 1
                    last_request = None
                    picture = None
                    canvas.delete('all')
                    image_title.config(text='采集图像')
                    image_note.config(text='—')
                    canvas.create_text(
                        canvas.winfo_width() / 2,
                        canvas.winfo_height() / 2,
                        text=title,
                        fill=MUTED,
                        font=('Microsoft YaHei UI', 24),
                    )
                desired = select_task(task_view, value)
                if desired != task_view:
                    task_view = desired
                    generation += 1
                    last_request = None
                    picture = None
                    canvas.delete('all')
                    qr_stamp = 0
                    grasp_frame_id = None
                    image_title.config(text='采集图像')
                    image_note.config(text='等待当前任务画面')
                    for control in controls.winfo_children():
                        control.config(
                            state='normal' if task_view == 'station' else 'disabled'
                        )
                    accept.config(text='等待当前任务结果')
                    correction.config(text='—')
                    metrics.config(text='—')
                    timing.config(text='上传 — ms\n识别 — ms')
                    if task_view == 'station':
                        load(force=True)
                location = (
                    compute_location(task_view, value)
                    if phase in ('qr', 'station', 'grasp', 'error')
                    else '暂无记录'
                )
                angle = value.get('station_angle_deviation_deg')
                angle_text = (
                    f'  ·  连线偏角 {angle:+.2f}°'
                    if task_view == 'station' and angle is not None
                    else ''
                )
                compute_label.config(text='识别计算位置  ' + location + angle_text)
                missing_ports = value.get('pc_missing_ports', [])
                if missing_ports:
                    ports = '、'.join(map(str, missing_ports))
                    status.set(f'电脑识别未就绪（{ports}），请点击「启动视觉」')
                    stage_detail.config(text=f'电脑识别端口 {ports} 未就绪')
                else:
                    status.set(
                        ('● 已连接' if value['service'] == 'active' else '○ 服务未启动')
                        + '    ·    '
                        + {
                            'qr': '动态扫码',
                            'station': '三圆定位',
                            'grasp': '三停位抓取',
                        }.get(task_view, '等待任务')
                    )
                qr.config(
                    text=str(value.get('qr_result') or '—').replace('+', '  +  \n')
                )
                if task_view == 'grasp':
                    grasp = value.get('grasp') or {}
                    accept.config(text=title)
                    pose = grasp.get('pose')
                    correction.config(
                        text=('前推 %.1f mm\n下降 %.1f mm\n回转 %.1f°' % tuple(pose))
                        if pose
                        else '等待三轴反馈'
                    )
                    metrics.config(
                        text='目标颜色编号  %s\n会话  %s'
                        % (grasp.get('color', '—'), grasp.get('session', '—'))
                    )
                    capture = value.get('grasp_frame')
                    if capture:
                        data, jpeg = capture
                        if data['frame'] != grasp_frame_id:
                            picture = Image.open(io.BytesIO(jpeg)).convert('RGB')
                            marks = ImageDraw.Draw(picture)
                            for point in data['candidates_uv']:
                                if point is not None:
                                    u, v = point
                                    marks.ellipse(
                                        (u - 9, v - 9, u + 9, v + 9),
                                        outline='#ffbd6d',
                                        width=3,
                                    )
                            if data.get('selected_uv') is not None:
                                u, v = data['selected_uv']
                                marks.line(
                                    (u - 16, v, u + 16, v), fill='#48e6a5', width=3
                                )
                                marks.line(
                                    (u, v - 16, u, v + 16), fill='#48e6a5', width=3
                                )
                            grasp_frame_id = data['frame']
                            draw()
                        image_title.config(text='夹爪采集图像')
                        image_note.config(
                            text=f"帧 {data['sequence']}  ·  黄圈为候选  ·  绿十字为跟踪目标"
                        )
                        metrics.config(
                            text=f"颜色编号  {data['color']}\n候选  {len(data['candidates_uv'])}  ·  停位  {data['stop'] + 1}"
                        )
                        timing.config(text=f"图像时龄  {data['age_ms']:.0f} ms")
                incoming = value.get('log', '').splitlines()
                overlap = 0
                for count in range(min(len(last_log), len(incoming)), 0, -1):
                    if last_log[-count:] == incoming[:count]:
                        overlap = count
                        break
                append_log('\n'.join(incoming[overlap:]))
                last_log = incoming
                import re

                found = re.findall(
                    r'STATION_REMOTE id=[\w-]+ total_ms=(\d+) capture_ms=(\d+) transfer_compute_ms=(\d+)',
                    value.get('log', ''),
                )
                if found and task_view == 'station':
                    total, capture, remote = found[-1]
                    timing.config(
                        text=f'完整请求  {total} ms\n采图 {capture}  /  传输+处理 {remote}'
                    )
            elif kind == 'image_error':
                version, message = value
                if version == generation:
                    image_note.config(text=message)
                    last_request = None
            elif kind == 'image':
                version, path, frame, picture_value, data = value
                if (
                    version != generation
                    or task_view != 'station'
                    or (
                        not preview
                        and last_status
                        and visual_stage(last_status)[0] != 'station'
                    )
                ):
                    continue
                picture = picture_value
                draw()
                stamp = time.strftime(
                    '%H:%M:%S', time.localtime(data.get('received_at', 0))
                )
                image_note.config(
                    text=f'{stamp}  ·  原始采集 {picture.width}×{picture.height}＋识别标记  ·  第 {frame + 1} / 5 帧'
                )
                accept.config(
                    text='五帧识别通过' if data.get('ok') else '识别未通过',
                    fg=ACCENT if data.get('ok') else '#ffbc72',
                )
                mm = data.get('correction_mm')
                correction.config(
                    text=('前后   %+.2f mm\n左右   %+.2f mm' % tuple(mm))
                    if mm
                    else '修正量不可用'
                )
                details, latency = station_numbers(data)
                metrics.config(text=details)
                timing.config(text=latency)
                if preview or (
                    last_status and visual_stage(last_status)[0] == 'station'
                ):
                    stage_detail.config(
                        text=('前后 %+.2f mm    左右 %+.2f mm' % tuple(mm))
                        if mm
                        else '本批无有效修正量'
                    )
        if task_view == 'qr':
            # 单文件原子快照保证图片与识别结果来自同一帧。
            try:
                import base64

                value = _qr_preview_snapshot(last_status)
                if value['time'] != qr_stamp:
                    qr_stamp = value['time']
                    picture = Image.open(
                        io.BytesIO(base64.b64decode(value['jpeg']))
                    ).convert('RGB')
                    draw()
                    accept.config(
                        text='本帧识别成功' if value.get('value') else '本帧未识别'
                    )
                    correction.config(text='任务码见上方')
                    metrics.config(
                        text='结果时间  '
                        + time.strftime('%H:%M:%S', time.localtime(value['time']))
                    )
                age = max(0, time.time() - qr_stamp)
                image_note.config(
                    text=time.strftime('%H:%M:%S', time.localtime(qr_stamp))
                    + ' 保存的扫码快照 · %.1f秒前 · ' % age
                    + str(value.get('value') or '本帧未识别到有效任务')
                )
            except (OSError, ValueError, KeyError):
                pass
        if (
            follow
            and task_view == 'station'
            and (preview or (last_status and visual_stage(last_status)[0] == 'station'))
        ):
            files = list_batches()
            if files and files[0] != batch:
                batch = files[0]
                load()
        if not closed.is_set():
            root.after(400, pump)

    def close():
        closed.set()
        root.destroy()

    root.protocol('WM_DELETE_WINDOW', close)
    if preview:
        stage_title.config(text='定位结果已返回')
        stage_detail.config(text='预览 · 等待主控移动或复核')
        qr_card.pack_forget()
        latest()
    else:
        for panel in (qr_card, result_card, timing_card):
            panel.pack_forget()
    root.after(200, pump)
    if not preview:
        threading.Thread(target=poll, daemon=True).start()
    if snapshot:

        def save():
            # 截图仅用于开发预览，失败也关闭预览窗口，不影响日常入口。
            try:
                from PIL import ImageGrab

                root.update()
                ImageGrab.grab(window=root.winfo_id()).save(snapshot)
            except OSError:
                # 无交互桌面时记录布局验证结果，不伪造截图。
                import json

                Path(str(snapshot) + '.layout.json').write_text(
                    json.dumps(
                        dict(
                            window=[root.winfo_width(), root.winfo_height()],
                            image=[canvas.winfo_width(), canvas.winfo_height()],
                            result_loaded=picture is not None,
                            sidebar_width=sidebar.winfo_width(),
                            frame=index + 1,
                            controls_count=len(controls.winfo_children()),
                            result=accept.cget('text'),
                        ),
                        ensure_ascii=False,
                        indent=2,
                    ),
                    encoding='utf8',
                )
            finally:
                close()

        root.after(6000, save)
    root.mainloop()
