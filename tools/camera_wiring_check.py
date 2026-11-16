"""Desktop camera wiring check: quick snapshots, no binding edits or motion commands."""
import base64
from concurrent.futures import ThreadPoolExecutor, as_completed
import io
import json
from pathlib import Path
import queue
import shlex
import sys
import threading
import tkinter as tk
from tkinter import ttk, messagebox
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'vision'))
from camera_bindings import GRIPPER_CAMERA, QR_CAMERA, STATION_CAMERA
from motion_vision_ui import connect, command, HOST

ROLES = {'夹爪（总览/跟踪）': GRIPPER_CAMERA, '扫码': QR_CAMERA, '三圆': STATION_CAMERA}
SERVICE = 'swust-raw-pick-trial'


def wiring_advice(actual):
    """actual maps observed paths to user-confirmed physical camera roles."""
    selected = [role for role in actual.values() if role in ROLES]
    if len(selected) != len(set(selected)):
        raise ValueError('同一种用途选了两次，请按画面重新确认')
    lines = []
    for path, role in actual.items():
        if role not in ROLES:
            continue
        expected = ROLES[role]
        if path == expected:
            lines.append(role + '：接口正确，无需换线。')
        else:
            lines.append(role + '：当前 ' + path.split('/')[-1] + '\n    应接到 ' + expected.split('/')[-1])
    if not lines:
        raise ValueError('请先根据画面选择“实际看到的相机”')
    return '\n'.join(lines) + '\n\n路径是USB拓扑编号，不是机壳上的插孔编号。换线后点“重新扫描”，直到用途全部对应。'


class App:
    def __init__(self, root):
        self.root = root
        root.title('摄像头接线检查 · Jetson')
        root.geometry('1160x770')
        root.minsize(850, 600)
        self.events = queue.Queue()
        self.client = None
        self.password = None
        self.remote = '/tmp/swust-camera-probe-' + uuid.uuid4().hex + '.py'
        self.busy = False
        self.closed = False
        self.paused = False
        self.cards = {}
        self.status = tk.StringVar(value='窗口已就绪，正在连接 Jetson ' + HOST + '…')
        ttk.Label(root, text='摄像头接线检查', font=('Microsoft YaHei UI', 19, 'bold')).pack(anchor='w', padx=18, pady=(14, 3))
        ttk.Label(root, text='低分辨率快照预览 · 不发运动指令 · 不自动修改绑定').pack(anchor='w', padx=18)
        expected = '当前接线要求：' + '   |   '.join(
            role + ' → ' + path.rsplit('usb-0:', 1)[-1].split(':', 1)[0]
            for role, path in ROLES.items())
        ttk.Label(root, text=expected).pack(anchor='w', padx=18, pady=(4, 0))
        bar = ttk.Frame(root)
        bar.pack(fill='x', padx=18, pady=10)
        self.buttons = []
        for title, action in [('重新扫描', self.scan), ('刷新画面', self.refresh),
                              ('暂停正式视觉', self.pause), ('恢复正式视觉', self.resume),
                              ('生成接线建议', self.advice)]:
            button = ttk.Button(bar, text=title, command=action)
            button.pack(side='left', padx=(0, 8))
            self.buttons.append(button)
        ttk.Label(root, textvariable=self.status, wraplength=1100).pack(anchor='w', padx=18, pady=(0, 8))
        canvas = tk.Canvas(root, highlightthickness=0)
        scroll = ttk.Scrollbar(root, orient='vertical', command=canvas.yview)
        scroll.pack(side='right', fill='y')
        canvas.pack(fill='both', expand=True, padx=18)
        self.body = ttk.Frame(canvas)
        window = canvas.create_window((0, 0), window=self.body, anchor='nw')
        canvas.configure(yscrollcommand=scroll.set)
        self.body.bind('<Configure>', lambda _: canvas.configure(scrollregion=canvas.bbox('all')))
        canvas.bind('<Configure>', lambda e: canvas.itemconfigure(window, width=e.width))
        for col in range(3): self.body.columnconfigure(col, weight=1)
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.root.after(80, self.poll)
        self.root.after(120, self.scan)

    def background(self, work):
        if self.busy: return
        self.busy = True
        for button in self.buttons: button.state(['disabled'])
        def run():
            try: work()
            except Exception as exc: self.events.put(('error', str(exc)))
            finally: self.events.put(('done', None))
        threading.Thread(target=run, daemon=True).start()

    def ensure_connection(self):
        if self.client is not None and self.client.get_transport() and self.client.get_transport().is_active():
            return
        if self.client is not None: self.client.close()
        self.client, self.password = connect()
        with self.client.open_sftp() as ftp:
            ftp.put(str(ROOT / 'tools/jetson_camera_probe.py'), self.remote)

    def probe(self, path=None):
        cmd = '/usr/bin/python3 ' + shlex.quote(self.remote)
        if path is not None: cmd += ' --preview ' + shlex.quote(path)
        result = json.loads(command(self.client, self.password, cmd).strip().splitlines()[-1])
        if not result.get('ok'): raise RuntimeError(result.get('error', '检查失败'))
        return result

    def scan(self):
        self.status.set('正在连接并枚举相机…（离线时可稍后重试）')
        def work():
            self.ensure_connection()
            rows = self.probe()['cameras']
            self.rows = rows
            self.events.put(('inventory', rows))
            self.capture_rows(rows)
        self.background(work)

    def capture_rows(self, rows):
        with ThreadPoolExecutor(max_workers=3) as pool:
            jobs = {pool.submit(self.probe, row['path']): row['path'] for row in rows}
            for future in as_completed(jobs):
                path = jobs[future]
                try: self.events.put(('image', (path, future.result())))
                except Exception as exc: self.events.put(('camera_error', (path, str(exc))))

    def refresh(self):
        if not getattr(self, 'rows', None): return self.scan()
        self.status.set('正在刷新快照…')
        def work():
            self.ensure_connection()
            self.capture_rows(self.rows)
        self.background(work)

    def pause(self):
        if not messagebox.askokcancel('暂停正式视觉', '请确认车辆已停止、当前没有执行任务。\n暂停后释放摄像头，检查完成请点击“恢复正式视觉”。'): return
        self.status.set('正在暂停正式视觉并读取画面…')
        def work():
            self.ensure_connection()
            state = command(self.client, self.password, 'systemctl is-active ' + SERVICE + ' || true').strip()
            if state not in ('inactive', 'failed', 'unknown'):
                self.paused = True
                command(self.client, self.password, 'systemctl stop ' + SERVICE, True)
            rows = self.probe()['cameras']; self.rows = rows
            self.events.put(('inventory', rows)); self.capture_rows(rows)
        self.background(work)

    def resume(self, close_after=False):
        self.status.set('正在恢复正式视觉…')
        def work():
            self.ensure_connection()
            command(self.client, self.password, 'systemctl start ' + SERVICE, True)
            self.paused = False
            self.events.put(('status', '已发送启动指令；如设备未接齐，请在正式面板查看启动结果。'))
            if close_after: self.events.put(('close', None))
        self.background(work)

    def advice(self):
        try: text = wiring_advice({p: c['actual'].get() for p, c in self.cards.items()})
        except ValueError as exc: return messagebox.showinfo('接线建议', str(exc))
        self.root.clipboard_clear(); self.root.clipboard_append(text)
        messagebox.showinfo('接线建议（已复制）', text)

    def show_inventory(self, rows):
        for child in self.body.winfo_children(): child.destroy()
        self.cards.clear()
        for i, row in enumerate(rows):
            card = ttk.LabelFrame(self.body, text='相机 '+str(i+1), padding=8)
            card.grid(row=i//3, column=i%3, sticky='nsew', padx=4, pady=5)
            role = next((role for role, path in ROLES.items() if path == row['path']), '未绑定接口')
            ttk.Label(card, text='程序分配（按接口）：' + role, font=('Microsoft YaHei UI', 10, 'bold')).pack(anchor='w')
            ttk.Label(card, text=row['device'] + '\n' + row['path'], wraplength=330).pack(anchor='w', pady=5)
            image = ttk.Label(card, text='正在读取画面…', anchor='center', width=42)
            image.pack(fill='both', pady=5)
            info = ttk.Label(card, text='', wraplength=325)
            info.pack(anchor='w')
            ttk.Label(card, text='实际看到的相机：').pack(anchor='w', pady=(8, 0))
            actual = tk.StringVar(value='待确认')
            ttk.Combobox(card, textvariable=actual, values=['待确认']+list(ROLES), state='readonly').pack(fill='x')
            self.cards[row['path']] = dict(image=image, info=info, actual=actual)
        missing = [role for role, path in ROLES.items() if path not in [r['path'] for r in rows]]
        self.status.set('发现 %d 路相机。%s' % (len(rows), ('原绑定缺失：'+ '、'.join(missing)) if missing else '原绑定接口均存在，请按画面确认身份。'))

    def poll(self):
        from PIL import Image, ImageTk
        try:
            while True:
                kind, value = self.events.get_nowait()
                if kind == 'inventory': self.show_inventory(value)
                elif kind == 'image':
                    path, data = value
                    if path in self.cards:
                        image = Image.open(io.BytesIO(base64.b64decode(data['jpeg'])))
                        image.thumbnail((340, 255))
                        photo = ImageTk.PhotoImage(image)
                        card = self.cards[path]; card['image'].configure(image=photo, text='');card['photo']=photo
                        card['info'].configure(text='快照 %d×%d · 采集 %d ms' % (data['width'],data['height'],data['ms']))
                elif kind == 'camera_error':
                    path, error = value
                    if path in self.cards:
                        self.cards[path]['image'].configure(image='', text='未取得画面')
                        self.cards[path]['info'].configure(text=error)
                elif kind == 'status': self.status.set(value)
                elif kind == 'error': self.status.set('未完成：'+value+'。可点击“重新扫描”重试。')
                elif kind == 'done':
                    self.busy=False
                    for button in self.buttons:button.state(['!disabled'])
                elif kind == 'close': self.destroy(); return
        except queue.Empty: pass
        if not self.closed:self.root.after(80, self.poll)

    def close(self):
        if self.busy:
            messagebox.showinfo('正在检查', '请等待当前操作结束后关闭。单路采集最多等待8秒。');return
        if self.paused:
            answer=messagebox.askyesnocancel('正式视觉尚未恢复', '是否恢复正式视觉后退出？\n选“否”将保持暂停。')
            if answer is None:return
            if answer:return self.resume(close_after=True)
        self.destroy()

    def destroy(self):
        self.closed=True
        if self.client is not None:self.client.close()
        self.root.destroy()


if __name__ == '__main__':
    try:
        import ctypes
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except (AttributeError, OSError):pass
    root=tk.Tk();App(root);root.mainloop()
