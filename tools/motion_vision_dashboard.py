"""全屏视觉联调面板。识别图来自电脑留档；网络与图片加载不阻塞界面。"""
import os
import queue
import sys
import threading
import time
from pathlib import Path
import tkinter as tk
from PIL import Image, ImageTk
from station_result_view import ROOT, ARCHIVE, list_batches, load_result
from vision_display_state import select_task

# 深色视觉面板，任务状态决定结果画面。
BG='#0b1020';PANEL='#131c30';TEXT='#e6ecfa';MUTED='#8f9db6';ACCENT='#56d9bc';LINE='#28354b'


def run_dashboard(preview=False, snapshot=None):
    import motion_vision_ui as backend
    root=tk.Tk();root.title('SWUST · Vision Control');root.geometry('1440x900');root.minsize(1080,720)
    root.configure(bg=BG)
    if snapshot:root.geometry('1440x900+0+0')
    else:root.attributes('-fullscreen',True)
    events=queue.Queue();closed=threading.Event();busy=False;batch=None;index=0;follow=True;overlay=True
    picture=None;photo=None;generation=0;last_request=None;last_status=None;task_view="station";qr_stamp=0
    def label(parent,text='',size=12,color=TEXT,**kwargs):
        return tk.Label(parent,text=text,font=('Microsoft YaHei UI',size),bg=parent['bg'],fg=color,**kwargs)
    def button(parent,text,command):
        return tk.Button(parent,text=text,command=command,bg='#23314a',fg=TEXT,activebackground='#354b6b',activeforeground=TEXT,
                         relief='flat',bd=0,padx=15,pady=9,font=('Microsoft YaHei UI',10),cursor='hand2')
    header=tk.Frame(root,bg=BG);header.pack(fill='x',padx=28,pady=(20,14))
    label(header,'▪',24,ACCENT).pack(side='left',padx=(0,10))
    label(header,'SWUST / VISION',23).pack(side='left')
    label(header,'纯运动 · 动态扫码 · 三圆对位',12,MUTED).pack(side='left',padx=24)
    def fullscreen(event=None):root.attributes('-fullscreen',not root.attributes('-fullscreen'))
    button(header,'退出',lambda:close()).pack(side='right')
    button(header,'全屏 F11',fullscreen).pack(side='right',padx=8)
    root.bind('<F11>',fullscreen);root.bind('<Escape>',lambda e:root.attributes('-fullscreen',False))
    status=tk.StringVar(value='本地预览 · 不连接设备' if preview else '等待连接')
    strip=tk.Frame(root,bg=PANEL,highlightbackground=LINE,highlightthickness=1);strip.pack(fill='x',padx=28,pady=(0,16))
    tk.Label(strip,textvariable=status,bg=PANEL,fg=ACCENT,font=('Microsoft YaHei UI',11),padx=18,pady=11,anchor='w').pack(fill='x')
    content=tk.Frame(root,bg=BG);content.pack(fill='both',expand=True,padx=28)
    side_outer=tk.Frame(content,bg=BG,width=330);side_outer.pack(side='right',fill='y',padx=(18,0));side_outer.pack_propagate(False)
    side_canvas=tk.Canvas(side_outer,bg=BG,highlightthickness=0)
    scroll=tk.Scrollbar(side_outer,orient='vertical',command=side_canvas.yview)
    scroll.pack(side='right',fill='y');side_canvas.pack(side='left',fill='both',expand=True)
    side_canvas.configure(yscrollcommand=scroll.set)
    sidebar=tk.Frame(side_canvas,bg=BG)
    side_window=side_canvas.create_window((0,0),window=sidebar,anchor='nw')
    sidebar.bind('<Configure>',lambda e:side_canvas.configure(scrollregion=side_canvas.bbox('all')))
    side_canvas.bind('<Configure>',lambda e:side_canvas.itemconfigure(side_window,width=e.width))
    image_panel=tk.Frame(content,bg=PANEL,highlightbackground=LINE,highlightthickness=1);image_panel.pack(side='left',fill='both',expand=True)
    image_header=tk.Frame(image_panel,bg=PANEL);image_header.pack(fill='x',padx=16,pady=12)
    image_title=label(image_header,'三圆识别结果',17);image_title.pack(side='left')
    image_mode=label(image_header,'去畸变图 / 结果标记',10,MUTED);image_mode.pack(side='right')
    canvas=tk.Canvas(image_panel,bg='#080d18',highlightthickness=0);canvas.pack(fill='both',expand=True,padx=12)
    image_note=label(image_panel,'等待电脑保存第一组图像；此处显示识别快照，不是实时视频',10,MUTED,anchor='w')
    image_note.pack(fill='x',padx=16,pady=10)
    controls=tk.Frame(image_panel,bg=PANEL);controls.pack(fill='x',padx=16,pady=(0,14))
    def load(force=False):
        nonlocal generation,last_request
        key=(str(batch),index,overlay)
        if batch is None or (key==last_request and not force):return
        generation+=1;version=generation;last_request=key
        path,frame,mark=batch,index,overlay
        def work():
            try:events.put(('image',(version,path,frame,*load_result(path,frame,mark))))
            except Exception as exc:events.put(('image_error',(version,str(exc))))
        threading.Thread(target=work,daemon=True).start()
    def step_frame(delta):
        nonlocal index
        index=(index+delta)%5;load()
    def previous_batch():
        nonlocal batch,follow,index
        files=list_batches()
        if not files:return
        pos=files.index(batch) if batch in files else -1
        batch=files[min(pos+1,len(files)-1)];follow=False;index=0;load()
    def latest():
        nonlocal follow,batch,index
        follow=True;files=list_batches()
        if files:batch=files[0];index=0;load()
    def toggle_overlay():
        nonlocal overlay
        overlay=not overlay;load();image_mode.config(text='去畸变图 / 结果标记' if overlay else '相机原始JPEG / 无标记')
    for text,fn in [('上一组',previous_batch),('最新结果',latest),('‹ 上一帧',lambda:step_frame(-1)),('下一帧 ›',lambda:step_frame(1)),('原图 / 标记',toggle_overlay)]:
        button(controls,text,fn).pack(side='left',padx=(0,7))
    def card(title):
        frame=tk.Frame(sidebar,bg=PANEL,highlightbackground=LINE,highlightthickness=1);frame.pack(fill='x',pady=(0,14))
        label(frame,title,11,MUTED,anchor='w').pack(fill='x',padx=18,pady=(10,6))
        return frame
    qr_card=card('02 / 任务二维码');qr=label(qr_card,'等待扫码',18,ACCENT,wraplength=290,justify='left',anchor='w');qr.pack(fill='x',padx=18,pady=(0,16))
    result_card=card('03 / 定位结果');accept=label(result_card,'等待结果',18);accept.pack(anchor='w',padx=18)
    correction=label(result_card,'前后 — mm\n左右 — mm',14,wraplength=290,justify='left');correction.pack(anchor='w',padx=18,pady=8)
    metrics=label(result_card,'五帧稳定性 —\n电脑处理 — ms',11,MUTED,justify='left');metrics.pack(anchor='w',padx=18,pady=(0,16))
    timing_card=card('04 / 处理耗时');timing=label(timing_card,'等待Jetson日志',14,ACCENT,justify='left');timing.pack(anchor='w',padx=18,pady=(0,15))
    label(sidebar,'绿圈：本帧中间圆心\n青十字：标定目标\n黄菱形：五帧平均圆心',10,MUTED,justify='left').pack(anchor='w',padx=4,pady=8)
    button(sidebar,'打开图像留档',lambda:os.startfile(ARCHIVE)).pack(fill='x',pady=8)
    log_frame=tk.Frame(root,bg=PANEL);log_frame.pack(fill='x',padx=28,pady=16)
    text=tk.Text(log_frame,height=2,bg=PANEL,fg=MUTED,relief='flat',font=('Consolas',10),wrap='word');text.pack(fill='x',padx=14,pady=10)
    footer=tk.Frame(root,bg=BG);footer.pack(fill='x',padx=28,pady=(0,16))
    label(footer,'人工接受的三圆标定 · 尚未完成独立精度验收  |  本界面不发车、不控制机构',10,MUTED).pack(side='left')
    def start():
        nonlocal busy
        if busy or preview:return
        busy=True;start_button.config(state='disabled');status.set('正在连接电脑视觉与Jetson…')
        def work():
            try:backend.deploy(lambda v:events.put(('log',v)));events.put(('log','服务已连接，等待主控请求'))
            except Exception as exc:events.put(('error',str(exc)))
            finally:events.put(('idle',None))
        threading.Thread(target=work,daemon=True).start()
    start_button=button(footer,'连接 / 启动服务',start);start_button.pack(side='right');start_button.configure(bg='#23314a',fg=TEXT,activebackground='#354b6b')
    if preview:start_button.config(state='disabled')
    def poll():
        while not closed.is_set():
            if not busy:
                try:events.put(('status',backend.read_status()))
                except Exception as exc:events.put(('error','Jetson离线：'+str(exc)))
            closed.wait(3)
    def draw(event=None):
        nonlocal photo
        if picture is None:return
        fit=picture.copy();fit.thumbnail((max(1,canvas.winfo_width()-24),max(1,canvas.winfo_height()-24)),Image.Resampling.LANCZOS)
        photo=ImageTk.PhotoImage(fit);canvas.delete('all');canvas.create_image(canvas.winfo_width()/2,canvas.winfo_height()/2,image=photo)
    canvas.bind('<Configure>',draw)
    def pump():
        nonlocal busy,picture,batch,last_status,last_request,task_view,qr_stamp,generation
        while not events.empty():
            kind,value=events.get()
            if kind=='idle':busy=False;start_button.config(state='normal')
            elif kind in ('log','error'):
                text.insert('end',value+'\n');text.see('end')
                if kind=='error':status.set(value[:140])
            elif kind=='status':
                last_status=value
                desired=select_task(task_view,value)
                if desired!=task_view:
                    task_view=desired;generation+=1;last_request=None;picture=None;canvas.delete('all');qr_stamp=0
                    image_title.config(text='动态扫码结果' if task_view=='qr' else '三圆识别结果')
                    image_note.config(text='等待当前任务图像；不显示其它任务旧画面')
                    for control in controls.winfo_children():control.config(state='disabled' if task_view=='qr' else 'normal')
                    accept.config(text='等待当前任务结果');correction.config(text='—');metrics.config(text='—');timing.config(text='等待当前任务耗时')
                    image_mode.config(text='扫码相机 / 识别快照' if task_view=='qr' else '去畸变图 / 结果标记')
                    if task_view=='station':load(force=True)
                status.set('Jetson '+value['service']+'   /   最近请求 '+str(value.get('command','—'))+('   /   扫码逐帧识别' if task_view=='qr' else '   /   三圆五帧并行'))
                qr.config(text=str(value.get('qr_result') or ('识别中' if value.get('qr_running') else '等待扫码')))
                text.delete('1.0','end');text.insert('end',value.get('log',''))
                import re
                found=re.findall(r'STATION_REMOTE id=[\w-]+ total_ms=(\d+) capture_ms=(\d+) transfer_compute_ms=(\d+)',value.get('log',''))
                if found and task_view=='station':
                    total,capture,remote=found[-1];timing.config(text=f'完整请求  {total} ms\n采图 {capture}  /  传输+处理 {remote}')
            elif kind=='image_error':
                version,message=value
                if version==generation:image_note.config(text=message);last_request=None
            elif kind=='image':
                version,path,frame,picture_value,data=value
                if version!=generation or task_view!='station':continue
                picture=picture_value;draw()
                stamp=time.strftime('%H:%M:%S',time.localtime(data.get('received_at',0)))
                image_note.config(text=f'{stamp} 保存的识别快照  ·  第 {frame+1} / 5 帧  ·  '+('跟随最新结果' if follow else '历史结果')+'  ·  '+data['request_id'][:8])
                accept.config(text='五帧识别通过' if data.get('ok') else '识别未通过',fg=ACCENT if data.get('ok') else '#ffbc72')
                mm=data.get('correction_mm')
                correction.config(text=('视觉建议修正\n前后 %+.2f mm\n左右 %+.2f mm'%tuple(mm)) if mm else '修正量不可用')
                import numpy as np
                points=data.get('centers',[])
                spread=np.ptp(points,axis=0) if len(points)==5 and all(p is not None for p in points) else None
                message=('圆心跨度 %.3f / %.3f px\n'%tuple(spread)) if spread is not None else ''
                message+='上传 %.0f ms\n电脑识别及保存 %.0f ms'%(data.get('upload_ms',0),data.get('compute_save_ms',0))
                if not data['profile_matches']:message+='\n标定已变更，未叠加旧坐标'
                metrics.config(text=message)
        if task_view=='qr':
            # 单文件原子快照保证图片与识别结果来自同一帧。
            try:
                import json,base64,io
                value=json.loads((ROOT/'output/qr-preview/latest.json').read_text(encoding='utf8'))
                if last_status and last_status.get('qr_result') and not last_status.get('qr_running'):
                    success_path=ROOT/'output/qr-preview/success.json'
                    if success_path.exists():
                        success=json.loads(success_path.read_text(encoding='utf8'))
                        if success.get('value')==last_status['qr_result']:value=success
                if value['time']!=qr_stamp:
                    qr_stamp=value['time'];picture=Image.open(io.BytesIO(base64.b64decode(value['jpeg']))).convert('RGB');draw()
                    image_mode.config(text='扫码相机 / 识别快照')
                    accept.config(text='本帧识别成功' if value.get('value') else '本帧未识别')
                    correction.config(text='扫码不产生位置修正');metrics.config(text='显示电脑收到的识别帧')
                age=max(0,time.time()-qr_stamp)
                image_note.config(text=time.strftime('%H:%M:%S',time.localtime(qr_stamp))+' 保存的扫码快照 · %.1f秒前 · '%age+str(value.get('value') or '本帧未识别到有效任务'))
            except (OSError,ValueError,KeyError):pass
        if follow and task_view=='station':
            files=list_batches()
            if files and files[0]!=batch:batch=files[0];load()
        if not closed.is_set():root.after(400,pump)
    def close():closed.set();root.destroy()
    root.protocol('WM_DELETE_WINDOW',close)
    latest();root.after(200,pump)
    if not preview:
        root.after(250,start);threading.Thread(target=poll,daemon=True).start()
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
                Path(str(snapshot)+'.layout.json').write_text(json.dumps(dict(
                    window=[root.winfo_width(),root.winfo_height()],
                    image=[canvas.winfo_width(),canvas.winfo_height()],
                    result_loaded=picture is not None, sidebar_width=sidebar.winfo_width(),
                    frame=index+1, controls_count=len(controls.winfo_children()),
                    result=accept.cget('text')),ensure_ascii=False,indent=2),encoding='utf8')
            finally:
                close()
        root.after(6000,save)
    root.mainloop()
