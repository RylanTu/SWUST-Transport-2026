"""现场集中采集窗口，样本分组保留在电脑和 Jetson 上。"""
import json
from pathlib import Path
import queue
import shlex
import threading
import time
import tkinter as tk
from tkinter import ttk
import uuid

from motion_vision_ui import ROOT, connect, command


def recording(enabled, log):
    client, password = connect()
    try:
        flag = "/home/rylantu/vision/material-dataset-active.json"
        with client.open_sftp() as ftp:
            if enabled:
                release = command(client, password,
                    "systemctl show swust-raw-pick-trial -p WorkingDirectory --value").strip()
                with ftp.open(release + "/raw_pick_archive.py") as stream:
                    source = stream.read().decode("utf8")
                if "material-dataset-active.json" not in source:
                    raise RuntimeError("请先在主面板点击启动视觉，更新采集支持")
                batch = "run-" + time.strftime("%Y%m%d-%H%M%S") + "-" + uuid.uuid4().hex[:8]
                with ftp.open(flag + ".tmp", "w") as stream:
                    stream.write(json.dumps(dict(batch=batch)))
                command(client, password, "mv " + shlex.quote(flag + ".tmp") + " " + shlex.quote(flag))
                log("抓取全程保存已开启 " + batch)
            else:
                try:
                    ftp.remove(flag)
                except FileNotFoundError:
                    pass
                log("抓取全程保存已关闭")
    finally:
        client.close()


def download_recordings(log):
    client, password = connect()
    try:
        base = "/home/rylantu/vision/material-datasets"
        with client.open_sftp() as ftp:
            for batch in ftp.listdir(base):
                if Path(batch).name != batch or not batch.startswith("run-"):
                    continue
                local = ROOT / "output/material-datasets" / batch
                local.mkdir(parents=True, exist_ok=True)
                for entry in ftp.listdir_attr(base + "/" + batch):
                    name = entry.filename
                    if Path(name).name != name or not name.endswith((".jpg", ".json")):
                        continue
                    target = local / name
                    if target.exists() and target.stat().st_size == entry.st_size:
                        continue
                    temporary = target.with_suffix(target.suffix + ".partial")
                    ftp.get(base + "/" + batch + "/" + name, str(temporary))
                    temporary.replace(target)
            log("抓取样本已取回 " + str(ROOT / "output/material-datasets"))
    finally:
        client.close()


def capture_batch(color, stage, exposures, seconds, log):
    client, password = connect()
    batch = time.strftime("%Y%m%d-%H%M%S") + "-" + uuid.uuid4().hex[:8]
    remote = "/home/rylantu/vision/material-datasets/" + batch
    local = ROOT / "output/material-datasets" / batch
    service = "swust-raw-pick-trial"
    try:
        release = command(client, password,
                          "systemctl show " + service + " -p WorkingDirectory --value").strip()
        if not release.startswith("/home/rylantu/vision/raw-pick-trial-"):
            raise RuntimeError("当前试抓服务路径不匹配")
        # 活跃抓取不能被采样操作打断。
        with client.open_sftp() as ftp:
            with ftp.open(release + "/trial-status.json") as stream:
                state = json.load(stream)
            if state.get("visual_phase") == "raw_pick":
                raise RuntimeError("抓取正在执行，请等本次抓取结束后采集")
            ftp.put(str(ROOT / "vision/material_dataset_capture.py"),
                    release + "/material_dataset_capture.py")
            ftp.put(str(ROOT / "vision/archive_storage.py"), release + "/archive_storage.py")
        args = ["python3", "material_dataset_capture.py", "--output", remote,
                "--color", color, "--stage", stage, "--exposures", exposures,
                "--seconds", str(seconds)]
        shell = (
            "set -e; systemctl is-active --quiet " + service + "; "
            "trap 'systemctl start " + service + "' EXIT; "
            "systemctl stop " + service + "; cd " + shlex.quote(release) + "; "
            "timeout 210s " + " ".join(shlex.quote(arg) for arg in args)
        )
        # 较长拍摄使用独立通道超时，异常时 shell trap 恢复原视觉服务。
        stdin, stdout, stderr = client.exec_command(
            "sudo -S -p '' flock -n /run/swust-material-capture.lock bash -c "
            + shlex.quote(shell), timeout=230)
        stdin.write(password + "\n")
        stdin.flush()
        stdout.channel.set_combine_stderr(True)
        for line in stdout:
            if line.startswith(("CAPTURE", "ARCHIVE_PAUSED")):
                log(line.strip())
        if stdout.channel.recv_exit_status():
            raise RuntimeError("采集失败，已请求恢复视觉服务；远端保留已采样本 " + remote)
        local.mkdir(parents=True, exist_ok=False)
        with client.open_sftp() as ftp:
            for name in ftp.listdir(remote):
                if Path(name).name == name and name.endswith((".jpg", ".json")):
                    ftp.get(remote + "/" + name, str(local / name))
            for name in ("dynamic_pick_calibration.trial.json", "camera_bindings.py"):
                ftp.get(release + "/" + name, str(local / name))
        command(client, password, "systemctl is-active " + service)
        log("已保存 " + str(local))
    finally:
        client.close()


def main():
    root = tk.Tk()
    root.title("物块集中采集")
    root.geometry("700x650")
    events = queue.Queue()
    colors = {"全部": "all", "绿色": "4", "浅蓝": "6", "蓝色": "3",
              "黑色": "5", "红色": "1", "黄色": "2"}
    stages = {"总览": "overview", "细定位": "precise", "空盘对照": "empty"}
    modes = {"自动曝光": "0", "追踪曝光 1.5ms": "1500",
             "自动＋0.8／1.5／2.2／3ms": "0,800,1500,2200,3000"}
    variables = []
    for title, choices in (("物块", colors), ("位置标签", stages), ("曝光", modes)):
        ttk.Label(root, text=title).pack(anchor="w", padx=18, pady=(8, 0))
        variable = tk.StringVar(value=next(iter(choices)))
        ttk.Combobox(root, textvariable=variable, values=list(choices),
                     state="readonly").pack(fill="x", padx=18)
        variables.append(variable)
    ttk.Label(root, text="先用主控把夹爪移到所选位置并停稳，再开始采集。\n"
                        "每档采 3 秒，约 10 帧/秒；自动保存原图、曝光和颜色标签。").pack(
                            anchor="w", padx=18, pady=12)
    continuous = tk.BooleanVar(value=False)
    ttk.Checkbutton(root, text="连续采集当前设置（完成一组后继续）",
                    variable=continuous).pack(anchor="w", padx=18)
    output = tk.Text(root, height=9)
    output.pack(fill="both", expand=True, padx=18, pady=8)
    busy = False
    stop = threading.Event()
    def background(function, *args):
        def work():
            try:
                function(*args, log=lambda text: events.put(text))
            except Exception as exc:
                events.put("错误 " + str(exc))
        threading.Thread(target=work, daemon=False).start()
    row = ttk.Frame(root)
    row.pack(fill="x", padx=18)
    ttk.Button(row, text="开启抓取全程保存", command=lambda: background(recording, True)).pack(side="left")
    ttk.Button(row, text="关闭全程保存", command=lambda: background(recording, False)).pack(side="left")
    ttk.Button(row, text="取回抓取样本", command=lambda: background(download_recordings)).pack(side="left")
    def start():
        nonlocal busy
        if busy:
            return
        busy = True
        stop.clear()
        settings = (colors[variables[0].get()], stages[variables[1].get()],
                    modes[variables[2].get()], 3)
        repeat = continuous.get()
        start_button.configure(state="disabled")
        def work():
            try:
                while not stop.is_set():
                    capture_batch(*settings, log=lambda text: events.put(text))
                    if not repeat:
                        break
            except Exception as exc:
                events.put("错误 " + str(exc))
            finally:
                events.put(None)
        threading.Thread(target=work, daemon=False).start()
    start_button = ttk.Button(root, text="开始采集", command=start)
    start_button.pack(fill="x", padx=18)
    ttk.Button(root, text="本组结束后停止", command=stop.set).pack(fill="x", padx=18, pady=8)
    def poll():
        nonlocal busy
        while not events.empty():
            value = events.get()
            if value is None:
                busy = False
                start_button.configure(state="normal")
            else:
                output.insert("end", value + "\n")
                output.see("end")
        root.after(150, poll)
    def close():
        stop.set()
        if busy:
            output.insert("end", "正在结束本组并恢复视觉服务，请等待。\n")
        else:
            root.destroy()
    root.protocol("WM_DELETE_WINDOW", close)
    poll()
    root.mainloop()


if __name__ == "__main__":
    main()
