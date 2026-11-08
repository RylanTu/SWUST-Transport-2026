"""正式启动的本地验收。使用合成标定、临时服务目录，不连接Jetson或电机。"""

import copy
import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from formal_vision_release import prepare, check_worker, deploy
from formal_vision_entry import verify_release, check_devices
from test_motion_calibration import fixture, hand_samples, held_samples, evidence


class ReleaseTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="formal-test-")
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        model, k = fixture(self.root)
        hand_samples(model, k)
        held_samples(model)
        model.record_evidence(evidence())
        model.export("dynamic")
        model.export("held")
        self.token = self.root / "token"
        self.token.write_text("test-only-token-never-deploy" * 2)
        self.folder = prepare(
            self.root / "dynamic_pick_calibration.json",
            self.root / "held_station_calibration.json",
            self.token,
            "http://192.168.137.1:18978",
            self.root / "releases",
        )
        self.manifest = json.loads((self.folder / "release.json").read_text())

    def test_release_validates_with_actual_loaders_and_detects_tamper(self):
        self.assertEqual(
            verify_release(self.folder)["release"], self.manifest["release"]
        )
        with (self.folder / "dynamic_pick_calibration.json").open("a") as f:
            f.write(" ")
        with self.assertRaisesRegex(ValueError, "摘要"):
            verify_release(self.folder)

    def test_wrong_usb_binding_rejected_before_package_created(self):
        p = self.root / "held_station_calibration.json"
        data = json.loads(p.read_text(encoding="utf8"))
        data["calibration_report"]["binding"]["device"] = "/dev/video0"
        p.write_text(json.dumps(data), encoding="utf8")
        with self.assertRaisesRegex(ValueError, "绑定"):
            prepare(
                self.root / "dynamic_pick_calibration.json",
                p,
                self.token,
                "http://192.168.137.1:18978",
                self.root / "bad",
            )
        self.assertFalse((self.root / "bad").exists())

    def test_worker_digest_and_serial_ownership_must_match(self):
        health = dict(
            version="calibrated-worker-v3",
            capabilities=["dynamic-v2"],
            dynamic_calibration_sha256=self.manifest["dynamic_digest"],
            serial_owner=False,
        )
        check_worker(health, self.manifest)
        for change in (
            dict(version="old"),
            dict(capabilities=[]),
            dict(serial_owner=True),
            dict(dynamic_calibration_sha256="old"),
        ):
            with self.assertRaises(ValueError):
                check_worker(dict(health, **change), self.manifest)

    @unittest.skipUnless(os.name == 'nt', 'PowerShell一键入口在Windows电脑运行')
    def test_actual_one_click_local_only_starts_matching_worker(self):
        """启动真实PC识别服务，用本机HTTP验收，结束仅关闭本次启动的进程。"""
        import socket
        from urllib.request import Request, urlopen
        # 项目统一使用PowerShell 7，测试与现有启动环境一致。
        shell = shutil.which('pwsh') or str(Path.home()/'.cache/codex-runtimes/codex-primary-runtime/dependencies/native/powershell/pwsh.exe')
        with socket.socket() as reserve:
            reserve.bind(('127.0.0.1', 0))
            port = reserve.getsockname()[1]
        output = self.root/'one-click'
        command = [shell, '-NoProfile', '-File', str(ROOT/'tools/start_formal_vision.ps1'),
                   '-LocalOnly', '-DynamicCalibrationPath', str(self.root/'dynamic_pick_calibration.json'),
                   '-HeldCalibrationPath', str(self.root/'held_station_calibration.json'),
                   '-TokenPath', str(self.token), '-ReleaseRoot', str(output),
                   '-WorkerUrl', 'http://127.0.0.1:'+str(port)]
        try:
            # 常驻worker会继承Windows句柄；使用日志文件，不等待后代关闭PIPE才能返回。
            log = self.root/'one-click.log'
            with log.open('wb') as stream:
                run = subprocess.run(command, cwd=ROOT, stdout=stream, stderr=subprocess.STDOUT,
                                     timeout=50, env=dict(os.environ, PYTHONUTF8='1'))
            self.assertEqual(run.returncode, 0, log.read_text(encoding='utf8', errors='replace'))
            releases = list(output.iterdir())
            self.assertEqual(len(releases), 1)
            manifest = json.loads((releases[0]/'release.json').read_text())
            req = Request('http://127.0.0.1:'+str(port)+'/health',
                          headers={'Authorization':'Bearer '+self.token.read_text()})
            with urlopen(req, timeout=3) as response:
                check_worker(json.load(response), manifest)
        finally:
            # PID文件只由当前脚本启动的子进程产生，不会结束预先存在的服务。
            for pid_file in output.glob('*/pc-worker.pid'):
                subprocess.run(['taskkill.exe', '/PID', str(int(pid_file.read_text())), '/T', '/F'],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=8)

    def test_camera_mode_failure_closes_capture(self):
        import numpy as np

        cap = Mock()
        cap.read.return_value = (True, np.zeros((480, 640, 3), np.uint8))
        with patch("os.path.exists", return_value=True), patch(
            "qr_capture.configure_qr_exposure"
        ):
            with self.assertRaisesRegex(ValueError, "原图模式"):
                check_devices(
                    dict(qr="/q", gripper="/g", station="/s"),
                    opener=Mock(return_value=cap),
                )
        cap.release.assert_called_once()

    def test_failed_remote_install_closes_connection_without_password_in_command(self):
        client = Mock()
        stream = Mock()
        stream.read.return_value = b"install failed"
        stream.channel.recv_exit_status.side_effect = [0, 1]
        client.exec_command.return_value = (Mock(), stream, Mock())
        client.open_sftp.return_value.__enter__ = Mock(return_value=Mock())
        client.open_sftp.return_value.__exit__ = Mock(return_value=False)
        with self.assertRaisesRegex(RuntimeError, "install failed"):
            deploy(
                self.folder,
                "offline.invalid",
                "test",
                "never-log-this",
                True,
                lambda: client,
            )
        client.close.assert_called_once()
        self.assertTrue(
            all(
                "never-log-this" not in c.args[0]
                for c in client.exec_command.call_args_list
            )
        )
        stream.channel.set_combine_stderr.assert_called_with(True)

    def shell_install(self, fail=False):
        """运行真实安装脚本的路径替换副本，systemctl/设备就绪探针均为本地替身。

        保留停止、备份、trap回退、健康检查和enable/disable的原控制流。
        只替换权限检查、系统路径、Python位置、PID存活探针，不触碰系统目录。
        """
        bash = Path("D:/Git/bin/bash.exe") if os.name == "nt" else Path("/bin/bash")
        if not bash.exists():
            self.skipTest("需要Git Bash或/bin/bash执行安装回退测试")
        system = self.root / "system"
        system.mkdir()
        unit = system / "swust-vision.service"
        unit.write_text("previous-service-unit")
        target = self.root / "opt" / "releases" / self.manifest["release"]
        state = self.root / "services.json"
        original = {
            s: dict(
                active=s == "swust-dual-camera-calibration", enabled=s != "swust-vision"
            )
            for s in (
                "swust-vision",
                "swust-dual-camera-calibration",
                "swust-station-motion-test",
                "swust-flow-raw-capture",
                "swust-stop-trace-test",
            )
        }
        state.write_text(json.dumps(original))
        emulator = self.root / "systemctl.py"
        emulator.write_text(
            """import json,os,sys
from pathlib import Path
p=Path(os.environ['MOCK_STATE']);d=json.loads(p.read_text())
args=[a for a in sys.argv[1:] if a!='--quiet'];cmd=args[0]
if cmd=='daemon-reload':sys.exit(0)
s=args[1];code=0
if cmd=='is-active':print('active' if d[s]['active'] else 'inactive');code=0 if d[s]['active'] else 3
elif cmd=='is-enabled':print('enabled' if d[s]['enabled'] else 'disabled');code=0 if d[s]['enabled'] else 1
elif cmd=='cat':print('mock unit')
elif cmd in ('enable','disable'):d[s]['enabled']=cmd=='enable'
elif cmd in ('start','stop'):
 if cmd=='start' and s=='swust-vision':
  if os.environ['MOCK_FAIL']=='1':sys.exit(1)
  t=Path(os.environ['MOCK_TARGET']);m=json.loads((t/'release.json').read_text())
  (t/'ready.json').write_text(json.dumps(dict(release=m['release'],dynamic_digest=m['dynamic_digest'],baud=115200,pid=42)))
 d[s]['active']=cmd=='start'
else:raise RuntimeError(args)
p.write_text(json.dumps(d));sys.exit(code)
""",
            encoding="utf8",
        )

        def unix(path):
            value = Path(path).resolve().as_posix()
            return "/" + value[0].lower() + value[2:] if os.name == "nt" else value

        import shlex

        binary = self.root / "bin"
        binary.mkdir()
        shim = binary / "systemctl"
        shim.write_text(
            "#!/usr/bin/env bash\nexec "
            + shlex.quote(unix(sys.executable))
            + " "
            + shlex.quote(unix(emulator))
            + ' "$@"\n',
            encoding="utf8",
            newline="\n",
        )
        shim.chmod(0o755)
        script = (ROOT / "tools/formal_vision_install.sh").read_text(encoding="utf8")
        script = script.replace('test "$EUID" = 0', ": # 本地替身不需要root")
        script = script.replace("/opt/swust-vision", unix(self.root / "opt")).replace(
            "/etc/systemd/system", unix(system)
        )
        script = script.replace("/usr/bin/python3", shlex.quote(unix(sys.executable)))
        script = script.replace(
            "os.kill(r['pid'],0)", "assert r['pid']==42 # PID存活探针替身"
        )
        runner = self.root / "test-install.sh"
        runner.write_text(script, encoding="utf8", newline="\n")
        env = dict(
            os.environ,
            MOCK_STATE=str(state),
            MOCK_TARGET=str(target),
            MOCK_FAIL=str(int(fail)),
            PATH=str(binary) + os.pathsep + os.environ["PATH"],
            PYTHONUTF8="1",
        )
        process = subprocess.run(
            [str(bash), unix(runner), unix(self.folder), "1"],
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=40,
        )
        log = process.stdout.decode("utf8", "replace")
        return process.returncode, log, json.loads(state.read_text()), original, unit

    def test_install_success_commits_only_after_health_check(self):
        code, log, state, _, unit = self.shell_install()
        self.assertEqual(code, 0, log)
        self.assertEqual(state["swust-vision"], dict(active=True, enabled=True))
        self.assertTrue(
            all(
                not r["active"] and not r["enabled"]
                for s, r in state.items()
                if s != "swust-vision"
            )
        )
        self.assertIn(self.manifest["release"], unit.read_text())

    def test_install_failure_restores_previous_unit_and_services(self):
        code, log, state, original, unit = self.shell_install(fail=True)
        self.assertNotEqual(code, 0, log)
        self.assertIn("已恢复原服务配置", log)
        self.assertEqual(state, original, log)
        self.assertEqual(unit.read_text(), "previous-service-unit")


if __name__ == "__main__":
    unittest.main()
