"""切换 Jetson Wi-Fi，失败定时回退。仅改网络，不部署视觉。"""
import argparse
import concurrent.futures
import getpass
import ipaddress
import json
import shlex
import socket
import time
import uuid
from pathlib import Path
import paramiko
import motion_vision_ui as ui
from deploy_dual_camera_calibration import Pinned


def discover(network):
    def probe(ip):
        try:
            with socket.create_connection((str(ip),22),.4):return str(ip)
        except OSError:return None
    with concurrent.futures.ThreadPoolExecutor(max_workers=24) as pool:
        return [ip for ip in pool.map(probe,network.hosts()) if ip]


def login(ip,password):
    c=paramiko.SSHClient();c.set_missing_host_key_policy(Pinned())
    try:
        c.connect(ip,username='rylantu',password=password,timeout=2,auth_timeout=3,
                  banner_timeout=3,allow_agent=False,look_for_keys=False)
        return c
    except Exception:
        c.close();raise


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ssid',default='Tu')
    parser.add_argument('--old-host',default='192.168.137.168')
    parser.add_argument('--subnet',default='192.168.31.0/24')
    parser.add_argument('--device',default='wlan0')
    args=parser.parse_args()
    network=ipaddress.ip_network(args.subnet)
    if network.version!=4 or network.num_addresses>256 or not network.is_private:
        parser.error('只允许指定一个私有 IPv4 /24 或更小网段')
    ui.HOST=str(ipaddress.ip_address(args.old_host))
    c,password=ui.connect()  # 先连通旧地址；失败时绝不改网络。
    q=shlex.quote
    try:
        device=q(args.device)
        old=ui.command(c,password,'nmcli -g GENERAL.CON-UUID device show '+device).strip()
        uuid.UUID(old)
        wifi_password=getpass.getpass('新 Wi-Fi 密码（不显示、不写入电脑文件）: ')
        if not 8<=len(wifi_password)<=63:raise ValueError('WPA 密码长度应为 8～63')
        run=uuid.uuid4().hex
        folder='/tmp/swust-wifi-'+run
        unit='swust-wifi-rollback-'+run
        new_uuid=str(uuid.uuid4())
        ui.command(c,password,'mkdir -m 700 '+folder)
        rollback='#!/bin/sh\nif [ ! -f '+folder+'/confirmed ]; then\n nmcli -w 30 con up uuid '+q(old)+' ifname '+device+'\nfi\n'
        switch=('#!/bin/sh\ntrap '+q('rm -f '+folder+'/switch.sh')+' EXIT\nset -e\n'
                'nmcli con add type wifi ifname '+device+' con-name '+q('SWUST-'+args.ssid+'-'+run[:8])+
                ' ssid '+q(args.ssid)+' connection.uuid '+q(new_uuid)+' connection.autoconnect no >/dev/null\n'
                'nmcli con modify uuid '+q(new_uuid)+' wifi-sec.key-mgmt wpa-psk wifi-sec.psk '+q(wifi_password)+
                ' ipv4.method auto ipv6.method auto 802-11-wireless.powersave 2 >/dev/null\n'
                'nmcli -w 30 con up uuid '+q(new_uuid)+' ifname '+device+' >/dev/null\n')
        with c.open_sftp() as ftp:
            for name,body in [('rollback.sh',rollback),('switch.sh',switch)]:
                with ftp.file(folder+'/'+name,'w') as f:f.write(body)
                ftp.chmod(folder+'/'+name,0o700)
        ui.command(c,password,'systemd-run --unit='+unit+' --on-active=180s /bin/sh '+folder+'/rollback.sh',True)
        ui.command(c,password,'systemctl is-active '+unit+'.timer',True)
        print('已设置 180 秒回退，正在切换；保持电脑热点开启。',flush=True)
        ui.command(c,password,'systemd-run --unit=swust-wifi-switch-'+run+' /bin/sh '+folder+'/switch.sh',True)
    finally:c.close()
    deadline=time.monotonic()+100
    while time.monotonic()<deadline:
        for ip in discover(network):
            try:target=login(ip,password)
            except Exception:continue
            try:
                active=ui.command(target,password,'nmcli -g GENERAL.CON-UUID device show '+device).strip()
                if active!=new_uuid:continue
                # 核验设备主机密钥及新 Wi-Fi 配置，不把其他 SSH 设备误当成 Jetson。
                ui.command(target,password,'systemctl is-active '+unit+'.timer',True)
                ui.command(target,password,'touch '+folder+'/confirmed && systemctl stop '+unit+'.timer',True)
                ui.command(target,password,'nmcli con modify uuid '+q(new_uuid)+' connection.autoconnect yes connection.autoconnect-priority 20',True)
                out=Path(__file__).resolve().parents[1]/'output/router-connection.json'
                out.write_text(json.dumps(dict(host=ip,ssid=args.ssid,subnet=str(network),
                                               confirmed_at=time.time()),ensure_ascii=False,indent=2),encoding='utf8')
                print('切换成功，已核验 Jetson SSH：'+ip+'；回退已取消。')
                print('视觉服务地址尚未迁移；本脚本不修改视觉部署。')
                return
            finally:target.close()
        time.sleep(3)
    print('未确认新网络连接，保留自动回退；切换开始约 180 秒后将尝试连回电脑热点。')
    raise SystemExit(2)


if __name__=='__main__':
    try:main()
    except (OSError,ValueError,paramiko.SSHException,RuntimeError) as exc:
        print('连接/核验未完成：'+type(exc).__name__+'。若已显示回退定时器启用，请保持原热点开启等待回退。')
        raise SystemExit(1)
