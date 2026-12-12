#!/usr/bin/env python3
"""Run driver, prepare, apply and check in order."""
import argparse
import errno
import getpass
import hashlib
import uuid
import json
import os
from pathlib import Path
import shlex
import socket
import sys

import paramiko
from worm_address import record


DRIVER_SHA256 = '23327c55f441466a4032d5c6ca5f3dfcda4a24054c31277c0ef17a9880e5ad92'


def driver(client, stage, rid, password):
    script = Path(__file__).with_name('worm_usb_driver.sh').read_text()
    args = ['bash', '-c', script, 'worm-driver', str(rid), stage]
    remote = '/tmp/worm-aic-'+uuid.uuid4().hex+'.deb'
    sftp = None
    try:
        if stage == 'driver':
            package = Path.home()/'Wifi-driver/aic8800fdrvpackage.deb'
            if hashlib.sha256(package.read_bytes()).hexdigest() != DRIVER_SHA256:
                raise ValueError('驱动包校验失败，预期 AIC8800 1.0.13 原始安装包')
            sftp = client.open_sftp()
            sftp.put(str(package), remote)
            args = ['sudo', '-S', '-p', ''] + args + [remote, DRIVER_SHA256]
        channel = client.get_transport().open_session()
        channel.settimeout(1200)
        channel.set_combine_stderr(True)
        channel.exec_command(shlex.join(args))
        if sftp is not None:
            channel.sendall((password+'\n').encode())
        channel.shutdown_write()
        for line in channel.makefile('rb'):
            print(line.decode('utf-8', 'replace').rstrip(), flush=True)
        if channel.recv_exit_status():
            raise RuntimeError('驱动检查或安装失败，请查看上方输出')
    finally:
        if sftp is not None:
            try:
                sftp.remove(remote)
            except OSError:
                print('请检查临时文件 '+remote, file=sys.stderr)
            sftp.close()


def connect_robot(client, host, password):
    for attempt in range(1, 4):
        try:
            sock = socket.create_connection((host, 22), timeout=10)
            break
        except OSError as exc:
            if not isinstance(exc, socket.timeout) and exc.errno not in (errno.EHOSTUNREACH, errno.ENETUNREACH, errno.ETIMEDOUT):
                raise
            if attempt == 3:
                raise RuntimeError('连接 {}:22 失败（3 次，{}），未执行远端命令，请检查 Wi-Fi 和路由器地址'.format(host, exc)) from exc
            print('{}:22 暂不可达，重试 {}/3'.format(host, attempt+1), flush=True)
    try:
        client.connect(host, sock=sock, username='wheeltec', password=password, timeout=10,
                       auth_timeout=12, banner_timeout=12, look_for_keys=False, allow_agent=False)
    except Exception:
        sock.close()
        raise


def migrate(stage, rid, password):
    path = record(rid)
    state = json.loads(path.read_text()) if path.exists() else {}
    old, new = ['192.168.1.%d' % (base+rid) for base in (140, 150)]
    if stage in ('apply', 'check') and not state.get('mac'):
        raise ValueError('请先运行 prepare 记录 USB MAC')
    host = new if stage in ('apply', 'check') else old
    if stage == 'prepare' and state.get('active'):
        raise ValueError('该车已迁移，请运行 check，无需重新 prepare')
    with paramiko.SSHClient() as client:
        client.load_host_keys(str(Path.home()/'.ssh/known_hosts'))
        keys = client.get_host_keys()
        if old not in keys:
            raise ValueError('请先用 ssh wheeltec@'+old+' 核对并保存原网卡主机密钥')
        if host == new:
            if new in keys and not any(keys.check(old, k) for k in keys[new].values()):
                raise ValueError('新地址已登记其他主机密钥，请检查路由器绑定')
            for kind, key in list(keys[old].items()):
                keys.add(new, kind, key)
        connect_robot(client, host, password)
        key = client.get_transport().get_remote_server_key()
        if not keys.check(old, key):
            raise ValueError('SSH 主机密钥与原地址不符')
        if stage in ('driver', 'driver-check'):
            return driver(client, stage, rid, password)
        src = Path(__file__).with_name('worm_usb_remote.py').read_text()
        cmd = 'sudo -S -p "" python3 -c '+shlex.quote(src)+' '+shlex.join(
            [stage, str(rid), state.get('mac', ''), state.get('machine', '')])
        stdin, stdout, stderr = client.exec_command(cmd, timeout=260)
        stdin.write(password+'\n')
        stdin.flush()
        stdin.channel.shutdown_write()
        try:
            raw = stdout.read().decode()
            err = stderr.read().decode()
        except socket.timeout as exc:
            raise RuntimeError('{} 已登录，等待 {} 返回超时，远端可能已部分执行'.format(host, stage)) from exc
        if stdout.channel.recv_exit_status():
            raise RuntimeError(err.strip()[-500:] or '远端配置失败')
        result = json.loads(raw)
        if stage == 'apply':
            # Save only the verified key, without rewriting unrelated known_hosts lines.
            known = Path.home()/'.ssh/known_hosts'
            existing = paramiko.HostKeys(str(known))
            if not existing.check(new, key):
                with known.open('a') as f:
                    f.write('\n%s %s %s\n' % (new, key.get_name(), key.get_base64()))
        if stage != 'check':
            result['active'] = stage == 'apply' or state.get('active', False)
            path.parent.mkdir(parents=True, exist_ok=True)
            tmp = path.with_suffix('.tmp')
            tmp.write_text(json.dumps(result, indent=2)+'\n')
            os.replace(tmp, path)
        print('worm%d  wlan1 MAC %s  当前 %s  预约 %s' % (rid, result['mac'], result['ip'], new))
        print(result['route'], result['boot'], result.get('backup',''), flush=True)
        if stage == 'check' and not result['ready']:
            raise ValueError('路由或 ROS 环境仍需核查')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=['driver-check','driver','prepare','apply','check'])
    parser.add_argument('robots', type=int, nargs='+', choices=range(1,7))
    args = parser.parse_args()
    password = getpass.getpass('wheeltec SSH/sudo 密码：')
    failed = False
    for rid in dict.fromkeys(args.robots):
        try:
            print('worm%d %s ...' % (rid, args.stage), flush=True)
            migrate(args.stage, rid, password)
        except Exception as exc:
            print('worm%d: %s' % (rid, exc), file=sys.stderr)
            failed = True
    sys.exit(int(failed))
