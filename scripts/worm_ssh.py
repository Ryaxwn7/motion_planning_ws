#!/usr/bin/env python3
"""Session-scoped robot SSH connections; passwords never enter command lines."""
from worm_address import address
import getpass
import os
from pathlib import Path
import shutil
import signal
import subprocess
import tempfile
import threading
import time


class RobotSSH:
    def __init__(self):
        self._password = None
        self._directory = tempfile.TemporaryDirectory(prefix="worm-ssh-")
        self._masters = []
        self._password_lock = threading.Lock()

    def _connected(self, options, target):
        return subprocess.run(['ssh'] + options + ['-O', 'check', target],
                              stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                              stderr=subprocess.DEVNULL, timeout=3).returncode == 0

    def _start(self, args, options, target, pass_fds=()):
        # Supervise a foreground master and return when its control socket is
        # usable. A forked -f master can keep sshpass's PTY/output pipes open,
        # even after authentication, so waiting for communicate() can hang.
        process = subprocess.Popen(args, stdin=subprocess.DEVNULL,
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                   pass_fds=pass_fds, start_new_session=True)
        deadline = time.monotonic() + 20
        try:
            while time.monotonic() < deadline:
                if self._connected(options, target):
                    self._masters.append(process)
                    return 0
                status = process.poll()
                if status is not None:
                    return status or 255
                time.sleep(.1)
        except BaseException:
            self._terminate(process)
            raise
        self._terminate(process)
        raise ValueError('SSH 连接超时，请检查机器人网络；未启动本次功能')

    @staticmethod
    def _terminate(process):
        if process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                process.wait()

    def password(self):
        with self._password_lock:
            if self._password is None:
                self._password = getpass.getpass('六台机器人共用 SSH 密码（本次菜单会话只输入一次）：')
            return self._password

    def _options(self, robot_id):
        if robot_id not in range(1, 7):
            raise ValueError('机器人编号必须为 1～6')
        return ['-S', str(Path(self._directory.name) / address(robot_id)),
                '-o', 'ConnectTimeout=8', '-o', 'StrictHostKeyChecking=accept-new',
                '-o', 'ServerAliveInterval=15', '-o', 'ServerAliveCountMax=3']

    @staticmethod
    def _target(robot_id):
        return 'wheeltec@'+address(robot_id)

    def command(self, robot_id, tty=True):
        """Authenticate once per host, reusing one password across all six hosts."""
        options = self._options(robot_id)
        target = self._target(robot_id)
        if not self._connected(options, target):
            start = ['ssh'] + options + ['-o', 'ControlMaster=yes',
                     '-o', 'ControlPersist=600', '-N']
            # Existing public-key or agent authentication needs no password.
            status = self._start(start + ['-o', 'BatchMode=yes', target], options, target)
            if status:
                if not shutil.which('sshpass'):
                    raise ValueError('单次密码登录需要 sshpass，请先安装 sshpass')
                password = self.password()
                secret = (password + '\n').encode()
                if len(secret) > 4096 or '\n' in password or '\r' in password:
                    self._password = None
                    raise ValueError('SSH 密码过长或含换行，请重新输入')
                read_fd, write_fd = os.pipe()
                try:
                    os.write(write_fd, secret)
                    os.close(write_fd)
                    write_fd = None
                    status = self._start(
                        ['sshpass', '-d', str(read_fd)] + start +
                        ['-o', 'BatchMode=no', '-o', 'NumberOfPasswordPrompts=1',
                         '-o', 'PreferredAuthentications=password,keyboard-interactive', target],
                        options, target, pass_fds=(read_fd,))
                finally:
                    os.close(read_fd)
                    if write_fd is not None:
                        os.close(write_fd)
                if status:
                    if status == 5:
                        self._password = None
                        raise ValueError('机器人 SSH 密码验证失败；下次操作将重新询问密码')
                    raise ValueError('无法连接 worm%d（SSH 状态 %d），请检查网络和主机密钥' %
                                     (robot_id, status))
        # Child terminals only attach to the authenticated connection. Never
        # prompt in multiple windows or expose the password in their environment.
        return ['ssh'] + (['-tt'] if tty else []) + options + [
            '-o', 'ControlMaster=no', '-o', 'BatchMode=yes', target]
