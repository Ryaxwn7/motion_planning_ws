#!/usr/bin/env python3
"""Verify robot login reuse without contacting robots or running commands."""
import os
from pathlib import Path
import subprocess
import tempfile
import time
import unittest
from unittest.mock import patch

from worm_ssh import RobotSSH


class RobotSSHTests(unittest.TestCase):
    def setUp(self):
        state = tempfile.TemporaryDirectory()
        self.addCleanup(state.cleanup)
        isolated = patch("worm_address.STATE", Path(state.name))
        isolated.start()
        self.addCleanup(isolated.stop)
        self.ssh = RobotSSH()
        self.addCleanup(self.ssh._directory.cleanup)
        self.addCleanup(lambda: [self.ssh._terminate(p) for p in self.ssh._masters])

    def test_one_password_for_six_hosts_and_reconnect(self):
        connected = set()
        passwords = []
        calls = []

        def start(args, options, target, **kwargs):
            calls.append(args)
            if args[0] == 'sshpass':
                fd = int(args[2])
                self.assertEqual(kwargs['pass_fds'], (fd,))
                passwords.append(os.read(fd, 4096))
                connected.add(args[-1])
                return 0
            return 255

        with patch.object(self.ssh, '_connected', side_effect=lambda opts, target: target in connected), \
                patch.object(self.ssh, '_start', side_effect=start), \
                patch('worm_ssh.shutil.which', return_value='/usr/bin/sshpass'), \
                patch('worm_ssh.getpass.getpass', return_value='test-shared-secret') as prompt:
            for rid in range(1, 7):
                command = self.ssh.command(rid)
                self.assertEqual(command[-1], 'wheeltec@192.168.1.%d' % (140+rid))
                self.assertIn('BatchMode=yes', command)
                self.assertIn('ControlMaster=no', command)
            self.ssh.command(4)
            self.assertEqual(len(passwords), 6)
            connected.remove('wheeltec@192.168.1.144')
            self.ssh.command(4)
            prompt.assert_called_once()
        self.assertEqual(passwords, [b'test-shared-secret\n'] * 7)
        self.assertNotIn('test-shared-secret', repr(calls))

    def test_failed_password_is_not_reused(self):
        with patch.object(self.ssh, '_connected', return_value=False), \
                patch.object(self.ssh, '_start', side_effect=[255, 5]), \
                patch('worm_ssh.shutil.which', return_value='/usr/bin/sshpass'), \
                patch('worm_ssh.getpass.getpass', return_value='incorrect'):
            with self.assertRaisesRegex(ValueError, '密码验证失败'):
                self.ssh.command(4)
        self.assertIsNone(self.ssh._password)

    def test_existing_connection_does_not_prompt(self):
        with patch.object(self.ssh, '_connected', return_value=True), \
                patch('worm_ssh.getpass.getpass') as prompt:
            self.ssh.command(6)
            prompt.assert_not_called()

    def test_public_key_login_does_not_prompt(self):
        with patch.object(self.ssh, '_connected', return_value=False), \
                patch.object(self.ssh, '_start', return_value=0), \
                patch('worm_ssh.getpass.getpass') as prompt:
            self.ssh.command(5)
            prompt.assert_not_called()

    def test_timeout_closes_password_pipe(self):
        descriptors = []

        def start(args, options, target, **kwargs):
            if args[0] == 'sshpass':
                descriptors.append(int(args[2]))
                raise subprocess.TimeoutExpired(args, 30)
            return 255

        with patch.object(self.ssh, '_connected', return_value=False), \
                patch.object(self.ssh, '_start', side_effect=start), \
                patch('worm_ssh.shutil.which', return_value='/usr/bin/sshpass'), \
                patch('worm_ssh.getpass.getpass', return_value='test-secret'):
            with self.assertRaises(subprocess.TimeoutExpired):
                self.ssh.command(4)
        with self.assertRaises(OSError):
            os.fstat(descriptors[0])

    def test_invalid_robot_does_not_connect(self):
        with patch('worm_ssh.subprocess.run') as run:
            for rid in (0, 7):
                with self.assertRaises(ValueError):
                    self.ssh.command(rid)
            run.assert_not_called()

    def test_ready_socket_returns_while_authentication_process_is_alive(self):
        # Real local processes and real sshpass PTY authentication reproduce a
        # persistent SSH master, without a robot, SSH server or network access.
        with tempfile.TemporaryDirectory() as folder:
            fake = Path(folder)/'ssh'
            fake.write_text('''#!/usr/bin/env python3
import os,sys,time,termios
from pathlib import Path
a=sys.argv[1:]
p=Path(a[a.index('-S')+1])
if '-O' in a:
 try:
  os.kill(int(p.read_text()),0)
  sys.exit(0)
 except (OSError,ValueError): sys.exit(255)
if 'BatchMode=yes' in a: sys.exit(255)
with open('/dev/tty','w') as tty:
 settings=termios.tcgetattr(tty)
 settings[3] &= ~termios.ECHO
 termios.tcsetattr(tty,termios.TCSANOW,settings)
 tty.write('Password: ');tty.flush()
with open('/dev/tty','r') as tty:
 password=tty.readline().rstrip('\\n')
if password!='synthetic-shared-password': sys.exit(255)
p.write_text(str(os.getpid()))
time.sleep(60)
''')
            fake.chmod(0o700)
            with patch.dict(os.environ, PATH=folder+os.pathsep+os.environ['PATH']), \
                    patch('worm_ssh.getpass.getpass', return_value='synthetic-shared-password') as prompt:
                started = time.monotonic()
                self.ssh.command(3)
                self.ssh.command(4)
                self.ssh.command(3)
                self.assertLess(time.monotonic()-started, 8)
                prompt.assert_called_once()
                self.assertEqual(len(self.ssh._masters), 2)
                self.assertTrue(all(p.poll() is None for p in self.ssh._masters))


if __name__ == '__main__':
    unittest.main()
