#!/usr/bin/env python3
"""Robot selection and scoped launch cleanup shared by menu and remote jobs."""
import re


def parse_robot_ids(value):
    if value.strip().lower() in ('all', '全部', '*'):
        return list(range(1, 7))
    parts = re.split(r'[\s,，、]+', value.strip())
    if not parts or any(not p.isdigit() or int(p) not in range(1, 7) for p in parts):
        raise ValueError('请输入 1～6 的编号，空格/逗号分隔，例如 1 3 4；全部请输入 all')
    return list(dict.fromkeys(int(p) for p in parts))


def stop_launch_parents(robot_ids, only_teleop=False):
    """Signal only roslaunch processes whose argv identifies a selected robot."""
    import os
    import re
    import signal
    stopped = []
    patterns = [re.compile(r'(?<![A-Za-z0-9_])robot_%d(?![A-Za-z0-9_])' % rid)
                for rid in robot_ids]
    for entry in os.listdir('/proc'):
        if not entry.isdigit():
            continue
        try:
            with open('/proc/%s/cmdline' % entry, 'rb') as f:
                args = [a.decode('utf-8', 'replace') for a in f.read().split(b'\0') if a]
            # Match the executable, not a shell's embedded Python source.
            if not any(os.path.basename(a) == 'roslaunch' for a in args[:2]):
                continue
            if only_teleop and not any(a.endswith('.launch') and 'teleop' in a for a in args):
                continue
            if any(p.search(' '.join(args)) for p in patterns):
                os.kill(int(entry), signal.SIGINT)
                stopped.append(int(entry))
        except (IOError, OSError):
            pass
    return stopped
