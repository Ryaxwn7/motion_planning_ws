#!/usr/bin/env python3
"""Incremental, backed-up communication patches; never starts ROS or enables motion."""
from worm_address import address
import argparse
import datetime
import getpass
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import stat
import xml.etree.ElementTree as ET

import paramiko

ROOT = Path(__file__).resolve().parents[1]
TF_FILE = 'src/turn_on_wheeltec_robot/launch/robot_model_visualization.launch'
SCAN_FILE = 'src/rplidar_ros/src/node.cpp'
AMCL_FILE = 'src/turn_on_wheeltec_robot/scripts/amcl_periodic_scan.py'
BRINGUP_FILE = 'src/turn_on_wheeltec_robot/launch/worm_gather_bringup.launch'


def patch_tf_isolation(text):
    root = ET.fromstring(text)
    if not any(n.get('name') == 'isolate_robot_tf' for n in root.findall('arg')):
        text, count = re.subn(r'(<arg\b[^>]*\bname="robot_name"[^>]*/>)',
                              r'\1\n  <arg name="isolate_robot_tf" default="true" />', text, count=1)
        if count != 1:
            raise ValueError('Missing robot_name launch argument')
    root = ET.fromstring(text)
    groups = [n for n in root.findall('group') if n.get('ns') == '$(arg robot_name)']
    if len(groups) != 1:
        raise ValueError('Expected one vehicle namespace group')
    existing = {n.get('from'): n.get('to') for n in groups[0].findall('remap')}
    additions = []
    for topic in ['tf', 'tf_static']:
        target = "$(eval '/' + arg('robot_name') + '/"+topic+"' if arg('isolate_robot_tf') else '/"+topic+"')"
        if '/'+topic in existing:
            if existing['/'+topic] != target:
                raise ValueError('Custom TF remapping requires manual review')
        else:
            additions.append('    <remap from="/'+topic+'" to="'+target+'" />')
    if additions:
        text, count = re.subn(r'(<group\s+ns="\$\(arg robot_name\)"\s*>)',
                              lambda m: m[0]+'\n'+'\n'.join(additions), text, count=1)
        if count != 1:
            raise ValueError('Unsupported namespace group formatting')
    ET.fromstring(text)
    return text


def patch_static_tf(text):
    """Retain XML formatting, conditions, frames and each vehicle's exact geometry."""
    before = ET.fromstring(text)
    geometry = [n.get('args') for n in before.iter('node')
                if n.get('type') == 'static_transform_publisher']
    def replace(match):
        tag = match.group(0)
        if ET.fromstring(tag).get('type') != 'static_transform_publisher':
            return tag
        node = ET.fromstring(tag)
        if node.get('pkg') == 'tf2_ros':
            return tag
        if node.get('pkg') != 'tf':
            raise ValueError('Unknown static TF publisher package')
        args = node.get('args', '')
        new_args, count = re.subn(r'\s+\d+(?:\.\d+)?\s*$', '', args)
        # Mask substitutions only when validating argument count; preserve them verbatim.
        tokens = re.sub(r'\$\([^)]*\)', 'SUBSTITUTION', new_args).split()
        if count != 1 or len(tokens) not in (8, 9):
            raise ValueError('Unsupported legacy static TF arguments: '+args)
        tag = re.sub(r'\bpkg\s*=\s*([\'"])tf\1', 'pkg="tf2_ros"', tag, count=1)
        tag = re.sub(r'\bargs\s*=\s*([\'"])(.*?)\1',
                     lambda m: 'args='+m[1]+new_args+m[1], tag, count=1, flags=re.S)
        return tag
    # Ignore commented nodes and preserve all other source bytes.
    text = re.sub(r'<!--[\s\S]*?-->|<node\b[^>]*?/>',
                  lambda m: m[0] if m[0].startswith('<!--') else replace(m), text)
    after = ET.fromstring(text)
    nodes = [n for n in after.iter('node') if n.get('type') == 'static_transform_publisher']
    if len(nodes) != len(geometry):
        raise ValueError('Static TF node count changed')
    for old, node in zip(geometry, nodes):
        if node.get('pkg') != 'tf2_ros':
            raise ValueError('Unsupported non-self-closing static TF node; inspect launch manually')
        if node.get('args') != old and node.get('args') != re.sub(r'\s+\d+(?:\.\d+)?\s*$', '', old):
            raise ValueError('TF geometry changed')
    return text


def patch_scan(text):
    pattern = r'nh\.advertise<sensor_msgs::LaserScan>\(\s*"scan"\s*,\s*\d+\s*\)'
    replacement = 'nh.advertise<sensor_msgs::LaserScan>("scan", 2)'
    text, count = re.subn(pattern, replacement, text)
    if count != 1:
        raise ValueError('Expected exactly one RPLIDAR scan publisher')
    return text


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('robots', type=int, nargs='+', choices=range(1, 7))
    p.add_argument('--apply', action='store_true', help='default: compare only')
    p.add_argument('--build', action='store_true', help='build patched RPLIDAR target; requires --apply')
    p.add_argument('--output', type=Path, default=ROOT/'analysis/worm_communication_install')
    args = p.parse_args()
    if args.build and not args.apply:
        p.error('--build requires --apply')
    password = os.environ.get('WORM_SSH_PASSWORD') or getpass.getpass('Robot SSH password: ')
    args.output.mkdir(parents=True, exist_ok=True)
    failed = False
    for rid in dict.fromkeys(args.robots):
        c = paramiko.SSHClient()
        c.load_system_host_keys()
        c.set_missing_host_key_policy(paramiko.RejectPolicy())
        result = {'robot': rid, 'applied': False, 'changed': [], 'processes_started': False}
        try:
            c.connect(address(rid), username='wheeltec', password=password,
                      timeout=8, auth_timeout=10, banner_timeout=10)
            s = c.open_sftp()
            s.stat('/opt/ros/melodic/lib/tf2_ros/static_transform_publisher')
            ws = '/home/wheeltec/worm_final'
            stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
            backup = '/home/wheeltec/worm_backups/communication_'+stamp
            def read(rel):
                with s.open(ws+'/'+rel, 'rb') as f:
                    return f.read()
            originals = {rel: read(rel) for rel in [TF_FILE, SCAN_FILE, AMCL_FILE, BRINGUP_FILE]}
            updates = {TF_FILE: patch_static_tf(originals[TF_FILE].decode()).encode(),
                       SCAN_FILE: patch_scan(originals[SCAN_FILE].decode()).encode(),
                       AMCL_FILE: (ROOT/'integration/worm_final/amcl_periodic_scan.py').read_bytes(),
                       BRINGUP_FILE: patch_tf_isolation(originals[BRINGUP_FILE].decode()).encode()}
            result['changed'] = [rel for rel in originals if originals[rel] != updates[rel]]
            if args.apply:
                try:
                    s.stat('/home/wheeltec/worm_backups')
                except IOError:
                    s.mkdir('/home/wheeltec/worm_backups')
                s.mkdir(backup)
                result['backup'] = backup
                for rel in result['changed']:
                    with s.open(backup+'/'+rel.replace('/', '__'), 'wb') as f:
                        f.write(originals[rel])
                    dest = ws+'/'+rel
                    mode = stat.S_IMODE(s.stat(dest).st_mode)
                    with s.open(dest+'.communication_pending', 'wb') as f:
                        f.write(updates[rel])
                    s.chmod(dest+'.communication_pending', mode | (0o111 if rel == AMCL_FILE else 0))
                    s.posix_rename(dest+'.communication_pending', dest)
                    if read(rel) != updates[rel]:
                        raise RuntimeError('Post-write verification failed: '+rel)
                result['applied'] = True
                if args.build:
                    cmd = ('source /opt/ros/melodic/setup.bash; source '+ws+'/devel/setup.bash; '
                           'cd '+ws+' && catkin_make --pkg rplidar_ros -j2')
                    _, stdout, stderr = c.exec_command('bash -lc '+shlex.quote(cmd), timeout=600)
                    log = stdout.read().decode()+stderr.read().decode()
                    status = stdout.channel.recv_exit_status()
                    (args.output/('worm%d_build.log'%rid)).write_text(log)
                    if status:
                        raise RuntimeError('RPLIDAR build failed; see build log (originals backed up)')
                    result['build_passed'] = True
            result['sha256'] = {rel: hashlib.sha256(updates[rel]).hexdigest() for rel in updates}
            s.close()
        except Exception as exc:
            failed = True
            result['error'] = str(exc)
        finally:
            c.close()
            (args.output/('worm%d.json'%rid)).write_text(json.dumps(result, indent=2)+'\n')
            print(json.dumps(result), flush=True)
    raise SystemExit(1 if failed else 0)


if __name__ == '__main__':
    main()
