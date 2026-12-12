"""Executed via SSH on the robot under sudo. Compatible with Python 3.6."""
import datetime
import json
import os
from pathlib import Path
import re
import shutil
import socket
import subprocess
import sys
import time

os.environ['LC_ALL'] = 'C'


def run(*args):
    proc = subprocess.run(args, universal_newlines=True, timeout=65,
                          stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    if proc.returncode:
        raise RuntimeError('{} (exit {}): {}'.format(
            args[0], proc.returncode, proc.stderr.strip() or proc.stdout.strip()))
    return proc.stdout.strip()


def activate_usb(usb):
    # NetworkManager may already be associating or waiting for DHCP after modify.
    for attempt in range(2):
        deadline = time.monotonic() + 55
        time.sleep(1)
        while True:
            state = int(run('nmcli', '-g', 'GENERAL.STATE', 'device', 'show', 'wlan1').split()[0])
            if state == 100 and profile('wlan1') == usb and ip('wlan1'):
                return
            if state in (30, 120):
                break
            require(time.monotonic() < deadline, 'wlan1 activation timed out, state=%d' % state)
            time.sleep(1)
        try:
            run('nmcli','--wait','55','connection','up','uuid',usb,'ifname','wlan1')
            return
        except RuntimeError as error:
            if attempt or 'supplicant failed' not in str(error):
                raise
            time.sleep(2)


def verify_route(route, target, wait):
    deadline = time.monotonic() + wait
    while True:
        try:
            line = route()
        except RuntimeError:
            if time.monotonic() >= deadline:
                raise
        else:
            correct = 'dev wlan1 ' in line and 'src '+target+' ' in line+' '
            if correct or time.monotonic() >= deadline:
                return line, correct
        time.sleep(.5)


def update_metric(device, uuid, metric, int64):
    # NM 1.10 rejects a full profile reapply if seen-bssids has changed.
    active, version = device.GetAppliedConnection(0)
    require(active['connection']['uuid'] == uuid, 'Active Wi-Fi profile changed')
    if active['ipv4'].get('route-metric') != int(metric):
        active['ipv4']['route-metric'] = int64(int(metric))
        device.Reapply(active, version, 0)


def reapply_metric(dev, uuid, metric):
    import dbus
    nm = 'org.freedesktop.NetworkManager'
    bus = dbus.SystemBus()
    manager = dbus.Interface(bus.get_object(nm, '/org/freedesktop/NetworkManager'), nm)
    try:
        path = manager.GetDeviceByIpIface(dev)
        device = dbus.Interface(bus.get_object(nm, path), nm + '.Device')
        update_metric(device, uuid, metric, dbus.Int64)
    except dbus.DBusException as exc:
        raise RuntimeError('{} metric saved, live update failed: {}'.format(dev, exc))


def save_usb_credentials(onboard, usb):
    # Keep the PSK off the command line and out of SSH output.
    import dbus
    bus = dbus.SystemBus()
    nm = 'org.freedesktop.NetworkManager'
    settings = dbus.Interface(bus.get_object(nm, '/org/freedesktop/NetworkManager/Settings'),
                              nm + '.Settings')

    def connection(uuid):
        path = settings.GetConnectionByUuid(uuid)
        return dbus.Interface(bus.get_object(nm, path), nm + '.Settings.Connection')

    security = '802-11-wireless-security'
    dest = connection(usb)
    data = dest.GetSettings()
    require(data.get(security, {}).get('key-mgmt') == 'wpa-psk',
            'Expected WPA-PSK on wlan1')
    try:
        psk = connection(onboard).GetSecrets(security)[security]['psk']
    except (dbus.DBusException, KeyError):
        raise RuntimeError('Cannot read saved wlan0 PSK. Save BSRL403 password for all users first.')
    data[security]['psk'] = psk
    data[security]['psk-flags'] = dbus.UInt32(0)
    data['connection']['permissions'] = dbus.Array([], signature='s')
    dest.Update(data)


def require(ok, msg):
    if not ok:
        raise RuntimeError(msg)


def profile(dev):
    for line in run('nmcli','-t','-f','UUID,DEVICE','connection','show','--active').splitlines():
        uuid, _, device = line.partition(':')
        if device == dev:
            return uuid
    return ''


def prop(uuid, field):
    return run('nmcli','-g',field,'connection','show','uuid',uuid)


def ip(dev):
    return re.findall(r'inet ([0-9.]+)/', run('ip','-4','-o','addr','show','dev',dev))


def service(action, name):
    return subprocess.run(['systemctl',action,name], stdout=subprocess.PIPE,
                          stderr=subprocess.PIPE, universal_newlines=True).stdout.strip()


def env_text(text, target, bash):
    text = re.sub(r'(?m)^[ \t]*(?:export[ \t]+)?(?:ROS_HOSTNAME|ROS_IP|ROS_MASTER_URI)(?:_VALUE)?=.*$|^[ \t]*unset[ \t]+ROS_HOSTNAME[ \t]*$', '', text)
    if bash:
        lines = 'unset ROS_HOSTNAME\nexport ROS_IP='+target+'\nexport ROS_MASTER_URI=http://192.168.1.100:11311'
    else:
        lines = 'ROS_IP_VALUE='+target+'\nROS_MASTER_URI_VALUE=http://192.168.1.100:11311'
    return text.rstrip()+'\n'+lines+'\n'


def main(stage, number, mac, machine):
    rid = int(number)
    old, target = ['192.168.1.%d'%(base+rid) for base in (140,150)]
    require(socket.gethostname().split('.')[0] == 'worm'+number, 'Unexpected robot hostname')
    identity = Path('/etc/machine-id').read_text().strip()
    require(not machine or identity == machine, 'Robot identity mismatch')
    require(old in ip('wlan0'), 'Check wlan0 address')
    onboard = profile('wlan0')
    ssid = prop(onboard, '802-11-wireless.ssid')
    require(ssid == 'BSRL403', 'Unexpected onboard SSID')
    usb = profile('wlan1')
    cloned = False
    if stage == 'prepare' and usb in ('','--',onboard):
        name = 'BSRL403 1'
        if name in run('nmcli','-g','NAME','connection','show').splitlines():
            usb = run('nmcli','-g','connection.uuid','connection','show',name)
        else:
            cloned = True
            run('nmcli','connection','clone','uuid',onboard,name)
            usb = run('nmcli','-g','connection.uuid','connection','show',name)
    require(usb not in ('','--',onboard) and prop(usb,'802-11-wireless.ssid') == ssid,
            'Expected a separate USB profile on the same SSID')
    if stage == 'prepare':
        require(cloned or prop(usb,'connection.interface-name') in ('','--','wlan1'), 'USB profile belongs to another interface')
        require(not mac or Path('/sys/class/net/wlan1/address').read_text().strip() == mac,
                'USB MAC changed, check adapter')
        save_usb_credentials(onboard, usb)
        run('nmcli','connection','modify','uuid',usb,'connection.interface-name','wlan1',
            'connection.autoconnect','yes','802-11-wireless.mac-address','',
            '802-11-wireless.cloned-mac-address','permanent','802-11-wireless.powersave','2',
            'ipv4.method','auto','ipv4.addresses','','ipv4.gateway','','ipv4.routes','',
            'ipv4.route-metric','100' if mac and prop(usb,'ipv4.route-metric')=='100' else '900')
        activate_usb(usb)
    current = Path('/sys/class/net/wlan1/address').read_text().strip()
    require(not mac or current == mac, 'USB MAC differs from prepare')
    addresses = ip('wlan1')
    require(addresses and old not in addresses and profile('wlan1') == usb, 'Check USB DHCP lease')
    result = dict(machine=identity, mac=current, ip=addresses, boot='unchanged')
    def route():
        return run('ip','route','get','192.168.1.100').splitlines()[0]
    if stage != 'prepare':
        require(target in addresses, 'Reserve the USB IP in the router and renew DHCP first')
        home = Path('/home/wheeltec')
        bash = home/'.bashrc'
        config = home/'worm_final/config/worm_vehicle.conf'
        files = [bash]+([config] if config.exists() else [])
        networkd = 'systemd-networkd-wait-online.service'
        nm = 'NetworkManager-wait-online.service'
        if stage == 'apply':
            backup = home/'worm_backups'/('usb_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
            backup.mkdir(parents=True)
            result['backup'] = str(backup)
            for path in files:
                require(path.is_file() and not path.is_symlink(), 'Check '+str(path))
                shutil.copy2(str(path),str(backup/path.name))
            (backup/'network.json').write_text(json.dumps({
                'metrics':{u:prop(u,'ipv4.route-metric') for u in [usb,onboard]},
                'wait_online':service('is-enabled',networkd)}))
            for uuid, metric, dev in [(usb,'100','wlan1'),(onboard,'600','wlan0')]:
                run('nmcli','connection','modify','uuid',uuid,'ipv4.route-metric',metric,
                    'connection.interface-name',dev,'connection.autoconnect','yes')
            reapply_metric('wlan1', usb, '100')
            reapply_metric('wlan0', onboard, '600')
        result['route'], correct = verify_route(route, target, 30 if stage == 'apply' else 0)
        if stage == 'apply':
            require(correct, 'Metrics saved but route not active. Reconnect or reboot then retry apply')
            for path in files:
                original = path.stat()
                tmp = path.with_name(path.name+'.worm_usb_tmp')
                with tmp.open('x') as f:
                    f.write(env_text(path.read_text(),target,path == bash))
                shutil.copymode(str(path),str(tmp))
                os.chown(str(tmp),original.st_uid,original.st_gid)
                os.replace(str(tmp),str(path))
            if (service('is-active','systemd-networkd.service') in ('inactive','failed')
                    and service('is-enabled','systemd-networkd.service') in ('disabled','masked','static')
                    and service('is-active','NetworkManager.service') == 'active'
                    and service('is-enabled',nm) == 'enabled'
                    and service('is-enabled',networkd) == 'enabled'):
                run('systemctl','disable',networkd)
        if stage == 'check':
            result['boot'] = run('systemd-analyze','time')
        result['boot'] += ' networkd-wait='+service('is-enabled',networkd)+' NM-wait='+service('is-enabled',nm)
        result['ready'] = correct and all(env_text(p.read_text(),target,p == bash)==p.read_text() for p in files)
        result['ready'] = result['ready'] and prop(usb,'ipv4.route-metric')=='100' and prop(onboard,'ipv4.route-metric')=='600'
        if stage == 'apply':
            require(result['ready'], 'Verification failed')
    else:
        result['route'] = route()
    print(json.dumps(result))


if __name__ == '__main__':
    try:
        main(*sys.argv[1:])
    except RuntimeError as exc:
        sys.exit(str(exc))
