import json
from pathlib import Path
import tempfile
import subprocess
import unittest
from unittest.mock import patch, Mock
import worm_address
import worm_usb_remote as remote
from worm_ssh import RobotSSH


class Migration(unittest.TestCase):
    def test_tcp_retry_before_login(self):
        import worm_usb_wifi as wifi
        sock, client = Mock(), Mock()
        with patch.object(wifi.socket, 'create_connection', side_effect=[wifi.socket.timeout(), sock]):
            wifi.connect_robot(client, '192.168.1.144', 'test')
        client.connect.assert_called_once()
        self.assertIs(client.connect.call_args[1]['sock'], sock)

    def test_tcp_unreachable(self):
        import worm_usb_wifi as wifi
        client = Mock()
        with patch.object(wifi.socket, 'create_connection', side_effect=wifi.socket.timeout()) as dial:
            with self.assertRaisesRegex(RuntimeError, '未执行远端命令'):
                wifi.connect_robot(client, '192.168.1.144', 'test')
        self.assertEqual(dial.call_count, 3)
        client.connect.assert_not_called()

    def test_metric_preserves_active_wifi(self):
        device = Mock()
        active = {'connection': {'uuid':'usb'}, 'ipv4': {'route-metric':900},
                  '802-11-wireless': {'seen-bssids':['ap']}}
        device.GetAppliedConnection.return_value = active, 7
        remote.update_metric(device, 'usb', '100', int)
        self.assertEqual(active['ipv4']['route-metric'], 100)
        self.assertEqual(active['802-11-wireless'], {'seen-bssids':['ap']})
        remote.update_metric(device, 'usb', '100', int)
        device.Reapply.assert_called_once_with(active, 7, 0)

    @patch.object(remote.time, 'sleep')
    def test_dhcp_route_delay(self, sleep):
        expected = '192.168.1.100 dev wlan1 src 192.168.1.155'
        route = Mock(side_effect=[RuntimeError('no route'), 'dev wlan0 src 192.168.1.145', expected])
        self.assertEqual(remote.verify_route(route, '192.168.1.155', 30), (expected, True))

    def test_retry_only_package_lock(self):
        script = Path(__file__).with_name('worm_usb_driver.sh').read_text()
        function = script[script.index('with_lock_retry()'):script.index('if (( ${#deps')]
        with tempfile.TemporaryDirectory() as tmp:
            shell = """set -euo pipefail
work=$1
sleep(){ :; }
fake_install(){
    if [[ ! -e $work/first ]]; then
        touch "$work/first"
        echo "$2" >&2
        return 2
    fi
}
""" + function + 'with_lock_retry fake_install "$1" "$2"'
            for msg, code in [('dpkg: error: dpkg frontend is locked by another process', 0),
                              ('dpkg: error: driver build failed', 2)]:
                result = subprocess.run(['bash', '-c', shell, 'test', tmp, msg], capture_output=True)
                self.assertEqual(result.returncode, code, result.stderr)
                (Path(tmp)/'first').unlink()

    def test_driver_guards(self):
        script = Path(__file__).with_name('worm_usb_driver.sh').read_text()
        with tempfile.TemporaryDirectory() as tmp:
            script = script.replace('/sys/', tmp+'/sys/')
            shell = """hostname(){ echo worm5; }
ip(){ echo 'inet 192.168.1.145/24'; }
modinfo(){ return 1; }
dpkg-query(){ return 1; }
""" + script
            def check(rid):
                return subprocess.run(['bash', '-c', shell, 'probe', rid, 'driver-check'],
                                      text=True, capture_output=True)
            self.assertIn('编号不匹配', check('4').stderr)
            usb = Path(tmp)/'sys/bus/usb/devices/1-1'
            usb.mkdir(parents=True)
            (usb/'idVendor').write_text('368b')
            (usb/'idProduct').write_text('88e5')
            self.assertIn('拔下', check('5').stderr)
            for name in ['aic_load_fw', 'aic8800_fdrv']:
                (Path(tmp)/'sys/module'/name).mkdir(parents=True)
            result = check('5')
            self.assertEqual(result.returncode, 0)
            self.assertIn('跳过安装', result.stdout)

    @patch.object(remote.time, 'sleep')
    def test_wait_for_dhcp_without_second_activation(self, sleep):
        with patch.object(remote, 'run', side_effect=['50 (config)', '70 (ip-config)', '100 (connected)']) as run, \
                patch.object(remote, 'profile', return_value='usb'), \
                patch.object(remote, 'ip', return_value=['192.168.1.102']):
            remote.activate_usb('usb')
            self.assertEqual(run.call_count, 3)
            self.assertTrue(all('up' not in call[0] for call in run.call_args_list))

    @patch.object(remote.time, 'sleep')
    def test_retry_supplicant_failure(self, sleep):
        with patch.object(remote, 'run', side_effect=['30', RuntimeError('supplicant failed'), '30', 'ok']) as run:
            remote.activate_usb('usb')
            self.assertEqual(run.call_count, 4)

    def test_activation_error_shows_reason(self):
        with patch.object(remote.subprocess, 'run') as run:
            run.return_value.returncode = 4
            run.return_value.stderr = 'No secrets were provided'
            with self.assertRaisesRegex(RuntimeError, 'exit 4.*No secrets'):
                remote.run('nmcli', 'connection', 'up')

    def test_partial_fleet(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(worm_address, 'STATE', Path(tmp)):
            for i in range(1,7):
                worm_address.record(i).write_text(json.dumps({'active':i%2==1}))
                self.assertEqual(RobotSSH._target(i), 'wheeltec@192.168.1.%d'%((150 if i%2 else 140)+i))

    def test_shell_preserves_other_settings(self):
        for bash in [True,False]:
            text = 'export OTHER=1\nexport ROS_HOSTNAME=192.168.1.141\nROS_IP_VALUE=192.168.1.141\n'
            result = remote.env_text(text,'192.168.1.151',bash)
            self.assertIn('export OTHER=1',result)
            self.assertNotIn('.141',result)
            self.assertIn('.151',result)
            self.assertEqual(result,remote.env_text(result,'192.168.1.151',bash))

    def test_wrong_robot_stops_before_mutation(self):
        with patch.object(remote.socket,'gethostname',return_value='worm2'), patch.object(remote,'run') as run:
            with self.assertRaises(RuntimeError):
                remote.main('apply','1','mac','id')
            run.assert_not_called()

    def test_profiles_are_device_specific(self):
        with patch.object(remote,'run',return_value='a:wlan0\nb:wlan1'):
            self.assertEqual(remote.profile('wlan1'),'b')
            self.assertEqual(remote.profile('wlan0'),'a')


if __name__ == '__main__':
    unittest.main()
