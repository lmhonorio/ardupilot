"""Testes sem acesso ao LiDAR e sem alterar a rede do computador."""
from pathlib import Path
import tempfile
import unittest

import yaml

from configurar_eth0 import addresses, configuration, FILENAME, generate, read_netplan, validate_merge


class NetworkTests(unittest.TestCase):
    def test_default_host(self):
        host, net = addresses('192.168.1.161')
        self.assertEqual(host, '192.168.1.50')
        self.assertEqual(str(net), '192.168.1.0/24')

    def test_other_subnet(self):
        self.assertEqual(addresses('10.20.30.161')[0], '10.20.30.50')
        self.assertEqual(addresses('172.16.1.6', '172.16.1.5', 30)[0], '172.16.1.5')

    def test_invalid_addresses(self):
        for args in [('192.168.1.50',), ('192.168.1.255',), ('8.8.8.8',),
                     ('192.168.1.161', '192.168.2.50'), ('192.168.1.161', '192.168.1.0'),
                     ('192.168.1.161', None, 31), ('192.168.1.161', None, 16)]:
            with self.subTest(args=args), self.assertRaises(ValueError):
                addresses(*args)

    def test_netplan_merge_generate_and_replace(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            directory = root / 'etc/netplan'
            directory.mkdir(parents=True)
            original = directory / '50-cloud-init.yaml'
            original.write_text(yaml.safe_dump({'network': {'version': 2,
                'ethernets': {'eth0': {'dhcp4': True, 'optional': True}},
                'wifis': {'wlan0': {'dhcp4': True, 'access-points': {
                    'test-only': {'password': 'test-only-password'}}}}}}))
            original.chmod(0o600)
            original_bytes = original.read_bytes()
            for host in ('192.168.1.50', '192.168.2.50', '192.168.2.50'):
                overlay = directory / FILENAME
                overlay.unlink(missing_ok=True)
                base = read_netplan(root)
                expected = configuration(host, 24)
                overlay.write_text(yaml.safe_dump(expected))
                overlay.chmod(0o600)
                validate_merge(base, read_netplan(root), expected)
                generate(root)
                rendered = (root / 'run/systemd/network/10-netplan-eth0.network').read_text()
                self.assertIn('Address=' + host + '/24', rendered)
                self.assertNotIn('Gateway=', rendered)
                self.assertNotIn('DHCP=ipv4', rendered)
                self.assertEqual(original.read_bytes(), original_bytes)

    def test_reject_existing_route(self):
        conf = configuration('192.168.1.50', 24)
        merged = configuration('192.168.1.50', 24)
        merged['network']['ethernets']['eth0']['routes'] = [{'to': 'default', 'via': '192.168.1.1'}]
        with self.assertRaises(ValueError):
            validate_merge({}, merged, conf)

    def test_reject_other_interface_changes(self):
        conf = configuration('192.168.1.50', 24)
        merged = configuration('192.168.1.50', 24)
        merged['network']['wifis'] = {'wlan0': {'dhcp4': False}}
        with self.assertRaises(ValueError):
            validate_merge({}, merged, conf)


if __name__ == '__main__':
    unittest.main()
