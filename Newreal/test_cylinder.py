"""Offline tests: no ROS, CAN interface, or valve output is used."""
import contextlib
import io
import json
import subprocess
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import cylinder


class CylinderTests(unittest.TestCase):
    def test_state_and_protocol_self_test(self):
        cylinder.self_test()

    def test_mapping_schema_and_exact_bytes(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'mapping.json'
            expected = {s.action: [0, 1, 0, 1] for s in cylinder.STEPS}
            path.write_text(json.dumps(expected), encoding='utf-8-sig')
            result = cylinder.load_mapping(path)
            self.assertEqual(result['vertical_up'], bytes.fromhex('0001000100000000'))
            for invalid in ({}, [], {**expected, 'extra': [0, 0, 0, 0]},
                            {**expected, 'vertical_up': [0, 0, 0, 2]}):
                path.write_text(json.dumps(invalid), encoding='utf-8')
                with self.assertRaises(ValueError):
                    cylinder.load_mapping(path)

    def test_full_mapped_cycle_and_no_automatic_start(self):
        mapping = {step.action: cylinder.payload([int(step.horizontal_closed),
                   int(step.vertical_up), 0, 0]) for step in cylinder.STEPS}
        ctrl = cylinder.OutputControl(live=True, mapping=mapping)
        self.assertEqual(ctrl.command(0), cylinder.ZERO)
        now = 0.01
        for step in (*cylinder.STEPS, cylinder.STEPS[0]):
            ctrl.on_joy(0, now)
            ctrl.on_joy(1, now + .01)
            self.assertEqual(ctrl.command(now + .01), mapping[step.action])
            ctrl.on_joy(0, now + .02)
            self.assertEqual(ctrl.command(now + .02), mapping[step.action])
            now += .03

    def test_timeout_detected_in_joy_callback_without_timer(self):
        ctrl = cylinder.OutputControl(live=True, test_channel=1)
        ctrl.on_joy(0, 0)
        ctrl.on_joy(1, .01)
        self.assertNotEqual(ctrl.output, cylinder.ZERO)
        ctrl.on_joy(0, .20)
        ctrl.on_joy(1, .21)
        self.assertIsNotNone(ctrl.fault)
        self.assertEqual(ctrl.output, cylinder.ZERO)

    def test_socket_packets_startup_and_shutdown(self):
        # Stub OS primitives; verify real CanOutput writes the exact wire frame.
        bus = Mock()
        bus.send.return_value = cylinder.CAN_FRAME.size
        fake_fcntl = types.SimpleNamespace(LOCK_EX=2, LOCK_NB=4, flock=Mock())
        lock = Mock()
        with patch.dict(sys.modules, fcntl=fake_fcntl), \
             patch('builtins.open', return_value=lock), \
             patch.object(cylinder.socket, 'AF_CAN', 29, create=True), \
             patch.object(cylinder.socket, 'CAN_RAW', 1, create=True), \
             patch.object(cylinder.socket, 'SOL_CAN_RAW', 101, create=True), \
             patch.object(cylinder.socket, 'CAN_RAW_FILTER', 1, create=True), \
             patch.object(cylinder.socket, 'socket', return_value=bus):
            output = cylinder.CanOutput('can0')
            output.send(cylinder.payload([0, 0, 0, 1]))
            output.close()
        self.assertEqual(bus.send.call_count, 3)
        self.assertEqual([cylinder.CAN_FRAME.unpack(c.args[0]) for c in bus.send.call_args_list], [
            (0x2C0, 8, bytes(8)),
            (0x2C0, 8, bytes.fromhex('0000000100000000')),
            (0x2C0, 8, bytes(8)),
        ])
        bus.bind.assert_called_once_with(('can0',))
        bus.setblocking.assert_called_once_with(False)
        bus.close.assert_called_once()
        lock.close.assert_called_once()

    def test_cli_refuses_incomplete_live_configuration(self):
        for args in (['--live'], ['--live', '--interface', 'can0'],
                     ['--interface', 'can0', '--test-channel', '1'],
                     ['--test-channel', '0'], ['--test-seconds', 'nan'],
                     ['--test-seconds', '0.6']):
            result = subprocess.run([sys.executable, str(Path(cylinder.__file__)),
                                     '--check-config', *args], capture_output=True, text=True)
            self.assertEqual(result.returncode, 2, result.stdout + result.stderr)


if __name__ == '__main__':
    unittest.main()
