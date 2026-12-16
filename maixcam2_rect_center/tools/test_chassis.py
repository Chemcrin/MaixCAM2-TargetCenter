"""Exercise menu interaction and serial framing with a fragmented UART."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from config import Config
from vision.chassis import Chassis, crc8, frame
from vision.logic import VisionControl, GimbalAim
from test_gimbal_actions import Clock, Link


class Port:
    def __init__(self):
        self.rx = bytearray()
        self.tx = []

    def available(self, timeout):
        return len(self.rx)

    def read(self, n, timeout):
        data = self.rx[:n]
        del self.rx[:n]
        return data

    def write(self, data):
        self.tx.append(data)
        return len(data)


class ChassisTest(unittest.TestCase):
    def setUp(self):
        self.clock, self.link, self.port = Clock(), Link(), Port()
        self.car = Chassis(Config, self.port)
        self.ctrl = VisionControl(Config, self.link, GimbalAim(Config), self.clock,
                                  task_menu=True, chassis=self.car)

    def tick(self, stamp, response='', arg=0, mm=None):
        if response:
            self.port.rx.extend(frame(self.car.session, response, arg))
        self.clock.now = stamp
        valid = mm is not None
        self.ctrl.accept_result(dict(valid=valid, aim_valid=valid, ref_mm=mm, dx=0, dy=0), stamp)

    def ops(self):
        return ''.join(chr(p[3]) for p in self.port.tx)

    def test_q1_fragmented_reply_and_stop_priority(self):
        self.assertEqual(crc8(b'123456789'), 0xF4)
        self.ctrl.request_action('Q1')
        self.tick(1.)
        ack = frame(self.car.session, 'A', 4)
        self.port.rx.extend(b'noise' + frame(self.car.session ^ 1, 'A', 3) + ack[:5] + ack[:2])
        self.tick(1.03)
        self.assertEqual(self.ops(), 'P')
        self.port.rx.extend(ack[2:])
        self.tick(1.06)
        self.assertEqual(self.ops(), 'PG')
        self.assertEqual(self.port.tx[-1][4], 0)
        self.tick(1.12, 'R', 4 << 5)
        self.assertIn('Q1 RUN N4', self.ctrl.status())
        self.assertFalse(self.link.calls)
        self.ctrl.request_action('stop')
        self.ctrl.request_action('Q5')
        self.tick(1.15)
        self.assertEqual(self.ops(), 'PGS')

    def test_stationary_and_deadlines(self):
        for task, limit in [('Q2', 2), ('Q3', 4)]:
            self.setUp()
            self.ctrl.request_action(task)
            self.tick(1.)
            for i in range(1, limit*10):
                self.tick(1. + i/10, 'A', 3)
            self.assertNotIn('G', self.ops())
            self.assertEqual(self.car.task, task)
            self.tick(1. + limit)
            self.assertIn('TIMEOUT', self.ctrl.status())
            self.assertTrue(self.ops().endswith('S'))

    def test_tracking_and_completion(self):
        for task, n in [('Q4', 1), ('Q5', 2)]:
            self.setUp()
            self.ctrl.request_action(task)
            self.tick(1.)
            self.tick(1.05, 'A', 3, 21)
            self.assertNotIn('G', self.ops())
            self.tick(1.09, mm=20)
            self.assertEqual(self.ops(), 'PG')
            self.tick(1.18, 'R', (n << 5) | 2, 7)
            self.assertIn('C2/%d' % (4*n), self.ctrl.status())
            self.tick(1.32, 'D', n, 12)
            self.assertIn('DONE N%d 0.3s' % n, self.ctrl.status())
            self.assertTrue(self.ops().endswith('S'))
            self.assertIsNone(self.ctrl.task)
            self.assertEqual(self.link.calls[-1], ('stop', None))

    def test_lost_and_uart_timeout(self):
        self.ctrl.request_action('Q4')
        self.tick(1.)
        self.tick(1.06, 'A', 1, 5)
        self.tick(1.40, 'R', 32)
        self.tick(1.59)
        self.assertIn('LOST', self.ctrl.status())
        self.assertTrue(self.ops().endswith('S'))
        self.ctrl.request_action('Q1')
        self.tick(1.7)
        self.tick(2.21)
        self.assertIn('NO ACK', self.ctrl.status())
        self.assertTrue(self.ops().endswith('PS'))

    def test_switch_to_q1_and_remote_fault(self):
        self.ctrl.request_action('Q5')
        self.tick(1.)
        self.tick(1.04, 'A', 2, 15)
        self.ctrl.request_action('Q1')
        self.tick(1.08)
        self.assertIsNone(self.ctrl.task)
        self.assertEqual(self.link.calls[-1], ('stop', None))
        self.tick(1.12, 'F', 3)
        self.assertIn('FAULT 3', self.ctrl.status())
        self.assertTrue(self.ops().endswith('PS'))


if __name__ == '__main__':
    unittest.main()
