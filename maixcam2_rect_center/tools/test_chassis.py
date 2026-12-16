"""Exercise menu interaction and serial framing with a fragmented UART."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from config import Config
from vision.chassis import Chassis, RunTiming, crc8, frame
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
        self.assertIn('Q1 RUN LAP 0/4', self.ctrl.status())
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
            self.tick(1.12, 'W', n, 7)
            self.assertIn('WAIT LINE', self.ctrl.status())
            self.tick(1.18, 'R', (n << 5) | (n-1), 7)
            self.assertIn('LAP %d/%d' % (n-1, n), self.ctrl.status())
            self.tick(1.32, 'D', n, 12)
            self.assertIn('DONE N%d' % n, self.ctrl.status())
            self.assertTrue(self.ops().endswith('S'))
            self.assertIsNone(self.ctrl.task)
            self.assertEqual(self.link.calls[-1], ('stop', None))

    def test_exit_timestamps_and_split_final_reply(self):
        self.ctrl.request_action('Q4')
        self.tick(1.)
        self.tick(1.04, 'A', 1, 10)
        def mark(index, end, finish=0):
            body = (bytes((0x5A,)) + self.car.session.to_bytes(2, 'little') +
                    bytes((index,)) + end.to_bytes(3, 'little') + finish.to_bytes(3, 'little'))
            return body + bytes((crc8(body),))
        first = mark(1, 5730)
        self.port.rx.extend(first[:-1] + bytes((first[-1] ^ 1,)) + first + first)
        self.tick(1.20, 'R', 32, 8)
        self.assertEqual(self.car.timing.exits, {1: 5730})
        last = mark(2, 14315, 16290)
        self.port.rx.extend(last[:7])
        self.tick(1.28, mm=9)
        self.assertEqual(self.car.completed, 0)
        self.port.rx.extend(last[7:])
        self.tick(1.35, 'D', 1, 10)
        self.assertIn('DONE N1 16.29s', self.ctrl.status())
        self.assertEqual(self.car.timing.exits, {1: 5730, 2: 14315})
        self.ctrl.request_action('Q1')
        self.tick(1.40)
        self.assertFalse(self.car.timing.exits)

    def test_plan_c_nonuniform_anchors(self):
        run = RunTiming((6100, 14000, 16000))
        self.assertEqual(run.predict_finish_ms(1), 16000)
        run.record(1, 6710, 0)
        self.assertEqual(run.predict_finish_ms(1), 17600)
        self.assertFalse(run.record(1, 7000, 0))
        run.record(2, 14700, 0)
        self.assertEqual(run.predict_finish_ms(1), 16800)
        self.assertIsNone(run.predict_finish_ms(2))
        run.record(2, 14700, 16620)
        self.assertEqual(run.predict_finish_ms(1), 16620)
        self.assertIsNone(RunTiming().predict_finish_ms(1))

    def test_old_four_turn_progress_rejected(self):
        self.ctrl.request_action('Q4')
        self.tick(1.)
        self.tick(1.05, 'A', 1, 5)
        self.tick(1.1, 'R', 35, 3)
        self.assertIn('BAD COURSE', self.ctrl.status())
        self.assertTrue(self.ops().endswith('S'))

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
