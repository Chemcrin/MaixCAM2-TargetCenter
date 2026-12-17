"""Q6 perspective, timing, control and UI regression tests."""
import math
import sys
import unittest
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from config import Config
from vision.algo import rect_quad
from vision.chassis import Chassis, RunTiming, frame
from vision.circle import Circle
from vision.logic import GimbalAim, VisionControl
from vision.output import draw_result, draw_laser_overlay
from test_chassis import Port
from test_gimbal_actions import Clock, Link


def image(t, x=60., y=0.):
    return dict(valid=True, aim_valid=True, captured_at=t, dx=-x, dy=-y,
                plane_size_mm=(297., 210.), rect_to_image=np.eye(3),
                laser_u=148.5+x, laser_v=105.+y)


class CircleTest(unittest.TestCase):
    def test_project_and_unwrap(self):
        circle = Circle(Config)
        circle.begin(1.)
        for j in range(97):
            # Same physical rectangle at changing ranges, cyclic ordering and perspective.
            q = np.float32([[50, 90], [540, 118], [480, 381], [110, 310]])
            q = (q-200)*(.7+.25*math.cos(j/8))+250
            h = cv2.getPerspectiveTransform(rect_quad(297, 210), q)
            a = j*math.pi/48
            p = h @ [148.5+60*math.cos(a), 105+60*math.sin(a), 1]
            u, v = p[:2]/p[2]
            t = 1+j*Config.CIRCLE_TIME_S/96
            dims = (210, 297) if j%2 else (297, 210)
            f = image(t)
            center = h @ [148.5, 105., 1]
            f.update(laser_u=u, laser_v=v, plane_size_mm=dims, quad=q,
                     u=center[0]/center[2], v=center[1]/center[2],
                     rect_to_image=cv2.getPerspectiveTransform(rect_quad(*dims), np.roll(q, j, axis=0)))
            circle.target(f, t)
            self.assertLess(f['point_error'], .001)
            self.assertAlmostEqual(f['circle_est'], math.degrees(a), places=3)
            self.assertLess(math.hypot(f['dx'], f['dy']), .001)
            canvas = draw_result(np.zeros((480, 640), np.uint8), f, 640)
            self.assertEqual(canvas[round(v), round(u)].tolist(), [0, 240, 255])
            draw_laser_overlay(canvas, dict(found=True, u=u, v=v, reason='fixed'), f)

    def test_no_center_fallback(self):
        for change in (dict(hold=True), dict(aim_valid=False), dict(rect_to_image=None),
                       dict(rect_to_image=np.zeros((3, 3))), dict(laser_u=float('nan'))):
            f = dict(image(1.), **change)
            Circle(Config).target(f, 1.)
            self.assertFalse(f['aim_valid'])
            self.assertFalse(f['circle_ready'])

    def test_speed_correction(self):
        timing = RunTiming((6100, 14000, 16000))
        c = Circle(Config, timing.predict_finish_ms(1))
        c.begin(0.)
        for i, t in enumerate((6.71, 14.7), 1):
            before = c.sample(t)
            timing.record(i, round(t*1000), 0)
            c.correct(t, timing)
            self.assertEqual(c.sample(t), before)
            self.assertEqual(c.index, i)
            c.correct(t+.1, timing)
            self.assertEqual(c.anchor, t)
        self.assertLess(c.sample(16.7)[0], 360.)
        self.assertAlmostEqual(c.sample(16.8)[0], 360.)
        self.assertEqual(c.sample(50.)[0], 360.)
        c = Circle(Config, 16000)
        c.begin(0.)
        timing = RunTiming((6000, 13200, 16000))
        timing.record(1, 350, 0)
        c.correct(.4, timing)
        self.assertEqual(c.sample(8.)[0], 180.)

    def setup_task(self, bench=False):
        self.clock, self.link, self.port = Clock(), Link(), Port()
        self.car = None if bench else Chassis(Config, self.port)
        self.ctrl = VisionControl(Config, self.link, GimbalAim(Config), self.clock,
                                  task_menu=True, chassis=self.car)
        self.ctrl.request_action('Q6')
        self.tick(1., x=0)

    def tick(self, t, op='', n=0, x=60., y=0., valid=True):
        self.clock.now = t
        if op:
            self.port.rx.extend(frame(self.car.session, op, n))
        return self.ctrl.accept_result(image(t, x, y) if valid else dict(valid=False, aim_valid=False), t)

    def run_car(self):
        self.setup_task()
        self.assertEqual(self.port.tx[0], frame(self.car.session, 'P', 4))
        # The opposite point is on the correct ring, but cannot trigger GO.
        self.tick(1.05, 'A', 3, -60)
        self.tick(1.10)
        self.tick(1.15)
        self.tick(1.20, valid=False)
        self.tick(1.25)
        self.tick(1.30)
        self.assertEqual(self.car.phase, 'WAIT')
        self.tick(1.35)
        self.assertEqual(self.port.tx[-1], frame(self.car.session, 'G'))
        self.tick(1.4, 'W', 1)
        self.assertIsNone(self.ctrl.circle.start)
        self.tick(1.6, 'R', 32)
        self.assertEqual(self.ctrl.circle.start, 1.6)

    def test_link_and_finish(self):
        self.run_car()
        self.tick(1.7, x=85.)
        self.assertEqual(self.ctrl.ring.outside, 1)
        self.assertEqual(self.ctrl.ring.peak, 25.)
        for j in range(1, 81):
            a = j*math.pi/40
            out = self.tick(1.6+j*.2, 'R', 32, 60*math.cos(a), 60*math.sin(a))
            expected = min(360., j*.2*360/(Config.CIRCLE_TIME_S-Config.CIRCLE_FINISH_LEAD_S))
            self.assertAlmostEqual(out['circle_deg'], expected)
        self.tick(17.65, 'D', 1)
        self.assertIn('DONE N1 PLAN 360', self.ctrl.status())
        self.assertIsNone(self.ctrl.circle)
        self.assertEqual(self.link.calls[-1], ('stop', None))

    def test_early_stripe_is_not_a_complete_circle(self):
        self.run_car()
        self.tick(1.85, 'D', 1)
        self.assertIn('DONE N1 PLAN', self.ctrl.status())
        self.assertNotIn('360', self.ctrl.status())
        self.assertEqual(self.link.calls[-1], ('stop', None))

    def test_lost_and_stop(self):
        self.run_car()
        self.tick(1.85, 'R', 32, valid=False)
        self.tick(2.15, 'R', 32, valid=False)
        self.assertIn('LOST', self.ctrl.status())
        self.assertEqual(self.port.tx[-1][3], ord('S'))
        self.run_car()
        self.ctrl.request_action('stop')
        self.tick(1.7)
        self.assertIsNone(self.ctrl.circle)
        self.assertEqual(self.link.calls[-1], ('stop', None))

    def test_full_loop_with_variable_scale(self):
        from test_gimbal_actions import PlantLink
        from test_smoke import draw_frame
        # CCW makes the stationary paper move right/down in camera coordinates.
        link, clock = PlantLink(-1.76), Clock()
        link.u, link.v = Config.LASER_U_NOMINAL, Config.LASER_V_NOMINAL
        ctrl = VisionControl(Config, link, GimbalAim(Config), clock, task_menu=True)
        ctrl.request_action('Q6')
        for j in range(500):
            clock.now = 1+j/25
            w = int(200+60*math.sin(j*math.pi/200))
            gray = draw_frame(round(link.u), round(link.v), w, round(w*210/297), rings=0)
            ctrl.process(gray, clock.now)
            if ctrl.task_end:
                break
        self.assertEqual(ctrl.task_end, 'BENCH END')
        self.assertGreater(ctrl.ring.total, 350)
        self.assertEqual(ctrl.ring.outside+ctrl.ring.missing, 0)
        self.assertLess(abs(ctrl.circle.measured-360), 8)

    def test_bench(self):
        self.setup_task(True)
        for j in range(1, 4):
            self.tick(1+j*.1)
        self.assertEqual(self.ctrl.circle.start, 1.3)
        for j in range(1, 81):
            a = j*math.pi/40
            self.tick(1.3+j*Config.CIRCLE_TIME_S/80, x=60*math.cos(a), y=60*math.sin(a))
        self.tick(1.31+Config.CIRCLE_TIME_S+Config.CIRCLE_FINISH_LEAD_S)
        self.assertIn('BENCH END', self.ctrl.status())
        self.assertEqual(self.link.calls[-1], ('stop', None))
        n = self.ctrl.ring.total
        self.tick(18., x=0.)
        self.assertEqual(n, self.ctrl.ring.total)


if __name__ == '__main__':
    unittest.main()
