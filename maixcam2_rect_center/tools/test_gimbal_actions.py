"""Offline checks for touch-triggered ZDT motion sequencing."""
import os
import sys
import unittest
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(__file__)))

from config import Config
from vision.heading import YawHistory
from vision.zdt import estimate_move_seconds
from vision.logic import GimbalAim, VisionControl, MotionFollow, reference_distance_mm
from vision.output import TouchButtons


class Clock:
    def __init__(self):
        self.now = 1.0

    def perf_counter(self):
        return self.now


class Link:
    def __init__(self):
        self.calls = []

    def poll(self, now):
        return {}

    def enable(self, axis=None, now=None):
        return True                      # 使能心跳不进 calls：它不参与动作时序断言

    def stop(self, axis=None, now=None):
        self.calls.append(('stop', axis))
        return True

    def move(self, axis, ccw, pulses, rpm, acc, now=None):
        self.calls.append(('move', axis, ccw, pulses))
        return True


class PlantLink(Link):
    """把脉冲换成画面位移的假被控对象：CCW 让坐标变小（与真机同口径）。"""

    def __init__(self, px_per_pulse=1.76):
        Link.__init__(self)
        self.u, self.v = 320.0, 240.0
        self.k = float(px_per_pulse)

    def move(self, axis, ccw, pulses, rpm, acc, now=None):
        Link.move(self, axis, ccw, pulses, rpm, acc, now)
        delta = pulses*self.k*(1.0 if ccw else -1.0)
        if axis == 'yaw':
            self.u -= delta
        else:
            self.v -= delta
        return True


class ActionsTest(unittest.TestCase):
    def setUp(self):
        # 动作时序测试不跑自标定，否则探针会抢在按键动作之前占住帧
        self.cfg = type('TestConfig', (Config,), dict(AUTO_CALIBRATE=False))
        self.clock = Clock()
        self.link = Link()
        self.aim = GimbalAim(self.cfg)
        self.control = VisionControl(self.cfg, self.link, self.aim, self.clock)

    def tick(self, result=None):
        self.control._control(result, self.clock.now, result is not None)

    def frame(self, visible=False, dx=0, dy=0):
        return self.control.accept_result(dict(valid=visible, aim_valid=visible,
                                               dx=dx, dy=dy), self.clock.now)

    def test_boot_sweep_then_observe(self):
        self.control.idle()
        self.assertFalse(self.link.calls)
        for _ in range(4):
            self.frame()
            self.clock.now = self.control._action_ready_at + .01
        self.frame()
        moves = [c for c in self.link.calls if c[0] == 'move']
        p = Config.MOTOR_PULSES_PER_REV // 4
        self.assertEqual(moves, [('move', 'yaw', True, p),
                                 ('move', 'yaw', False, p),
                                 ('move', 'yaw', False, p),
                                 ('move', 'yaw', True, p)])
        self.assertIsNone(self.control._action)
        self.clock.now += .1
        self.assertIsNotNone(self.frame(True, dx=30)['cmds']['yaw'])

    def test_boot_visible_never_sweeps(self):
        self.assertEqual(self.frame(True)['aim_state'], 'SETTLE')
        self.clock.now += .1
        self.frame()
        self.assertFalse(any(c[0] == 'move' for c in self.link.calls))

    def test_search_stale_and_stop(self):
        self.frame()
        self.clock.now += .5
        self.control.idle()
        self.assertEqual(self.link.calls[-1], ('stop', None))
        self.assertTrue(self.control._manual_hold)
        self.control.request_action('search')
        self.frame()
        self.control.request_action('stop')
        self.control.idle()
        before = len(self.link.calls)
        self.clock.now += 1
        self.frame(True, dx=50)
        self.assertEqual(len(self.link.calls), before)

    def test_acquire_during_each_leg(self):
        for legs in range(1, 5):
            self.setUp()
            for n in range(legs):
                self.frame()
                if n+1 < legs:
                    self.clock.now = self.control._action_ready_at + .01
            self.clock.now += .1
            self.frame(True, dx=40)
            self.assertIsNone(self.control._action)
            self.assertEqual(self.link.calls[-1], ('stop', None))
            self.clock.now += .05
            self.assertIsNotNone(self.frame(True, dx=20)['cmds']['yaw'])

    def test_acquisition_interrupts_scan(self):
        self.control.request_action('search')
        self.tick()
        self.clock.now += .1
        before = len(self.link.calls)
        self.tick({'valid': True, 'hold': False, 'aim_valid': False})
        self.assertIsNone(self.control._action)
        self.assertFalse(self.control._manual_hold)
        self.assertEqual(self.link.calls[before], ('stop', None))

    def test_self_test_and_stop(self):
        self.control.request_action('self_test')
        self.tick()
        for _ in range(5):
            self.clock.now = self.control._action_ready_at + .01
            self.tick()
        moves = [c[1:3] for c in self.link.calls if c[0] == 'move']
        self.assertEqual(moves, [('yaw', True), ('yaw', False), ('yaw', True),
                                 ('pitch', True), ('pitch', False), ('pitch', True)])
        self.control.request_action('stop')
        self.tick()
        count = len([c for c in self.link.calls if c[0] == 'move'])
        self.clock.now += 10
        self.tick()
        self.assertEqual(count, len([c for c in self.link.calls if c[0] == 'move']))

    def test_touch_press_edge(self):
        class Touch:
            def __init__(self):
                self.value = (15, 450, True)

            def read(self):
                return self.value

        touch = Touch()
        buttons = TouchButtons(640, 480, touch)
        self.assertEqual(buttons.poll(1), 'self_test')
        self.assertIsNone(buttons.poll(1.1))
        touch.value = (0, 0, False)
        buttons.poll(1.2)
        touch.value = (125, 450, True)
        self.assertEqual(buttons.poll(1.3), 'search')

    def test_move_failure_faults_and_stops(self):
        self.link.move = lambda *args, **kwargs: False
        self.control.request_action('search')
        self.frame()
        self.assertEqual(self.aim.state, 'FAULT')
        self.assertIsNone(self.control._action)
        self.assertIn(('stop', None), self.link.calls)


class TaskTest(unittest.TestCase):
    def setUp(self):
        self.clock, self.link = Clock(), Link()
        self.control = VisionControl(Config, self.link, GimbalAim(Config), self.clock,
                                     task_menu=True)

    def frame(self, t, valid=False, dx=0, age=0):
        self.clock.now = t
        return self.control.accept_result(dict(valid=valid, aim_valid=valid,
                                               dx=dx, dy=0), t-age)

    def test_wait_and_buttons(self):
        self.frame(1., True, 40)
        self.control.request_action('Q1')
        self.frame(1.2)
        self.assertFalse(self.link.calls)
        self.assertIn('SELECT', self.control.status())
        class Touch:
            def read(self):
                return self.value
        touch = Touch()
        buttons = TouchButtons(640, 480, touch, task_menu=True)
        for label, rect in zip(('Q1','Q2','Q3','Q4','Q5','Q6','stop'), buttons._rects()):
            x, y, w, h = rect
            touch.value = (x+w//2, y+h//2, True)
            self.assertEqual(buttons.poll(1.), label)
            self.assertIsNone(buttons.poll(5.))
            touch.value = (0, 0, False)
            buttons.poll(6.)

    def test_questions_acquire_and_track(self):
        for name in ('Q2', 'Q3', 'Q4', 'Q5'):
            self.setUp()
            self.control.request_action(name)
            self.frame(1.03, True, 20, age=.06)  # 旧帧不可抢答
            self.assertIsNone(self.control.task_found_s)
            self.assertFalse(any(c[0]=='move' for c in self.link.calls))
            self.assertTrue(self.frame(1.1)['cmds']['yaw'][0])
            result = self.frame(1.25, True, 10)
            self.assertAlmostEqual(result['found_s'], .25)
            self.assertEqual(result['task'], name)
            self.assertEqual(self.link.calls[-1], ('stop', None))
            yaw = self.frame(1.35, True, 10)['cmds']['yaw']
            self.assertIsNotNone(yaw)
            self.assertEqual(self.control.ring.yaw_pulses, -yaw[1])
            self.assertIsNotNone(self.frame(4.5, True, 10)['cmds']['yaw'])
            self.control.request_action('stop')
            self.control.request_action('Q5')
            self.assertIsNone(self.frame(4.6, True, 10)['cmds']['yaw'])
            self.assertIsNone(self.control.task)

    def test_ring_counts_only_after_entry_and_freezes_at_stop(self):
        def measure(t, radius):
            self.clock.now = t
            return self.control.accept_result(dict(valid=True, aim_valid=True,
                                                   dx=0, dy=0, ref_mm=radius), t)
        self.control.request_action('Q2')
        self.assertNotIn('ref_peak_mm', measure(1.1, 40))
        self.assertEqual(measure(1.2, 20)['outside'], 0)
        self.frame(1.3)
        self.assertEqual(measure(1.4, 24)['outside'], 1)
        self.control.request_action('stop')
        out = measure(1.5, 90)
        self.assertEqual((out['ref_peak_mm'], out['measured'], out['missing']), (24, 2, 1))
        self.control.request_action('Q3')
        self.assertNotIn('ref_peak_mm', measure(1.6, 30))

    def test_timeout_from_press_and_retry(self):
        self.control.request_action('Q5')
        for i in range(1,75):
            self.frame(1+i*.04)
        self.assertEqual([c[2] for c in self.link.calls if c[0]=='move'],
                         [True, False, False, True])
        self.clock.now = 4.
        self.control.idle()
        self.assertEqual(self.control.task_end, 'TIMEOUT')
        before = len(self.link.calls)
        self.frame(4.2, True, 30)
        self.assertEqual(len(self.link.calls), before)
        self.control.request_action('Q4')
        result = self.frame(4.3, True, 20)
        self.assertAlmostEqual(result['found_s'], .1)
        self.assertIsNone(result['task_end'])

    def test_fine_command_uses_new_exposure_and_keeps_deadband(self):
        self.control.request_action('Q5')
        self.frame(1.01, True)
        self.assertIsNone(self.frame(1.06, True, 1.8)['cmds']['yaw'])
        first = self.frame(1.10, True, 8)['cmds']['yaw']
        self.assertIsNotNone(first)
        self.assertIsNone(self.frame(1.14, True, 8, age=.035)['cmds']['yaw'])
        second = self.frame(1.16, True, 8)['cmds']['yaw']
        self.assertGreaterEqual(second[1], first[1])
        self.assertGreater(second[3], 0)
        self.assertIsNone(self.frame(1.17, True, -4)['cmds']['yaw'])
        self.assertEqual(self.link.calls[-1], ('stop', 'yaw'))


class MotionFollowTest(unittest.TestCase):
    def test_damp_only_on_repeated_reversals(self):
        aim = GimbalAim(Config)
        def step(t, dx):
            return aim.update(dict(aim_valid=True, valid=True, dx=dx, dy=0,
                                   captured_at=t), t)['cmds']['yaw']
        step(1., 12)
        step(1.1, -12)
        self.assertLess(aim._follow['yaw'].damp_until, 1.1)
        step(1.2, 12)
        self.assertGreater(aim._follow['yaw'].damp_until, 1.2)
        self.assertIsNone(step(1.25, 12))
        self.assertEqual(aim._gate['yaw'], 'damp')
        self.assertIsNotNone(step(1.34, 12))
        self.assertEqual(aim._follow['yaw'].extra, 0)
        self.assertIsNotNone(step(1.7, 12))
        self.assertIsNotNone(step(1.8, 12))
        self.assertGreater(aim._follow['yaw'].extra, 0)

    def test_reference_projection(self):
        matrix = np.array([[.54, .07, 195], [-.05, .51, 142], [.001, -.0006, 1.]])
        for w, h in ((297, 210), (210, 297)):
            p = matrix @ [w/2 + 12, h/2 - 16, 1.]
            result = dict(rect_to_image=matrix, plane_size_mm=(w, h),
                          laser_u=p[0]/p[2], laser_v=p[1]/p[2])
            self.assertAlmostEqual(reference_distance_mm(result), 20.)
        result.update(rect_to_image=np.zeros((3, 3)))
        self.assertIsNone(reference_distance_mm(result))
        self.assertIsNone(reference_distance_mm({}))

    def test_lead_needs_consistent_motion(self):
        f = MotionFollow(Config)
        for i, error in enumerate((0, 2, 4, 6, 5, -1, -3, -5)):
            f.sample(error, 1+i*.04, .04, True)
            self.assertEqual(f.lead > 0, i in (2, 3, 7))
            self.assertLessEqual(f.lead, Config.FOLLOW_LEAD_PX)
        f.sample(-7, 1.32, .2, True)
        self.assertEqual(f.lead, 0)
        f.sample(-9, 1.36, .04, True)
        f.sample(-11, 1.40, .04, True)
        self.assertEqual(f.lead, 0)
        f.sample(-13, 1.44, .04, False)
        self.assertEqual(f.lead, 0)

    def test_no_accumulation_until_motion_complete(self):
        aim = GimbalAim(Config)
        def step(t, dx, valid=True):
            return aim.update(dict(valid=valid, aim_valid=valid, dx=dx, dy=0,
                                   captured_at=t), t)['cmds']['yaw']
        first = step(1., 31)
        for t in (1.005, 1.010, 1.015):
            self.assertIsNone(step(t, 34))
            self.assertEqual(aim._follow['yaw'].extra, 0)
        self.assertGreater(step(1.12, 33)[1], first[1])
        self.assertLessEqual(aim._follow['yaw'].extra, Config.FOLLOW_EXTRA_LIMIT)
        step(1.24, 6)
        self.assertEqual(aim._follow['yaw'].extra, 0)
        step(1.36, 6)
        self.assertGreater(aim._follow['yaw'].extra, 0)
        step(1.48, -6)
        self.assertEqual(aim._follow['yaw'].extra, 0)
        step(1.60, -6)
        step(1.65, 0, False)
        self.assertEqual(aim._follow['yaw'].pulses, 0)

    def test_repeat_motion_and_stop(self):
        # 不同传动下重放同一段横移、换向、静止。每段按估计耗时走完，图像晚 40ms。
        def run(enabled, ppp, lag=0.):
            cfg = type('FollowConfig', (Config,), dict(FOLLOW_ENABLED=enabled))
            aim = GimbalAim(cfg)
            start = end = origin = delta = 0.
            def position(t):
                if end <= start:
                    return origin
                return origin + delta*max(0., min(1., (t-start)/(end-start)))
            errors = []
            for i in range(225):
                t = i*.04
                x = 48 * (t if t <= 2. else max(0., 4.-t))
                error = x - position(t)
                errors.append(abs(error))
                now = t+lag+.04
                out = aim.update(dict(valid=True, aim_valid=True, captured_at=t+lag,
                                      dx=error, dy=0), now)
                if 'yaw' in out['stops']:
                    origin, delta = position(now), 0.
                cmd = out['cmds']['yaw']
                if cmd:
                    ccw, pulses, rpm, acc = cmd
                    self.assertLessEqual(pulses, cfg.MAX_STEP_PULSES)
                    self.assertGreater(acc, 0)
                    origin = position(now)
                    delta = pulses*(-1 if ccw else 1)/ppp
                    start, end = now, now+estimate_move_seconds(pulses, rpm, acc)
            self.assertEqual(aim.state, 'SETTLE')
            self.assertLessEqual(max(errors[-20:]), cfg.DEADBAND_PX)
            return sum(errors[:100])
        for ppp in (.568, 1.5, 3.0, 3.67):
            self.assertLess(run(True, ppp), run(False, ppp))
        # 相机缓存会使 read 返回时刻晚于曝光，停稳后仍需回到死区。
        for lag in (.05, .075):
            run(True, .568, lag)


class HeadingTest(unittest.TestCase):
    def setUp(self):
        self.clock, self.link = Clock(), Link()
        self.imu = YawHistory(Config)
        self.control = VisionControl(Config, self.link, GimbalAim(Config), self.clock,
                                     imu=self.imu)

    def sample(self, t, rate):
        self.imu.push(t, (0, -1, 0), (0, -rate, 0))  # 竖装，左转为正

    def frame(self, stamp, visible=True, dx=0, delay=0):
        self.clock.now = stamp + delay
        return self.control.accept_result(dict(valid=visible, aim_valid=visible,
                                               dx=dx, dy=0), stamp)

    def test_camera_rotation_and_visual_refresh(self):
        for i in range(6):
            self.sample(1+i*.01, 40)
        r = self.frame(1.005, delay=.045)
        self.assertEqual(r['control_source'], 'turn')
        self.assertAlmostEqual(self.imu.delta(1.005, 1.05), 1.8)
        self.assertFalse(r['cmds']['yaw'][0])  # 镜头左转，控制向右
        self.assertEqual(r['dx'], 0)           # 不篡改图像测量值
        for i in range(6, 31):
            self.sample(1+i*.01, 40)
        self.assertEqual(self.frame(1.30)['aim_state'], 'SETTLE')

    def test_quarter_turn(self):
        """理想模型，25fps、20ms 延迟，按估计的运动时间匀速走完每段。"""
        for speed in (-45, 45):
            self.setUp()
            yaw = start = end = amount = 0.
            positions = []
            for i in range(301):
                now = 1 + i*.01
                body = speed if i < 200 else 0
                elapsed = max(0., min(end, now) - max(start, now-.01))
                step = amount*elapsed/(end-start) if elapsed else 0.
                yaw += body*.01 + step
                positions.append(yaw)
                self.sample(now, body + step*100)
                if i < 2 or i%4:
                    continue
                error = positions[i-2]*Config.MOTOR_PULSES_PER_REV/(360*Config.PULSE_PER_PX_YAW)
                r = self.frame(now-.02, abs(positions[i-2]) < 15, error, .02)
                if r['cmds']['yaw']:
                    left, pulses, rpm, acc = r['cmds']['yaw']
                    amount = pulses*360/Config.MOTOR_PULSES_PER_REV*(1 if left else -1)
                    start = now
                    end = now + estimate_move_seconds(pulses, rpm, acc, Config.MOTOR_PULSES_PER_REV)
            self.assertLess(max(map(abs, positions)), 15)
            self.assertEqual(r['aim_state'], 'SETTLE')

    def test_gap_and_relock(self):
        self.sample(.99, -30)
        self.sample(1., -30)
        self.frame(1.)
        for i in range(1, 11):
            self.sample(1+i*.01, -30)
        r = self.frame(1.10, False)
        self.assertEqual(r['control_source'], 'imu_hold')
        self.assertTrue(r['cmds']['yaw'][0])
        self.assertIsNone(r['cmds']['pitch'])
        self.assertFalse(r['valid'])
        for i in range(11, 27):
            self.sample(1+i*.01, -30)
        self.assertEqual(self.frame(1.26, False)['aim_state'], 'HOLD')
        self.assertEqual(self.link.calls[-1], ('stop', None))
        for i in range(27, 36):
            self.sample(1+i*.01, -30)
        self.assertEqual(self.frame(1.35)['aim_state'], 'SETTLE')

    def test_sensor_dropout_invalidates_anchor(self):
        self.sample(.99, 30)
        self.sample(1., 30)
        self.frame(1.)
        self.sample(1.12, 30)
        self.sample(1.13, 30)
        self.assertEqual(self.frame(1.13, False)['aim_state'], 'HOLD')
        self.assertIsNone(self.imu.delta(1., 1.13))
        self.sample(1.14, float('nan'))
        self.assertEqual(self.frame(1.14, dx=30)['control_source'], 'vision')


class AutoCalibrationTest(unittest.TestCase):
    def test_four_step_probe_recovers_scale_and_sign(self):
        """四步探针应能从假被控对象反推出 1/1.76 脉冲/px、方向 -1。"""
        cfg = type('CalibConfig', (Config,), dict(
            AUTO_CALIBRATE=True, AUTO_TRACK_ON_BOOT=True,
            CAL_PROBE_PULSES=60, CAL_PROBE_DEG_S=30.0, CAL_SETTLE_S=0.10,
            CAL_TIMEOUT_S=1.0, CAL_START_TIMEOUT_S=5.0,
            CAL_VALID_FRAMES=4, CAL_STABLE_PX=3.0))
        clock = Clock()
        link = PlantLink(1.76)
        aim = GimbalAim(cfg)
        control = VisionControl(cfg, link, aim, clock)

        def result():
            return dict(valid=True, hold=False, aim_valid=True,
                        raw_u=link.u, raw_v=link.v, u=link.u, v=link.v,
                        captured_at=clock.now)

        for _ in range(400):
            clock.now += 0.15
            control._control(result(), clock.now, True)
            if control._calib_done:
                break

        self.assertTrue(control._calib_done)
        self.assertAlmostEqual(aim.tuning['yaw']['ppp'], 1/1.76, places=2)
        # 假对象里 CCW 让 u 变小；误差为正（靶心偏右）时该往 CCW 走 → sign=+1
        self.assertEqual(aim.tuning['yaw']['sign'], 1)
        self.assertAlmostEqual(aim.tuning['pitch']['ppp'], 1/1.76, places=2)


if __name__ == '__main__':
    unittest.main()
