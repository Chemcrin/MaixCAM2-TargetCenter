"""随相机转动的 MaixCAM2 六轴 IMU。仅积分两次观测间的航向变化。"""
from collections import deque
import math
import threading
import time


class YawHistory:
    """按单调时钟记录连续采样段，查询时对采图时刻做线性插值。"""

    def __init__(self, cfg):
        self.gap = cfg.IMU_MAX_GAP_S
        self.sign = cfg.IMU_YAW_SIGN
        self.samples = deque(maxlen=int(cfg.IMU_SAMPLE_HZ * (cfg.RESULT_MAX_AGE_S +
                                                             cfg.IMU_HOLD_S + 1)))
        self.lock = threading.Lock()
        self.up = None

    def push(self, stamp, acc, gyro):
        with self.lock:
            if self.samples and not 0 < stamp - self.samples[-1][0] <= self.gap:
                self.samples.clear()
                self.up = None
            norm = math.sqrt(sum(v*v for v in acc))
            if not all(map(math.isfinite, (stamp, norm, *gyro))) or max(map(abs, gyro)) >= 999:
                self.samples.clear()
                self.up = None
                return
            # 比赛中板子可能竖装。低通估计竖直轴，减小车身加速对投影的影响。
            if 0.85 <= norm <= 1.15:
                unit = tuple(v/norm for v in acc)
                if self.up is None:
                    self.up = unit
                else:
                    self.up = tuple(.96*a + .04*b for a, b in zip(self.up, unit))
            if self.up is None:
                return
            rate = self.sign * sum(a*b for a, b in zip(self.up, gyro))
            yaw = 0.
            if self.samples:
                t, previous, last_rate = self.samples[-1]
                yaw = previous + (rate + last_rate) * .5 * (stamp - t)
            self.samples.append((stamp, yaw, rate))

    def delta(self, captured, now):
        """采图到最近样本间的相机转角（左正）。不跨缺口，不外推旧角速度。"""
        with self.lock:
            if len(self.samples) < 2 or captured < self.samples[0][0]:
                return None
            # 处理串口期间采样线程可能又写入了一帧，跳过决策时刻之后的数据。
            history = reversed(self.samples)
            for right, current, _ in history:
                if right <= now + 1e-9:
                    break
            else:
                return None
            if now - right > self.gap or captured > now:
                return None
            if captured >= right:
                return 0.
            end = current
            for t, angle, _ in history:
                if t <= captured:
                    return current - (angle + (end-angle)*(captured-t)/(right-t))
                right, end = t, angle
        return None


class CameraIMU(YawHistory):
    """独立采样，不访问串口。SDK 缺失或读数异常时允许视觉独立工作。"""

    def __init__(self, cfg, clock, sensor):
        super().__init__(cfg)
        self.clock, self.sensor = clock, sensor
        self.period = 1.0 / cfg.IMU_SAMPLE_HZ
        self.done = threading.Event()
        self.thread = threading.Thread(target=self._run, name='camera-imu', daemon=True)
        self.thread.start()

    @classmethod
    def open(cls, cfg, clock):
        if not cfg.IMU_ENABLED:
            return None
        try:
            from maix.ext_dev import imu
            sensor = imu.IMU('lsm6dsowtr', mode=imu.Mode.DUAL,
                             acc_odr=imu.AccOdr.ACC_ODR_104,
                             gyro_odr=imu.GyroOdr.GYRO_ODR_104,
                             gyro_scale=imu.GyroScale.GYRO_SCALE_1000DPS)
            calibrated = sensor.calib_gyro_exists()
            if calibrated:
                sensor.load_calib_gyro()
            print('[imu] camera yaw, saved_bias=%s sign=%s' % (calibrated, cfg.IMU_YAW_SIGN))
            return cls(cfg, clock, sensor)
        except Exception as exc:
            print('[imu] vision only: %s' % exc)
            return None

    def _run(self):
        try:
            while not self.done.is_set():
                data = self.sensor.read_all(True, False)  # 已加载的零偏，角速度单位 °/s
                a, g = data.acc, data.gyro
                self.push(self.clock.perf_counter(), (a.x, a.y, a.z), (g.x, g.y, g.z))
                self.done.wait(self.period)
        except Exception as exc:
            with self.lock:
                self.samples.clear()
            print('[imu] read failed, vision only: %s' % exc)

    def close(self):
        self.done.set()
        self.thread.join(timeout=.5)


class HeadingReference:
    """每张有效帧重设黑框方向为零。仅保存当时的水平偏差和采图时间。"""

    def __init__(self, cfg, history):
        self.cfg, self.history = cfg, history
        self.reset()

    def reset(self):
        self.anchor = None

    def correct(self, result, now, tune, settled_at=None):
        visible = result.get('valid') and result.get('aim_valid') and not result.get('hold')
        if visible:
            self.anchor = (result['captured_at'], result['dx'])
        elif result.get('valid') or result.get('hold'):
            self.reset()  # 例如光斑无效，不允许绕过视觉的禁止控制信号
        if not self.anchor or self.history is None:
            return result, 'vision'
        stamp, dx = self.anchor
        if not 0 <= now-stamp <= self.cfg.IMU_HOLD_S:
            self.reset()
            return result, 'vision'
        delta = self.history.delta(stamp, now)
        scale = tune['ppp'] * tune['sign']
        if delta is None or not math.isfinite(scale) or not scale:
            self.reset()
            return result, 'vision'
        # 镜头自身的转动已包含车身和云台，不能再叠加一次电机命令。
        ppd = self.cfg.MOTOR_PULSES_PER_REV * self.cfg.YAW_GEAR_RATIO / 360.
        error = dx*scale/ppd - delta
        limit = self.cfg.IMU_MAX_CORRECTION_DEG
        if visible:
            if abs(delta) > limit:
                self.reset()
                return dict(result, aim_valid=False), 'turn_too_fast'
            # 仅在上次 yaw 动作已结束时估计车身转动。动作中 IMU 也会测到
            # 云台自身转速，不能直接拿来预测下一次动作。
            if settled_at is not None and stamp > settled_at and error:
                window = .02
                change = self.history.delta(now-window, now)
                if change is not None and change*error < 0:
                    rate = abs(change)/window
                    if rate >= self.cfg.TURN_MIN_DPS:
                        lead = min(rate*self.cfg.TURN_LEAD_S, self.cfg.TURN_MAX_LEAD_DEG)
                        error += math.copysign(lead, error)
                        return dict(result, dx=error*ppd/scale, turning=True), 'turn'
            return dict(result, dx=error*ppd/scale), 'vision+imu'
        if abs(error) > limit:
            self.reset()
            return result, 'vision'
        # 短暂丢框只更新 yaw，不伪造视觉 valid，也不沿用上次 pitch 偏差。
        return dict(result, aim_valid=True, dx=error*ppd/scale, dy=0.), 'imu_hold'
