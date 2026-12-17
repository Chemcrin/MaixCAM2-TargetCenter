"""Q6 纸面坐标、单圈轨迹和双弯校时。无串口、无显示依赖。"""
import math


def paper_offset(frame):
    """逆投影参考点，返回相对靶心的有符号毫米坐标。"""
    matrix = frame.get('rect_to_image')
    dims = frame.get('plane_size_mm')
    if matrix is None or dims is None or 'laser_u' not in frame or 'laser_v' not in frame:
        return None
    u, v = frame['laser_u'], frame['laser_v']
    (a, b, c), (d, e, f), (g, h, i) = matrix.tolist()
    a, b, c = a-u*g, b-u*h, u*i-c
    d, e, f = d-v*g, e-v*h, v*i-f
    det = a*e - b*d
    if abs(det) < 1e-9:
        return None
    x, y = (c*e-b*f)/det-dims[0]/2, (a*f-c*d)/det-dims[1]/2
    if math.isfinite(x) and math.isfinite(y):
        return x, y


class Circle:
    """顺时针单圈，首次 RUN 前固定在起点，结束后不回绕。"""

    def __init__(self, cfg, baseline_ms=None, lead=0.):
        self.cfg = cfg
        self.radius = cfg.CIRCLE_RADIUS_MM
        self.period = baseline_ms/1000. if baseline_ms else cfg.CIRCLE_TIME_S
        if not (0 <= lead < self.period and math.isfinite(self.period)
                and 0 < cfg.CIRCLE_ALIGN_MM < self.radius < cfg.TARGET_SHORT_MM/2
                and 0 < cfg.CIRCLE_RATE_LIMIT < 1 and cfg.CIRCLE_RAMP_S > 0
                and cfg.CIRCLE_ALIGN_FRAMES >= 1):
            raise ValueError('invalid Q6 timing or geometry')
        self.lead = lead
        self.nominal = 360. / (self.period-lead)
        self.start = None
        self.anchor = self.phase = self.ramp = 0.
        self.rate = self.goal = self.nominal
        self.index = self.aligned = 0
        self.axis = (1., 0.)
        self.width = None
        self.last_valid = self.previous = self.measured = None

    def begin(self, now):
        if self.start is None:
            self.start = self.anchor = self.last_valid = now
            print('[circle] start period=%.3fs' % self.period)

    def sample(self, now):
        if self.start is None:
            return 0., 0.
        elapsed = max(0., now-self.anchor)
        # 对线性变速段积分。漏帧不拖慢画圆，切换预测不改变当前相位。
        t = min(elapsed, self.ramp)
        speed = self.rate + (self.goal-self.rate)*t/self.ramp if self.ramp else self.goal
        angle = self.phase + (self.rate+speed)*t*.5 + (elapsed-t)*self.goal
        return min(360., angle), speed

    def correct(self, now, timing):
        if self.start is None or timing.finish_ms is not None:
            return
        index = max(timing.exits, default=0)
        if not self.index < index <= 2:
            return
        self.index = index
        prediction = timing.predict_finish_ms(1)
        if not prediction:
            return
        left = prediction/1000. - (now-self.start) - self.lead
        phase, rate = self.sample(now)
        limit = self.cfg.CIRCLE_RATE_LIMIT
        if left <= 0 or phase >= 360 or abs(prediction/1000./self.period-1) > limit:
            return
        ramp = min(self.cfg.CIRCLE_RAMP_S, left*.5)
        goal = (360.-phase-rate*ramp*.5)/(left-ramp*.5)
        self.goal = max(self.nominal*(1-limit), min(self.nominal*(1+limit), goal))
        self.phase, self.rate, self.anchor, self.ramp = phase, rate, now, ramp
        print('[circle] C%d phase=%.1f rate=%.2f predicted_ms=%d' %
              (index, phase, self.goal, prediction))

    def _orientation(self, rows, w, h):
        # 取中心处两条投影轴的方向。角点循环换序时选择最接近上帧正轴的方向。
        (a, b, c), (d, e, f), (g, k, i) = rows
        u, v, z = a*w+b*h+2*c, d*w+e*h+2*f, g*w+k*h+2*i
        ex, ey = a*z-g*u, d*z-g*v
        fx, fy = b*z-k*u, e*z-k*v
        det = ex*fy-ey*fx
        if not math.isfinite(det) or det <= 1e-10:
            return None
        best = -1.
        for j, (x, y) in enumerate(((ex, ey), (fx, fy), (-ex, -ey), (-fx, -fy))):
            length = math.hypot(x, y)
            score = (self.axis[0]*x+self.axis[1]*y)/length
            if score > best:
                best, direction, quarter = score, (x/length, y/length), j
        width = h if quarter % 2 else w
        if best < .65 or (self.width is not None and width != self.width):
            return None
        self.axis, self.width = direction, width
        return quarter * math.pi / 2

    def target(self, frame, now):
        """只改控制偏差，保留检测器的中心和四角。无可信投影时禁止退回追中心。"""
        angle, _ = self.sample(now)
        frame.update(circle_deg=angle, circle_radius=self.radius, circle_ready=False)
        valid = frame.get('valid') and frame.get('aim_valid') and not frame.get('hold')
        frame['aim_valid'] = False
        point = frame.get('paper_xy') if valid else None
        if valid and point is None:
            point = paper_offset(frame)
        if point is None:
            self.aligned = 0
            return
        w, h = frame['plane_size_mm']
        rows = frame['rect_to_image'].tolist()
        offset = self._orientation(rows, w, h)
        if offset is None:
            self.aligned = 0
            return
        theta = math.radians(angle) + offset
        tx, ty = self.radius*math.cos(theta), self.radius*math.sin(theta)
        x, y = tx+w/2, ty+h/2
        (a, b, c), (d, e, f), (g, k, i) = rows
        z = g*x+k*y+i
        if abs(z) < 1e-9:
            self.aligned = 0
            return
        u, v = (a*x+b*y+c)/z, (d*x+e*y+f)/z
        if not math.isfinite(u) or not math.isfinite(v):
            self.aligned = 0
            return
        px, py = point
        radius = math.hypot(px, py)
        error = math.hypot(tx-px, ty-py)
        stamp = frame['captured_at']
        if self.last_valid is not None and stamp-self.last_valid > self.cfg.RESULT_MAX_AGE_S:
            self.aligned = 0
        self.last_valid = stamp
        self.aligned = self.aligned+1 if error <= self.cfg.CIRCLE_ALIGN_MM else 0
        frame.update(aim_valid=True, circle_uv=(u, v), dx=u-frame['laser_u'], dy=v-frame['laser_v'],
                     ref_mm=radius, circle_error=abs(radius-self.radius), point_error=error,
                     circle_ready=self.aligned >= self.cfg.CIRCLE_ALIGN_FRAMES)
        if self.start is not None and stamp >= self.start and radius > self.radius/2:
            # 参考点方位展开，保留少画和多画；fixed 模式只能估算。
            bearing = math.degrees(math.atan2(py, px)-offset)
            delta = (bearing-(self.previous or 0.)+180.) % 360.-180.
            self.measured = (self.measured or 0.) + delta
            self.previous = bearing
            frame['circle_est'] = self.measured
