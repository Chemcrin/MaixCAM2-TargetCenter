"""③ 逻辑层：流程编排、状态机、对外接口 —— `main.py` 的业务本体就在这里。

四层之一，装"决定该做什么"的全部代码，**一行副作用都不做**：

    结果契约   fail_result / finish_result
    检测器     RectangleCenterDetector（环-洞结构 + ROI 跟踪）
               LaserSpotDetector（光斑读数）
    闭环决策   GimbalAim（BOOT/COARSE/FINE/SETTLE/HOLD/FAULT）
               VisionControl（识别 → 偏差 → 决策；命令只填进 `self.commands`）
    主循环     `_capture_loop`（三条时间轴调度）/ `run`（装配）/ `_release`（按序释放）
    命令行入口 见根目录 `main.py`；对外脚本接口见根目录 `target_api.py`

依赖方向：**本层 import 轮询层、算法层、执行层**，反向一律禁止。
本层不直接产生副作用：

    绘制 → `output.draw_result` / `output.draw_preview` / `output.Preview`
    串口 → `output.stop_motion` / `output.apply_commands`

`link.move` / `link.stop` 在整份代码里只允许出现在执行层，逻辑层只产出
`{'yaw': (ccw, pulses, rpm) | None, 'pitch': ...}` 这样的决策值。

时序约定（不可改）：`stop_motion()` 返回 False 时**必须立刻终止**本轮决策链，
不能继续下发。"先停后走"与 ACK/E2 看门狗都依赖这一点。
"""
import math
import os
import threading
import time

import cv2
import numpy as np

from .algo import (deviation, edge_lengths, order_quad, profile_samples,
                   project_points, quad_diagonal_center, rect_quad,
                   refine_sample_points, sample_points, valid_quad)
from .chassis import Chassis
from .circle import Circle, paper_offset
from .heading import CameraIMU, HeadingReference
from .output import (Preview, TouchButtons, aligned_frame, apply_commands, display_result,
                    draw_preview, perf_line, stop_motion)
from .poll import FramePoller, FrameRate, LatestFrameWorker, to_gray_frame
from .zdt import StepperLink, estimate_move_seconds, speed_profile

BUILD_ID = "3.0.0-2026-12-17"

# 主循环单轮超过该毫秒数（不含 show）即判为"慢"，打一次归因提示。
MAIN_LOOP_SLOW_MS = 66.0

# 结果阶段词汇（检测器写入 result["stage"]）
STAGE_PLANE = "plane_frame"
STAGE_NONE = "no_black_frame"


def _implied_fov(pulses_per_px, cfg):
    """用标定值反推水平视场，做常识校验（先假设无减速比）。"""
    px_per_pulse = 1.0/max(1e-6, float(pulses_per_px))
    deg_per_pulse = 360.0/float(cfg.MOTOR_PULSES_PER_REV)
    px_per_deg = px_per_pulse/deg_per_pulse
    f_px = px_per_deg*180.0/math.pi
    return 2.0*math.degrees(math.atan((cfg.CAMERA_W/2.0)/max(1.0, f_px)))


# ================================================================== 结果契约
def fail_result(stage, fail_stage, reason):
    """统一的失败结果。`fail_stage` 是走过的层，`reason` 是首次失败原因。"""
    return dict(valid=False, stage=stage, fail_stage=fail_stage, fail_reason=reason)


def finish_result(result, timestamp, image_size, started):
    """补齐时间戳、图像尺寸、耗时。"""
    result.update(captured_at=timestamp, image_size=image_size,
                  detector_ms=(time.perf_counter() - started) * 1000.0)
    return result


def _poly_area_py(quad):
    """四点多边形面积（纯 Python：板上每次 numpy 调用约 1ms，四点不值得付）。"""
    total = 0.0
    n = len(quad)
    for i in range(n):
        x1, y1 = float(quad[i][0]), float(quad[i][1])
        x2, y2 = float(quad[(i + 1) % n][0]), float(quad[(i + 1) % n][1])
        total += x1 * y2 - x2 * y1
    return abs(total) * 0.5


def _median(values):
    """用于每边约 24 个元素的非空样本，避开板上小数组的通用归约开销。"""
    ordered = sorted(values)
    n = len(ordered)
    return (ordered[n//2] + ordered[(n-1)//2]) * .5


def _aspect_py(quad):
    """四边形长边/短边（>=1），纯 Python。仅作日志与显示的标量指标。"""
    n = len(quad)
    lengths = [math.hypot(float(quad[(i + 1) % n][0]) - float(quad[i][0]),
                          float(quad[(i + 1) % n][1]) - float(quad[i][1])) for i in range(n)]
    a = (lengths[0] + lengths[2]) * 0.5
    b = (lengths[1] + lengths[3]) * 0.5
    lo, hi = min(a, b), max(a, b)
    return float(hi / lo) if lo > 1e-6 else 0.0


# ================================================================== 编排
class RectangleCenterDetector:
    """黑框检测 + ROI 跟踪：低分辨率四边形提案 → 窄带黑带验证 → 当前帧四边精修。

    三段各自的理由（每一条都对应板上实测）：

    - **提案**：在 1/2 尺度上整幅一次 Otsu（无确认目标才退化到自适应阈值），
      连通域 + 多边形逼近出四边形。不用全图 Canny/Hough：板端一次 cv2 调用约 1ms，
      Hough 的参数扫描是几十次调用，帧率直接被吃掉。
    - **验证**：把物理矩形（纸面 + 胶带）按真实带宽向内、向外各取两点，
      要求"两点都暗、纸面一点明显更亮"，且四条边里至少三条覆盖达标。
      带宽因此进入判据 —— 细边框、印刷细环、洞洞板、门框在结构上就过不来。
    - **精修**：沿四边法线采样拟线。弱边候选必须精修复核通过，才可报告有效。
    - **中心取内框对角线交点**：优先实测纸边。仅有外框时按等宽模型推算并标记。

    锁定后只在上帧框附近的 ROI 里重复同一套判据，失败才回全图重搜。
    """

    def __init__(self, config):
        self.cfg = config
        self.search_width = float(getattr(config, "SEARCH_WIDTH", 320))
        self.edge_samples = int(getattr(config, "EDGE_SAMPLES", 24))
        self.refine_radius = int(getattr(config, "REFINE_RADIUS", 6))
        self.track_radius = int(getattr(config, "TRACK_RADIUS", 12))
        self.min_contour_area = float(getattr(config, "MIN_CONTOUR_AREA", 350.0))
        self.min_quad_side = float(getattr(config, "MIN_QUAD_SIDE", 14.0))
        self.min_area_ratio = float(getattr(config, "MIN_AREA_RATIO", 0.025))
        self.max_area_ratio = float(getattr(config, "MAX_AREA_RATIO", 0.92))
        self.max_candidates = int(getattr(config, "MAX_CANDIDATES", 8))
        self.max_contours = int(getattr(config, "MAX_CONTOURS", 128))
        self.approx_epsilon = float(getattr(config, "APPROX_EPSILON", 0.025))
        self.max_line_residual = float(getattr(config, "MAX_LINE_RESIDUAL_PX", 2.0))
        self.adaptive_block = int(getattr(config, "ADAPTIVE_BLOCK_SIZE", 31))
        self.adaptive_c = float(getattr(config, "ADAPTIVE_C", 8.0))
        self.min_edge_coverage = float(getattr(config, "MIN_EDGE_COVERAGE", 0.55))
        self.weak_edge_coverage = float(getattr(config, "WEAK_EDGE_COVERAGE", 0.25))
        self.max_dark_ratio = float(getattr(config, "MAX_DARK_BRIGHT_RATIO", 0.72))
        self.min_edge_contrast = float(getattr(config, "MIN_EDGE_CONTRAST", 20.0))
        self.tape_mm = float(getattr(config, "BLACK_FRAME_MM", 18.0))
        self.aspect_min = float(getattr(config, "RECT_ASPECT_MIN", 1.05))
        self.perspective_ratio = float(config.RECT_PERSPECTIVE_RATIO)
        self.aspect_max = float(getattr(config, "RECT_ASPECT_MAX", 3.40))
        self.short_mm = float(getattr(config, "TARGET_SHORT_MM", 210.0))
        self.long_mm = float(getattr(config, "TARGET_LONG_MM", 297.0))
        self.model_mm = tuple(getattr(config, "RECT_MODEL_MM", (297.0, 210.0)))
        self.roi_padding = float(getattr(config, "ROI_PADDING", 0.20))
        self.roi_min_padding = float(getattr(config, "ROI_MIN_PADDING", 24.0))
        self.min_roi_size = int(getattr(config, "MIN_ROI_SIZE", 32))
        self.center_alpha = float(getattr(config, "CENTER_ALPHA", 0.70))
        self.filter_reset = float(getattr(config, "FILTER_RESET_PX", 25.0))
        self.keep_stages = bool(getattr(config, "RECT_KEEP_STAGES", False))
        if self.tape_mm <= 0 or self.tape_mm * 2 >= self.short_mm:
            raise ValueError("BLACK_FRAME_MM must be less than half the short side")
        self._kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        self._sample_t = np.linspace(0.12, 0.88, max(6, self.edge_samples), dtype=np.float32)
        self._profile_cache = {}
        self._offset_cache = {}
        # 上一帧胜出的"纸面横放/竖放"物理解释：跟踪态先试它，通过就不再试另一种。
        self._layout = None
        self._layout_kept = 0     # 命中上帧解释（少做一次体检）的次数，排障用
        self._profiles = 0        # 本帧真正做过的带宽体检次数（= 单应 + 采样次数）
        # 丢锁后重搜的调度状态：一帧最多一条重搜路径 + 单帧时间预算。
        self._budget_ms = float(getattr(config, "SEARCH_BUDGET_MS", 150.0))
        self._truncated = False   # 本帧是否因为预算提前收手（下一帧换另一种阈值优先试）
        self._adaptive_first = False
        self._mode_first = None   # 本帧先试的阈值档（otsu / adaptive），排障用
        self.last_stages = {}
        self.last = None
        self.reset()

    def reset(self):
        """清空跟踪与平滑状态。换靶/重开一题/独立图片之间必须调用。"""
        self._track = None
        self._smooth = None
        self._layout = None
        self._frame = 0
        self._search_count = 0
        self._threshold_count = 0
        self._proposals = 0
        self._timing = dict(prep=0.0, comp=0.0, quad=0.0)

    # ------------------------------------------------------------- 内部工具
    def _valid_quad(self, q, shape, allow_border=False):
        return valid_quad(q, shape, self.min_quad_side, self.min_contour_area,
                          allow_border=allow_border)

    def _physical_layouts(self, q):
        """纸面横放还是竖放：两种对应关系都试，强透视会让图像边长次序反转。"""
        lengths = edge_lengths(q)
        pair_a = (lengths[0] + lengths[2]) * 0.5
        pair_b = (lengths[1] + lengths[3]) * 0.5
        short, long = self.short_mm, self.long_mm
        if pair_a >= pair_b:
            return ((long, short), (short, long))
        return ((short, long), (long, short))

    def _profile(self, gray, q, kind, width, height):
        """映射四边上的少量点：暗带两个采样点都须暗，框内的纸面须明显更亮。"""
        tape = self.tape_mm
        physical_boundary = rect_quad(width, height, tape if kind == "inner" else 0.0)
        try:
            phys_to_img = cv2.getPerspectiveTransform(physical_boundary, np.asarray(q, np.float32))
        except cv2.error:
            return None
        if not np.all(np.isfinite(phys_to_img)):
            return None
        key = (kind, width, height, tape)
        samples_phys = self._profile_cache.get(key)
        if samples_phys is None:
            samples_phys = profile_samples(kind, width, height, tape, self._sample_t)
            if samples_phys is None:
                return None
            self._profile_cache[key] = samples_phys
        mapped = project_points(phys_to_img, samples_phys.reshape(-1, 2)).reshape(samples_phys.shape)
        gh, gw = gray.shape
        if (mapped[..., 0].min() < 0 or mapped[..., 1].min() < 0 or
                mapped[..., 0].max() >= gw - 1 or mapped[..., 1].max() >= gh - 1):
            return None
        self._profiles += 1
        values = sample_points(gray, mapped).astype(np.float32)
        # 暗带两点取最大值：显示器窄边框的第二点可能已经跨进亮屏，取大值即判它不达标。
        dark = np.maximum(values[:, :, 0], values[:, :, 1])
        bright = values[:, :, 2]
        contrast = bright - dark
        coverage = ((contrast >= self.min_edge_contrast) &
                    (dark <= bright * self.max_dark_ratio)).mean(axis=1)
        if np.count_nonzero(coverage >= self.min_edge_coverage) < 3:
            return None
        median = _median(contrast.ravel().tolist())
        # 对比度足够后，优先保留四边均有支持的候选，避免高亮背景压过纸边。
        score = float(coverage.mean() + coverage.min() +
                      0.25 * min(1., median / max(1., self.min_edge_contrast * 3)))
        return dict(matrix=phys_to_img, coverage=coverage, score=score,
                    contrast=median,
                    min_contrast=float(contrast.min()))

    def _verify(self, gray, q, kind, refined=False, retry=None, layout=None):
        """把提案四边形当作物理解释一遍：带宽、亮度、覆盖率、内外框都自洽才算通过。

        纸面横放/竖放两种解释都要试——强透视会让图像边长次序反转。但**上帧胜出的那种
        先试，通过就不再试另一种**：跟踪态绝大多数帧的物理解释不变，省掉一次单应 +
        带宽采样（板上约 9ms，占跟踪帧成本的 1/4）。判据本体一个都没动：仍是同一套
        带宽/亮度/覆盖率门，只是不再对同一条边做第二遍体检。
        """
        if refined:
            # 精修已验证凸性与边界，交点按上帧边序排列。保留最小 x+y 起点约定。
            start = int((q[:, 0] + q[:, 1]).argmin())
            if start:
                q = np.roll(q, -start, axis=0)
                if layout and start % 2:
                    layout = layout[::-1]
        else:
            q = order_quad(q)
            if not self._valid_quad(q, gray.shape):
                return None
        aspect = _aspect_py(q)
        if aspect > self.aspect_max:
            return None
        if aspect < self.aspect_min:
            # 横版 A4 在赛道拐角可能投影成近正方形。仅明显近大远小的梯形
            # 可以继续接受后续带宽、覆盖率验证，正视方框仍然拒绝。
            a, b, c, d = edge_lengths(q)
            if max(a/c, c/a, b/d, d/b) < self.perspective_ratio:
                return None
        best = None
        cached = layout
        layouts = (cached, cached[::-1]) if cached is not None else self._physical_layouts(q)
        for width, height in layouts:
            evidence = self._profile(gray, q, kind, width, height)
            if evidence is None:
                continue
            if evidence["coverage"].min() < self.weak_edge_coverage:
                # 只记下可补拟的三边候选。第四边不过线时绝不产生有效结果。
                if retry is not None:
                    retry.append((evidence["score"], q, kind))
                continue
            matrix = evidence["matrix"]
            outer = project_points(matrix, rect_quad(width, height)).astype(np.float32)
            inner = project_points(matrix, rect_quad(width, height, self.tape_mm)).astype(np.float32)
            if not self._valid_quad(outer, gray.shape):
                continue
            item = dict(quad=q, outer_quad=outer, inner_quad=inner, kind=kind,
                        rect_to_image=matrix, width_mm=width, height_mm=height,
                        score=evidence["score"], contrast=evidence["contrast"],
                        min_contrast=evidence["min_contrast"], coverage=evidence["coverage"])
            if best is None or item["score"] > best["score"]:
                best = item
            if (width, height) == cached:
                self._layout_kept += 1
                break                    # 与上帧同一解释且已通过 -> 另一种不必再试
        return best

    def _refine(self, gray, q, kind, radius):
        """当前帧窄带梯度采样 → 每边鲁棒拟线 → 相邻求交，得到亚像素四角。"""
        q = np.asarray(q, np.float32)
        if edge_lengths(q).min() < 10:
            return None
        points, base, normals, offsets = refine_sample_points(q, self._sample_t, radius)
        h, w = gray.shape
        valid = ((points[..., 0] >= 1) & (points[..., 0] < w - 1) &
                 (points[..., 1] >= 1) & (points[..., 1] < h - 1)).all(axis=2)
        values = sample_points(gray, points).astype(np.float32)
        gradient = values[:, :, 2:] - values[:, :, :-2]
        # 内框：向内是亮纸面（梯度为正）；外框：向内先跨过暗带（梯度为负）。
        if kind == "outer":
            gradient *= -1
        penalty = self._offset_cache.get(radius)
        if penalty is None:
            penalty = np.abs(offsets[1:-1])[None, None, :] * 0.35
            self._offset_cache[radius] = penalty
        idx = np.argmax(gradient - penalty, axis=2)
        strength = np.take_along_axis(gradient, idx[..., None], axis=2)[..., 0]
        shift = offsets[idx + 1]
        min_points = max(5, int(len(self._sample_t) * self.weak_edge_coverage))
        lines = []
        good = valid & (strength >= self.min_edge_contrast * 0.65)
        for i in range(4):
            values = shift[i, good[i]].tolist()
            if len(values) < min_points:
                return None
            median = _median(values)
            spread = _median(abs(x-median) for x in values)
            keep = good[i] & (np.abs(shift[i] - median) <= max(2.5, spread * 3.0))
            pts = base[i, keep] + shift[i, keep, None] * normals[i]
            if len(pts) < 5:
                return None
            vx, vy, x, y = cv2.fitLine(pts, cv2.DIST_HUBER, 0, 0.01, 0.01).reshape(4)
            residual = np.abs((pts[:, 0] - x) * vy - (pts[:, 1] - y) * vx)
            if _median(residual.tolist()) > self.max_line_residual:
                return None
            # 与原实现保持相同精度，直线系数用 float32，随后以双精度求交。
            lines.append((float(-vy), float(vx), float(vy*x-vx*y)))
        corners = []
        for i, (a, b, c) in enumerate(lines):
            u, v, w = lines[i-1]
            den = u*b-v*a
            if abs(den) < 1e-8:
                return None
            x, y = (v*c-w*b)/den, (w*a-u*c)/den
            if math.hypot(x-float(q[i, 0]), y-float(q[i, 1])) > radius * 2.8:
                return None
            corners.append((x, y))
        refined = np.asarray(corners, np.float32)
        return refined if self._valid_quad(refined, gray.shape) else None

    def _candidate_quads(self, mask, paper=None):
        """暗块外轮廓（outer）+ 亮面补集轮廓（inner）都做提案，去重后按面积取前 N。

        ★ 这一层**不按时间截断**：`findContours` 的检索顺序是空间顺序，砍尾巴等于每帧
        都从左上角开始砍掉后半幅，下一帧还是同一刀——目标可能永远轮不到，那是识别退化。
        单帧预算只作用在它后面（候选验证、第二档阈值）。这一层真正的贵点是每条轮廓两次
        图像库调用（boundingRect + contourArea），要提速应改这里，但要单独一轮、单独验。
        """
        # MIN_AREA_RATIO 以外框计。内框天生小一圈，按纸面与胶带的面积比折算。
        inner_ratio = ((1 - 2*self.tape_mm/self.long_mm) *
                       (1 - 2*self.tape_mm/self.short_mm))
        max_area = mask.size * self.max_area_ratio
        candidates = []
        if paper is None:
            paper = cv2.bitwise_not(mask)
        for source, kind, limit in ((mask, "outer", None), (paper, "inner", self.max_contours)):
            factor = inner_ratio if kind == 'inner' else 1.
            min_area = max(self.min_contour_area, mask.size * self.min_area_ratio * factor)
            # 亮背景包围闭合黑框时，RETR_EXTERNAL 会把真实纸面当作嵌套区域漏掉。
            mode = cv2.RETR_EXTERNAL if kind == "outer" else cv2.RETR_CCOMP
            contours, hierarchy = cv2.findContours(source, mode, cv2.CHAIN_APPROX_SIMPLE)[-2:]
            if limit is not None and hierarchy is not None:
                contours = [contours[i] for i in np.flatnonzero(hierarchy[0, :, 3] < 0)[:limit]]
            eligible = []
            for contour in contours:
                _x, _y, bw, bh = cv2.boundingRect(contour)
                if min(bw, bh) < self.min_quad_side or bw * bh < min_area:
                    continue
                area = abs(float(cv2.contourArea(contour)))
                if min_area <= area <= max_area:
                    eligible.append((area, contour))
            # 取面积最大的若干个再做多边形逼近：检索顺序是空间顺序，不是面积顺序。
            for area, contour in sorted(eligible, key=lambda item: item[0], reverse=True)[:self.max_candidates]:
                perimeter = cv2.arcLength(contour, True)
                approx = cv2.approxPolyDP(contour, self.approx_epsilon * perimeter, True)
                if len(approx) != 4:
                    hull = cv2.convexHull(contour)
                    approx = cv2.approxPolyDP(hull, self.approx_epsilon * 1.4 * cv2.arcLength(hull, True), True)
                if len(approx) != 4 or not cv2.isContourConvex(approx):
                    continue
                q = order_quad(approx.reshape(4, 2))
                if not self._valid_quad(q, mask.shape, allow_border=True):
                    continue
                candidates.append((q, kind, area))
        # 同类候选去重。内外轮廓是两次独立观测，保留到验证阶段再比较。
        unique = []
        for candidate in sorted(candidates, key=lambda item: item[2], reverse=True):
            q, kind, _area = candidate
            duplicate = any(np.mean(np.linalg.norm(q - old[0], axis=1)) < 5.0 and kind == old[1]
                            for old in unique)
            if not duplicate:
                unique.append(candidate)
        return self._filter_nested(unique, inner_ratio)[:self.max_candidates]

    @staticmethod
    def _filter_nested(candidates, inner_ratio):
        """亮面嵌在完整暗框里时，排除明显过宽的同心暗带。背景融合时不猜外沿。"""
        result, outers = [], []
        for q, kind, area in candidates:
            center = quad_diagonal_center(q)
            if center is None:
                continue
            if kind == "outer":
                outers.append((center, area, q))
            elif any(area < outer_area * inner_ratio ** 2 and
                     math.hypot(center[0]-p[0], center[1]-p[1]) < .05 * math.sqrt(area) and
                     all(cv2.pointPolygonTest(outer, pt, False) >= 0 for pt in q.tolist())
                     for p, outer_area, outer in outers):
                # 两次等比例内缩后的面积比，给透视与低分辨率锯齿留余量。
                continue
            result.append((q, kind, area))
        return result

    def _scan(self, gray, roi=None):
        """在 roi（或整幅）里做一次"降采样 → 阈值 → 提案 → 验证 → 精修"。

        单帧时间预算（`SEARCH_BUDGET_MS`）只约束"这一帧还继续验不验"：到点就收手并记
        `truncated`，绝不放宽带宽/亮度/覆盖率/形状门。**提案阶段（轮廓遍历）不截断**，
        所以候选集与不加预算时完全一致；被截掉的只是尾部候选的"体检"。
        真目标通常按面积排在最前面，早就验完了。
        """
        deadline = None
        if self._budget_ms > 0:
            deadline = time.perf_counter() + self._budget_ms / 1000.0
        x, y, w, h = roi if roi is not None else (0, 0, gray.shape[1], gray.shape[0])
        crop = gray[y:y + h, x:x + w]
        if crop.size == 0:
            return None
        started = time.perf_counter()
        scale = min(1.0, self.search_width / w)
        sw, sh = max(32, round(w * scale)), max(24, round(h * scale))
        small = cv2.resize(crop, (sw, sh), interpolation=cv2.INTER_AREA) if scale < 1 else crop
        xy_scale = np.array([w / float(sw), h / float(sh)], np.float32)
        # INTER_AREA 缩小后像素中心对应原图覆盖区域的中心。
        origin = np.array([x, y], np.float32) + (xy_scale - 1.) * .5
        # 先全局 Otsu；本次扫描没有确认目标才退化到局部阈值。不做阈值扫描、不做全图 Hough。
        otsu, otsu_mask = cv2.threshold(small, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)
        self._timing["prep"] += (time.perf_counter() - started) * 1000.0
        # 上一帧没机会跑自适应阈值的话，这一帧先试它：预算不能把退路永久饿死。
        modes = ("adaptive", "otsu") if self._adaptive_first else ("otsu", "adaptive")
        self._adaptive_first = False
        self._mode_first = modes[0]
        ran_adaptive = False
        has_adaptive = "adaptive" in modes
        for mode in modes:
            if deadline is not None and time.perf_counter() > deadline:
                self._truncated = True
                self._adaptive_first = has_adaptive and not ran_adaptive
                break
            started = time.perf_counter()
            if mode == "adaptive":
                ran_adaptive = True
            if mode == "otsu":
                mask = otsu_mask
                threshold = int(otsu)
            else:
                block = self.adaptive_block + (1 - self.adaptive_block % 2)
                mask = cv2.adaptiveThreshold(small, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                                             cv2.THRESH_BINARY_INV, block, self.adaptive_c)
                threshold = "adaptive"
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._kernel)
            self._threshold_count += 1
            self._search_count += 1
            if self.keep_stages:
                self.last_stages = dict(binary=mask)
            paper = None
            if mode == "otsu" and cv2.countNonZero(mask) > mask.size // 2:
                # 大面积暗背景使 Otsu 阈值偏低，反光会把纸面与支架连成一块。
                # 仅收紧亮面提案，暗带及原灰度图的验证标准保持不变。
                light = cv2.bitwise_not(otsu_mask)
                split = (otsu + cv2.mean(small, mask=light)[0]) * .5
                paper = cv2.threshold(small, split, 255, cv2.THRESH_BINARY)[1]
                paper = cv2.morphologyEx(paper, cv2.MORPH_OPEN, self._kernel)
            proposals = self._candidate_quads(mask, paper)
            self._proposals += len(proposals)
            self._timing["prep"] += (time.perf_counter() - started) * 1000.0
            best, retries = None, []
            for q, kind, _area in proposals:
                if deadline is not None and time.perf_counter() > deadline:
                    self._truncated = True
                    self._adaptive_first = has_adaptive and not ran_adaptive
                    break
                q = q * xy_scale + origin
                started = time.perf_counter()
                verified = self._verify(gray, q, kind, retry=retries)
                self._timing["comp"] += (time.perf_counter() - started) * 1000.0
                if verified is not None and (best is None or self._rank(verified) > self._rank(best)):
                    best = verified
            if best is not None:
                q, kind = best["quad"], best["kind"]
            elif retries and not self._truncated:
                _, q, kind = max(retries, key=lambda item: item[0])
            else:
                continue
            if deadline is None or time.perf_counter() <= deadline:
                started = time.perf_counter()
                # 斜视时纸面角点可能沿长边偏移，窄窗口只看见局部梯度。
                # 仅弱内边借用跟踪半径。外框周围的背景干扰仍用窄窗口隔离。
                radius = self.refine_radius
                if kind == "inner" and (best is None or best["coverage"].min() < self.min_edge_coverage):
                    radius = max(radius, self.track_radius)
                refined = self._refine(gray, q, kind, radius)
                if refined is not None:
                    layout = (best["width_mm"], best["height_mm"]) if best else None
                    precise = self._verify(gray, refined, kind, refined=True, layout=layout)
                    if precise is not None:
                        precise["refined"] = True
                        best = precise
                self._timing["quad"] += (time.perf_counter() - started) * 1000.0
            else:
                self._truncated = True
            if best is not None and (best.get("refined") or
                                     best["coverage"].min() >= self.min_edge_coverage):
                best["threshold"] = threshold
                return best
        return None

    @staticmethod
    def _rank(item):
        """在同一阈值档内比较证据，接近时优先直接观测的纸边。"""
        return item["score"] + (0.1 if item["kind"] == "inner" else 0.)

    def _search_roi(self, gray):
        """上帧外框外扩一圈的搜索窗；窗太小说明框已贴边，直接回全图。"""
        if self._track is None:
            return None
        q = np.asarray(self._track["outer_quad"], np.float32)
        lo, hi = q.min(axis=0), q.max(axis=0)
        pad = np.maximum((hi - lo) * self.roi_padding, self.roi_min_padding)
        lo = np.maximum(0, np.floor(lo - pad)).astype(int)
        hi = np.minimum([gray.shape[1], gray.shape[0]], np.ceil(hi + pad)).astype(int)
        if np.any(hi - lo < self.min_roi_size):
            return None
        return int(lo[0]), int(lo[1]), int(hi[0] - lo[0]), int(hi[1] - lo[1])

    def _fail_reason(self):
        """no_proposal = 画面里连候选块都没有；all_filtered = 有候选但带宽/亮度/覆盖率不过。"""
        return "all_filtered" if self._proposals else "no_proposal"

    # ------------------------------------------------------------- 对外入口
    def process(self, gray, timestamp=None):
        started = time.perf_counter()
        ts = started if timestamp is None else float(timestamp)
        if not np.isfinite(ts):
            raise ValueError("non-finite timestamp")
        g = to_gray_frame(gray)
        self._frame += 1
        self._search_count = self._threshold_count = self._proposals = 0
        self._profiles = 0
        self._truncated = False
        scanned = False          # 本帧已经跑过一条重搜路径（ROI 或全图），不再跑第二条
        self._timing = dict(prep=0.0, comp=0.0, quad=0.0)
        candidate, search_mode = None, None
        if self._track is not None and g.size:
            old_q, kind = self._track["detected_quad"], self._track["kind"]
            # 跟踪态也要有分项计时：否则 [perf] 里 det_split 恒为 0，等于盲调。
            t_stage = time.perf_counter()
            q = self._refine(g, old_q, kind, self.track_radius)
            self._timing["quad"] += (time.perf_counter() - t_stage) * 1000.0
            if q is not None:
                t_stage = time.perf_counter()
                candidate = self._verify(g, q, kind, refined=True, layout=self._layout)
                self._timing["comp"] += (time.perf_counter() - t_stage) * 1000.0
            if candidate is not None:
                candidate["refined"] = True
                search_mode = "track"
            else:
                # 预测 ROI 内重搜一次；同一帧内完成，不拿上一帧的角点冒充本帧测量。
                # 掉锁那一帧最容易出尖峰：refine/verify/ROI/全图四份班排在同一帧里。
                # 这里定死"一帧最多一条重搜路径"——ROI 扫过就不再全图。
                roi = self._search_roi(g)
                if roi is not None:
                    scanned = True
                    candidate = self._scan(g, roi)
                    if candidate is not None:
                        search_mode = "roi_search"
        if candidate is None and g.size and not scanned:
            candidate = self._scan(g)
            if candidate is not None:
                search_mode = "full_search"
        if candidate is None:
            self._track = self._smooth = None
            self._layout = None
            result = dict(valid=False, stage=STAGE_NONE, fail_stage="detect",
                          fail_reason=self._fail_reason(), center=None)
        else:
            self._layout = (candidate["width_mm"], candidate["height_mm"])
            candidate["detected_quad"] = candidate["quad"]
            self._track = candidate
            raw = quad_diagonal_center(candidate["inner_quad"])
            if raw is None:
                self._smooth = None
                result = dict(valid=False, stage=STAGE_NONE, fail_stage="detect",
                              fail_reason="degenerate", center=None)
            else:
                alpha = self.center_alpha
                if (self._smooth is None or alpha <= 0 or
                        math.hypot(raw[0] - self._smooth[0], raw[1] - self._smooth[1]) > self.filter_reset):
                    smooth = raw
                else:
                    smooth = (self._smooth[0] + alpha * (raw[0] - self._smooth[0]),
                              self._smooth[1] + alpha * (raw[1] - self._smooth[1]))
                self._smooth = smooth
                result = self._make_result(candidate, raw, smooth, search_mode)
        result.update(masks=1, proposals=self._proposals, verifies=self._profiles,
                      truncated=self._truncated, search_count=self._search_count,
                      threshold=self._threshold_count, reject=dict(proposals=self._proposals),
                      t_ms=dict(self._timing), build=BUILD_ID)
        self.last = finish_result(result, ts,
                                  (int(g.shape[1]), int(g.shape[0])) if g.size else (0, 0),
                                  started)
        return self.last

    def _make_result(self, cand, raw, smooth, search_mode):
        """把验证通过的候选翻译成主轨结果契约（下游只认这里的字段）。

        逐帧不做单应反变换、不投影响应圆点：中心已经是内框对角线交点的几何解，
        每帧多付两次 numpy 调用（板端各约 1ms）换不到精度。
        """
        outer, inner = cand["outer_quad"], cand["inner_quad"]
        bx = outer[:, 0]
        by = outer[:, 1]
        return dict(valid=True, stage=STAGE_PLANE, search_mode=search_mode,
                    u=float(smooth[0]), v=float(smooth[1]),
                    raw_u=float(raw[0]), raw_v=float(raw[1]),
                    quad=outer, inner_quad=inner, detected_quad=cand["quad"],
                    outer_inferred=cand["kind"] == "inner", center_ref="inner",
                    inner_inferred=cand["kind"] == "outer", refined=cand.get("refined", False),
                    bbox=(int(bx.min()), int(by.min()),
                          int(bx.max() - bx.min()), int(by.max() - by.min())),
                    area=_poly_area_py(outer), aspect=_aspect_py(inner),
                    band=dict(paper=cand["contrast"], contrast=cand["contrast"]),
                    confidence=float(np.mean(cand["coverage"])),
                    width_mm=float(self.model_mm[0]), height_mm=float(self.model_mm[1]),
                    rect_to_image=cand["rect_to_image"],
                    plane_size_mm=(cand["width_mm"], cand["height_mm"]),
                    partial=False, hold=False, lost=0)


# ================================================================== 光斑
class LaserSpotDetector:
    """标称位置附近找最亮点，亚像素质心 + 限频 + 跳变门限。

    为什么只搜一个小 ROI：相机与激光笔刚性固连（同装在俯仰平台上），光斑在图像里的
    位置近似固定 —— 2026-10-07 现场一帧实测约 (294, 202)（640x480），背景灰度 145、
    峰值 177。因此不必全图找"最亮的东西"（那会把白墙高光、灯光、反光都算进去）。

    两种取位方式（`LASER_MODE`），云台侧拿到的 (u,v) 语义完全相同：
        "fixed"（默认） 光斑位置写死 = (LASER_U_NOMINAL, LASER_V_NOMINAL)，
            全程不做任何图像检测；每帧唯一的运算是"黑框中心 − 该常量"的两次减法。
            之所以可行：相机与激光刚性同转 → 光斑位置本来就是常量。
        "detect"        每 LASER_INTERVAL_S 在标称位附近 ROI 实测一次（自校准）。
            只在需要重新标定 U/V、或想验证"写死的值还准不准"时临时启用。

    输出契约（dict）：
        found    bool    本次是否有可信光斑（未更新时间沿用的仍是它）
        updated  bool    本次是否真的重算了（False = 限频沿用 / fixed 模式）
        u, v     float   光斑位置，相机原图坐标。**调用方必须先看 found**
        peak/bg  float   ROI 最大灰度 / 背景灰度
        area     int     超过阈值的像素数
        reason   str     原因码：ok / fixed / no_peak / too_big / too_small / jumped / roi
        ms       float   本次计算耗时（毫秒），未更新时为 0
    """

    def __init__(self, config):
        self.cfg = config
        self.mode = str(getattr(config, "LASER_MODE", "detect")).strip().lower()
        self.nominal = (float(config.LASER_U_NOMINAL), float(config.LASER_V_NOMINAL))
        self.interval = float(getattr(config, "LASER_INTERVAL_S", 0.30))
        self.alpha = float(getattr(config, "LASER_SMOOTH_ALPHA", 0.0))
        self.max_jump = float(getattr(config, "LASER_MAX_JUMP_PX", 40.0))
        self.last = dict(found=False, updated=False, u=0.0, v=0.0, peak=0.0, bg=0.0,
                         area=0, reason="init", ms=0.0)
        self._t = None
        self._uv = None

    def _detect(self, g):
        """在标称位附近的方形 ROI 内做一次"阈值 + 加权质心"，返回 (u,v)。

        判据链（任一不满足即判无光斑，并带 reason 便于排障）：
            峰值 >= max(LASER_MIN_PEAK, 背景 + LASER_MIN_CONTRAST)  → 否则 no_peak
            亮点像素数在 [LASER_MIN_PIXELS, LASER_MAX_PIXELS] 内    → 过大 too_big / 过小 too_small
        质心用 (灰度−阈值) 加权，越亮的像素权重越大 → 亚像素级、抗噪。
        """
        cfg = self.cfg
        H, W = g.shape[:2]
        cx, cy = float(cfg.LASER_U_NOMINAL), float(cfg.LASER_V_NOMINAL)
        r = int(cfg.LASER_ROI_RADIUS)
        # ROI = 标称位 ± r，并夹取到图像内（标称值决定"往哪儿看"，不决定结果）。
        x0 = max(0, int(cx - r))
        y0 = max(0, int(cy - r))
        x1 = min(W, int(cx + r) + 1)
        y1 = min(H, int(cy + r) + 1)
        if x1 - x0 < 5 or y1 - y0 < 5:
            return dict(found=False, reason="roi", peak=0.0, bg=0.0, area=0, u=cx, v=cy)
        roi = g[y0:y1, x0:x1]
        # 背景用 1/4 子采样中位数：抗光斑/噪点污染，又不必对 16k 像素排序。
        bg = float(np.median(roi[::4, ::4]))
        peak = float(roi.max())
        thr = max(float(cfg.LASER_MIN_PEAK), bg + float(cfg.LASER_MIN_CONTRAST))
        if peak < thr:
            return dict(found=False, reason="no_peak", peak=peak, bg=bg, area=0, u=cx, v=cy)
        mask = roi >= thr
        area = int(mask.sum())
        if area > int(cfg.LASER_MAX_PIXELS):
            # 大片高光/反光，不是激光点（激光点在 165cm 处只有几个像素）。
            return dict(found=False, reason="too_big", peak=peak, bg=bg, area=area, u=cx, v=cy)
        if area < int(cfg.LASER_MIN_PIXELS):
            return dict(found=False, reason="too_small", peak=peak, bg=bg, area=area, u=cx, v=cy)
        ys, xs = np.nonzero(mask)
        w = roi[ys, xs].astype(np.float32) - thr
        total = float(w.sum())
        if total <= 0:
            return dict(found=False, reason="flat", peak=peak, bg=bg, area=area, u=cx, v=cy)
        # 加权质心：权重 = 灰度−阈值；坐标加 ROI 原点 (x0,y0) 回到全图坐标。
        return dict(found=True, reason="ok", peak=peak, bg=bg, area=area,
                    u=x0 + float((xs * w).sum() / total), v=y0 + float((ys * w).sum() / total))

    @staticmethod
    def _fixed_dict(nominal):
        return dict(found=True, updated=False, u=nominal[0], v=nominal[1],
                    peak=0.0, bg=0.0, area=0, reason="fixed", ms=0.0)

    def static_state(self):
        """fixed 模式的常量结果：光斑位置写死，不做任何图像运算。"""
        return self._fixed_dict(self.nominal)

    def process(self, gray, now=None):
        """每帧调用；fixed 模式恒返回标定常量，detect 模式内部按 LASER_INTERVAL_S 限频。

        限频逻辑：距上次实测不足 interval 时**直接沿用上次结果**（updated=False, ms=0），
        因此每帧调用的代价近似为零；真正重算时依次做跳变门限与平滑。
        """
        if self.mode == "fixed":
            return self.static_state()
        now = time.perf_counter() if now is None else float(now)
        if self._t is not None and (now - self._t) < self.interval:
            out = dict(self.last)                 # 沿用上次：位置不变，仅标记未更新
            out["updated"] = False
            out["ms"] = 0.0
            return out
        self._t = now
        g = np.asarray(gray)
        if g.ndim == 3 and g.shape[2] == 1:
            g = g[:, :, 0]
        started = time.perf_counter()
        res = self._detect(g)
        res["ms"] = (time.perf_counter() - started) * 1000.0
        res["updated"] = True
        if res["found"] and self._uv is not None and self.max_jump > 0:
            if abs(res["u"] - self._uv[0]) > self.max_jump or abs(res["v"] - self._uv[1]) > self.max_jump:
                # 单次跳太远：判为误检（高光/干扰物），保留上次位置。
                keep = dict(res)
                keep.update(found=True, reason="jumped", u=self._uv[0], v=self._uv[1])
                self.last = keep
                return keep
        if res["found"]:
            if self._uv is not None and 0.0 < self.alpha < 1.0:
                # 位置一阶低通（仅 detect 模式）；alpha=0 时关闭平滑，直接用最新质心。
                self._uv = (self._uv[0] + self.alpha * (res["u"] - self._uv[0]),
                            self._uv[1] + self.alpha * (res["v"] - self._uv[1]))
            else:
                self._uv = (res["u"], res["v"])
            res["u"], res["v"] = self._uv
        self.last = res
        return res



# ================================================================== 闭环决策
# 状态语义（给日志和上层判断用）
BOOT = "BOOT"        # 上电，等第一帧合法误差
COARSE = "COARSE"    # 大误差，大步快速逼近
FINE = "FINE"        # 小误差，小步逼近
SETTLE = "SETTLE"    # 进入死区，停止发指令
HOLD = "HOLD"        # 视觉失效，保持不动
FAULT = "FAULT"      # 链路/机械故障，停机不再发指令


def reference_distance_mm(result):
    """把参考点投回纸面，解二元一次方程，保留横放和竖放的物理尺寸对应关系。"""
    point = paper_offset(result)
    return math.hypot(*point) if point is not None else None


class RingStats:
    """从首次进入第一环开始统计，新一轮选题时重建，停止后保留读数。"""
    def __init__(self):
        self.peak = None
        self.total = self.outside = self.missing = 0
        self.yaw_pulses = 0

    def record(self, frame, drawing=False):
        field = 'circle_error' if drawing else 'ref_mm'
        radius = frame.get(field) if frame.get('valid') and not frame.get('hold') else None
        if radius is None:
            if drawing or self.total:
                self.missing += 1
            return
        if not drawing and not self.total and radius > 20.:
            return
        self.peak = max(self.peak or 0., radius)
        self.total += 1
        self.outside += int(radius > 20.)


class MotionFollow:
    """按实际下发节拍观察剩余偏差，避免在电机等待期间按视频帧数累加。"""

    def __init__(self, cfg):
        self.cfg = cfg
        self.reset()

    def reset(self):
        self.error = 0.
        self.last_reverse = self.damp_until = -1e9
        self.pulses = 0
        self.extra = 0.
        self.lead = 0.
        self._sample = None
        self._rate = 0.

    def sample(self, error, captured, age, visible):
        """只预测连续两帧都在远离中心的分量，收敛和反向时不外推。"""
        previous, rate = self._sample, self._rate
        self.lead = self._rate = 0.
        if not visible or not 0 <= age <= self.cfg.FOLLOW_MAX_AGE_S:
            self.reset()
            return
        self._sample = (captured, error)
        if previous is None:
            return
        t, old = previous
        dt = captured-t
        if not .012 <= dt <= .10 or abs(error-old) > 12 or old*error < 0:
            return
        self._rate = (error-old)/dt
        if self._rate * rate <= 0 or self._rate*error <= 0:
            return
        speed = min(abs(self._rate), abs(rate))
        if speed >= 10:
            self.lead = min(self.cfg.FOLLOW_LEAD_PX, speed*(age+self.cfg.FOLLOW_LEAD_S),
                            abs(error)*.9)

    def observe(self, error, visible, age, turning):
        cfg = self.cfg
        enabled = (cfg.FOLLOW_ENABLED and visible and not turning
                   and 0 <= age <= cfg.FOLLOW_MAX_AGE_S
                   and cfg.DEADBAND_PX < abs(error) <= cfg.FOLLOW_MAX_ERROR_PX)
        if not enabled or error*self.error < 0:
            self.clear_correction()
        return enabled

    def clear_correction(self):
        self.error = self.extra = 0.
        self.pulses = 0

    def damping(self, now, reversing):
        """只按可执行的动作判断换向，等待中的重复帧不算新换向。"""
        window = self.cfg.FOLLOW_REVERSAL_S
        if reversing:
            if now-self.last_reverse <= window:
                self.damp_until = now+window
            self.last_reverse = now
        return now < self.damp_until

    def correction(self, error, ppp, gain, limit):
        cfg = self.cfg
        size = abs(error)
        base = size * ppp * min(1., max(gain, cfg.FOLLOW_GAIN))
        extra = self.lead * ppp
        if self.pulses and size <= .60*abs(self.error):
            extra = 0.
        elif self.pulses and size > cfg.DEADBAND_PX+1:
            # 若上一步后偏差收小 40% 或更多，立刻退回比例修正；
            # 否则按剩余比例连续衰减。偏差继续扩大时补偿本次增长的一部分。
            previous = abs(self.error)
            retain = min(1., max(0., (size/previous-.60)/.30))
            growth = max(0., size-previous)
            extra = retain * cfg.FOLLOW_CARRY * self.pulses + max(extra, .75 * ppp * growth)
        extra = min(extra, cfg.FOLLOW_EXTRA_LIMIT, 3*ppp*max(0., size-cfg.DEADBAND_PX))
        self.error, self.extra = error, extra
        self.pulses = min(limit, max(1, int(round(base+extra))))
        return self.pulses


class GimbalAim:
    """基于像素误差的两轴增量比例控制器 + 状态机。

    - 闭环输入 = ``result["dx"]/["dy"]``（靶心 − 光斑，见 `deviation`）；
    - 每帧只发一帧**相对位置**命令（0xFD、mode=0），单帧脉冲限幅；
      速度按误差排（远快近慢）、起停斜坡随指令下发，驱动器自己走完加/减速；
    - 状态机 ``BOOT / COARSE / FINE / SETTLE / HOLD / FAULT``；
    - 保护：离群拒收（``JUMP_REJECT_PX``）、死区（``DEADBAND_PX``）、指令限频
      （``COMMAND_INTERVAL_S``）、单帧限幅（``MAX_STEP_PULSES``）、发散看护（``DIVERGE_GUARD``）。

    本类**保持纯 Python（不 import maix）**，可在 PC 上离线仿真。
    控制律可整体替换：``controller(axis, error_px, now) -> 带符号脉冲数``，传 None 用内置比例律。
    """

    def __init__(self, cfg, controller=None):
        self.cfg = cfg
        self.controller = controller
        self.state = BOOT
        self.fault_reason = None
        self.last_command_time = {"yaw": -1e9, "pitch": -1e9}
        self.last = {"state": self.state, "dx": None, "dy": None,
                     "cmds": {"yaw": None, "pitch": None}}
        self._jump = {"yaw": 0, "pitch": 0}
        self._lost = 0
        self._busy_until = {"yaw": -1e9, "pitch": -1e9}
        self._capture_after = {"yaw": -1e9, "pitch": -1e9}
        self._direction = {"yaw": 0., "pitch": 0.}
        self._last_measurement_time = None
        self._previous_error = {'yaw': 0., 'pitch': 0.}
        self._follow = {name: MotionFollow(cfg) for name in ('yaw', 'pitch')}
        self._stops = []
        self._guard_error = {"yaw": None, "pitch": None}
        self._diverge = {"yaw": 0, "pitch": 0}
        self._gate = {"yaw": "-", "pitch": "-"}   # 最后一次没发指令的原因（排障用）
        self._tx = {"yaw": 0, "pitch": 0}         # 已下发指令计数（排障用）
        # 运行期可改的换算系数与方向：开机自标定直接写这里，不改磁盘配置。
        self.tuning = {
            "yaw": {"ppp": float(getattr(cfg, "PULSE_PER_PX_YAW", 3.67)),
                    "sign": float(getattr(cfg, "DIR_SIGN_YAW", 1))},
            "pitch": {"ppp": float(getattr(cfg, "PULSE_PER_PX_PITCH", 3.67)),
                      "sign": float(getattr(cfg, "DIR_SIGN_PITCH", 1))},
        }

    # ------------------------------------------------------------- 外部接口
    def fault(self, reason):
        """进入 FAULT：不再发任何指令，由上层决定是否复位。"""
        self.state = FAULT
        self.fault_reason = str(reason)
        print("[aim] FAULT: %s" % self.fault_reason)
        return self.state

    def reset(self):
        tuning = getattr(self, "tuning", None)
        self.__init__(self.cfg, self.controller)
        if tuning is not None:
            self.tuning = tuning          # 标定结果不能因为一次 reset 被抹掉
        self.state = BOOT
        self.fault_reason = None
        self._lost = 0
        self._jump = {"yaw": 0, "pitch": 0}
        self.last_command_time = {"yaw": -1e9, "pitch": -1e9}
        return self.state

    def update(self, result, now=0.0):
        """输入视觉 result，返回 ``cmds``；无效结果按状态机处理（HOLD）。"""
        now = float(now)
        self._stops = []
        if self.state == FAULT:
            return self._emit(None, None, {"yaw": None, "pitch": None})
        valid = bool(result and result.get("aim_valid") and
                     result.get("dx") is not None and result.get("dy") is not None)
        if not valid:
            return self._on_lost(now)
        dx, dy = float(result["dx"]), float(result["dy"])
        captured = float(result.get("captured_at", now))
        if not all(map(math.isfinite, (dx, dy, now, captured))) or captured > now:
            return self._on_lost(now)
        if self._last_measurement_time is not None:
            if captured <= self._last_measurement_time:
                return self._emit(dx, dy, {"yaw": None, "pitch": None})
            if captured-self._last_measurement_time > getattr(self.cfg, "AIM_HISTORY_MAX_GAP_S", .30):
                self._previous_error = {'yaw': 0., 'pitch': 0.}
                for follow in self._follow.values():
                    follow.reset()
                self._jump = {"yaw": 0, "pitch": 0}
                self._guard_error = {"yaw": None, "pitch": None}
                self._diverge = {"yaw": 0, "pitch": 0}
        self._last_measurement_time = self._captured_at = captured
        self._lost = 0
        visible = result.get('valid', True)
        for axis, error in (("yaw", dx), ("pitch", dy)):
            self._follow[axis].sample(error, captured, now-captured,
                                      visible and not result.get('turning', False))
            if self._busy_until[axis] > now and (abs(error) <= self._deadband() or error*self._direction[axis] < 0):
                self._stops.append(axis)
                self._busy_until[axis] = now
                self._capture_after[axis] = now
        deadband = self._deadband()
        if abs(dx) <= deadband and abs(dy) <= deadband:
            self._previous_error = {'yaw': 0., 'pitch': 0.}
            for follow in self._follow.values():
                follow.observe(0., visible, now-captured, False)
            self.state = SETTLE
            return self._emit(dx, dy, {"yaw": None, "pitch": None})
        coarse_px = float(getattr(self.cfg, "COARSE_PX", 0.0))
        self.state = COARSE if (coarse_px > 0 and max(abs(dx), abs(dy)) > coarse_px) else FINE
        cmds = {"yaw": self._axis_command("yaw", dx, now, result.get('turning', False), visible),
                "pitch": self._axis_command("pitch", dy, now, visible=visible)}
        self._previous_error = {'yaw': dx if visible else 0., 'pitch': dy if visible else 0.}
        return self._emit(dx, dy, cmds)

    def status_line(self):
        def fmt(cmd):
            if not cmd:
                return "-"
            return ("CCW" if cmd[0] else "CW") + "/%dp" % cmd[1]
        return ("[aim] state=%s dx=%s dy=%s yaw=%s pit=%s lost=%d tx=yaw:%d,pit:%d "
                "gate=yaw:%s,pit:%s tune=yaw:%.3f/%+d,pit:%.3f/%+d extra=%.1f/%.1f") % (
            self.last.get("state", self.state), self.last.get("dx"), self.last.get("dy"),
            fmt(self.last.get("cmds", {}).get("yaw")),
            fmt(self.last.get("cmds", {}).get("pitch")), self._lost,
            self._tx["yaw"], self._tx["pitch"],
            self._gate["yaw"], self._gate["pitch"],
            self.tuning["yaw"]["ppp"], self.tuning["yaw"]["sign"],
            self.tuning["pitch"]["ppp"], self.tuning["pitch"]["sign"],
            self._follow['yaw'].extra, self._follow['pitch'].extra)

    # ------------------------------------------------------------- 内部实现
    def _emit(self, dx, dy, cmds):
        out = {"state": self.state, "dx": dx, "dy": dy, "cmds": cmds, "stops": list(self._stops)}
        self.last = out
        return out

    def _deadband(self):
        return float(getattr(self.cfg, "DEADBAND_PX", 2.0))

    def _on_lost(self, now):
        for follow in self._follow.values():
            follow.reset()
        self._previous_error = {'yaw': 0., 'pitch': 0.}
        self._guard_error = {"yaw": None, "pitch": None}
        self._diverge = {"yaw": 0, "pitch": 0}
        self._lost += 1
        self.state = HOLD
        return self._emit(None, None, {"yaw": None, "pitch": None})

    def _mix(self, error):
        fine, coarse = self._deadband(), float(getattr(self.cfg, "COARSE_PX", 24.))
        if not getattr(self.cfg, "AIM_PROGRESSIVE", True):
            return float(abs(error) > coarse)
        return max(0., min(1., (abs(error)-fine)/max(.001, coarse-fine)))

    def _gain(self, axis, error):
        fine = float(getattr(self.cfg, "GAIN_"+axis.upper(), .3))
        coarse = float(getattr(self.cfg, "GAIN_COARSE", .65))
        if not 0 < fine <= 1 or not 0 < coarse <= 1:
            raise ValueError("gain must be in (0, 1]")
        return fine + self._mix(error)*(coarse-fine)

    def _speed(self, error):
        """远快近慢：目标角速度随误差线性上升，上下限夹住。

        单位是**电机轴**度/秒；有减速比时输出端按比例更慢。这里只管"想多快"，
        真正的 rpm/acc 换算在驱动层 `zdt.speed_profile`。
        """
        per_px = float(getattr(self.cfg, "AIM_DEG_S_PER_PX", 0.5))
        low = float(getattr(self.cfg, "AIM_MIN_DEG_S", 8.0))
        high = float(getattr(self.cfg, "AIM_MAX_DEG_S", 60.0))
        return max(low, min(high, abs(float(error))*per_px))

    def mark_stopped(self, now, axis=None):
        for name in ("yaw", "pitch") if axis is None else (axis,):
            self._follow[name].reset()
            self._busy_until[name] = now
            self._capture_after[name] = now
            self._direction[name] = 0.

    def _axis_command(self, axis, error, now, turning=False, visible=True):
        cfg = self.cfg
        follow = self._follow[axis]
        tracking = follow.observe(error, visible and self.controller is None,
                                  now-self._captured_at, turning)
        if self.state == FAULT:
            self._gate[axis] = "fault"
            return None
        # 离群拒收：单帧超大误差先当误检丢弃，连续若干帧才采信（防甩头）。
        jump = float(getattr(cfg, "JUMP_REJECT_PX", 0.0))
        if jump > 0 and abs(error) > jump:
            self._jump[axis] += 1
            if self._jump[axis] < int(getattr(cfg, "JUMP_CONFIRM_FRAMES", 3)):
                self._gate[axis] = "jump"
                return None
        else:
            self._jump[axis] = 0
        if abs(error) <= self._deadband():
            self._gate[axis] = "dead"
            return None
        fine = (cfg.FINE_TRACK_ENABLED and visible and not turning
                and abs(error) < cfg.COARSE_PX and self.controller is None)
        interval = cfg.FINE_INTERVAL_S if fine or tracking else cfg.COMMAND_INTERVAL_S
        if now - self.last_command_time[axis] < interval:
            self._gate[axis] = "interval"
            return None
        if getattr(cfg, "AIM_WAIT_MOTION", True) and (now < self._busy_until[axis] or self._captured_at <= max(self._busy_until[axis], self._capture_after[axis])):
            self._gate[axis] = "wait"
            return None
        damping = False
        if tracking:
            # 每次换向只记一次。处于抑制期时，先等图像更新再判断方向。
            if now < follow.damp_until and self._captured_at < self._busy_until[axis]+cfg.FOLLOW_SETTLE_S:
                self._gate[axis] = 'damp'
                return None
            damping = follow.damping(now, error*self._direction[axis] < 0)
        if getattr(cfg, "DIVERGE_GUARD", False):
            previous = self._guard_error[axis]
            if previous is not None:
                grew = abs(error) > abs(previous)*getattr(cfg, "DIVERGE_RATIO", 1.15)+getattr(cfg, "DIVERGE_MIN_PX", 4.)
                self._diverge[axis] = self._diverge[axis]+1 if grew and error*previous > 0 else 0
                if self._diverge[axis] >= getattr(cfg, "DIVERGE_CONFIRM_FRAMES", 6):
                    self.fault("diverge:"+axis)
                    return None
            self._guard_error[axis] = error
        tune = self.tuning[axis]
        sign = float(tune["sign"])
        max_pulses = int(getattr(cfg, "MAX_STEP_PULSES", 360))
        if self.controller is not None:
            output = self.controller(axis, float(error), now)
            if output is None or float(output) == 0:
                return None
            pulses = min(max_pulses, max(1, int(round(abs(float(output))))))
            ccw = float(output) * sign > 0
        else:
            ppp = float(tune["ppp"])
            if not math.isfinite(ppp) or ppp <= 0:
                self._gate[axis] = "scale"
                self.fault("invalid_scale:"+axis)
                return None
            gain = self._gain(axis, error)
            previous = self._previous_error[axis]
            if fine and previous*error > 0 and abs(previous) > self._deadband():
                gain = max(gain, min(1., cfg.FINE_GAIN_FLOOR))
            if damping:
                follow.clear_correction()
                pulses = min(max_pulses, max(1, int(round(abs(error)*ppp*cfg.FINE_GAIN_FLOOR))))
            elif tracking:
                pulses = follow.correction(error, ppp, gain, max_pulses)
            else:
                pulses = min(max_pulses, max(1, int(round(abs(error) * ppp * gain))))
            ccw = error * sign > 0
        if not math.isfinite(sign) or abs(sign) != 1:
            self._gate[axis] = "dir"
            self.fault("invalid_direction:"+axis)
            return None
        self._gate[axis] = "ok"
        self._tx[axis] += 1
        self.last_command_time[axis] = now
        # 速度按"误差大走得快、误差小走得慢"排，斜坡时间固定；驱动器自己完成
        # 加速—匀速—减速，一条指令就是一次完整动作，不会一顿一顿。
        ramp = cfg.TURN_RAMP_S if turning else float(getattr(cfg, "AIM_RAMP_S", 0.12))
        if tracking:
            ramp = cfg.FOLLOW_RAMP_S
        elif fine:
            ramp = cfg.FINE_RAMP_S
        rpm, acc = speed_profile(cfg.AIM_MAX_DEG_S if turning or tracking else self._speed(error), ramp)
        self._direction[axis] = error
        margin = cfg.FINE_MARGIN_S if fine else cfg.AIM_MOTION_MARGIN_S
        if tracking:
            margin = cfg.FOLLOW_MARGIN_S
        self._busy_until[axis] = now + estimate_move_seconds(
            pulses, rpm, acc, cfg.MOTOR_PULSES_PER_REV) + margin
        return ccw, pulses, rpm, acc



# ================================================================== 串口唯一所有者
class VisionControl:
    """识别 → 偏差 → 决策 → 下发。串口的唯一所有者（识别线程内调用）。

    职责边界：本类只做**决策**，任何 `link.move` / `link.stop` 都经 `apply_commands`
    与 `stop_motion` 走执行层；本类不直接写串口。
    """

    def __init__(self, cfg, link=None, aim=None, clock=None, calibrate=None, imu=None,
                 task_menu=False, chassis=None):
        self.cfg, self.link, self.aim = cfg, link, aim
        self._clock = clock if clock is not None else time
        self.detector = RectangleCenterDetector(cfg)
        self.laser = LaserSpotDetector(cfg) if cfg.ENABLE_LASER else None
        self.laser_static = self.laser is not None and self.laser.mode == 'fixed'
        self.laser_state = self.laser.static_state() if self.laser_static else None
        self.last_capture = -1e9
        self.stale_stopped = True
        self.control_source = 'vision'
        self.heading = HeadingReference(cfg, imu)
        self.commands = {'yaw': None, 'pitch': None}
        self._action_lock = threading.Lock()
        self._requested_action = None
        self._action = None
        self._action_steps = ()
        self._action_index = 0
        self._action_ready_at = 0.0
        self.task_menu = task_menu
        self.chassis = chassis
        self.circle = None
        self.task = None
        self.task_started = None
        self.task_found_s = None
        self.ring = RingStats()
        self.task_end = None
        self._manual_hold = task_menu or not getattr(cfg, 'AUTO_TRACK_ON_BOOT', True)
        self._cmd_prints = 0
        self._last_enable = -1e9        # 使能心跳：驱动器与应用同时上电时，第一帧可能丢
        # 开机自标定：拿到第一段稳定目标后自己走四步探针，测换算系数与方向。
        auto = bool(getattr(cfg, 'AUTO_CALIBRATE', False)) if calibrate is None else bool(calibrate)
        self._calib_done = task_menu or not (auto and link is not None and aim is not None)
        self._boot_search = (cfg.AUTO_SEARCH_ON_BOOT and self._calib_done and
                             not self._manual_hold and cfg.GIMBAL_CALIBRATED)
        self._resume_after = -1e9
        self._calib = None if self._calib_done else {
            'axis': 'yaw', 'phase': 'wait', 'points': [], 'n': 0, 'offset': 0,
            'center0': None, 'plus': None, 'back': None, 'minus': None,
            'ready': 0.0, 't0': self._clock.perf_counter(), 'result': {}}

    # ------------------------------------------------------------- 开机自标定
    def _calib_step(self, result, now, new_measurement):
        """四步探针状态机。返回 True 表示本帧归标定，不要再走追踪。

        每轴：正走 N → 回 → 反走 N → 回。位移由"靶心在画面里挪了多少像素"
        直接量出来，所以不依赖任何先验系数。中途丢目标就原路退回、保留原值。
        """
        c, cfg = self._calib, self.cfg
        started = now - c['t0']
        if c['phase'] == 'wait':
            if not (new_measurement and result and result.get('valid')
                    and not result.get('hold')):
                c['points'] = []
                if started > float(getattr(cfg, 'CAL_START_TIMEOUT_S', 8.0)):
                    print('[calib] %.0fs 内没拿到稳定目标，保留配置值' % started)
                    self._calib_done = True
                return True
            c['points'].append(self._calib_center(result))
            if len(c['points']) > int(cfg.CAL_VALID_FRAMES):
                c['points'].pop(0)
            if len(c['points']) < int(cfg.CAL_VALID_FRAMES):
                return True
            pts = c['points']
            spread = max(max(p[0] for p in pts)-min(p[0] for p in pts),
                         max(p[1] for p in pts)-min(p[1] for p in pts))
            if spread > float(cfg.CAL_STABLE_PX):
                return True
            c['center0'] = (sum(p[0] for p in pts)/len(pts),
                            sum(p[1] for p in pts)/len(pts))
            c['n'] = self._calib_probe_n(c['center0'], c['axis'])
            ok, wait = self._calib_send(c['axis'], True, c['n'], now)
            if not ok:
                self._calib_done = True
                return True
            c['offset'] = c['n']
            c['phase'] = 'plus'
            c['ready'] = now + wait
            print('[calib] %s 探针 n=%d (%.1f°)' %
                  (c['axis'], c['n'], c['n']*360.0/float(cfg.MOTOR_PULSES_PER_REV)))
            return True
        if now < c['ready']:
            return True
        if now - c['ready'] > float(getattr(cfg, 'CAL_TIMEOUT_S', 2.0)):
            self._calib_abort('等测量超时', now)
            return True
        if not new_measurement:
            return True
        if not (result and result.get('valid') and not result.get('hold')):
            return True                      # 这一帧没量到，等下一帧，超时再放弃
        # 只认"运动结束后才曝光"的帧：否则可能拿运动前的旧位置算位移
        captured = float(result.get('captured_at', now))
        if captured < c['ready'] - 0.02:
            return True
        center = self._calib_center(result)
        phase = c['phase']
        if phase == 'plus':
            c['plus'] = center
            ok, wait = self._calib_send(c['axis'], False, c['n'], now)
            c['offset'], c['phase'] = 0, 'back'
        elif phase == 'back':
            c['back'] = center
            ok, wait = self._calib_send(c['axis'], False, c['n'], now)
            c['offset'], c['phase'] = -c['n'], 'minus'
        elif phase == 'minus':
            c['minus'] = center
            ok, wait = self._calib_send(c['axis'], True, c['n'], now)
            c['offset'], c['phase'] = 0, 'return'
        else:
            self._calib_compute(c['axis'])
            self._calib_next_axis(now)
            return True
        if not ok:
            self._calib_done = True
            return True
        c['ready'] = now + wait
        return True

    def _calib_center(self, result):
        if result.get('raw_u') is not None and result.get('raw_v') is not None:
            return float(result['raw_u']), float(result['raw_v'])
        return float(result['u']), float(result['v'])

    def _calib_probe_n(self, center, axis):
        """按靶心到边缘的余量定探针幅度：假设最坏 1 脉冲走 4px，别把靶纸推出去。"""
        u, v = center
        margin = (min(u, self.cfg.CAMERA_W-u) if axis == 'yaw'
                  else min(v, self.cfg.CAMERA_H-v))
        return max(8, min(int(self.cfg.CAL_PROBE_PULSES), int(margin*0.6/4.0)))

    def _calib_send(self, axis, ccw, pulses, now):
        self.link.enable(axis, now=now)     # 探针前先确保该轴使能
        rpm, acc = speed_profile(float(self.cfg.CAL_PROBE_DEG_S),
                                 float(self.cfg.CAL_RAMP_S))
        ok, _failed, _applied = apply_commands(
            self.link, self.aim, {axis: (ccw, pulses, rpm, acc)}, now, acc)
        wait = estimate_move_seconds(pulses, rpm, acc,
                                     self.cfg.MOTOR_PULSES_PER_REV) + float(self.cfg.CAL_SETTLE_S)
        return ok, max(0.05, wait)

    def _calib_abort(self, reason, now):
        """中止：把还在偏移上的探针原路退回，未测的轴保留配置值。"""
        c = self._calib
        if c is None:
            return
        offset = int(c.get('offset', 0))
        if offset:
            self._calib_send(c['axis'], offset < 0, abs(offset), now)
        print('[calib] 中止（%s）：%s offset=%d' % (reason, c['axis'], offset))
        self._calib_next_axis(now)

    def _calib_compute(self, axis):
        c = self._calib
        comp = 0 if axis == 'yaw' else 1
        start = c['center0'][comp]
        d_plus = c['plus'][comp]-start
        d_minus = c['minus'][comp]-start
        travel = abs(d_plus)+abs(d_minus)
        back = abs(c['back'][comp]-start) if c['back'] is not None else float('nan')
        if travel < 6.0:
            print('[calib] %s 位移只有 %.1fpx，结果不可信，保留配置值' % (axis, travel))
            return
        k = 2.0*c['n']/travel
        sign = 1 if d_plus < 0 else -1
        fov = _implied_fov(k, self.cfg)
        print('[calib] %s Δ+=%+.1fpx Δ-=%+.1fpx 回程=%.1fpx → K=%.4f DIR=%+d 视场≈%.0f°'
              % (axis, d_plus, d_minus, back, k, sign, fov))
        if not (0.02 <= k <= 30.0) or not (10.0 <= fov <= 130.0):
            print('[calib] %s 数值不合理（K 或视场超界），保留配置值' % axis)
            return
        self.aim.tuning[axis]['ppp'] = k
        self.aim.tuning[axis]['sign'] = sign
        c['result'][axis] = (k, sign)

    def _calib_next_axis(self, now):
        c = self._calib
        if c['axis'] == 'yaw':
            c.update(axis='pitch', phase='wait', points=[], offset=0,
                     center0=None, plus=None, back=None, minus=None,
                     ready=0.0, t0=now)
            return
        self._calib_done = True
        parts = ['%s K=%.4f DIR=%+d' % (a, v[0], v[1]) for a, v in sorted(c['result'].items())]
        print('[calib] 完成：' + (' | '.join(parts) if parts else '两轴都没测出，保留配置值'))
        if parts:
            print('[calib] 可写入 config：' + '  '.join(
                'PULSE_PER_PX_%s=%.4f DIR_SIGN_%s=%+d' %
                (a.upper(), v[0], a.upper(), v[1]) for a, v in sorted(c['result'].items())))

    def request_action(self, name, pressed_at=None):
        """May be called from the camera/touch thread; UART work stays in this worker."""
        if name not in ('search', 'self_test', 'stop', 'Q1', 'Q2', 'Q3', 'Q4', 'Q5', 'Q6'):
            raise ValueError('unknown gimbal action: ' + str(name))
        if name == 'Q1' and self.chassis is None:
            return
        stamp = self._clock.perf_counter() if pressed_at is None else pressed_at
        with self._action_lock:
            if self._requested_action is None or self._requested_action[0] != 'stop':
                self._requested_action = (name, stamp)

    def _take_action(self):
        with self._action_lock:
            name, self._requested_action = self._requested_action, None
        return name or (None, None)

    def _start_request(self, name, stamp, now):
        if self.task and self.ring.total:
            print('[ring] %s peak=%.1fmm outside=%d/%d missing=%d' %
                  (self.task, self.ring.peak, self.ring.outside, self.ring.total, self.ring.missing))
        if self.circle and self.circle.start is not None:
            print('[circle] planned=%.1f estimated=%s' %
                  (self.circle.sample(now)[0], self.circle.measured))
        self.circle = None
        self.task = self.task_started = self.task_found_s = self.task_end = None
        if name.startswith('Q'):
            self.ring = RingStats()
            self.task, self.task_started = name, stamp
            if name == 'Q6':
                baseline = self.chassis.timing.predict_finish_ms(1) if self.chassis else None
                try:
                    lead = self.cfg.CIRCLE_FINISH_LEAD_S if self.chassis else 0.
                    self.circle = Circle(self.cfg, baseline, lead)
                except (TypeError, ValueError, OverflowError):
                    self._start_action('stop', now)
                    self.task_end = 'BAD CIRCLE CONFIG'
                    return
            self._start_action('search', now)
            if not self._action:
                self.task_end = 'DISABLED'
                self._manual_hold = True
        else:
            self._start_action(name, now)

    def _end_search(self, reason, now):
        if not self._stop_motion(now):
            return
        self.heading.reset()
        self._action = None
        self._manual_hold = True
        self.task_end = reason
        self.aim.update({'aim_valid': False}, now=now)
        print('[gimbal] %s %s' % (self.task or 'search', reason))

    def _start_action(self, name, now):
        self._boot_search = False
        self.heading.reset()
        if not self._stop_motion(now):
            return
        self.stale_stopped = True
        self._action = None
        if name == 'stop':
            self._manual_hold = True
            self.aim.update({'aim_valid': False}, now=now)
            return
        self._manual_hold = False
        if not getattr(self.cfg, 'GIMBAL_CALIBRATED', False):
            print('[gimbal] %s ignored: GIMBAL_CALIBRATED=False' % name)
            return
        ppr = int(self.cfg.MOTOR_PULSES_PER_REV)
        angle = float(self.cfg.SEARCH_ANGLE_DEG if name == 'search' else self.cfg.SELF_TEST_ANGLE_DEG)
        ratio = float(self.cfg.YAW_GEAR_RATIO) if name == 'search' else 1.
        if (ppr <= 0 or not 0 < angle <= (90 if name == 'search' else 60)
                or not math.isfinite(ratio) or ratio <= 0):
            self.aim.fault('invalid_action_angle')
            return
        pulses = round(ppr * ratio * angle / 360.0)
        if not 0 < pulses <= 0xffffffff:
            self.aim.fault('invalid_action_pulses')
            return
        if name == 'search':
            # 四条独立相对位移，中心点有独立停稳和观测机会。
            self._action_steps = tuple(('yaw', left, pulses)
                                       for left in (True, False, False, True))
            self.detector.reset()
        else:
            self._action_steps = (('yaw', True, pulses), ('yaw', False, 2*pulses),
                                  ('yaw', True, pulses), ('pitch', True, pulses),
                                  ('pitch', False, 2*pulses), ('pitch', True, pulses))
        self._action = name
        self._action_index = 0
        self._action_ready_at = now
        self.aim.update({'aim_valid': False}, now=now)
        print('[gimbal] %s started, angle=%.1f deg' % (name, angle))

    def _search_limit(self):
        return getattr(self.cfg, 'TASK_SEARCH_LIMITS', {}).get(self.task, self.cfg.TASK_SEARCH_S)

    def _advance_action(self, result, now):
        if self.task:
            if now - self.task_started >= self._search_limit():
                self._end_search('TIMEOUT', now)
                return
            if result is not None and result['captured_at'] < self.task_started:
                return  # 按下前采到的画面不计入本题
        if self._action == 'search' and result and result.get('valid') and not result.get('hold'):
            if not self._stop_motion(now):
                return
            self._action = None
            if self.task:
                self.task_found_s = now - self.task_started
                print('[task] %s found %.3fs' % (self.task, self.task_found_s))
            self.aim.reset()
            self._resume_after = now
            self.stale_stopped = True
            if result.get('aim_valid'):
                self.heading.correct(result, now, self.aim.tuning['yaw'])
            print('[gimbal] target acquired; tracking')
            return
        if self._action == 'search' and result is None:
            # 没有新画面时不能开始下一段。摄像头断流时中止本次搜索。
            if self._action_index and now-self.last_capture > self.cfg.RESULT_MAX_AGE_S:
                self._end_search('CAMERA STALE', now)
            return
        if now < self._action_ready_at:
            return
        if self._action_index >= len(self._action_steps):
            if self.task:
                return  # 扫完仍在原点观察，直至本题搜索时限到期
            print('[gimbal] %s complete' % self._action)
            self._manual_hold = self._action != 'search'
            self._action = None
            return
        axis, ccw, pulses = self._action_steps[self._action_index]
        rpm, acc = int(self.cfg.MANUAL_RPM), int(self.cfg.MANUAL_ACC)
        if self.task:
            acc = self.cfg.TASK_SCAN_ACC
        if not 0 < rpm <= 5000 or not 0 < acc <= 255:
            self.aim.fault('invalid_manual_speed')
            self._stop_motion(now)
            return
        ok, _, applied = apply_commands(self.link, self.aim,
                                         {axis: (ccw, pulses, rpm, acc)}, now, acc)
        if not ok:
            self._action = None
            return
        self.commands.update(applied)
        self._action_index += 1
        settle = self.cfg.TASK_SETTLE_S if self.task else self.cfg.MANUAL_SETTLE_S
        self._action_ready_at = (now + estimate_move_seconds(pulses, rpm, acc,
                                 self.cfg.MOTOR_PULSES_PER_REV) + settle)

    def process(self, gray, captured_at):
        started = self._clock.perf_counter()
        result = self.detector.process(gray, timestamp=captured_at)
        detected = self._clock.perf_counter()
        if self.laser is not None and not self.laser_static:
            self.laser_state = self.laser.process(gray, captured_at)
        dv = deviation(self.laser_state, result, use_raw=self.cfg.AIM_USE_RAW) if self.laser_state else None
        if dv is not None:
            result.update(laser_u=self.laser_state['u'], laser_v=self.laser_state['v'], dx=dv[0], dy=dv[1])
            point = paper_offset(result)
            result['paper_xy'] = point
            result['ref_mm'] = math.hypot(*point) if point is not None else None
        result['aim_valid'] = dv is not None
        output = self.accept_result(result, captured_at)
        return dict(result=output, detector_result=result,
                    laser=dict(self.laser_state) if self.laser_state else None,
                    captured_at=captured_at, completed_at=self._clock.perf_counter(),
                    detect_ms=(detected-started)*1000, status=self.status())

    def accept_result(self, result, captured_at, now=None):
        now = self._clock.perf_counter() if now is None else float(now)
        captured_at = float(captured_at)
        fresh = (math.isfinite(now) and math.isfinite(captured_at) and
                 0 <= now-captured_at <= self.cfg.RESULT_MAX_AGE_S and captured_at > self.last_capture)
        output = dict(result) if fresh else dict(valid=False, aim_valid=False, stage='stale')
        output.update(captured_at=captured_at, age_s=now-captured_at)
        if fresh:
            self.last_capture = captured_at
        self._control(output, now, new_measurement=fresh)
        if self.task_found_s is not None and not self.task_end and self.aim.state != FAULT:
            if self.circle is None or self.circle.start is not None:
                self.ring.record(output, drawing=self.circle is not None)
            yaw = self.commands.get('yaw')
            if yaw:
                self.ring.yaw_pulses += yaw[1] if yaw[0] else -yaw[1]
        if self.ring.total:
            output.update(ref_peak_mm=self.ring.peak, outside=self.ring.outside,
                          measured=self.ring.total, missing=self.ring.missing,
                          yaw_sent=self.ring.yaw_pulses)
        output.update(aim_state=self.aim.state if self.aim else None, cmds=dict(self.commands),
                      control_source=self.control_source, task=self.task,
                      found_s=self.task_found_s, task_end=self.task_end)
        return output

    def idle(self):
        self._control(None, self._clock.perf_counter(), new_measurement=False)

    def status(self):
        if self.aim is not None and self.aim.state == 'FAULT':
            return 'FAULT'
        if self.chassis is not None:
            car = self.chassis
            if car.message:
                return car.message
            if car.task == 'Q1' or (car.task in ('Q4', 'Q5', 'Q6') and self.task_found_s is not None):
                return car.status() + (' ' + self.aim.state if car.task != 'Q1' else '')
        if not self._calib_done:
            return 'CALIB'
        if self.task:
            if self.task_end:
                return '%s %s' % (self.task, self.task_end)
            if self.task_found_s is None:
                left = max(0., self._search_limit() - (self._clock.perf_counter()-self.task_started))
                return '%s SEARCH %.1fs' % (self.task, left)
            if self.circle:
                return 'Q6 BENCH ' + ('DRAW' if self.circle.start is not None else 'ALIGN')
            return '%s FOUND %.2fs  %s' % (self.task, self.task_found_s, self.aim.state)
        if self.task_menu and self._manual_hold:
            if self.chassis is not None:
                return 'SELECT  Q1 - Q6' if self.aim else 'SELECT  Q1'
            return 'SELECT  Q2 - Q6' if self.aim else 'VISION ONLY'
        return self._action.upper() if self._action else (self.aim.state if self.aim else 'vision')

    def _stop_motion(self, now, axis=None):
        """停机（实现在执行层 `stop_motion`）。False = 停机失败，调用方必须终止决策链。"""
        return stop_motion(self.link, self.aim, now, axis)

    def _control(self, result, now, new_measurement):
        self.commands = {'yaw': None, 'pitch': None}
        if new_measurement:
            self.control_source = 'vision'
        requested, pressed_at = self._take_action()
        car = self.chassis
        if car is not None:
            if requested == 'stop':
                car.stop()
            elif requested and requested.startswith('Q'):
                if requested == 'Q1' and not self._manual_hold and self.aim is not None:
                    self._start_request('stop', pressed_at, now)
                if self.aim is not None and self.aim.state == FAULT:
                    car.stop('FAULT')
                    return
                car.select(requested, now, pressed_at)
                if not car.task:
                    if self.aim is not None:
                        self._start_request('stop', now, now)
                    return
                if requested == 'Q1':
                    requested = None
        self._gimbal_control(result, now, new_measurement, requested, pressed_at)
        if car is None:
            if self.circle and not self.task_end and self.task_found_s is not None:
                self._bench_circle(result if new_measurement else None, now)
            return
        if not car.task:
            return
        if car.task != 'Q1' and (not self.aim or self.aim.state == FAULT or self.task_end):
            car.stop(self.task_end or 'NO GIMBAL')
            return
        reason = car.poll(now, result if new_measurement else None, self.task_found_s is not None)
        if self.circle and not reason and car.phase == 'RUN':
            self.circle.begin(now)
            self.circle.correct(now, car.timing)
        if reason:
            if self.circle and reason.startswith('DONE'):
                reason += ' PLAN %.0f' % self.circle.sample(now)[0]
            tracking = car.task != 'Q1'
            car.stop(reason)
            if tracking:
                self._start_request('stop', now, now)
                self.commands = {'yaw': None, 'pitch': None}

    def _bench_circle(self, result, now):
        circle = self.circle
        if self.aim.state == FAULT:
            return
        if circle.start is None:
            if now-self.task_started >= self.cfg.CHASSIS_WAIT_S:
                self._end_search('ALIGN TIMEOUT', now)
            elif result and result.get('circle_ready'):
                circle.begin(now)
        elif now-circle.last_valid >= self.cfg.CHASSIS_LOST_S:
            self._end_search('LOST', now)
        elif now-circle.start >= circle.period + self.cfg.CIRCLE_FINISH_LEAD_S:
            self._end_search('BENCH END', now)

    def _gimbal_control(self, result, now, new_measurement, requested, pressed_at):
        link, aim = self.link, self.aim
        if link is None or aim is None:
            return
        # FAULT before poll: even E2 re-enable is forbidden once motion is faulted.
        if aim.state == 'FAULT':
            return
        if self.task_menu and requested == 'stop':
            self._start_request('stop', pressed_at, now)
            return
        if self.task_menu and self._manual_hold and requested is None:
            return  # 选题待机期间不发送使能心跳
        # 使能心跳：驱动器上电比应用慢时，开机那一帧 F3 会丢，之后永远不动。
        # 每 2s 补一次，代价可忽略；收不到回帧也不影响（开环发令）。
        if now - self._last_enable > 2.0:
            self._last_enable = now
            if link.enable(now=now) is False:
                self._stop_motion(now)
                aim.fault('enable_failed')
                return
        feedback = link.poll(now)
        if feedback and feedback.get('fault'):
            self._stop_motion(now)
            aim.fault('link:%s' % feedback.get('reason'))
            return
        if requested is None and self._boot_search and new_measurement:
            self._boot_search = False
            if not result.get('valid') or result.get('hold'):
                requested = 'search'
        if requested is not None:
            if not self._calib_done:
                self._calib_abort('按键打断', now)
                self._calib_done = True
            self._start_request(requested, pressed_at, now)
            if aim.state == 'FAULT':
                return
        if self.circle and not self.task_end and result is not None:
            if new_measurement and result['captured_at'] >= self.task_started:
                self.circle.target(result, now)
            else:
                self.circle.aligned = 0
        if self._action is not None:
            self.control_source = self._action
            self._advance_action(result if new_measurement else None, now)
            return
        if self._manual_hold:
            aim.update({'aim_valid': False}, now=now)
            return
        if not getattr(self.cfg, 'GIMBAL_CALIBRATED', True):
            if not self.stale_stopped:
                self._stop_motion(now)
            self.stale_stopped = True
            aim.update({'aim_valid': False}, now=now)
            return
        if not self._calib_done:
            if self._calib_step(result, now, new_measurement):
                return
        if not new_measurement:
            if (result is not None and result.get('stage') == 'stale' or
                    now-self.last_capture > self.cfg.RESULT_MAX_AGE_S):
                self.heading.reset()
                if not self.stale_stopped:
                    if not self._stop_motion(now):
                        return
                    aim.update({'aim_valid': False}, now=now)
                    self.stale_stopped = True
            return
        if result.get('captured_at', now) <= self._resume_after:
            return
        measurement = result
        result, self.control_source = self.heading.correct(
            result, now, aim.tuning['yaw'], max(aim._busy_until['yaw'], self._resume_after + .03))
        if not result or not result.get('aim_valid'):
            if self.circle:
                measurement['aim_valid'] = False
                self.circle.aligned = 0
            if not self.stale_stopped:
                if not self._stop_motion(now):
                    return
            self.stale_stopped = True
        else:
            self.stale_stopped = False
        if aim.state == 'FAULT':
            return
        output = aim.update(result or {'aim_valid': False}, now=now)
        if aim.state == 'FAULT':
            self._stop_motion(now)
            return
        for axis in output.get('stops', ()):
            if not self._stop_motion(now, axis):
                return
        # 顺序（stops 先、cmds 后）与失败路径是不可变的时序约定。
        ok, _failed, applied = apply_commands(link, aim, output['cmds'], now, self.cfg.ACC_TRACK)
        if not ok:
            return
        self.commands.update(applied)
        if applied and self._cmd_prints < 5:
            self._cmd_prints += 1
            print('[aim] send %s' % applied)


# ================================================================== 主循环
def _capture_loop(cfg, clock, app, image, state, build_id):
    cam, worker, controller, preview = (state[k] for k in ('camera', 'worker', 'controller', 'preview'))
    capture_rate = FrameRate()
    last_log = clock.perf_counter()
    read_times, draw_times, loop_times = [], [], []
    poller = FramePoller(cam, image, getattr(cfg, 'LENS_CORR', False),
                         getattr(cfg, 'LENS_STRENGTH', 1.5), clock)
    buttons = state.get('buttons')
    # 按 CAPTURE_MAX_FPS 排节拍，实际相机帧率较低时 read 仍可能等待。
    #   `loop=` 从 sleep 之后开始计，量到的仍是"真正干活的时间"。
    cap_fps = float(getattr(cfg, 'CAPTURE_MAX_FPS', 0) or 0)
    interval = (1.0 / cap_fps) if cap_fps > 0 else 0.0
    next_at = clock.perf_counter()
    while not app.need_exit():
        if interval > 0:
            now0 = clock.perf_counter()
            if next_at > now0:
                time.sleep(min(interval, next_at - now0))
            else:
                next_at = now0          # 落后了就重新对齐，不追帧
            next_at += interval
        started = clock.perf_counter()
        if buttons is not None:
            action = buttons.poll(started)
            if action is not None:
                controller.request_action(action, started)
        gray, captured, read_ms = poller.poll()
        if worker.error is not None:
            raise RuntimeError('vision worker failed: ' + worker.error)
        if gray is None:
            if not cfg.VISION_ASYNC:
                controller.idle()
            continue
        read_times.append(read_ms)
        capture_rate.record(captured)
        worker.submit(gray, captured)
        now = clock.perf_counter()
        snapshot, fps, _ = worker.snapshot(now)
        if worker.error is not None:
            raise RuntimeError('vision worker failed: ' + worker.error)
        result, laser, age = display_result(snapshot, now, cfg.RESULT_MAX_AGE_S)
        if preview.due(now):
            t_draw = clock.perf_counter()
            try:
                # 这里只投递（≤1ms）；标注/letterbox/show 都在显示线程，见 output.Preview。
                view = aligned_frame(snapshot, gray, result)
                draw_preview(cfg, preview, view, result, laser, age, fps,
                             snapshot['status'] if snapshot else 'waiting', now,
                             owned=view is not gray)
            except Exception as exc:
                # 绘制/转换错误属于显示，绝不能升级成电机错误。
                preview.enabled = False
                print('[preview] render disabled: %s' % exc)
            draw_times.append((clock.perf_counter()-t_draw)*1000)
        loop_times.append((clock.perf_counter()-started)*1000)
        now = clock.perf_counter()
        if now-last_log >= cfg.LOG_INTERVAL:
            capture_fps, _ = capture_rate.values(now)
            display_fps, low1 = preview.rate.values(now)
            avg, p95, worst, n = preview.take_show_stats()
            paint_avg = preview.take_paint_stats()[0]
            mean = lambda values: float(np.mean(values)) if values else 0.
            loop_avg = mean(loop_times)
            detector_result = snapshot.get('detector_result', snapshot['result']) if snapshot else {}
            print(perf_line(build_id, capture_fps, display_fps, low1, fps, result,
                             mean(read_times), mean(draw_times), loop_avg, avg, p95, worst, n, age,
                             preview.shown, preview.dropped, worker.dropped,
                             detector_result=detector_result, paint_avg=paint_avg))
            metrics = worker.metrics(now)
            print('[throughput] valid_fps=%.1f valid_low1=%.1f worker_p95=%.1fms' %
                  (metrics['valid_fps'], metrics['valid_low1'], metrics['worker_p95_ms']))
            if state['aim'] is not None:
                print(state['aim'].status_line())
                print('[heading] source=%s' % controller.control_source)
            if p95 > 100:
                preview.warn_slow_once(p95)
            if loop_avg > MAIN_LOOP_SLOW_MS:
                print('[preview] main loop slow: loop=%.0fms（不含 show）；看 read= 是否偏大' % loop_avg)
            last_log = now
            read_times.clear(); draw_times.clear(); loop_times.clear()


def _release(state):
    errors = []
    def close(resource):
        if resource is not None and hasattr(resource, 'close'):
            try:
                resource.close()
            except Exception as exc:
                errors.append(exc)
    worker = state.get('worker')
    close(worker)
    if worker is None or worker.thread is None or not worker.thread.is_alive():
        close(state.get('chassis'))
        link = state.get('link')
        if link is not None:
            # 退出停机也走执行层入口：`stop_motion` 内部已捕获异常并回报 False。
            if stop_motion(link, None, time.perf_counter()) is False:
                errors.append(RuntimeError('stop on exit failed'))
        close(link)
    close(state.get('imu'))
    close(state.get('preview'))
    close(state.get('camera'))
    if errors:
        raise RuntimeError('cleanup: ' + '; '.join(map(str, errors)))


def run():
    # 兜底：绕过 main.py 直接调 run()（单文件版/其它入口）时同样关掉内置图传。
    os.environ.setdefault("MAIXVISION", "0")
    from config import Config
    cfg, clock = Config, time
    state = dict(camera=None, link=None, aim=None, worker=None, controller=None, preview=None)
    try:
        from maix import app, camera, image
        cv2.setNumThreads(cfg.OPENCV_THREADS)
        cam = state['camera'] = camera.Camera(cfg.CAMERA_W, cfg.CAMERA_H,
                                             image.Format.FMT_GRAYSCALE,
                                             fps=cfg.CAMERA_FPS, buff_num=cfg.CAMERA_BUFFERS)
        cam.skip_frames(cfg.SKIP_FRAMES)
        if cfg.ENABLE_GIMBAL:
            link = state['link'] = StepperLink(cfg, clock=clock)
            aim = state['aim'] = GimbalAim(cfg)
            if not cfg.TASK_MENU and link.enable() is False:
                aim.fault('enable_failed')
            print('[gimbal] configured yaw=%s(ID%d) pitch=%s(ID%d) acc=%d' %
                  (cfg.YAW_DEV, cfg.ADDR_YAW, cfg.PITCH_DEV, cfg.ADDR_PITCH, cfg.ACC_TRACK))
        preview = state['preview'] = Preview(cfg, clock=clock)
        if getattr(cfg, 'ENABLE_TOUCH_BUTTONS', False) and preview.enabled:
            try:
                state['buttons'] = TouchButtons(preview.width, preview.height, task_menu=cfg.TASK_MENU)
                preview.buttons = state['buttons']
            except Exception as exc:
                print('[touch] unavailable: %s' % exc)
        state['imu'] = CameraIMU.open(cfg, clock) if cfg.ENABLE_GIMBAL else None
        if cfg.TASK_MENU and cfg.CHASSIS_ENABLE:
            try:
                state['chassis'] = Chassis.open(cfg)
            except Exception as exc:
                print('[car] unavailable: %s' % exc)
                state['chassis'] = Chassis(cfg, None)
        controller = state['controller'] = VisionControl(cfg, state['link'], state['aim'],
                                                        clock=clock, imu=state['imu'], task_menu=cfg.TASK_MENU,
                                                        chassis=state.get('chassis'))
        worker = state['worker'] = LatestFrameWorker(controller.process, controller.idle,
                                                    cfg.VISION_ASYNC, clock=clock)
        print('[rect-center] %s search_width=%d tape=%.0fmm edge=%d refine=%d track_radius=%d '
              'display_width=%d display_fps=%d' %
              (BUILD_ID, cfg.SEARCH_WIDTH, cfg.BLACK_FRAME_MM, cfg.EDGE_SAMPLES,
               cfg.REFINE_RADIUS, cfg.TRACK_RADIUS, preview.render_width, cfg.SHOW_FPS))
        print('[preview] async=%s canvas=%dx%d' % (cfg.SHOW_ASYNC, preview.render_width, preview.render_height))
        print('[vision] latest-frame worker=%s max_result_age=%.0fms capture_max_fps=%d'
              % (cfg.VISION_ASYNC, cfg.RESULT_MAX_AGE_S*1000, int(getattr(cfg, 'CAPTURE_MAX_FPS', 0))))
        _capture_loop(cfg, clock, app, image, state, BUILD_ID)
    finally:
        _release(state)
