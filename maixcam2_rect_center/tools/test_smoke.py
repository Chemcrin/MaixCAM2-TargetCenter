"""PC 冒烟回归：验证四层链路（提案 → 带宽验证 → 四边精修 → 内框交点 → 偏差）没被改坏。

不依赖任何图片固件，全部用合成图，因此可以进无人值守的门禁。
合成图的**黑带宽度按物理比例绘制**（`BLACK_FRAME_MM` / 纸面长边 × 框像素长边）——
带宽是判据的一部分，随手画的细边框本来就应该被拒，不能拿来当正样本。
另用仓库内的遮挡与显示器截图回归。实时帧率和运动场景上板另行确认。
"""
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from target_api import CenterTracker, detect_black_frame, load_config   # noqa: E402
from vision.algo import deviation, quad_diagonal_center, rect_quad, refine_sample_points  # noqa: E402

FAILS = []
TAPE_MM = 18.0
PAPER_LONG_MM = 297.0


def check(label, ok, detail=""):
    print("  %s %s%s" % ("OK  " if ok else "FAIL", label, ("  <- " + detail) if detail and not ok else ""))
    if not ok:
        FAILS.append(label)


def tape_px(box_long_px):
    """按物理比例算黑带像素宽度：框长边 px 对应纸面长边 297mm。"""
    return max(3, int(round(TAPE_MM * box_long_px / PAPER_LONG_MM)))


def draw_frame(cx, cy, w, h, thickness=None, rings=4, background=235, ink=40,
               size=(640, 480), angle=0.0, warp=None):
    """画一张白底黑框 + 同心环的合成靶纸；框中心即期望靶心。

    rings=0 用来造"亮面被暗边包住但没有同心环"的变体。
    angle：整图绕 (cx, cy) 旋转（真值中心不变，测旋转不变性）。
    warp：3×3 单应，整图透视变换（真值 = H × 中心，测透视正确性）。
    borderValue 必须是背景色，否则变换后的黑边本身就是一圈假候选。
    """
    if thickness is None:
        thickness = tape_px(max(w, h))
    img = np.full((size[1], size[0]), background, np.uint8)
    cv2.rectangle(img, (cx - w // 2, cy - h // 2), (cx + w // 2, cy + h // 2), ink, thickness)
    if rings > 0:
        r0 = 0.42 * min(w, h)
        for i in range(rings):
            cv2.circle(img, (cx, cy), int(r0 * (1 - 0.22 * i)), ink, 2, cv2.LINE_AA)
    if angle:
        M = cv2.getRotationMatrix2D((float(cx), float(cy)), float(angle), 1.0)
        img = cv2.warpAffine(img, M, size, flags=cv2.INTER_LINEAR,
                             borderMode=cv2.BORDER_CONSTANT, borderValue=(float(background),))
    if warp is not None:
        img = cv2.warpPerspective(img, np.asarray(warp, np.float64), size,
                                  flags=cv2.INTER_LINEAR,
                                  borderMode=cv2.BORDER_CONSTANT,
                                  borderValue=(float(background),))
    return img


def _center_error(res, truth):
    return max(abs(res.u - truth[0]), abs(res.v - truth[1]))


def corner_frame(degrees, focal):
    """镜头朝向纸心，沿距纸面 500mm 的直线行驶，模拟 AB 两端的横版 A4。"""
    angle = np.radians(degrees)
    distance = 500 / np.cos(angle)
    image = np.full((960, 1280), 230, np.uint8)
    for inset, gray in ((0, 15), (18, 230)):
        x, y = (rect_quad(297, 210, inset) - [148.5, 105]).T
        scale = focal / (distance + x*np.sin(angle))
        corners = np.array([320+scale*x*np.cos(angle), 240+scale*y]).T
        cv2.fillConvexPoly(image, np.rint(corners*2).astype(np.int32), gray)
    return cv2.resize(image, (640, 480), interpolation=cv2.INTER_AREA)


def check_frame_evidence():
    print("[smoke] 1d. 嵌套纸边、多目标排序、弱边复核")
    for top in (14, 22):
        frame = np.full((480, 640), 230, np.uint8)
        frame[135:345, 172:469] = 15
        frame[135+top:345-(36-top), 190:451] = 230
        result = detect_black_frame(frame)
        check("上下带不等宽时实测纸边 %d" % top, result.valid and result.refined and
              not result.inner_inferred and _center_error(result, (320, 239.5+top-18)) < 1.)

    pair = np.full((480, 640), 220, np.uint8)
    pair[120:330, 20:317] = 15
    pair[138:312, 38:299] = 220
    pair[121:201, 21:37] = 160  # 大框一段反光，单独仍可检出
    check("大框单独可检出", detect_black_frame(pair).valid)
    pair[130:298, 370:608] = 40
    pair[144:284, 384:594] = 220
    result = detect_black_frame(pair)
    check("小框四边证据更完整", result.valid and _center_error(result, (488.5, 213.5)) < 1.)
    thick = draw_frame(320, 240, 240, 170, thickness=36, rings=0)
    check("过宽同心黑带不能由嵌套亮面绕过", not detect_black_frame(thick).valid)

    quad = np.float32([[30, 50], [210, 85], [240, 185], [10, 160]])
    for q in (quad, quad[::-1]):
        _, base, normals, _ = refine_sample_points(q, np.float32([.5]), 4)
        dot = ((np.roll(q, -1, axis=0)-q) * normals).sum(axis=1)
        inward = ((q.mean(axis=0)-base[:, 0]) * normals).sum(axis=1)
        check("梯形法线垂直且指向内部", np.max(np.abs(dot)) < 1e-4 and inward.min() > 0)

    for name in ("real_scene_corner_gap", "negative_e421", "negative_e880"):
        data = np.fromfile(str(ROOT / "tools" / (name + ".png")), np.uint8)
        result = detect_black_frame(cv2.imdecode(data, cv2.IMREAD_GRAYSCALE))
        if name == "real_scene_corner_gap":
            check("右上遮挡补拟后复核通过", result.valid and result.refined and
                  _center_error(result, (245, 162)) < 4.)
        else:
            check("显示器拒检 " + name, not result.valid)


def main():
    print("[smoke] 1. 正样本：240x170 黑框（带宽按物理比例），中心应落在 (320, 240) 附近")
    res = detect_black_frame(draw_frame(320, 240, 240, 170))
    check("valid", bool(res.valid), repr(res))
    if res.valid:
        err = _center_error(res, (320.0, 240.0))
        check("中心误差 <= 2px", err <= 2.0, "err=%.2fpx center=(%.1f, %.1f)" % (err, res.u, res.v))
        check("四点齐全", res.get("quad") is not None and len(res["quad"]) == 4)
        # 中心语义：必须是纸边（内框）对角线交点，不能退化成外框中心。
        inner_c = quad_diagonal_center(res["inner_quad"])
        check("中心=内框对角线交点",
              inner_c is not None and max(abs(inner_c[0] - res.u), abs(inner_c[1] - res.v)) <= 0.5,
              "inner=%s center=(%.1f,%.1f)" % (inner_c, res.u, res.v))
        ow = float(np.linalg.norm(np.asarray(res["quad"][0]) - np.asarray(res["quad"][1])))
        iw = float(np.linalg.norm(np.asarray(res["inner_quad"][0]) - np.asarray(res["inner_quad"][1])))
        check("内框比外框小一个带宽", ow - iw > 5.0, "outer=%.1f inner=%.1f" % (ow, iw))

    print("[smoke] 1b. 旋转不变：30°/45° 旋转后中心不动")
    for deg in (30.0, 45.0):
        res = detect_black_frame(draw_frame(320, 240, 240, 170, angle=deg))
        check("%g° valid" % deg, bool(res.valid), repr(res))
        if res.valid:
            err = _center_error(res, (320.0, 240.0))
            check("%g° 中心误差 <= 3px" % deg, err <= 3.0,
                  "err=%.2fpx center=(%.1f, %.1f)" % (err, res.u, res.v))

    print("[smoke] 1c. 透视正确：梯形（顶边缩 25%）中心 = H×(320,240)")
    src = np.float32([[200, 155], [440, 155], [440, 325], [200, 325]])
    dst = np.float32([[230, 155], [410, 155], [440, 325], [200, 325]])   # 顶边缩 25%
    H = cv2.getPerspectiveTransform(src, dst)
    truth = H @ np.array([320.0, 240.0, 1.0])
    truth = (truth[0] / truth[2], truth[1] / truth[2])
    res = detect_black_frame(draw_frame(320, 240, 240, 170, warp=H))
    check("透视 valid", bool(res.valid), repr(res))
    if res.valid:
        err = _center_error(res, truth)
        check("透视中心误差 <= 3px", err <= 3.0,
              "err=%.2fpx center=(%.1f, %.1f) truth=(%.1f, %.1f)" % (err, res.u, res.v, truth[0], truth[1]))

    for focal in (600, 750, 900):
        for sign in (-1, 1):
            tracker = CenterTracker()
            frames = [tracker.track(corner_frame(sign*a, focal))
                      for a in np.arange(35, 45.01, .25)]
            check("拐角连续跟踪 f=%d 方向=%+d" % (focal, sign),
                  all(r.valid and abs(r.raw_u-320) < 3 and abs(r.raw_v-240) < 3
                      for r in frames))

    check_frame_evidence()
    # 远处靶纸的黑带与背景相连，只有内轮廓，内框约占 2.3%。
    distant = np.full((480, 640), 20, np.uint8)
    cv2.rectangle(distant, (268, 206), (372, 274), 210, -1)
    small = detect_black_frame(distant)
    check("内框按胶带面积折算", small.valid and small.outer_inferred and
          _center_error(small, (320, 240)) <= 2.)
    print("[smoke] 2. 负样本：空白画面应判 no_proposal，不得伪检出")
    res = detect_black_frame(np.full((480, 640), 235, np.uint8))
    check("invalid", not res.valid, repr(res))
    check("归因 no_proposal", res.get("fail_reason") == "no_proposal", str(res.get("fail_reason")))

    print("[smoke] 3. 带宽门：细边框（3px，远窄于 18mm 胶带）必须拒检")
    res = detect_black_frame(draw_frame(320, 240, 240, 170, thickness=3))
    check("invalid", not res.valid, repr(res))
    check("归因 all_filtered", res.get("fail_reason") == "all_filtered", str(res.get("fail_reason")))

    print("[smoke] 3b. 形状门：正方形框（显示器/窗格那类）必须拒检")
    res = detect_black_frame(draw_frame(320, 240, 200, 200, rings=0))
    check("invalid", not res.valid, repr(res))

    print("[smoke] 3c. 结构负样本：洞洞板/门框/纯同心环都不得检出")
    slab = np.full((480, 640), 235, np.uint8)
    cv2.rectangle(slab, (120, 90), (520, 390), 40, -1)
    for gy in range(130, 390, 40):
        for gx in range(160, 520, 40):
            cv2.circle(slab, (gx, gy), 8, 235, -1)
    res = detect_black_frame(slab)
    check("洞洞板 invalid", not res.valid, str(res.get("fail_reason")))
    door = np.full((480, 640), 235, np.uint8)
    cv2.rectangle(door, (140, 80), (180, 400), 40, -1)
    cv2.rectangle(door, (140, 80), (420, 120), 40, -1)
    res = detect_black_frame(door)
    check("门框 invalid", not res.valid, str(res.get("fail_reason")))
    rings_only = np.full((480, 640), 235, np.uint8)
    for r in (80, 60, 40):
        cv2.circle(rings_only, (320, 240), r, 40, 4, cv2.LINE_AA)
    res = detect_black_frame(rings_only)
    check("纯同心环 invalid", not res.valid, str(res.get("fail_reason")))

    print("[smoke] 3d. 遮挡鲁棒：角部被亮块盖住仍应锁定（现场手/夹具挡角很常见）")
    occluded = draw_frame(320, 240, 240, 170)
    cv2.rectangle(occluded, (195, 150), (250, 190), 235, -1)
    res = detect_black_frame(occluded)
    check("遮挡后 valid", bool(res.valid), repr(res))
    if res.valid:
        check("遮挡后中心误差 <= 3px", _center_error(res, (320.0, 240.0)) <= 3.0,
              "center=(%.1f, %.1f)" % (res.u, res.v))

    print("[smoke] 3e. 出画：靶纸大半移出画面必须拒检（没有完整框就没有真值）")
    clipped = np.full((480, 640), 235, np.uint8)
    th = tape_px(max(240, 170))
    cv2.rectangle(clipped, (-60, 155), (180, 325), 40, th)
    res = detect_black_frame(clipped)
    check("大半出画 invalid", not res.valid, str(res.get("fail_reason")))

    print("[smoke] 4. 偏差符号：dx=靶心-光斑，右/下为正")
    laser = dict(found=True, u=300.0, v=200.0)
    target = dict(valid=True, u=320.0, v=240.0, raw_u=320.0, raw_v=240.0, image_size=(640, 480))
    dv = deviation(laser, target, use_raw=True)
    check("dx=+20 dy=+40", dv is not None and abs(dv[0] - 20.0) < 1e-6 and abs(dv[1] - 40.0) < 1e-6, str(dv))
    check("光斑丢失返回 None", deviation(dict(found=False, u=0.0, v=0.0), target) is None)

    print("[smoke] 5. 追踪器：连续三帧稳定 + reset 后可继续使用")
    tracker = CenterTracker()
    frame = draw_frame(320, 240, 240, 170)
    hits = [tracker.track(frame) for _ in range(3)]
    check("三帧全部 valid", all(r.valid for r in hits), str([r.valid for r in hits]))
    drift = max(abs(r.u - hits[0].u) + abs(r.v - hits[0].v) for r in hits) if hits[0].valid else 1e9
    check("位置稳定（漂移 < 1px）", drift < 1.0, "drift=%.3fpx" % drift)
    check("第二帧起走跟踪态", hits[-1].get("search_mode") == "track", str(hits[-1].get("search_mode")))
    check("reset 后仍可检出", bool(tracker.reset().track(frame).valid))

    print("[smoke] 5b. 跟踪态带宽体检只做一次，几何仍与\"两种解释全试\"一致")
    # 跟踪态先试上帧胜出的\"纸面横放/竖放\"解释，通过就不再试另一种（板上省一次单应+采样）。
    # 这条用例守两件事：真的只做了一次；做一次选中的解释与\"两种全试取最高分\"几何等价。
    from vision.logic import RectangleCenterDetector
    cfg = load_config()
    worst, single_hits = 0.0, 0
    for deg in (0.0, 10.0, 20.0, 30.0, 45.0):
        frame = draw_frame(320, 240, 240, 170, angle=deg)
        tracker = CenterTracker()
        res = None
        for _ in range(3):
            res = tracker.track(frame)
        if not res.valid:
            check("%g° 跟踪有效" % deg, False, repr(res))
            continue
        det = tracker.detector
        quad, kind = res["detected_quad"], det._track["kind"]
        warm = det._verify(frame, quad, kind, refined=True, layout=det._layout)
        cold = RectangleCenterDetector(cfg)._verify(frame, quad, kind)  # 无缓存：两种都试
        if warm is None or cold is None:
            check("%g° 复核有效" % deg, False, "%s / %s" % (warm is not None, cold is not None))
            continue
        cw = quad_diagonal_center(warm["inner_quad"])
        cc = quad_diagonal_center(cold["inner_quad"])
        worst = max(worst, abs(cw[0] - cc[0]), abs(cw[1] - cc[1]))
        single_hits += 1 if res.get("verifies") == 1 else 0
    check("冷/热两种解释的中心差 < 0.2px", worst < 0.2, "worst=%.3fpx" % worst)
    check("跟踪帧确实只做了一次体检（verifies==1）", single_hits >= 4, "hits=%d" % single_hits)

    print("[smoke] 5c. 掉锁帧封顶：一帧最多一条重搜路径、预算只截断不放松、重捕获 <=5 帧")
    target = draw_frame(320, 240, 240, 170)
    blank = np.full((480, 640), 235, np.uint8)
    tracker = CenterTracker()
    for _ in range(3):
        tracker.track(target)
    det = tracker.detector
    lost = tracker.track(blank)          # 跟踪失败：本帧最多跑一条重搜路径
    check("掉锁帧 valid=False", not lost.valid, repr(lost))
    check("一帧只扫一条重搜路径（<=2 个阈值档）", det._search_count <= 2,
          "search_count=%d" % det._search_count)
    again = tracker.track(blank)         # 锁已清：这一帧才允许全图
    check("清锁后仍只扫一条路径", det._search_count <= 2,
          "search_count=%d" % det._search_count)
    hits = [tracker.track(target).valid for _ in range(5)]
    check("重捕获 <=5 帧", any(hits), str(hits))
    check("重捕获发生在第 1 帧", hits[0] is True, str(hits))

    print("[smoke] 5d. 单帧搜索预算：超预算就收手，且不放宽判据")
    crowded = np.full((480, 640), 225, np.uint8)
    for gy in range(8, 400, 100):
        for gx in range(8, 640, 100):
            cv2.rectangle(crowded, (gx, gy), (gx + 90, gy + 90), 35, -1)
    tight = detect_black_frame(crowded, cfg=load_config(SEARCH_BUDGET_MS=0.5))
    check("紧预算被触发", bool(tight.get("truncated")), repr(tight))
    normal = detect_black_frame(crowded, cfg=load_config(SEARCH_BUDGET_MS=150.0))
    check("默认预算下不截断", not normal.get("truncated"), repr(normal))
    check("两种预算都不误检", not tight.valid and not normal.valid)
    probe = CenterTracker(load_config(SEARCH_BUDGET_MS=150.0))
    probe.detector._adaptive_first = True
    probe.track(target)
    check("自适应阈值优先时确实先试 adaptive", probe.detector._mode_first == "adaptive",
          str(probe.detector._mode_first))
    check("跑完一帧后不再强制 adaptive 优先", probe.detector._adaptive_first is False)

    print("[smoke] %s（失败 %d 项）" % ("PASS" if not FAILS else "FAIL", len(FAILS)))
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
