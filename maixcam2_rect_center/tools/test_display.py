"""PC 回归：显示线程（时间轴 C）的线程安全与失败降级。

为什么单独有这个用例：2026-11-30 那版把绘制搬进显示线程时，`_paint` 里判空写错下标，
显示线程**首帧就崩**（`disp=0`、画面冻结），而识别其实还在跑——结果被误判成"识别变慢"，
整轮优化被回滚。这个用例把当时的三条教训锁成断言：

    1. 采集线程只投递：`submit()` 不得改变画布，也不得因为显示慢而阻塞；
    2. 标注绘制抛异常 → 降级为"只显示原帧"，线程**继续**跑（画面不冻结）；
    3. `show()` 偶发失败 → 重试；连续失败超过 `SHOW_RETRY` 才停用；缓冲不泄漏。

显示在 PC 上不存在，所以这里用替身模块顶掉 `maix.display` / `maix.image`——
只有 "cv2 ndarray → 图像对象" 这一步是假的，线程、池、条件变量、失败路径全是真的。
"""
import sys
import time
import types
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

FAILS = []


def check(label, ok, detail=""):
    print("  %s %s%s" % ("OK  " if ok else "FAIL", label, ("  <- " + detail) if detail and not ok else ""))
    if not ok:
        FAILS.append(label)


# ---------------------------------------------------------------- maix 替身
class FakeDisplay:
    """替身 Display：能按需变慢 / 变坏，用来制造"显示拖后腿"和"显示坏掉"。"""

    instance = None

    def __init__(self):
        FakeDisplay.instance = self
        self.frames = 0
        self.delay = 0.0
        self.fail_after = None          # 非 None 时，第 N 帧起每次 show 都抛异常

    def width(self):
        return 640

    def height(self):
        return 480

    def show(self, img):
        if self.fail_after is not None and self.frames >= self.fail_after:
            raise RuntimeError("fake display failure")
        if self.delay:
            time.sleep(self.delay)
        self.frames += 1

    def close(self):
        pass


def install_fake_maix():
    image = types.ModuleType("maix.image")
    image.cv2image = lambda arr, bgr=True, copy=True: np.array(arr)   # 只有这一步是假的
    display = types.ModuleType("maix.display")
    display.Display = FakeDisplay
    display.set_trans_image_quality = lambda q: None
    maix = types.ModuleType("maix")
    maix.image = image
    maix.display = display
    sys.modules["maix"] = maix
    sys.modules["maix.image"] = image
    sys.modules["maix.display"] = display


def make_cfg(**over):
    from config import Config
    cfg = type("TestConfig", (Config,), dict(SHOW=True, SHOW_STREAM=False, SHOW_ASYNC=True,
                                             SHOW_WIDTH=0, SHOW_FPS=30, SHOW_RETRY=3,
                                             ENABLE_TOUCH_BUTTONS=False))
    for key, value in over.items():
        setattr(cfg, key, value)
    return cfg


def pump(preview, frame, result, laser, seconds=0.3, dt=0.002):
    """按显示节拍投递，持续 seconds 秒；返回 (投递次数, 投递本身耗时ms)。"""
    end = time.perf_counter() + float(seconds)
    sent = 0
    spent = 0.0
    while time.perf_counter() < end:
        now = time.perf_counter()
        if preview.due(now):
            t0 = time.perf_counter()
            preview.submit(frame, result, laser, 0.05, 10.0, "FINE", now)
            spent += (time.perf_counter() - t0) * 1000.0
            sent += 1
        time.sleep(dt)
    return sent, spent


def wait_until(pred, timeout=2.0):
    end = time.perf_counter() + timeout
    while time.perf_counter() < end:
        if pred():
            return True
        time.sleep(0.01)
    return False


def main():
    install_fake_maix()
    from vision import output

    frame = np.full((480, 640), 120, np.uint8)
    result = dict(valid=True, u=320.0, v=240.0, raw_u=320.0, raw_v=240.0,
                  quad=np.array([[100, 100], [540, 100], [540, 380], [100, 380]], np.float32),
                  inner_quad=np.array([[110, 110], [530, 110], [530, 370], [110, 370]], np.float32),
                  detected_quad=np.array([[100, 100], [540, 100], [540, 380], [100, 380]], np.float32),
                  area=1, aspect=1.4, detector_ms=1.0, build="test")
    laser = dict(found=True, u=294.0, v=202.0, reason="fixed", peak=0.0, bg=0.0, area=0)

    # ---------------------------------------------------------------- 1
    print("[display] 1. 采集线程只投递：submit 不改画布、不阻塞")
    preview = output.Preview(make_cfg())
    check("显示已就绪", preview.enabled)
    before = frame.copy()
    sent, spent = pump(preview, frame, result, laser, seconds=0.4)
    check("节拍内有投递（due 在限速）", 3 <= sent <= 20, "sent=%d" % sent)
    check("投递总耗时 < 40ms", spent < 40.0, "%.1fms" % spent)
    check("投递不改原帧", np.array_equal(before, frame))
    check("显示线程确实在画", wait_until(lambda: preview.shown >= min(3, sent)),
          "shown=%d sent=%d" % (preview.shown, sent))

    # ---------------------------------------------------------------- 2
    print("[display] 2. 标注绘制抛异常 → 降级为只显示原帧，线程不退出")
    real_draw = output.draw_result
    output.draw_result = lambda *a, **k: (_ for _ in ()).throw(ValueError("draw boom"))
    shown_before = preview.shown
    pump(preview, frame, result, laser, seconds=0.4)
    ok = wait_until(lambda: preview.shown > shown_before + 2)
    check("绘制崩了画面还在刷新", ok, "shown %d -> %d enabled=%s"
          % (shown_before, preview.shown, preview.enabled))
    check("已降级为只贴原帧", preview._annotate is False)
    check("显示仍启用", preview.enabled)
    check("线程仍活着", preview.thread.is_alive())
    output.draw_result = real_draw

    # ---------------------------------------------------------------- 3
    print("[display] 3. 缓冲池不泄漏（慢显示 + 大量投递）")
    fake = FakeDisplay.instance
    fake.delay = 0.10                        # 100ms/帧 > 2 个显示周期：必然整帧丢弃
    pump(preview, frame, result, laser, seconds=1.0)
    check("帧缓冲池上限仍为 2", preview._pool <= 2, "pool=%d" % preview._pool)
    check("池里缓冲不超过 2", len(preview._free) <= 2, "free=%d" % len(preview._free))
    check("丢帧计数有增长（丢帧而不是排队）", preview.dropped > 0, "dropped=%d" % preview.dropped)

    # ---------------------------------------------------------------- 4
    print("[display] 4. show 偶发失败 → 重试；连续失败 → 停用但不影响识别")
    fake.delay = 0.0
    fake.fail_after = fake.frames           # 从下一帧起每次都失败
    pump(preview, frame, result, laser, seconds=0.6)
    ok = wait_until(lambda: not preview.enabled, timeout=3.0)
    check("连续 show 失败后停用显示", ok, "enabled=%s shown=%d" % (preview.enabled, preview.shown))
    preview.close()

    # ---------------------------------------------------------------- 5
    print("[display] 5. 同步模式（SHOW_ASYNC=False）仍能画完再返回")
    FakeDisplay.instance = None
    sync = output.Preview(make_cfg(SHOW_ASYNC=False))
    for i in range(12):
        now = time.perf_counter()
        if sync.due(now):
            sync.submit(frame, result, laser, 0.05, 10.0, "FINE", now)
        time.sleep(0.01)
    check("同步模式已上屏", sync.shown >= 1, "shown=%d" % sync.shown)
    check("同步模式无显示线程", sync.thread is None)
    sync.close()

    # ---------------------------------------------------------------- 6
    print("[display] 6. 标注就地画进画布：像素与\"另分配一张\"逐位一致，尺寸不符时安全退回")
    rng = np.random.RandomState(0)
    noise = (rng.rand(480, 640) * 255).astype(np.uint8)
    res6 = dict(result)
    ref = output.draw_result(noise, res6, 640, top_offset=output.PANEL_H)
    canvas = np.zeros((480, 640, 3), np.uint8)
    got = output.draw_result(noise, res6, 640, top_offset=output.PANEL_H, canvas=canvas)
    check("返回的就是传入的画布", got is canvas)
    check("与另分配一张逐像素一致", np.array_equal(ref, canvas))
    small = np.zeros((16, 16, 3), np.uint8)
    other = output.draw_result(noise, res6, 640, canvas=small)
    check("尺寸不符时退回自己分配", other is not small and other.shape == (480, 640, 3))
    half = np.zeros((240, 320, 3), np.uint8)
    half_out = output.draw_result(noise, res6, 320, canvas=half)
    check("缩放后尺寸相符时同样就地画", half_out is half and half_out.shape == (240, 320, 3))

    # ---------------------------------------------------------------- 7
    print("[display] 7. 显示节拍自适应：画得贵就刷稀，夹在 SHOW_MIN_FPS..SHOW_FPS 之间")
    adp = output.Preview(make_cfg())
    base = 1.0 / 30.0
    floor = 1.0 / 15.0
    check("还没画过 → 用 SHOW_FPS 上限", abs(adp._period_now() - base) < 1e-9,
          "%.4fs" % adp._period_now())
    adp._paint_ewma = 8.0                      # 很便宜
    check("画得便宜仍用上限", abs(adp._period_now() - base) < 1e-9, "%.4fs" % adp._period_now())
    adp._paint_ewma = 26.0                     # 2 x 26 = 52ms，介于两者之间
    check("26ms → 周期 52ms", abs(adp._period_now() - 0.052) < 1e-6, "%.4fs" % adp._period_now())
    adp._paint_ewma = 200.0                    # 再贵也不低于 15fps
    check("再贵也不低于 15fps", abs(adp._period_now() - floor) < 1e-6, "%.4fs" % adp._period_now())
    # due() 用自适应周期：设成 200ms 后，接下来的节拍间隔应是 66ms 而不是 33ms
    adp._paint_ewma = 200.0
    t = 1000.0
    adp.due(t)
    t_next_ok = adp.due(t + 0.067)
    check("节拍确实被拉长到下限", t_next_ok is True)
    check("半个周期内不再出帧", adp.due(t + 0.068 + 0.033) is False)
    adp.close()

    print("[display] %s（失败 %d 项）" % ("PASS" if not FAILS else "FAIL", len(FAILS)))
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
