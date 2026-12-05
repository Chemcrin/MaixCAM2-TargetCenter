"""张大头（ZDT）Emm_V5.0 闭环步进驱动器 —— 设备驱动层。

本文件是**唯一**知道"电机怎么说话"的地方：协议帧怎么拼、总线怎么开、
返回帧怎么切、ACK/E2 怎么统计、运动时间怎么估。上层（云台决策、识别追踪）
只调用 ``StepperLink.enable()`` / ``move()`` / ``speed()`` / ``stop()`` / ``poll()``，
不关心字节序、校验字节和串口设备名。

**总线是"多机共线"的一条**：两台驱动器并联在同一路 UART（同一条 TX/RX），
靠**帧头的 1 字节地址**区分归属——发令时按轴填地址，收帧时按地址把帧分回各轴。
所以"哪台电机"由 ``ADDR_*`` 决定，与"哪条线"无关；两条 ``*_DEV`` 写成同一个
设备路径就是共用总线（见 :func:`bus_plan`）。

**为什么单独成文件**：驱动是"设备方言"，和画图、显示、日志没有关系。原先两者
合在 ``output.py`` 里，改一个显示配色要翻电机协议，改协议又怕碰坏显示。分开之后
驱动可以单独回归（``tools/test_gimbal_actions.py`` 用假链路跑动作时序）。

层次位置：在 ``algo`` 之上、``output`` 之下。

    依赖方向：poll ← algo ← zdt ← output ← logic

本文件**不 import** 任何其它 vision 模块，也不在顶层 import maix
（``StepperLink`` 构造时才按需 import uart/pinmap），所以 PC 上能直接导入。

帧格式（Emm_V5.0，手册 p.36-38）::

    | addr | func | data ... | 0x6B |

    F3 使能    AB + 使能位 + 同步位
    FD 位置    方向 + 转速(2B) + 加减速档 + 脉冲数(4B) + 绝对/相对 + 同步位
    FE 立即停  98 + 同步位
    F6 速度    方向 + 转速(2B) + 加减速档 + 同步位

⚠ 驱动器菜单三项必须先改：``P_Serial → UART_FUN``（出厂 ``RxTx_OFF``，不改则串口
完全不响应）、``Checksum = 0x6B``、两轴 ``ID_Addr`` **必须不同**（本项目 yaw=2、
pitch=1）。写串口不校验对端是否存在，这几项没配好时代码这边**看不出任何异常**，
只是电机不动；而两条不同轴的地址撞在一起时，一条指令会同时驱动两台电机——
:func:`bus_plan` 会把这种总线标成 ``conflict`` 并拒绝打开。
"""
import math
import time

__all__ = ["CR", "STATUS_OK", "STATUS_E2",
           "cmd_enable", "cmd_speed", "cmd_position", "cmd_stop_now",
           "frame_status", "estimate_move_seconds", "speed_profile",
           "bus_plan", "StepperLink"]

# ZDT Emm_V5.0 帧头校验字节与状态码（手册 p.36-38）
CR = 0x6B
STATUS_OK = 0x02
STATUS_E2 = 0xE2        # 未使能 / 堵转类故障


def _frame(addr, func, data=()):
    return bytes([int(addr) & 0xFF, int(func) & 0xFF] +
                 [int(x) & 0xFF for x in data] + [CR])


def cmd_enable(addr, enable=True, sync=False):
    return _frame(addr, 0xF3, (0xAB, 1 if enable else 0, 1 if sync else 0))


def cmd_speed(addr, ccw, rpm, acc=0, sync=False):
    rpm = max(0, min(5000, int(rpm)))
    return _frame(addr, 0xF6, (1 if ccw else 0, rpm >> 8, rpm,
                               int(acc), 1 if sync else 0))


def cmd_position(addr, ccw, rpm, pulses, acc=0, absolute=False, sync=False):
    rpm = max(0, min(5000, int(rpm)))
    pulses = max(0, min(0xFFFFFFFF, int(abs(pulses))))
    return _frame(addr, 0xFD, (
        1 if ccw else 0, rpm >> 8, rpm, int(acc),
        pulses >> 24, pulses >> 16, pulses >> 8, pulses,
        1 if absolute else 0, 1 if sync else 0))


def cmd_stop_now(addr, sync=False):
    return _frame(addr, 0xFE, (0x98, 1 if sync else 0))


def frame_status(frame):
    """返回帧第 3 字节 = 命令状态；帧太短返回 None。"""
    return int(frame[2]) if frame is not None and len(frame) >= 3 else None


def estimate_move_seconds(pulses, rpm, acc=0, pulses_per_rev=3200):
    """ZDT 的梯形/三角速度模型：估算走完指定脉冲需要多久（秒）。"""
    values = tuple(map(float, (pulses, rpm, acc, pulses_per_rev)))
    if not all(math.isfinite(v) for v in values):
        raise ValueError("non-finite motion parameters")
    pulses, rpm, acc, ppr = values
    if ppr <= 0 or rpm <= 0 or not 0 <= acc <= 255:
        raise ValueError("invalid motion parameters")
    pulses, rpm = abs(pulses), min(5000., rpm)
    speed = rpm*ppr/60
    if acc == 0:
        return pulses/speed
    ramp = (256-acc)*50e-6
    acceleration = ppr/(60*ramp)
    ramp_seconds = rpm*ramp
    ramp_distance = speed*ramp_seconds
    if pulses <= ramp_distance:
        return 2*math.sqrt(pulses/acceleration)
    return 2*ramp_seconds+(pulses-ramp_distance)/speed


# 驱动器低速不启动的实测下限（假设值，待本轮验证）：20rpm ≈ 120°/s。
# 低于它时驱动器可能接收指令但不出力，表现为"指令发了、轴不动"。
MIN_RPM = 20


def speed_profile(deg_s, ramp_s):
    """把"电机轴角速度 + 起停斜坡时间"换算成驱动器要的 (rpm, acc)。

    ZDT 的 acc 不是物理加速度，而是 0~255 的档位：0 = 瞬时启停，255 = 最缓。
    手册的斜坡模型是 ``t_ramp = rpm × (256 - acc) × 50µs``，这里反解 acc。

    ⚠ 低转速时斜坡时间有上限（rpm 越小，能拉出的斜坡越短）：算出来 acc < 1
    就取 1（最缓档），此时实际斜坡是 ``rpm × 255 × 50µs``，比要求短。
    这不是 bug，是驱动器本身的量化；想要更长的软启动只能提高目标转速。
    """
    deg_s = max(0.0, float(deg_s))
    rpm = int(round(deg_s * 60.0 / 360.0))
    rpm = max(MIN_RPM, min(5000, rpm))
    ramp_s = max(0.0, float(ramp_s))
    if ramp_s <= 0:
        return rpm, 0                     # 0 = 不加速（瞬时启停），仅调试用
    acc = int(round(256.0 - ramp_s / (rpm * 50e-6)))
    return rpm, max(1, min(255, acc))


def _readback_pin(pinmap, pin):
    """回读引脚当前实际功能（"某轴不通"的第一手证据）。失败返回 '?'。"""
    try:
        return pinmap.get_pin_function(pin)
    except Exception:
        return "?"


def _axis_devices(cfg):
    return {"yaw": (getattr(cfg, "YAW_DEV", "/dev/ttyS0"),
                    getattr(cfg, "YAW_BAUD", 115200)),
            "pitch": (getattr(cfg, "PITCH_DEV", "/dev/ttyS0"),
                      getattr(cfg, "PITCH_BAUD", 115200))}


def _axis_addrs(cfg):
    return {"yaw": int(getattr(cfg, "ADDR_YAW", 2)),
            "pitch": int(getattr(cfg, "ADDR_PITCH", 1))}


def bus_plan(cfg):
    """把两轴的 (设备 / 引脚 / 地址) 归并成**物理总线清单**。

    ``*_DEV`` 相同 = 同一条总线：只开一个 UART 实例、共用一份 RX 缓冲，
    收到的帧按帧头地址分回各轴。返回每项::

        {"dev", "baud", "pins", "axes", "addrs", "by_addr", "conflict"}

    ``conflict`` 为真表示**同一条总线上两轴地址相同**——此时一条指令会同时驱动
    两台电机（云台会自己打自己），所以这类总线必须拒绝打开。
    纯函数、不碰硬件，可在 PC 上直接单测。
    """
    plan, index = [], {}
    for axis in ("yaw", "pitch"):
        dev, baud = _axis_devices(cfg)[axis]
        key = str(dev)
        entry = index.get(key)
        if entry is None:
            entry = index[key] = {"dev": dev, "baud": baud, "pins": {},
                                  "axes": [], "addrs": {}, "by_addr": {},
                                  "conflict": False}
            plan.append(entry)
        pins = getattr(cfg, "YAW_PINS" if axis == "yaw" else "PITCH_PINS", None) or {}
        entry["pins"].update(pins)          # 同总线两轴引脚一致，重复设置无害
        entry["axes"].append(axis)
        entry["addrs"][axis] = _axis_addrs(cfg)[axis]
    for entry in plan:
        addrs = list(entry["addrs"].values())
        entry["conflict"] = len(set(addrs)) != len(addrs)
        entry["by_addr"] = {addr: axis for axis, addr in entry["addrs"].items()}
    return plan


class StepperLink:
    """多机共线的一条（或按需两条）UART 总线；任一总线打开失败不会阻塞另一条。

    对外只暴露五个动作：``enable(axis=None)`` / ``move(axis, ccw, pulses, rpm, acc)`` /
    ``speed(...)`` / ``stop(axis=None)`` / ``poll(now)``，外加 ``stats()`` / ``close()``。
    上层不需要知道帧长什么样、更不需要知道两台电机是同一条线还是两条线。

    内部两层视图：``_buses`` 是**物理**总线（一个 UART 实例一项，可挂多台），
    ``_ports`` 是**按轴**的 UART 视图（同总线时两轴指向同一个实例）。
    所以"两轴并到 U0"只需把两个 ``*_DEV`` 写成同一个值，上层代码零改动。
    """

    def __init__(self, cfg, clock=None):
        self._clock = clock if clock is not None else time
        self.cfg = cfg
        self._buses = []
        self._ports = {}
        self._stats = {"tx": 0, "rx": 0, "ok": 0, "e2": 0, "err": 0,
                       "timeout": 0, "yaw": True, "pitch": True}
        self._last_status = {"yaw": None, "pitch": None}
        self._last_cmd = {"yaw": 0.0, "pitch": 0.0}
        self._last_ack = {"yaw": 0.0, "pitch": 0.0}
        self._pending_ack_since = {"yaw": None, "pitch": None}
        # ★ ACK 看门狗必须**按轴独立武装**（板端实锤）：
        #   原先用全局 `_stats["ok"] > 0` 武装，只要 yaw 会回帧，pitch 就被一并
        #   要求回帧；而 pitch 的驱动器 Response=None（或未接线/ID 不符）时永远
        #   不回帧 → 累计 20 次超时 → `FAULT: link:ack_timeout:pitch`，整机锁死，
        #   连一条运动指令都发不出去。从未回过帧的轴不应据此判障。
        self._ack_seen = {"yaw": False, "pitch": False}
        self._no_ack_warned = {"yaw": False, "pitch": False}
        self._timeout_count = {"yaw": 0, "pitch": 0}
        self._e2_times = []
        self.fault_reason = None
        try:
            from maix import uart, pinmap
        except Exception as exc:
            self._stats["err"] += 1
            self._stats["yaw"] = self._stats["pitch"] = False
            print("[gimbal] maix uart/pinmap 不可用，双轴链路关闭: %s" % exc)
            return
        # ★ 轴映射定案（AGENTS.md §2）：两轴并联在 UART0/A28A29/ttyS0，
        #   靠帧头地址区分（yaw=1、pitch=2）。总线必须显式 pinmap（U0 走空表会静默不通），
        #   ID 跟着"电机"走，不跟着端口。
        strict = bool(getattr(cfg, "PINMAP_STRICT", False))
        flush_rx = bool(getattr(cfg, "FLUSH_RX_ON_START", False))
        for entry in bus_plan(cfg):
            axes = entry["axes"]
            if entry["conflict"]:
                # 同一条线上两台电机同地址：每条指令会被两台同时执行（云台自打自）。
                # 宁可整条总线不打开、上电即 FAULT，也不下发会伤机械的模糊指令。
                self._stats["err"] += 1
                for axis in axes:
                    self._stats[axis] = False
                self.fault_reason = self.fault_reason or "addr_conflict"
                print("[gimbal] ERROR %s 上 %s 的 ID_Addr 相同（%s）：一条指令会同时驱动"
                      "两台电机，已拒绝打开这条总线。请先在驱动器菜单把两轴地址改成不同值"
                      "（本项目 yaw=2 / pitch=1）。" %
                      (entry["dev"], "/".join(axes),
                       ", ".join("%s=%d" % kv for kv in sorted(entry["addrs"].items()))))
                continue
            try:
                for pin, func in entry["pins"].items():
                    try:
                        result = pinmap.set_pin_function(pin, func)
                        failed = (result is not None and hasattr(result, "value")
                                  and result.value != 0)
                    except Exception as exc:              # 无该引脚 / 固件不支持
                        result, failed = exc, True
                    if failed:
                        message = "pinmap %s=%s failed: %s" % (pin, func, result)
                        if strict:
                            raise RuntimeError(message)
                        # 非严格模式：只告警，仍尝试打开 UART —— 否则真故障会被藏成"打不开"。
                        print("[gimbal] WARN " + message)
                    else:
                        print("[gimbal] pinmap %s=%s ok (readback=%s)" %
                              (pin, func, _readback_pin(pinmap, pin)))
                bus = {"port": uart.UART(entry["dev"], entry["baud"]),
                       "axes": list(axes), "by_addr": dict(entry["by_addr"]),
                       "rx": bytearray()}
                self._buses.append(bus)
                for axis in axes:
                    self._ports[axis] = bus["port"]
                if flush_rx:
                    # U0 是系统日志口：开机先丢掉内核启动日志/终端回显等 RX 残留。
                    self._flush_bus(bus)
            except Exception as exc:
                for axis in axes:
                    self._stats[axis] = False
                self._stats["err"] += 1
                print("[gimbal] %s UART open failed: %s" % (entry["dev"], exc))

    # ------------------------------------------------------------- 发送
    def _flush_bus(self, bus):
        """清空该总线开机前的 RX 残留（U0=系统日志口，会混内核启动日志/终端回显）。"""
        try:
            available = int(bus["port"].available(0))
            if available > 0:
                bus["port"].read(min(available, int(getattr(self.cfg, "UART_RX_MAX_BYTES", 256))),
                                 timeout=0)
        except Exception:
            pass
        bus["rx"] = bytearray()

    def _flush_rx(self, axis):
        for bus in self._buses:
            if axis in bus["axes"]:
                self._flush_bus(bus)

    def _write(self, axis, payload, now=None):
        port = self._ports.get(axis)
        if port is None:
            return False
        try:
            n = port.write(payload)
            if n is not None and int(n) != len(payload):
                raise IOError("write returned %s" % n)
            self._stats["tx"] += 1
            self._last_cmd[axis] = self._clock.perf_counter() if now is None else float(now)
            pending = getattr(self, "_pending_ack_since", None)
            if pending is None:
                pending = self._pending_ack_since = {"yaw": None, "pitch": None}
            if pending[axis] is None:
                pending[axis] = self._last_cmd[axis]
            return True
        except Exception as exc:
            self._stats["err"] += 1
            print("[gimbal] %s TX failed: %s" % (axis, exc))
            return False

    def enable(self, axis=None, now=None):
        axes = ("yaw", "pitch") if axis is None else (axis,)
        ok = True
        for name in axes:
            ok = self._write(name, cmd_enable(self._addr(name)), now=now) and ok
        return ok

    def move(self, axis, ccw, pulses, rpm, acc=0, now=None):
        if axis not in ("yaw", "pitch"):
            raise ValueError("axis must be yaw or pitch")
        if int(pulses) <= 0:
            return False
        return self._write(axis, cmd_position(self._addr(axis), ccw, rpm, pulses, acc=acc),
                           now=now)

    def move_smooth(self, axis, ccw, pulses, deg_s, ramp_s=0.12, now=None):
        """按"角速度 + 起停斜坡"走一段相对位置，返回 ``(ok, rpm, acc)``。

        ``deg_s`` 是**电机轴**角速度（度/秒），不是输出轴；有减速比时传
        ``输出角速度 × 减速比``。驱动器自己按梯形曲线加速—匀速—减速，
        所以一条指令就是一次完整的平滑动作，不需要上层补小步。
        """
        rpm, acc = speed_profile(deg_s, ramp_s)
        ok = self.move(axis, ccw, pulses, rpm, acc, now=now)
        return ok, rpm, acc

    def speed(self, axis, ccw, rpm, acc=0, now=None):
        return self._write(axis, cmd_speed(self._addr(axis), ccw, rpm, acc=acc), now=now)

    def stop(self, axis=None, now=None):
        axes = ("yaw", "pitch") if axis is None else (axis,)
        ok = True
        for name in axes:
            ok = self._write(name, cmd_stop_now(self._addr(name)), now=now) and ok
        return ok

    def _addr(self, axis):
        return int(getattr(self.cfg, "ADDR_YAW" if axis == "yaw" else "ADDR_PITCH",
                           2 if axis == "yaw" else 1))

    # ------------------------------------------------------------- 接收
    def _drain(self):
        """非阻塞读走各总线现有字节，按**帧头地址**切出完整返回帧并归回所属轴。

        共线时两台驱动器都会回帧，字节流是交错的；归属只能靠每帧第 1 字节的
        地址。不属于本总线任何一轴的字节一律丢一字节重对齐（与单轴时的做法一致）。
        """
        frames = []
        limit = max(4, int(getattr(self.cfg, "UART_RX_BUFFER_MAX_BYTES", 1024)))
        for bus in self._buses:
            try:
                port = bus["port"]
                available = int(port.available(0))
                if available > 0:
                    data = port.read(min(available, int(getattr(self.cfg, "UART_RX_MAX_BYTES", 256))), timeout=0)
                    if data:
                        bus["rx"].extend(bytes(data))
                buf, by_addr = bus["rx"], bus["by_addr"]
                if len(buf) > limit:
                    del buf[:-limit]
                while len(buf) >= 4:
                    axis = by_addr.get(buf[0])
                    if axis is None:
                        del buf[0]
                        continue
                    end = buf.find(bytes([CR]), 1)
                    if end < 0:
                        break
                    if end < 3:
                        del buf[0]
                        continue
                    frames.append((axis, bytes(buf[:end + 1])))
                    del buf[:end + 1]
                    self._stats["rx"] += 1
            except Exception:
                self._stats["err"] += 1
        return frames

    def _ingest(self, frames, now):
        """解析返回帧：统计成功/E2、E2 自动补使能、E2 洪水与 ACK 超时判障。

        返回 dict(ok, e2, reenabled, fault, reason)。本方法不碰 MaixPy，可直接单测。
        """
        now = float(now)
        if not hasattr(self, "_pending_ack_since"):
            self._pending_ack_since = {"yaw": None, "pitch": None}
        if not hasattr(self, "_ack_seen"):
            # 兼容用 __new__ 构造的轻量实例（离线解析），与上面的 _pending 同口径。
            self._ack_seen = {"yaw": False, "pitch": False}
            self._no_ack_warned = {"yaw": False, "pitch": False}
        out = {"frames": list(frames), "ok": 0, "e2": 0,
               "reenabled": [], "fault": False, "reason": None}
        e2_axes = []
        for axis, frame in frames:
            status = frame_status(frame)
            self._last_status[axis] = status
            if status is None:
                continue
            # 凡是能解析出状态的帧都证明链路活着 -> 刷新该轴 ACK 时刻。
            self._last_ack[axis] = now
            self._ack_seen[axis] = True
            self._pending_ack_since[axis] = None
            self._timeout_count[axis] = 0
            if status == STATUS_OK:
                out["ok"] += 1
                self._stats["ok"] += 1
            elif status == STATUS_E2:
                out["e2"] += 1
                self._stats["e2"] += 1
                e2_axes.append(axis)
                self._e2_times.append(now)
        if not bool(getattr(self.cfg, "ENABLE_ACK_WATCHDOG", True)):
            return out
        if e2_axes and bool(getattr(self.cfg, "E2_REENABLE", True)):
            for axis in sorted(set(e2_axes)):
                if self.enable(axis, now=now):
                    out["reenabled"].append(axis)
        window = float(getattr(self.cfg, "E2_WINDOW_S", 2.0))
        self._e2_times = [t for t in self._e2_times if now - t <= window]
        limit = int(getattr(self.cfg, "E2_FAULT_COUNT", 10))
        if limit > 0 and len(self._e2_times) > limit:
            out["fault"] = True
            out["reason"] = "e2_flood(%d in %.1fs)" % (len(self._e2_times), window)
            self.fault_reason = out["reason"]
            return out
        # ACK 硬超时：**按轴独立**启用 —— 只有该轴自己回过确认帧
        # （Response=Receive/Reached/Both）才要求它继续回帧；从未回过帧的轴
        # （Response=None / 未接线 / ID 不符）只告警一次、不再据此判障，
        # 否则另一轴正常也会把整机拖进 FAULT。
        timeout_ms = float(getattr(self.cfg, "RX_TIMEOUT_MS", 0) or 0)
        if timeout_ms > 0:
            for axis in self._ports:
                if not self._ack_seen[axis]:
                    if (self._last_cmd[axis] > self._last_ack[axis]
                            and not self._no_ack_warned[axis]):
                        self._no_ack_warned[axis] = True
                        out["no_ack"] = axis
                        print("[gimbal] WARN %s 从未返回确认帧：驱动器 Response 可能不是 "
                              "Receive/Reached/Both；该轴 ACK 看门狗已停用（不影响发令，"
                              "但无法确认到位）" % axis)
                    self._timeout_count[axis] = 0
                    continue
                pending = self._pending_ack_since.get(axis)
                if pending is None and self._last_cmd[axis] > self._last_ack[axis]:
                    pending = self._last_cmd[axis]
                if pending is None or now - pending <= timeout_ms / 1000.0:
                    self._timeout_count[axis] = 0
                    continue
                if self._last_ack[axis] >= self._last_cmd[axis]:
                    self._timeout_count[axis] = 0
                    continue
                self._timeout_count[axis] += 1
                self._stats["timeout"] += 1
                if self._timeout_count[axis] > int(getattr(self.cfg, "RX_TIMEOUT_LIMIT", 20)):
                    out["fault"] = True
                    out["reason"] = "ack_timeout:%s" % axis
                    self.fault_reason = out["reason"]
                    return out
        return out

    def poll(self, now=None):
        """非阻塞读各总线并处理反馈；返回 `_ingest` 的 dict（含 frames）。"""
        now = self._clock.perf_counter() if now is None else float(now)
        return self._ingest(self._drain(), now)

    def stats(self):
        return dict(self._stats)

    def close(self):
        closed = []
        for bus in self._buses:
            port = bus["port"]
            if any(port is done for done in closed):   # 共线时两轴同一个实例，只关一次
                continue
            closed.append(port)
            try:
                port.close()
            except Exception:
                pass
        self._buses = []
        self._ports.clear()
