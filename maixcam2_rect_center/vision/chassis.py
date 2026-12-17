"""MaixCAM2 U2 ↔ MSPM0 UART1. Only the vision worker owns this port."""
import os

BENDS_PER_LAP = 2


class RunTiming:
    """MSP timestamps since the first start-line detection. Only single-lap runs use the optional baseline."""
    def __init__(self, baseline=None):
        self.exits = {}
        self.finish_ms = None
        self.baseline = baseline

    def record(self, index, exit_ms, finish_ms):
        # A finish remains valid even when no bend was observed.
        if finish_ms and self.finish_ms is None:
            self.finish_ms = finish_ms
        fresh = (1 <= index <= 5 * BENDS_PER_LAP and
                 index > max(self.exits, default=0) and
                 exit_ms > max(self.exits.values(), default=0))
        if fresh:
            self.exits[index] = exit_ms
            print('[car] C%d exit_ms=%d' % (index, exit_ms))
        if finish_ms:
            print('[car] exits_ms=%s finish_ms=%d' % (self.exits, finish_ms))
        return fresh

    def predict_finish_ms(self, laps):
        """Scale the untravelled portion by the observed/reference elapsed ratio."""
        if self.finish_ms is not None:
            return self.finish_ms
        ref = self.baseline
        if laps != 1 or not isinstance(ref, (tuple, list)) or len(ref) != 3:
            return None
        if not all(isinstance(x, int) for x in ref) or not 0 < ref[0] < ref[1] <= ref[2]:
            return None
        index = max(self.exits, default=0)
        if index > BENDS_PER_LAP:
            return None
        if not index:
            return ref[2]
        elapsed = self.exits[index]
        return round(elapsed * ref[2] / ref[index-1])


def crc8(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ (7 if crc & 128 else 0)) & 255
    return crc


def frame(session, op, arg=0):
    body = bytes((0xA5, session & 255, session >> 8, ord(op), arg))
    return body + bytes((crc8(body),))


class Chassis:
    def __init__(self, cfg, port):
        self.cfg, self.port = cfg, port
        self.session = int.from_bytes(os.urandom(2), 'little')
        self.rx = bytearray()
        self.task = self.phase = self.message = ''
        self.laps = self.completed = 0
        if port is None:
            self.message = 'CAR UART ERR'

    @classmethod
    def open(cls, cfg):
        from maix import pinmap, uart
        if cfg.CHASSIS_DEV in (cfg.YAW_DEV, cfg.PITCH_DEV):
            raise ValueError('chassis UART overlaps gimbal')
        for pin, func in cfg.CHASSIS_PINS.items():
            result = pinmap.set_pin_function(pin, func)
            if getattr(result, 'value', result) not in (0, None):
                raise IOError('pinmap %s %s: %s' % (pin, func, result))
        port = uart.UART(cfg.CHASSIS_DEV, 115200)
        print('[car] %s 115200 8N1' % cfg.CHASSIS_DEV)
        return cls(cfg, port)

    def _send(self, op, arg=0):
        if self.port is None:
            raise IOError('U2 unavailable')
        data = frame(self.session, op, arg)
        n = self.port.write(data)
        if n is not None and n != len(data):
            raise IOError('short write: %s' % n)

    def stop(self, reason=''):
        name = self.task
        self.task = self.phase = ''
        try:
            self._send('S')
        except Exception as exc:
            print('[car] stop failed: %s' % exc)
            reason = 'UART ERR'
        self.message = ('%s %s' % (name, reason)).strip() if reason else ''
        if self.message:
            print('[car] ' + self.message)

    def close(self):
        self.stop()
        if self.port is not None:
            self.port.close()

    def select(self, task, now, pressed_at=None):
        self.session = self.session % 65535 + 1
        self.rx.clear()
        self.task, self.phase, self.message = task, 'PREP', ''
        self.laps = self.completed = 0
        self.started = now if pressed_at is None else pressed_at
        self.sent = self.received = now
        self.last_valid = None
        self.timing = RunTiming(getattr(self.cfg, 'CHASSIS_TIMING_MS', None))
        try:
            # MSPM0 仅接受 1..5，Q6 和 Q4 共用同一条单圈路线。
            self._send('P', 4 if task == 'Q6' else int(task[1]))
        except Exception as exc:
            print('[car] prepare failed: %s' % exc)
            self.stop('UART ERR')

    def _responses(self):
        n = self.port.available(0)
        if n < 0:
            raise IOError('UART read failed')
        if n > 0:
            self.rx.extend(self.port.read(min(128, n), timeout=0) or b'')
        while self.rx:
            if self.rx[0] not in (0xA5, 0x5A):
                del self.rx[0]
                continue
            size = 11 if self.rx[0] == 0x5A else 6
            if len(self.rx) < size:
                break
            if crc8(self.rx[:size-1]) != self.rx[size-1]:
                del self.rx[0]
                continue
            packet = self.rx[:size]
            del self.rx[:size]
            if (packet[1] | (packet[2] << 8)) != self.session:
                continue
            if size == 11:
                if self.phase in ('START', 'MARK', 'RUN'):
                    fresh = self.timing.record(packet[3], int.from_bytes(packet[4:7], 'little'),
                                               int.from_bytes(packet[7:10], 'little'))
                    if fresh and not self.timing.finish_ms:
                        prediction = self.timing.predict_finish_ms(self.laps)
                        if prediction:
                            print('[car] C%d predicted_finish_ms=%d' % (packet[3], prediction))
                continue  # Timing data alone cannot renew the status watchdog.
            yield chr(packet[3]), packet[4]

    def poll(self, now, result, found):
        """Return a terminal reason. A heartbeat can never initiate motion."""
        try:
            return self._poll(now, result, found)
        except Exception as exc:
            print('[car] UART error: %s' % exc)
            return 'UART ERR'

    def _poll(self, now, result, found):
        if now - self.received >= .5:
            return 'NO ACK'
        for op, value in self._responses():
            if op == 'F':
                return 'NO MARK' if value == 8 else 'FAULT %d' % value
            if op == 'B':
                return 'NOT READY'
            if op == 'A' and self.phase in ('PREP', 'WAIT'):
                self.phase, self.laps = 'WAIT', value
            elif op in ('W', 'R', 'D') and self.phase in ('START', 'MARK', 'RUN'):
                laps = value >> 5 if op == 'R' else value
                if not 1 <= laps <= 5 or laps != self.laps:
                    return 'BAD LAPS'
                if op == 'W':
                    if self.phase == 'RUN':
                        return 'STOPPED'
                    self.phase = 'MARK'
                elif op == 'R':
                    completed = value & 31
                    if not self.completed <= completed < laps:
                        return 'BAD COURSE'
                    self.phase, self.completed = 'RUN', completed
                else:
                    self.completed = laps
                    if self.timing.finish_ms is not None:
                        return 'DONE N%d %.2fs' % (laps, self.timing.finish_ms / 1000.)
                    return 'DONE N%d' % laps
            else:
                return 'STOPPED'
            self.received = now

        moving = self.task in ('Q4', 'Q5', 'Q6')
        valid = (moving and found and result and result.get('aim_valid')
                 and result.get('valid') and not result.get('hold')
                 and result['captured_at'] >= self.started)
        if valid:
            self.last_valid = result['captured_at']
        if moving and self.phase in ('START', 'MARK', 'RUN'):
            if now - self.last_valid >= self.cfg.CHASSIS_LOST_S:
                return 'LOST'
        if moving and self.phase in ('PREP', 'WAIT') and now - self.started >= self.cfg.CHASSIS_WAIT_S:
            return 'ALIGN TIMEOUT'
        aligned = valid and (result.get('circle_ready', False) if self.task == 'Q6' else
                             result.get('ref_mm') is not None and result['ref_mm'] <= 20)
        if self.phase == 'WAIT' and (self.task == 'Q1' or aligned):
            self._send('G', self.cfg.CHASSIS_Q1_LAPS if self.task == 'Q1' else 0)
            if self.task == 'Q1':
                self.laps = self.cfg.CHASSIS_Q1_LAPS or self.laps
            else:
                self.laps = 2 if self.task == 'Q5' else 1
            self.phase, self.sent = 'START', now
        elif now - self.sent >= .10:
            self._send('H')
            self.sent = now
        return None

    def status(self):
        if self.phase == 'RUN':
            return '%s RUN LAP %d/%d' % (self.task, self.completed, self.laps)
        if self.phase == 'MARK':
            return self.task + ' WAIT LINE'
        if self.phase == 'WAIT' and self.task in ('Q4', 'Q5', 'Q6'):
            return self.task + ' ALIGN'
        return self.task + ' ' + self.phase
