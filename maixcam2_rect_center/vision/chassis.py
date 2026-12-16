"""MaixCAM2 U2 ↔ MSPM0 UART1. Only the vision worker owns this port."""
import os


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
        self.laps = self.corners = 0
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
        self.laps = self.corners = 0
        self.started = now if pressed_at is None else pressed_at
        self.sent = self.received = now
        self.last_valid = None
        try:
            self._send('P', int(task[1]))
        except Exception as exc:
            print('[car] prepare failed: %s' % exc)
            self.stop('UART ERR')

    def _responses(self):
        n = self.port.available(0)
        if n < 0:
            raise IOError('UART read failed')
        if n > 0:
            self.rx.extend(self.port.read(min(128, n), timeout=0) or b'')
        while len(self.rx) >= 6:
            if self.rx[0] != 0xA5 or crc8(self.rx[:5]) != self.rx[5]:
                del self.rx[0]
                continue
            packet = self.rx[:6]
            del self.rx[:6]
            if packet[1] | (packet[2] << 8) == self.session:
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
                return 'FAULT %d' % value
            if op == 'B':
                return 'NOT READY'
            if op == 'D':
                return 'DONE N%d %.1fs' % (value, now - self.started)
            if op == 'A' and self.phase in ('PREP', 'WAIT'):
                self.phase, self.laps = 'WAIT', value
            elif op == 'R' and self.phase in ('START', 'RUN'):
                self.phase, self.laps, self.corners = 'RUN', value >> 5, value & 31
            else:
                return 'STOPPED'
            self.received = now

        moving = self.task in ('Q4', 'Q5')
        valid = (moving and found and result and result.get('aim_valid')
                 and result.get('valid') and not result.get('hold')
                 and result['captured_at'] >= self.started)
        if valid:
            self.last_valid = result['captured_at']
        if moving and self.phase in ('START', 'RUN'):
            if now - self.last_valid >= self.cfg.CHASSIS_LOST_S:
                return 'LOST'
        if moving and self.phase in ('PREP', 'WAIT') and now - self.started >= self.cfg.CHASSIS_WAIT_S:
            return 'ALIGN TIMEOUT'
        aligned = valid and result.get('ref_mm') is not None and result['ref_mm'] <= 20
        if self.phase == 'WAIT' and (self.task == 'Q1' or aligned):
            self._send('G', self.cfg.CHASSIS_Q1_LAPS if self.task == 'Q1' else 0)
            self.phase, self.sent = 'START', now
        elif now - self.sent >= .10:
            self._send('H')
            self.sent = now
        return None

    def status(self):
        if self.phase == 'RUN':
            return '%s RUN N%d C%d/%d' % (self.task, self.laps, self.corners, 4*self.laps)
        if self.phase == 'WAIT' and self.task in ('Q4', 'Q5'):
            return self.task + ' ALIGN'
        return self.task + ' ' + self.phase
