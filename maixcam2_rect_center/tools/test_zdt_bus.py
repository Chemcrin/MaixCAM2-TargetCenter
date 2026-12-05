"""Regressions for StepperLink sharing one UART between both axes (multi-drop bus).

板端串口在 PC 上跑不了，这里用假 UART 复现"两台驱动器并联在同一条线"的真实字节流：
开几条端口、pinmap 是否只设一次、发令地址是否各归各、交错的回帧能否按地址分回、
撞地址时是否拒绝开总线。
"""
import os
import sys
import types
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(__file__)))

from config import Config
from vision.zdt import CR, StepperLink, bus_plan, cmd_position


class FakeUART:
    """够用的 UART：写入进 tx 缓冲，待读字节由测试塞进 rx。"""

    instances = []

    def __init__(self, dev, baud):
        self.dev, self.baud = dev, baud
        self.rx = bytearray()
        self.tx = bytearray()
        self.closed = 0
        FakeUART.instances.append(self)

    def available(self, timeout=0):
        return len(self.rx)

    def read(self, size, timeout=0):
        data = bytes(self.rx[:size])
        del self.rx[:size]
        return data

    def write(self, payload):
        self.tx.extend(bytes(payload))
        return len(payload)

    def close(self):
        self.closed += 1


class FakePinmap:
    def __init__(self):
        self.calls = []

    def set_pin_function(self, pin, func):
        self.calls.append((pin, func))
        return 0

    def get_pin_function(self, pin):
        return "UART0_TX"


def install_fake_maix():
    maix = types.ModuleType("maix")
    maix.uart = types.SimpleNamespace(UART=FakeUART)
    maix.pinmap = FakePinmap()
    sys.modules["maix"] = maix
    return maix


def cfg_with(**overrides):
    base = dict(YAW_DEV="/dev/ttyS0", PITCH_DEV="/dev/ttyS0",
                YAW_PINS={"A28": "UART0_TX", "A29": "UART0_RX"},
                PITCH_PINS={"A28": "UART0_TX", "A29": "UART0_RX"},
                ADDR_YAW=1, ADDR_PITCH=2)
    base.update(overrides)
    return type('BusCfg', (Config,), base)


ACK_OK = bytes([0xF3, 0x02, CR])          # 帧体：func + status + 0x6B


class SharedBusTest(unittest.TestCase):
    def setUp(self):
        FakeUART.instances = []
        self.maix = install_fake_maix()

    def test_two_axes_share_one_port_and_one_pinmap(self):
        link = StepperLink(cfg_with())
        self.assertEqual(len(FakeUART.instances), 1)
        self.assertEqual([bus["axes"] for bus in link._buses], [["yaw", "pitch"]])
        self.assertIs(link._ports["yaw"], link._ports["pitch"])
        # 两轴引脚表一致，不应重复设两遍
        self.assertEqual(len(self.maix.pinmap.calls), 2)

    def test_tx_carries_own_address(self):
        link = StepperLink(cfg_with())
        self.assertTrue(link.move("yaw", True, 100, 60, 10))
        self.assertTrue(link.move("pitch", False, 50, 60, 10))
        self.assertEqual(bytes(FakeUART.instances[0].tx),
                         cmd_position(1, True, 60, 100, acc=10) +
                         cmd_position(2, False, 60, 50, acc=10))

    def test_rx_frames_are_split_by_address(self):
        link = StepperLink(cfg_with())
        port = FakeUART.instances[0]
        # 先掺两字节垃圾，再交错来两帧
        port.rx.extend(bytes([0x00, 0xFF]) + bytes([1]) + ACK_OK +
                       bytes([2]) + ACK_OK + bytes([1]) + ACK_OK)
        feedback = link.poll(1.0)
        self.assertEqual([axis for axis, _ in feedback["frames"]],
                         ["yaw", "pitch", "yaw"])
        self.assertEqual(feedback["ok"], 3)
        self.assertTrue(link._ack_seen["yaw"])
        self.assertTrue(link._ack_seen["pitch"])

    def test_e2_frame_only_reenables_its_own_axis(self):
        link = StepperLink(cfg_with())
        port = FakeUART.instances[0]
        port.rx.extend(bytes([2, 0xF3, 0xE2, CR]))
        port.tx = bytearray()
        feedback = link.poll(1.0)
        self.assertEqual(feedback["reenabled"], ["pitch"])
        self.assertEqual(bytes(port.tx), bytes([2]) + bytes([0xF3, 0xAB, 1, 0, CR]))

    def test_same_address_refuses_to_open_bus(self):
        link = StepperLink(cfg_with(ADDR_YAW=2, ADDR_PITCH=2))
        self.assertEqual(FakeUART.instances, [])
        self.assertEqual(link.fault_reason, "addr_conflict")
        self.assertFalse(link._stats["yaw"])
        self.assertFalse(link._stats["pitch"])
        self.assertFalse(link.enable())

    def test_close_does_not_double_close_shared_port(self):
        link = StepperLink(cfg_with())
        link.close()
        self.assertEqual(FakeUART.instances[0].closed, 1)
        self.assertEqual(link._buses, [])


class SeparateBusTest(unittest.TestCase):
    def setUp(self):
        FakeUART.instances = []
        install_fake_maix()

    def test_legacy_two_ports_still_supported(self):
        link = StepperLink(cfg_with(YAW_DEV="/dev/ttyS2", PITCH_DEV="/dev/ttyS0",
                                    YAW_PINS={"B0": "UART2_TX", "B1": "UART2_RX"},
                                    ADDR_YAW=2, ADDR_PITCH=1))
        self.assertEqual(len(FakeUART.instances), 2)
        self.assertEqual([bus["axes"] for bus in link._buses], [["yaw"], ["pitch"]])
        link.move("pitch", True, 10, 60, 0)
        self.assertEqual(bytes(FakeUART.instances[1].tx)[0], 1)


class BusPlanTest(unittest.TestCase):
    def test_plan_groups_and_flags_conflict(self):
        plan = bus_plan(cfg_with())
        self.assertEqual(len(plan), 1)
        self.assertFalse(plan[0]["conflict"])
        self.assertEqual(plan[0]["by_addr"], {1: "yaw", 2: "pitch"})
        self.assertTrue(bus_plan(cfg_with(ADDR_PITCH=1))[0]["conflict"])


if __name__ == "__main__":
    unittest.main()
