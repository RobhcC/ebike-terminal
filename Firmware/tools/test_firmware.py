"""Exercise the Keil ARM image with simulated peripherals (pyelftools, unicorn)."""
from functools import reduce
from operator import xor
from pathlib import Path
from struct import pack, unpack
import unittest

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS
from unicorn import UC_HOOK_CODE, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
from unicorn.arm_const import (
    UC_ARM_REG_PC, UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PRIMASK,
    UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3,
)

AXF = Path(__file__).resolve().parents[1] / "OUTPUT" / "EbikeTerminal.axf"
GPIOB = 0x40010C00
I2C1 = 0x40005400
USART2 = 0x40004400
RETURN = 0x0800FFFE
IDLE, ARMED, SUSPECT, ALARM = range(4)
MOVE = 1200  # X acceleration, raw units (about 73 mg)


class Firmware(unittest.TestCase):
    def setUp(self):
        self.cpu = cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        cpu.mem_map(0x08000000, 65536)
        cpu.mem_map(0x20000000, 20480)
        cpu.mem_map(0x40000000, 0x20000)
        with AXF.open("rb") as f:
            elf = ELFFile(f)
            self.sym = {s.name: s["st_value"]
                        for s in elf.get_section_by_name(".symtab").iter_symbols()}
            for section in elf.iter_sections():
                if section["sh_flags"] & 2:
                    cpu.mem_write(section["sh_addr"], section.data())
        cpu.mem_write(USART2, pack("<I", 0x80))  # TXE
        self.time = 0
        self.call("State_Init")

    def call(self, name, *args):
        cpu = self.cpu
        sp = self.sym["__initial_sp"] - 8
        cpu.reg_write(UC_ARM_REG_SP, sp)
        cpu.reg_write(UC_ARM_REG_LR, RETURN | 1)
        for reg, arg in zip((UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3), args):
            cpu.reg_write(reg, arg)
        if len(args) == 5:
            cpu.mem_write(sp, pack("<I", args[4]))
        cpu.emu_start(self.sym[name], RETURN, count=500000)
        self.assertEqual(cpu.reg_read(UC_ARM_REG_PC), RETURN, name)
        return cpu.reg_read(UC_ARM_REG_R0)

    def value(self, name, size=1):
        return int.from_bytes(self.cpu.mem_read(self.sym[name], size), "little")

    def advance(self, ms):
        self.time = (self.time + ms) & 0xFFFFFFFF
        self.cpu.mem_write(self.sym["sys_ms"], pack("<I", self.time))

    def sentence(self, body):
        data = ("$" + body + f"*{reduce(xor, body.encode()):02X}\r\n").encode()
        head = self.value("rx_head", 2)
        for c in data:
            self.cpu.mem_write(self.sym["rx_buf"] + head, bytes([c]))
            head = (head + 1) % 512
        self.cpu.mem_write(self.sym["rx_head"], pack("<H", head))
        self.call("GNSS_Poll")

    def gga(self, utc, lat="3100.00000", hdop="1.2"):
        self.sentence(f"GNGGA,{utc},{lat},N,12100.00000,E,1,10,{hdop},0,M,0,M,,")

    def fix(self, far=False):
        self.sentence("GNGSA,A,3,,,,,,,,,,,,,1.5,1.2,0.8")
        sec = self.time // 1000
        self.gga(f"12{sec // 60:02}{sec % 60:02}.{self.time % 1000:03}", "3100.00600" if far else "3100.00000")

    def test_fix_validity_and_expiration(self):
        self.gga("120000")
        self.assertFalse(self.call("GNSS_IsValid"))
        self.sentence("GNGSA,A,3")
        self.assertTrue(self.call("GNSS_IsValid"))
        self.advance(4000)
        self.gga("120000.00")
        self.sentence("GNRMC,120004,A,3100.01000,N,12100.00000,E,1,2,010126")
        self.advance(1000)
        self.sentence("GNGSA,A,3")
        self.assertFalse(self.call("GNSS_IsValid"))
        self.gga("120005", hdop="2.0")
        self.assertTrue(self.call("GNSS_IsValid"))
        self.advance(5000)
        self.gga("120010")
        self.assertFalse(self.call("GNSS_IsValid"))
        self.sentence("GNGSA,A,2")
        self.assertFalse(self.call("GNSS_IsValid"))
        self.sentence("GNGSA,A,3")
        self.assertTrue(self.call("GNSS_IsValid"))
        for bad in ("", "2.1", "0", "1x"):
            self.gga("120011", hdop=bad)
            self.assertFalse(self.call("GNSS_IsValid"), bad)
        for bad in ("", "9100.00", "3160.00", "3100x", "100"):
            self.gga("120012", lat=bad)
            self.assertFalse(self.call("GNSS_IsValid"), bad)

    def test_clock_wrap_and_bad_fixes(self):
        self.advance(0xFFFFFF00)
        self.sentence("GNGSA,A,3")
        self.gga("235959.000")
        self.advance(4999)
        self.assertTrue(self.call("GNSS_IsValid"))
        self.advance(1)
        self.assertFalse(self.call("GNSS_IsValid"))
        self.sentence("GNGSA,A,3")
        for fields in ("246000,3100,N,12100,E,1", "000000,3100,E,12100,E,1",
                       "000000,3100,N,18000.01,E,1", "000000,3100,N,12100,E,0"):
            self.sentence(f"GNGGA,{fields},10,1.1")
            self.assertFalse(self.call("GNSS_IsValid"), fields)
        self.gga("000000")
        self.assertTrue(self.call("GNSS_IsValid"))

    def test_reference_across_antimeridian(self):
        self.call("Detect_RefReset")
        for lon in [1799999900, -1799999900] * 5:
            self.call("Detect_RefFeed", 0, lon & 0xFFFFFFFF)
        bits = self.call("Detect_Displacement", 0, (-1799999900) & 0xFFFFFFFF)
        self.assertAlmostEqual(unpack("<f", pack("<I", bits))[0], 1.112, places=2)

    def sample(self, cpu, address, size, user):
        if self.acc is not None:
            cpu.mem_write(cpu.reg_read(UC_ARM_REG_R0), pack("<hhh", self.acc, 0, 16384))
            cpu.mem_write(cpu.reg_read(UC_ARM_REG_R1), bytes(6))
        cpu.reg_write(UC_ARM_REG_R0, int(self.acc is None))
        cpu.reg_write(UC_ARM_REG_PC, cpu.reg_read(UC_ARM_REG_LR))

    def ticks(self, n, acc=0, key=0):
        self.acc = acc
        self.cpu.mem_write(GPIOB + 8, pack("<I", 0x3000 ^ (key << 12)))
        for _ in range(n):
            self.advance(10)
            self.call("State_Tick10ms")

    def start_arming(self):
        addr = self.sym["IMU_Read"] & ~1
        self.cpu.hook_add(UC_HOOK_CODE, self.sample, begin=addr, end=addr)
        self.ticks(3, key=1)
        self.assertEqual(self.value("st"), ARMED)

    def arm(self):
        self.start_arming()
        for i in range(10):
            self.ticks(99)
            self.fix()
            self.ticks(1)
            self.assertEqual(self.value("ref_n"), i + 1)
        self.assertEqual(self.value("arm_stage"), 2)

    def test_cold_start_without_gnss(self):
        self.start_arming()
        self.ticks(298)
        self.assertFalse(self.call("Detect_BaselineReady"))
        self.ticks(1)
        self.assertTrue(self.call("Detect_BaselineReady"))
        self.ticks(50, MOVE)
        self.assertEqual(self.value("st"), SUSPECT)
        for _ in range(5):
            self.fix(far=True)
            self.ticks(200, MOVE)
        self.assertEqual(self.value("st"), SUSPECT)
        self.assertFalse(self.value("ref_ready"))
        self.assertFalse(self.value("alarm_on"))
        self.ticks(500)
        self.assertEqual(self.value("st"), ARMED)
        self.assertFalse(self.value("ref_ready"))

    def test_imu_configuration_retry(self):
        writes = []

        def transfer(cpu, address, size, user):
            error = 0
            if address == self.sym["I2C_ReadBytes"] & ~1:
                reg = cpu.reg_read(UC_ARM_REG_R2)
                cpu.mem_write(cpu.reg_read(UC_ARM_REG_R3), bytes([0x68]) if reg == 0x75 else bytes(14))
            else:
                writes.append(bytes(cpu.mem_read(cpu.reg_read(UC_ARM_REG_R2), 2)))
                error = int(len(writes) == 2)
            cpu.reg_write(UC_ARM_REG_R0, error)
            cpu.reg_write(UC_ARM_REG_PC, cpu.reg_read(UC_ARM_REG_LR))

        for name in ("I2C_ReadBytes", "I2C_WriteBytes"):
            addr = self.sym[name] & ~1
            self.cpu.hook_add(UC_HOOK_CODE, transfer, begin=addr, end=addr)
        for delay, expected in [(1000, 2), (999, 2), (1, 7)]:
            self.advance(delay)
            self.assertEqual(self.call("IMU_Read", 0x20004000, 0x20004010), 1)
            self.assertEqual(len(writes), expected)
        self.advance(10)
        self.assertEqual(self.call("IMU_Read", 0x20004000, 0x20004010), 0)

    def test_touch_and_rearm(self):
        self.arm()
        self.ticks(10, 3000)
        self.ticks(1)
        self.assertEqual(self.value("st"), SUSPECT)
        self.assertGreater(unpack("<f", self.cpu.mem_read(self.sym["touch_peak"], 4))[0], 150)
        self.ticks(500)
        self.assertEqual(self.value("st"), ARMED)
        self.ticks(3, key=1)
        self.assertEqual(self.value("st"), IDLE)
        self.ticks(3)
        self.ticks(3, key=1)
        self.assertEqual(self.value("var_n"), 1)
        self.assertEqual(self.value("ref_n"), 0)

    def test_alarm_and_imu_loss(self):
        self.arm()
        self.ticks(49, MOVE)
        self.assertEqual(self.value("st"), ARMED)
        self.ticks(1, MOVE)
        self.assertEqual(self.value("st"), SUSPECT)
        for new, count in [(True, 1), (False, 1), (True, 2), (True, 3)]:
            if new:
                self.fix(far=True)
            self.ticks(200, MOVE)
            self.assertEqual(self.value("cnt"), count)
            self.assertEqual(self.value("st"), ALARM if count == 3 else SUSPECT)
        self.ticks(3, key=2)
        self.assertTrue(self.value("silenced"))
        self.assertTrue(self.value("alarm_on"))
        self.ticks(197)
        for acc in [None] * 15 + [0] * 14:
            self.fix(far=True)
            self.ticks(200, acc)
            self.assertEqual(self.value("st"), ALARM)
        self.fix(far=True)
        self.ticks(200)
        self.assertEqual(self.value("st"), ARMED)
        self.assertFalse(self.value("ref_ready"))
        self.assertFalse(self.value("alarm_on"))

    def test_motion_outlasts_window(self):
        self.arm()
        self.ticks(6050, MOVE)
        self.assertEqual(self.value("st"), SUSPECT)
        for _ in range(3):
            self.fix(far=True)
            self.ticks(200, MOVE)
        self.assertEqual(self.value("st"), ALARM)

    def test_i2c_address_and_receive_tail(self):
        # Model ready flags, incoming data, and hardware clearing START/STOP.
        # Inspect program order only. Wire timing still needs a board.
        cpu = self.cpu
        buf = 0x20004000
        tx, rx, stops = [], [], []
        cpu.mem_write(I2C1, pack("<H", 0x401))  # PE + ACK
        cpu.mem_write(I2C1 + 20, pack("<H", 0xC7))  # SB, ADDR, BTF, RXNE, TXE

        def read_reg(cpu, access, addr, size, value, user):
            if addr == I2C1:
                cr1 = int.from_bytes(cpu.mem_read(addr, 2), "little")
                cpu.mem_write(addr, pack("<H", cr1 & ~0x300))
            if addr == I2C1 + 16:
                rx.append(len(rx) + 1)
                cpu.mem_write(addr, pack("<H", rx[-1]))

        def write_reg(cpu, access, addr, size, value, user):
            if addr == I2C1 + 16:
                tx.append(value)
            if addr == I2C1 and value & 0x200:
                stops.append((len(rx), value & 0xC00, cpu.reg_read(UC_ARM_REG_PRIMASK)))

        cpu.hook_add(UC_HOOK_MEM_READ, read_reg, begin=I2C1, end=I2C1 + 20)
        cpu.hook_add(UC_HOOK_MEM_WRITE, write_reg, begin=I2C1, end=I2C1 + 20)
        self.assertEqual(self.call("I2C_WriteBytes", I2C1, 0x3C, buf, 1), 0)
        self.assertEqual(tx, [0x78, 0])
        for n in (1, 2, 3, 14):
            tx.clear()
            rx.clear()
            stops.clear()
            self.assertEqual(self.call("I2C_ReadBytes", I2C1, 0x68, 0x3B, buf, n), 0)
            self.assertEqual(tx, [0xD0, 0x3B, 0xD1])
            self.assertEqual(cpu.mem_read(buf, n), bytes(range(1, n + 1)))
            self.assertEqual(stops, [(max(0, n - 2), 0x800 if n == 2 else 0, 1)])
            self.assertEqual(cpu.reg_read(UC_ARM_REG_PRIMASK), 0)
            self.assertEqual(cpu.mem_read(I2C1, 2), pack("<H", 0x401))
        cpu.mem_write(I2C1 + 20, pack("<H", 0x400))  # NACK
        self.assertEqual(self.call("I2C_ReadBytes", I2C1, 0x68, 0x75, buf, 1), 1)

    def test_oled_reconnect(self):
        writes = []

        def send(cpu, address, size, user):
            writes.append(bytes(cpu.mem_read(cpu.reg_read(UC_ARM_REG_R2),
                                             cpu.reg_read(UC_ARM_REG_R3))))
            cpu.reg_write(UC_ARM_REG_R0, int(len(writes) == 1))
            cpu.reg_write(UC_ARM_REG_PC, cpu.reg_read(UC_ARM_REG_LR))

        addr = self.sym["I2C_WriteBytes"] & ~1
        self.cpu.hook_add(UC_HOOK_CODE, send, begin=addr, end=addr)
        self.call("OLED_Clear")
        self.advance(1000)
        self.call("OLED_RefreshStep")
        self.advance(999)
        self.call("OLED_RefreshStep")
        self.assertEqual(len(writes), 1)
        self.advance(1)
        for _ in range(8):
            self.call("OLED_RefreshStep")
        self.assertEqual(writes[0], writes[1])
        self.assertEqual(writes[1][:4], bytes([0, 0xAE, 0x20, 2]))
        self.assertEqual([cmd[1] for cmd in writes[2::2]], list(range(0xB0, 0xB8)))
        self.assertFalse(self.value("dirty"))

    def test_chinese_glyph(self):
        buf = 0x20004000
        self.cpu.mem_write(buf, "中\0".encode())
        self.call("OLED_ShowString", 0, 0, buf)
        fb = self.cpu.mem_read(self.sym["fb"], 256)
        rows = unpack("<12H", self.cpu.mem_read(self.sym["OLED_FontZh12x12"], 24))
        for y in range(12):
            row = sum(((fb[128 * (y // 8) + x] >> (y % 8)) & 1) << (11 - x)
                      for x in range(12))
            self.assertEqual(row, rows[y])


if __name__ == "__main__":
    unittest.main()
