"""Run the two Cortex-M3 images from reset with GPIO, ADC, UART and PWM models."""

from collections import deque
import struct

from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS
from unicorn import UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_PC

FLASH = 0x08000000
SRAM = 0x20000000
TIM4 = 0x40000800
USART1 = 0x40013800
USART3 = 0x40004800
ADC1 = 0x40012400
GPIOA_IDR = 0x40010808
SYSTICK = 0xE000E010
COMPARE = {"B": 0x34, "S": 0x38, "A": 0x3C, "C": 0x40}
MIN_GAP_US = 223


def pulse(angle):
    return 500 + (angle * 2000 + 90) // 180


def load_hex(path):
    flash = bytearray(b"\xff" * 65536)
    base = 0
    for line in path.read_text(encoding="ascii").splitlines():
        data = bytes.fromhex(line.removeprefix(":"))
        length, offset, kind = struct.unpack(">BHB", data[:4])
        if len(data) != length + 5 or sum(data) & 255:
            raise ValueError(f"Invalid Intel HEX record in {path.name}")
        payload = data[4:-1]
        if kind == 0:
            index = base + offset - FLASH
            if not 0 <= index <= len(flash) - length:
                raise ValueError("Firmware exceeds target address range")
            flash[index:index + length] = payload
        elif kind == 4:
            base = int.from_bytes(payload, "big") << 16
        elif kind == 1:
            return bytes(flash)
    raise ValueError("Missing Intel HEX end-of-file record")


class Board:
    def __init__(self, firmware, final_axis):
        self.core = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        for address, size in ((FLASH, 65536), (SRAM, 20480),
                              (0x40000000, 0x30000), (0xE000E000, 0x1000)):
            self.core.mem_map(address, size)
        self.core.mem_write(FLASH, firmware)
        sp, pc = struct.unpack_from("<II", firmware)
        self.core.reg_write(UC_ARM_REG_SP, sp)
        self.core.reg_write(UC_ARM_REG_PC, pc)
        self.rx = {USART1: deque(), USART3: deque()}
        self.tx = {USART1: bytearray(), USART3: bytearray()}
        self.lines = {USART1: [], USART3: []}
        self.peer = None
        self.transmit_link = True
        self.adc = {2: 2048, 3: 2048}
        self.pressed = set()
        self.frame = 0
        self.last_pwm = TIM4 + COMPARE[final_axis]
        self._retiring_store = False
        self.core.hook_add(UC_HOOK_MEM_READ, self._read, begin=0x40000000, end=0x4002FFFF)
        self.core.hook_add(UC_HOOK_MEM_READ, self._read, begin=SYSTICK, end=SYSTICK + 3)
        self.core.hook_add(UC_HOOK_MEM_WRITE, self._write, begin=0x40000000, end=0x4002FFFF)

    def word(self, address):
        return int.from_bytes(self.core.mem_read(address, 4), "little")

    def pwm(self, axis):
        return self.word(TIM4 + COMPARE[axis])

    def feed(self, port, line):
        self.rx[port].extend((line + "\n").encode("ascii"))

    def _read(self, cpu, access, address, size, unused, user_data):
        if address == SYSTICK:
            value = 0x10005  # COUNTFLAG and the firmware's clock/enable settings
        elif address in self.rx:
            value = 0xA0 if self.rx[address] else 0x80
        elif address - 4 in self.rx:
            value = self.rx[address - 4].popleft()
        elif address == ADC1 + 8:
            value = self.word(address) & ~12  # Calibration completes
        elif address == ADC1:
            value = 2  # End of conversion
        elif address == ADC1 + 0x4C:
            value = self.adc[self.word(ADC1 + 0x34)]
        elif address == GPIOA_IDR:
            value = sum(1 << pin for pin in (1, 4, 5) if pin not in self.pressed)
        else:
            return
        cpu.mem_write(address, value.to_bytes(size, "little"))

    def _write(self, cpu, access, address, size, value, user_data):
        if self._retiring_store:
            return
        if address - 4 in self.tx:
            port = address - 4
            self.tx[port].append(value)
            if value == 10:
                line = self.tx[port].decode("ascii").strip()
                self.tx[port].clear()
                self.lines[port].append(line)
                if port == USART3 and self.transmit_link:
                    self.peer.feed(USART3, line)
        elif address == self.last_pwm:
            self.frame += 1
            cpu.emu_stop()

    def tick(self):
        previous = self.frame
        self.core.emu_start(self.core.reg_read(UC_ARM_REG_PC) | 1, 0, count=60000)
        if self.frame != previous + 1:
            raise AssertionError(f"Firmware stalled at PC={self.core.reg_read(UC_ARM_REG_PC):#x}")
        # Unicorn stops inside the memory hook. Let the final store retire once.
        self._retiring_store = True
        self.core.emu_start(self.core.reg_read(UC_ARM_REG_PC) | 1, 0, count=1)
        self._retiring_store = False


class Arm:
    def __init__(self, main_image, small_image):
        self.main = Board(main_image, "C")
        self.small = Board(small_image, "S")
        self.connect()
        self.trace = []
        self.previous = {}
        self.check_count = 0
        self.min_gap = None

    def connect(self):
        self.main.peer = self.small
        self.small.peer = self.main

    def state(self):
        return (self.main.pwm("B"), self.main.pwm("A"), self.main.pwm("C"), self.small.pwm("S"))

    def inspect_gap(self):
        def compares(board, mask, axis):
            if not board.word(TIM4 + 0x20) & mask:
                self.previous.pop(board, None)
                return ()
            now = board.pwm(axis)
            old = self.previous.get(board)
            if old is None or old[0] != board.frame:
                self.previous[board] = (board.frame, now, old[1] if old else now)
            return self.previous[board][1:]
        large = compares(self.main, 0x100, "A")
        small = compares(self.small, 0x10, "S")
        if large and small:
            # Each timer can still be using its previous buffered compare.
            gap = min(small) - max(large)
            self.check_count += 1
            self.min_gap = gap if self.min_gap is None else min(gap, self.min_gap)
            if gap < MIN_GAP_US:
                raise AssertionError(f"PWM gap {gap} us at frames {self.main.frame}/{self.small.frame}")

    def advance(self, count):
        for _ in range(count):
            self.small.tick()
            self.inspect_gap()
            self.main.tick()
            self.inspect_gap()
            self.trace.append(self.state())

    def command(self, line, expected, frames=10):
        answers = self.main.lines[USART1]
        start = len(answers)
        self.main.feed(USART1, line)
        self.advance(frames)
        if answers[start:] != expected:
            raise AssertionError(f"Command {line!r} returned {answers[start:]!r}, expected {expected!r}")

    def press(self, pin):
        self.main.pressed.add(pin)
        self.advance(6)
        self.main.pressed.remove(pin)
        self.advance(6)

    def auto_count(self):
        return sum(line.startswith("P") for line in self.main.lines[USART3])

    def stop_count(self):
        return self.main.lines[USART3].count("H")
