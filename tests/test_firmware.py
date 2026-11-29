"""Offline, instruction-level regression tests for the deployed two-button build."""

from pathlib import Path
import unittest

from arm_simulator import Arm, Board, TIM4, USART1, USART3, load_hex, pulse


PREBUILT = Path(__file__).resolve().parents[1] / "prebuilt"
PICK_ARM, PICK_SMALL = 110, 131
OPEN, CLOSED = 120, 10


class FirmwareTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.main_image = load_hex(PREBUILT / "MainBoard.hex")
        cls.small_image = load_hex(PREBUILT / "SmallArmBoard.hex")

    def setUp(self):
        self.arm = Arm(self.main_image, self.small_image)

    def check_motion(self, steps):
        """Check each axis reaches its target while the other three hold."""
        expected = [pulse(90), pulse(90), pulse(CLOSED), pulse(150)]
        start = self.arm.trace.index(tuple(expected))
        milestones = []
        for axis, angle in steps:
            index = "BACS".index(axis)
            expected[index] = pulse(angle)
            for frame in range(start, len(self.arm.trace)):
                state = self.arm.trace[frame]
                for other in range(4):
                    if other != index:
                        self.assertEqual(state[other], expected[other], (axis, angle, frame))
                if state == tuple(expected):
                    start = frame + 1
                    milestones.append(frame)
                    break
            else:
                self.fail(f"{axis}{angle} was never reached")
        return milestones

    def test_button1_right_to_left(self):
        r = self.arm
        r.advance(60)
        # Starting away from home exercises the initial homing stages as well.
        for command, answer in (("B65", "BASE OK"), ("A100", "ARM OK"),
                                ("C75", "CLAW OK"), ("S125", "SMALL OK")):
            r.command(command, [answer], 75)
        r.trace.clear()
        r.press(4)
        r.advance(2300)
        steps = [("B", 0), ("A", PICK_ARM), ("S", PICK_SMALL),
                 ("C", OPEN), ("C", CLOSED), ("S", 150), ("A", 90), ("B", 90),
                 ("B", 180), ("A", PICK_ARM), ("S", PICK_SMALL), ("C", OPEN),
                 ("S", 150), ("A", 90), ("B", 90), ("C", CLOSED)]
        self.check_motion(steps)
        self.assertEqual(r.stop_count(), 1)

    def test_button2_left_to_right_and_front_dwell(self):
        r = self.arm
        r.advance(60)
        r.main.pressed.add(5)
        r.advance(2450)
        steps = [("B", 180), ("C", OPEN), ("A", PICK_ARM), ("S", PICK_SMALL),
                 ("C", CLOSED), ("S", 150), ("A", 90), ("B", 90),
                 ("B", 0), ("A", PICK_ARM), ("S", PICK_SMALL), ("C", OPEN),
                 ("S", 150), ("A", 90), ("B", 90), ("C", CLOSED)]
        front = self.check_motion(steps)[7]
        depart = next(i for i in range(front + 1, len(r.trace)) if r.trace[i][0] != pulse(90))
        self.assertIn(depart - front, range(100, 103))
        self.assertEqual(r.stop_count(), 1, "Holding button 2 repeated the operation")

    def test_button_edges_and_cross_cancellation(self):
        r = self.arm
        r.main.pressed.update((4, 5))
        r.advance(75)
        self.assertEqual(r.auto_count(), 0)
        r.main.pressed.clear()
        r.advance(10)
        r.main.pressed.update((4, 5))
        r.advance(10)
        r.main.pressed.clear()
        r.advance(10)
        self.assertEqual(r.auto_count(), 0)
        for start in (4, 5):
            for cancel in (4, 5):
                with self.subTest(start=start, cancel=cancel):
                    begins, stops = r.auto_count(), r.stop_count()
                    r.press(start)
                    self.assertGreater(r.auto_count(), begins)
                    r.press(cancel)
                    r.advance(100)
                    self.assertEqual(r.stop_count(), stops + 1)
                    frozen = r.auto_count()
                    r.advance(75)
                    self.assertEqual(r.auto_count(), frozen)

    def test_takeover(self):
        for source in ("base stick", "arm stick", "small stick", "claw switch", "link", "B", "A", "S", "C"):
            with self.subTest(source=source):
                r = Arm(self.main_image, self.small_image)
                r.advance(65)
                r.press(4)
                self.assertGreater(r.auto_count(), 0)
                r.command("?", ["MAIN OK", "SMALL OK"])
                starts = r.auto_count()
                if source == "base stick":
                    r.main.adc[3] = 3400
                elif source == "arm stick":
                    r.main.adc[2] = 1000
                elif source == "small stick":
                    r.small.adc[2] = 3300
                elif source == "claw switch":
                    r.main.pressed.add(1)
                elif source == "link":
                    r.small.transmit_link = r.main.transmit_link = False
                else:
                    answer = {"B": "BASE OK", "A": "ARM OK", "C": "CLAW OK", "S": "SMALL LIMIT"}
                    r.command(source + "65", [answer[source]])
                r.advance(320)
                self.assertEqual((r.auto_count(), r.stop_count()), (starts, 1))
                if source == "small stick":
                    self.assertIn("j", r.small.lines[USART3])
                    self.assertEqual(r.small.pwm("S"), pulse(180))
                self.assertFalse(any(msg in ("p", "d", "H", "j", "k") for msg in r.main.lines[USART1]))

    def test_bluetooth_clips_and_does_not_resume(self):
        r = self.arm
        r.advance(100)
        r.command("A150", ["ARM LIMIT"], 200)
        _, arm_limit, _, small = r.state()
        self.assertIn(small - arm_limit, range(223, 261))
        r.command("S180", ["SMALL OK"], 180)
        self.assertEqual((r.main.pwm("A"), r.small.pwm("S")), (arm_limit, pulse(180)))
        r.command("A90", ["ARM OK"], 140)
        r.command("S0", ["SMALL LIMIT"], 260)
        small_limit = r.small.pwm("S")
        self.assertIn(small_limit - pulse(90), range(223, 251))
        r.command("A20", ["ARM OK"], 180)
        self.assertEqual((r.main.pwm("A"), r.small.pwm("S")), (pulse(20), small_limit))

    def test_sticks_at_boundary_and_after_release(self):
        r = self.arm
        r.advance(70)
        r.main.adc[2], r.small.adc[2] = 3900, 200
        r.advance(250)
        state = r.state()
        self.assertIn(state[3] - state[1], range(223, 281))
        r.main.adc[2] = r.small.adc[2] = 2048
        r.advance(100)
        self.assertEqual(r.state(), state)
        r.main.adc[2], r.small.adc[2] = 100, 3900
        r.advance(330)
        self.assertEqual((r.main.pwm("A"), r.small.pwm("S")), (pulse(20), pulse(180)))

    def test_cold_start_link_loss_and_independent_resets(self):
        r = self.arm
        r.main.transmit_link = r.small.transmit_link = False
        r.advance(100)
        self.assertEqual(r.main.word(TIM4 + 0x20) & 0x100, 0)
        self.assertEqual(r.small.word(TIM4 + 0x20) & 0x10, 0)
        r.main.transmit_link = r.small.transmit_link = True
        r.advance(100)
        self.assertEqual((r.main.pwm("A"), r.small.pwm("S")), (pulse(90), pulse(150)))
        r.command("A20", ["ARM OK"], 130)
        r.command("S0", ["SMALL LIMIT"], 250)
        low = r.small.pwm("S")
        r.main = Board(self.main_image, "C")
        r.connect()
        r.advance(120)
        self.assertEqual(r.small.pwm("S"), low)
        r.command("S180", ["SMALL OK"], 240)
        r.command("A150", ["ARM OK"], 160)
        self.assertEqual(r.main.pwm("A"), pulse(150))
        r.small = Board(self.small_image, "S")
        r.connect()
        r.advance(160)
        for main_link, small_link in ((False, True), (True, False), (False, False)):
            r.main.transmit_link, r.small.transmit_link = main_link, small_link
            r.main.adc[2], r.small.adc[2] = 4090, 5
            r.advance(100)
            r.main.adc[2] = r.small.adc[2] = 2048
            r.advance(60)
            before = r.state()
            r.main.transmit_link = r.small.transmit_link = True
            r.advance(165)
            self.assertEqual(r.state(), before)
        self.assertGreater(r.check_count, 1500)

    def test_interleaved_control_clocks(self):
        r = self.arm
        r.advance(80)
        for tick in range(1400):
            if tick % 53 == 0:
                r.main.adc[2] = (0, 2048, 4095)[tick // 53 % 3]
            if tick % 37 == 0:
                r.small.adc[2] = (4095, 2048, 0)[tick // 37 % 3]
            if tick % 89 == 0:
                r.main.feed(USART1, ("A150", "S0", "A20", "S180")[tick // 89 % 4])
            if tick % 3:
                r.small.tick()
                r.inspect_gap()
            if tick % 5:
                r.main.tick()
                r.inspect_gap()
        self.assertGreater(r.check_count, 2000)
        self.assertGreaterEqual(r.min_gap, 223)
